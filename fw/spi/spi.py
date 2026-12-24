"""Host-side SPI drivers for PEMU: SpiMaster (fw/spi/spi_master.s) and SpiSlave
(fw/spi/spi_slave.s).

    m = SpiMaster(host, core=2, mosi=0, sck=1, cs=2, miso=3, mode=0, bits=8, sck_hz=4e6)
    await m.setup()
    rx = await m.transfer([0x9F, 0, 0, 0])        # full duplex, CS framed
    await m.write([0x06])                         # MOSI only (no RX words to pop)
    await m.transfer([0x03, 0, 0], hold=True)     # keep CS low ...
    data = await m.read(16)                       # ... and clock 16 words of fill out
    await m.cs_release()

    s = SpiSlave(host, core=0, sck=16, mosi=17, cs=18, miso=0, mode=0, bits=8)
    await s.setup(); await s.respond([0xAB, 0xCD]); words = await s.received(2)
"""

import os

from fw.lib.fwbuild import build, clkdiv, load, pin_mask, shiftcfg
from fw.lib.host import FIFO_DEPTH

HERE = os.path.dirname(os.path.abspath(__file__))
MASTER_SRC = os.path.join(HERE, "spi_master.s")
SLAVE_SRC = os.path.join(HERE, "spi_slave.s")

HOLD, NORX, NOTX, NOCS = 1 << 15, 1 << 14, 1 << 13, 1 << 12
MAX_COUNT = 0xFFF
TICKS_PER_BIT = 6


def _brev(v, n):
    r = 0
    for i in range(n):
        r = (r << 1) | ((v >> i) & 1)
    return r


class SpiMaster(object):
    def __init__(self, host, core=0, mosi=0, sck=1, cs=2, miso=3, mode=0, bits=8,
                 lsb_first=False, sck_hz=1_000_000, fill=0, clk_hz=None):
        if not 1 <= bits <= 16:
            raise ValueError("bits must be 1..16")
        self.host, self.core = host, core
        self.pins = dict(MOSI=mosi, SCK=sck, CS=cs, MISO=miso)
        self.mode, self.bits, self.lsb_first, self.fill = mode & 3, bits, lsb_first, fill
        self.clk_hz = clk_hz or host.clk_hz
        self.ticks_per_bit = TICKS_PER_BIT + (self.mode & 1)      # CPHA1 loop is 7 ticks
        if sck_hz in (None, "max"):
            sck_hz = self.clk_hz / float(self.ticks_per_bit)
        self.div = clkdiv(sck_hz * self.ticks_per_bit, self.clk_hz)
        self.sck_hz = self.div[2] / self.ticks_per_bit
        self.fw = build(MASTER_SRC, **self.pins)

    async def setup(self, start=True):
        t = self.bits & 15
        await load(self.host, self.core, self.fw, div=self.div[:2],
                   own=pin_mask(self.pins["MOSI"], self.pins["SCK"], self.pins["CS"]),
                   cfg={"SHIFTCFG": shiftcfg(out_lsb=self.lsb_first, in_lsb=self.lsb_first,
                                             pull_thresh=t, push_thresh=t)},
                   gprs={0: 0, 3: ((self.mode & 1) | ((self.mode >> 1) << 1)),
                         4: self.fill, 5: self.bits})
        if start:
            await self.host.start(self.core)

    # ------------------------------------------------------------------ commands
    async def _run(self, header_words, n_rx, poll=32, max_polls=20000):
        """Push the command stream with flow control while collecting n_rx RX words."""
        h = self.host
        q = list(header_words)
        got = []
        polls = 0
        while q or len(got) < n_rx:
            tx, rx = await h.levels(self.core)
            progressed = False
            if rx and len(got) < n_rx:
                got += await h.pop(self.core, min(rx, n_rx - len(got)))
                progressed = True
            room = FIFO_DEPTH - tx
            if q and room > 0:
                await h.push(self.core, q[:room])
                q = q[room:]
                progressed = True
            if not progressed:
                await h.wait(poll)
            polls += 1
            if polls > max_polls:
                raise TimeoutError("SPI master command did not complete")
        return got

    def _chunks(self, n):
        while n > 0:
            k = min(n, MAX_COUNT)
            yield k
            n -= k

    async def transfer(self, words, hold=False, rx=True, cs=True):
        """Full-duplex transfer of `words` in one CS frame; returns MISO words if rx."""
        words = [w & ((1 << self.bits) - 1) for w in words]
        stream, pos = [], 0
        sizes = list(self._chunks(len(words)))
        for i, k in enumerate(sizes):
            last = i == len(sizes) - 1
            hdr = k | (0 if rx else NORX)
            if not last or hold:
                hdr |= HOLD
            if i or not cs:
                hdr |= NOCS
            stream += [hdr] + words[pos:pos + k]
            pos += k
        got = await self._run(stream, len(words) if rx else 0)
        return got

    async def write(self, words, hold=False):
        await self.transfer(words, hold=hold, rx=False)

    async def read(self, n, hold=False, cs=True):
        """Clock n words of the fill pattern out and return the MISO words."""
        stream = []
        sizes = list(self._chunks(n))
        for i, k in enumerate(sizes):
            hdr = k | NOTX
            if i < len(sizes) - 1 or hold:
                hdr |= HOLD
            if i or not cs:
                hdr |= NOCS
            stream.append(hdr)
        return await self._run(stream, n)

    async def cs_assert(self):
        await self._run([HOLD], 0)

    async def cs_release(self):
        await self._run([NOCS], 0)

    async def idle(self, poll=32):
        """Wait until the core has consumed every command (TX FIFO empty)."""
        await self.host.wait_tx_empty(self.core, poll=poll)
        await self.host.wait(int(self.div[0] * self.ticks_per_bit * (self.bits + 4)) + 32)


class SpiSlave(object):
    def __init__(self, host, core=0, sck=16, mosi=17, cs=18, miso=0, mode=0, bits=8,
                 lsb_first=False, fill=0xFF, timeout=32):
        if not 1 <= bits <= 16:
            raise ValueError("bits must be 1..16")
        if not 0 <= miso < 8:
            raise ValueError("MISO must be a uio pin (0..7) so it can be released")
        self.host, self.core = host, core
        self.mode, self.bits, self.lsb_first = mode & 3, bits, lsb_first
        self.fill, self.timeout = fill, timeout
        self.pins = dict(SCK=sck, MOSI=mosi, CS=cs, MISO=miso)
        lsh = 0 if self.mode in (0, 3) else 1
        self.fw = build(SLAVE_SRC, LSH=lsh, CPHA=self.mode & 1, **self.pins)

    async def setup(self, start=True):
        await load(self.host, self.core, self.fw, div=(1, 0), own=pin_mask(self.pins["MISO"]),
                   cfg={"SHIFTCFG": shiftcfg(out_lsb=self.lsb_first, autopull=1,
                                             pull_thresh=self.bits & 15)},
                   gprs={0: 0, 4: self.fill, 6: self.timeout})
        if start:
            await self.host.start(self.core)

    def decode(self, w):
        w &= (1 << self.bits) - 1
        return _brev(w, self.bits) if self.lsb_first else w

    async def respond(self, words):
        """Queue response words (sent on MISO in order, fill when exhausted)."""
        await self.host.send(self.core, [w & 0xFFFF for w in words])

    async def received(self, n, poll=64):
        return [self.decode(w) for w in await self.host.recv(self.core, n, poll=poll)]

    async def received_avail(self):
        return [self.decode(w) for w in await self.host.recv_avail(self.core)]
