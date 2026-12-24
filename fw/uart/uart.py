"""Host-side UART driver for PEMU (fw/uart/uart_tx.s + fw/uart/uart_rx.s).

    from fw.lib.host import ModelHost, run          # or CocotbHost under cocotb
    from fw.uart.uart import Uart
    u = Uart(host, tx_core=0, rx_core=1, tx_pin=8, rx_pin=16, baud=115200,
             data_bits=8, parity="N", stop_bits=1)
    await u.setup()                 # assemble, load both cores, start them
    await u.write(b"hello")         # frames composed on the host, pushed with flow control
    frames = await u.read(5)        # [(value, framing_error, parity_error), ...]

Either direction can be disabled with tx_core=None / rx_core=None.  All methods are
coroutines; with a model host use fw.lib.host.run(...) to call them synchronously.
"""

import os

from fw.lib.fwbuild import build, clkdiv, load, pin_mask, shiftcfg

HERE = os.path.dirname(os.path.abspath(__file__))
TX_SRC = os.path.join(HERE, "uart_tx.s")
RX_SRC = os.path.join(HERE, "uart_rx.s")

FE_BIT = 15


def parity_of(v, data_bits, parity):
    ones = bin(v & ((1 << data_bits) - 1)).count("1") & 1
    return {"N": None, "E": ones, "O": ones ^ 1, "M": 1, "S": 0}[parity]


def pick_t(clk_hz, baud, lo, hi):
    """Largest even-preferred ticks/bit T in [lo, hi] with a divider >= 1."""
    tmax = int(clk_hz // baud)
    if tmax < lo:
        raise ValueError("baud %.0f too high (needs >= %d clocks per bit, have %.2f)"
                         % (baud, lo, clk_hz / float(baud)))
    t = min(hi, tmax)
    if t % 2 and t > lo:
        t -= 1
    return t


class Uart(object):
    TX_T_RANGE = (2, 16)
    RX_T_RANGE = (8, 16)

    def __init__(self, host, tx_core=0, rx_core=1, tx_pin=8, rx_pin=16, baud=115200,
                 data_bits=8, parity="N", stop_bits=1, invert=False, clk_hz=None):
        if not 5 <= data_bits <= 9:
            raise ValueError("data_bits must be 5..9")
        parity = parity.upper()[0]
        if parity not in "NEOMS":
            raise ValueError("parity must be N, E, O, M or S")
        if stop_bits not in (1, 2):
            raise ValueError("stop_bits must be 1 or 2")
        self.host = host
        self.tx_core, self.rx_core = tx_core, rx_core
        self.tx_pin, self.rx_pin = tx_pin, rx_pin
        self.baud = baud
        self.data_bits, self.parity, self.stop_bits = data_bits, parity, stop_bits
        self.invert = bool(invert)
        self.clk_hz = clk_hz or host.clk_hz
        self.pbits = 0 if parity == "N" else 1
        self.frame_len = 1 + data_bits + self.pbits + stop_bits
        self.tx_fw = self.rx_fw = None
        if tx_core is not None:
            self.tx_t = pick_t(self.clk_hz, baud, *self.TX_T_RANGE)
            self.tx_div = clkdiv(baud * self.tx_t, self.clk_hz)
            self.tx_fw = build(TX_SRC, TX=tx_pin, T=self.tx_t, INV=int(self.invert))
        if rx_core is not None:
            if self.invert:
                raise ValueError("inverted RX is not supported by uart_rx.s")
            self.rx_t = pick_t(self.clk_hz, baud, *self.RX_T_RANGE)
            self.rx_div = clkdiv(baud * self.rx_t, self.clk_hz)
            self.rx_fw = build(RX_SRC, RX=rx_pin, T=self.rx_t)

    # ------------------------------------------------------------------ info
    @property
    def actual_baud(self):
        d = self.tx_div if self.tx_core is not None else self.rx_div
        t = self.tx_t if self.tx_core is not None else self.rx_t
        return d[2] / t

    @property
    def bit_cycles(self):
        return self.clk_hz / float(self.baud)

    # ------------------------------------------------------------------ setup
    async def setup(self, start=True):
        h = self.host
        mask = 0
        if self.tx_core is not None:
            await load(h, self.tx_core, self.tx_fw, div=self.tx_div[:2],
                       own=pin_mask(self.tx_pin),
                       cfg={"SHIFTCFG": shiftcfg(out_lsb=1, autopull=1,
                                                 pull_thresh=self.frame_len)})
            mask |= 1 << self.tx_core
        if self.rx_core is not None:
            await load(h, self.rx_core, self.rx_fw, div=self.rx_div[:2],
                       cfg={"SHIFTCFG": shiftcfg(in_lsb=1)},
                       gprs={0: 0, 5: 0, 6: self.data_bits + self.pbits})
            mask |= 1 << self.rx_core
        if start and mask:
            await h.start_many(mask)

    # ------------------------------------------------------------------ framing
    def encode(self, v, parity_error=False, frame_error=False):
        d = self.data_bits
        v &= (1 << d) - 1
        w = v << 1                                   # start bit 0
        k = 1 + d
        if self.pbits:
            w |= (parity_of(v, d, self.parity) ^ int(parity_error)) << k
            k += 1
        if not frame_error:
            for _ in range(self.stop_bits):
                w |= 1 << k
                k += 1
        if self.invert:
            w ^= (1 << self.frame_len) - 1
        return w

    def encode_break(self):
        """A frame of all zeros (start, data, parity and stop low)."""
        return (1 << self.frame_len) - 1 if self.invert else 0

    def encode_idle(self):
        """A frame-length of idle (mark) line, e.g. to end a break or add an inter-frame gap."""
        return 0 if self.invert else (1 << self.frame_len) - 1

    def decode(self, word):
        d = self.data_bits
        v = word & ((1 << d) - 1)
        fe = bool((word >> FE_BIT) & 1)
        pe = False
        if self.pbits:
            pe = ((word >> d) & 1) != parity_of(v, d, self.parity)
        return v, fe, pe

    # ------------------------------------------------------------------ data
    async def write(self, data, **kw):
        if isinstance(data, int):
            data = [data]
        await self.host.send(self.tx_core, [self.encode(v, **kw) for v in data])

    async def send_break(self, frames=1):
        """Hold the line at space for `frames` frame times, then one frame time of mark."""
        await self.write_frames([self.encode_break()] * frames + [self.encode_idle()])

    async def write_frames(self, words):
        await self.host.send(self.tx_core, list(words))

    async def flush(self):
        """Wait until every queued frame has left the TX pin."""
        await self.host.wait_tx_empty(self.tx_core)
        await self.host.wait(int(self.bit_cycles * (self.frame_len + 1)) + 8)

    async def read(self, n, poll=None, max_polls=2000):
        poll = poll or max(64, int(self.bit_cycles * 2))
        words = await self.host.recv(self.rx_core, n, poll=poll, max_polls=max_polls)
        return [self.decode(w) for w in words]

    async def read_avail(self):
        return [self.decode(w) for w in await self.host.recv_avail(self.rx_core)]

    async def overruns(self):
        return await self.host.read_dbg(self.rx_core, 5)
