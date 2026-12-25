"""Host-side I2C master driver for PEMU (fw/i2c/i2c_master.s).

    i2c = I2cMaster(host, core=3, sda=0, scl=1, freq=400_000)
    await i2c.setup()
    ok = await i2c.write(0x50, [0x00, 0x11, 0x22])        # True if every byte was ACKed
    data = await i2c.write_read(0x50, [0x00], 2)          # repeated START read
    found = await i2c.scan()

Results raise I2cNack / I2cTimeout (or return False/None with check=False).
Command word format: see the header of i2c_master.s.
"""

import os

from fw.lib.fwbuild import build, clkdiv, load, pin_mask, shiftcfg
from fw.lib.host import FIFO_DEPTH

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "i2c_master.s")

START, STOP, XFER, ABORT = 1 << 9, 1 << 10, 1 << 11, 1 << 12
RD_ACK, RD_NACK = 0x1FE, 0x1FF
TIMEOUT = 1 << 15
TICKS_PER_BIT = 20


class I2cError(Exception):
    pass


class I2cNack(I2cError):
    pass


class I2cTimeout(I2cError):
    pass


def wr(byte, start=False, stop=False, abort=True):
    return (XFER | ((byte & 0xFF) << 1) | 1 | (START if start else 0) | (STOP if stop else 0)
            | (ABORT if abort else 0))


def rd(last, stop=False):
    return XFER | (RD_NACK if last else RD_ACK) | (STOP if stop else 0)


class I2cMaster(object):
    def __init__(self, host, core=0, sda=0, scl=1, freq=100_000, timeout_us=10_000,
                 clk_hz=None):
        if not (0 <= sda < 8 and 0 <= scl < 8):
            raise ValueError("SDA/SCL must be uio pins (0..7) for open-drain operation")
        self.host, self.core = host, core
        self.sda, self.scl = sda, scl
        self.clk_hz = clk_hz or host.clk_hz
        self.div = clkdiv(freq * TICKS_PER_BIT, self.clk_hz)
        self.freq = self.div[2] / TICKS_PER_BIT
        tick_us = 1e6 / self.div[2]
        self.timeout_ticks = max(2, min(0xFFFF, int(timeout_us / tick_us)))
        self.fw = build(SRC, SDA=sda, SCL=scl)

    async def setup(self, start=True):
        await load(self.host, self.core, self.fw, div=self.div[:2],
                   own=pin_mask(self.sda, self.scl),
                   cfg={"SHIFTCFG": shiftcfg(pull_thresh=9, push_thresh=9, open_drain=1)},
                   gprs={0: 0, 6: self.timeout_ticks})
        if start:
            await self.host.start(self.core)

    # ------------------------------------------------------------------ raw
    async def run_cmds(self, cmds, poll=None, max_polls=20000):
        """Push command words; return the list of result words (one per XFER, stops early
        on a timeout or an ABORT_ON_NACK abort)."""
        h = self.host
        poll = poll or max(32, int(self.div[0] * TICKS_PER_BIT * 2))
        xfers = [c for c in cmds if c & XFER]
        expect = len(xfers)
        q = list(cmds)
        res = []
        polls = 0
        aborted = False
        while len(res) < expect and not aborted:
            tx, rx = await h.levels(self.core)
            progressed = False
            if rx:
                for w in await h.pop(self.core, rx):
                    res.append(w)
                    if w & TIMEOUT:
                        aborted = True
                    elif (xfers[len(res) - 1] & ABORT) and (w & 1):
                        aborted = True                 # firmware sent STOP, skips the rest
                progressed = True
            room = FIFO_DEPTH - tx
            if q and room > 0 and not aborted:
                await h.push(self.core, q[:room])
                q = q[room:]
                progressed = True
            if not progressed:
                await h.wait(poll)
            polls += 1
            if polls > max_polls:
                raise TimeoutError("I2C command sequence did not complete")
        return res

    async def _txn(self, cmds, check=True):
        res = await self.run_cmds(cmds)
        if res and res[-1] & TIMEOUT:
            if check:
                raise I2cTimeout("SCL held low longer than the timeout")
            return None
        return res

    # ------------------------------------------------------------------ API
    async def write(self, addr, data, stop=True, check=True):
        """START, addr+W, data..., STOP. Returns True if all ACKed (raises I2cNack if check)."""
        data = list(data)
        cmds = [wr(addr << 1, start=True, stop=stop and not data)]
        for i, b in enumerate(data):
            cmds.append(wr(b, stop=stop and i == len(data) - 1))
        res = await self._txn(cmds, check)
        if res is None:
            return False
        ok = len(res) == len(cmds) and not any(w & 1 for w in res)
        if not ok and check:
            raise I2cNack("NACK at byte %d" % next(i for i, w in enumerate(res) if w & 1))
        return ok

    async def read(self, addr, n, stop=True, check=True):
        cmds = [wr((addr << 1) | 1, start=True)]
        cmds += [rd(i == n - 1, stop=stop and i == n - 1) for i in range(n)]
        return await self._read(cmds, n, check)

    async def write_read(self, addr, wdata, n, check=True):
        """START addr+W wdata, repeated START addr+R, n bytes, STOP."""
        wdata = list(wdata)
        cmds = [wr(addr << 1, start=True)] + [wr(b) for b in wdata]
        cmds += [wr((addr << 1) | 1, start=True)]
        cmds += [rd(i == n - 1, stop=i == n - 1) for i in range(n)]
        return await self._read(cmds, n, check)

    async def _read(self, cmds, n, check):
        res = await self._txn(cmds, check)
        if res is None:
            return None
        nw = len(cmds) - n
        if len(res) < len(cmds) or any(w & 1 for w in res[:nw]):
            if check:
                raise I2cNack("address/data NACKed")
            return None
        return bytes((w >> 1) & 0xFF for w in res[nw:])

    async def recover(self):
        """Bus recovery after a timeout / reset in mid-transfer: (repeated) START, nine SCL
        clocks with SDA released (a stuck target finishes its byte/ACK), then STOP.
        Returns True if SDA was seen high (bus free) during the clocks."""
        res = await self.run_cmds([START | XFER | 0x1FF | STOP])
        return bool(res) and not (res[0] & TIMEOUT) and (res[0] & 0x1FF) != 0

    async def probe(self, addr):
        res = await self._txn([wr(addr << 1, start=True, stop=True)], check=False)
        return bool(res) and not (res[0] & 1)

    async def scan(self, lo=0x08, hi=0x77):
        return [a for a in range(lo, hi + 1) if await self.probe(a)]


TARGET_SRC = os.path.join(HERE, "i2c_target.s")
EV_ADDR, EV_STOP = 0x100, 0x1FF


class I2cTargetEmu(object):
    """I2C target / device emulation (fw/i2c/i2c_target.s).

        t = I2cTargetEmu(host, core=1, sda=0, scl=1, addr=0x42)
        await t.setup()
        await t.respond([0x10, 0x20])        # bytes for the next master reads
        ev = await t.events()                # [("start", rw), ("data", b), ("stop",), ...]
    Reads with an empty TX FIFO stretch SCL until respond() is called.
    """

    def __init__(self, host, core=1, sda=0, scl=1, addr=0x42):
        if not (0 <= sda < 8 and 0 <= scl < 8):
            raise ValueError("SDA/SCL must be uio pins (0..7)")
        self.host, self.core, self.sda, self.scl, self.addr = host, core, sda, scl, addr
        self.fw = build(TARGET_SRC, SDA=sda, SCL=scl)

    async def setup(self, start=True):
        await load(self.host, self.core, self.fw, div=(1, 0),
                   own=pin_mask(self.sda, self.scl),
                   cfg={"SHIFTCFG": shiftcfg(pull_thresh=8, open_drain=1)},
                   gprs={0: 0, 4: 1, 5: 0x100 | (self.addr << 1)})
        if start:
            await self.host.start(self.core)

    async def respond(self, data):
        await self.host.send(self.core, [b & 0xFF for b in data])

    @staticmethod
    def decode(w):
        if w == EV_STOP:
            return ("stop",)
        if w & EV_ADDR:
            return ("start", w & 1)
        return ("data", w & 0xFF)

    async def events(self):
        return [self.decode(w) for w in await self.host.recv_avail(self.core)]
