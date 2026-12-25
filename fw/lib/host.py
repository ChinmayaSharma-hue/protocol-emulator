"""Abstract PEMU host interface shared by every firmware driver.

All driver code in fw/ is written once, as ``async`` methods that talk to a *host*
object with this small interface::

    await host.write_reg(addr, value)          # SPI cmd 0x01
    await host.read_reg(addr)          -> int  # SPI cmd 0x02
    await host.write_imem(core, addr, words)   # SPI cmd 0x03
    await host.push(core, words)               # SPI cmd 0x05 (words that do not fit are dropped)
    await host.pop(core, n)            -> list # SPI cmd 0x06 (returns 0x0000 for empty slots)
    await host.status()                -> int  # SPI cmd 0x07 ([3:0] RX non-empty, [7:4] TX full)
    await host.wait(cycles)                    # let the chip run

Three implementations are provided:

* ``ModelHost(bench)``           golden model, *backdoor* (instant register/FIFO access; only
                                 ``wait`` advances time) -- fast, for firmware development.
* ``ModelHost(bench, spi=True)`` golden model, *front door*: every access is clocked through
                                 the host SPI pins with ``pemu_iss.HostDriver``.
* ``CocotbHost(pemu_host)``      RTL simulation through test/pemu_host.py (real SPI pins).

With the model hosts no coroutine ever suspends, so ``run(coro)`` executes async driver
code synchronously (``run(drv.write(b"hi"))``).  Under cocotb just ``await`` it.
"""

import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (os.path.join(_ROOT, "model"), os.path.join(_ROOT, "asm")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

# register map (docs/ARCHITECTURE.md section 4)
CTRL, STATUS, CLKDIV_INT, CLKDIV_FRAC, PINBASE, SHIFTCFG = 0, 1, 2, 3, 4, 5
CRC_POLY_LO, CRC_POLY_HI, CRC_CFG, CODEC, DBG_SEL, DBG_DATA, TXF_DROPS = 6, 7, 8, 9, 0xA, 0xB, 0xC
PIN_OWNER0, PIN_OWNER1, DIFF_EN, EVENTS, GCTRL, ID, TIMESTAMP, CAPS = range(0x40, 0x48)
DBG_LEVELS = 14
CORE_REGS = {"CTRL": CTRL, "STATUS": STATUS, "CLKDIV_INT": CLKDIV_INT,
             "CLKDIV_FRAC": CLKDIV_FRAC, "PINBASE": PINBASE, "SHIFTCFG": SHIFTCFG,
             "CRC_POLY_LO": CRC_POLY_LO, "CRC_POLY_HI": CRC_POLY_HI, "CRC_CFG": CRC_CFG,
             "CODEC": CODEC, "DBG_SEL": DBG_SEL, "DBG_DATA": DBG_DATA, "TXF_DROPS": TXF_DROPS}
GLOBAL_REGS = {"PIN_OWNER0": PIN_OWNER0, "PIN_OWNER1": PIN_OWNER1, "DIFF_EN": DIFF_EN,
               "EVENTS": EVENTS, "GCTRL": GCTRL}
FIFO_DEPTH = 4
CLK_HZ = 50_000_000


def creg(core, off):
    return (core << 4) | off


def run(coro):
    """Run an async driver call to completion on a host that never suspends (model hosts)."""
    try:
        coro.send(None)
    except StopIteration as e:
        return e.value
    coro.close()
    raise RuntimeError("coroutine suspended: use a model host or await it under cocotb")


class HostBase(object):
    """Helpers built on the 7 primitives; shared by all host implementations."""

    clk_hz = CLK_HZ

    async def write_core(self, core, off, value):
        await self.write_reg(creg(core, off), value)

    async def read_core(self, core, off):
        return await self.read_reg(creg(core, off))

    async def write_gpr(self, core, n, value):
        await self.write_core(core, DBG_SEL, n)
        await self.write_core(core, DBG_DATA, value & 0xFFFF)

    async def read_dbg(self, core, sel):
        await self.write_core(core, DBG_SEL, sel)
        return await self.read_core(core, DBG_DATA)

    async def levels(self, core):
        """(tx_level, rx_level) of a core's FIFOs."""
        v = await self.read_dbg(core, DBG_LEVELS)
        return v & 7, (v >> 4) & 7

    async def set_owner(self, core, pin_mask):
        """Give `core` ownership of every physical pin 0..14 set in pin_mask."""
        if not pin_mask:
            return
        o0 = await self.read_reg(PIN_OWNER0)
        o1 = await self.read_reg(PIN_OWNER1)
        for k in range(15):
            if (pin_mask >> k) & 1:
                if k < 8:
                    o0 = (o0 & ~(3 << 2 * k)) | (core << 2 * k)
                else:
                    o1 = (o1 & ~(3 << 2 * (k - 8))) | (core << 2 * (k - 8))
        await self.write_reg(PIN_OWNER0, o0 & 0xFFFF)
        await self.write_reg(PIN_OWNER1, o1 & 0xFFFF)

    async def stop(self, core):
        await self.write_core(core, CTRL, 0)

    async def start(self, core, start_pc=0):
        await self.write_core(core, CTRL, ((start_pc & 0xFF) << 8) | 1)

    async def restart(self, core, start_pc=0, enable=False):
        await self.write_core(core, CTRL, ((start_pc & 0xFF) << 8) | 2 | int(bool(enable)))

    async def start_many(self, mask):
        """Enable several cores in the same clock (GCTRL)."""
        await self.write_reg(GCTRL, mask & 0xF)

    async def halted(self, core):
        return bool((await self.read_core(core, STATUS) >> 12) & 1)

    async def send(self, core, words, poll=64, max_polls=5000):
        """Push all words into a core's TX FIFO with flow control (never drops)."""
        words = list(words)
        polls = 0
        while words:
            tx, _ = await self.levels(core)
            room = FIFO_DEPTH - tx
            if room > 0:
                chunk, words = words[:room], words[room:]
                await self.push(core, chunk)
            else:
                await self.wait(poll)
            polls += 1
            if polls > max_polls:
                raise TimeoutError("TX FIFO of core %d never drained" % core)

    async def recv(self, core, n, poll=64, max_polls=5000):
        """Pop exactly n words from a core's RX FIFO (waits for them)."""
        out = []
        polls = 0
        while len(out) < n:
            _, rx = await self.levels(core)
            k = min(rx, n - len(out))
            if k:
                out += await self.pop(core, k)
            else:
                await self.wait(poll)
            polls += 1
            if polls > max_polls:
                raise TimeoutError("core %d produced %d of %d words" % (core, len(out), n))
        return out

    async def recv_avail(self, core):
        """Pop whatever is currently in a core's RX FIFO."""
        _, rx = await self.levels(core)
        return (await self.pop(core, rx)) if rx else []

    async def wait_tx_empty(self, core, poll=64, max_polls=5000):
        for _ in range(max_polls):
            tx, _ = await self.levels(core)
            if tx == 0:
                return
            await self.wait(poll)
        raise TimeoutError("TX FIFO of core %d not empty" % core)


class ModelHost(HostBase):
    """Golden-model host. ``bench`` is a ``pemu_iss.Bench``; ``spi=True`` uses the front door
    (``pemu_iss.HostDriver``, every access is clocked through the SPI pins)."""

    def __init__(self, bench, spi=False, half=4):
        import pemu_iss
        self.bench = bench
        self.chip = bench.chip
        self.spi = pemu_iss.HostDriver(bench, half=half) if spi else None

    async def write_reg(self, addr, value):
        if self.spi:
            self.spi.write_reg(addr, value)
        else:
            self.chip.write_reg(addr, value)

    async def read_reg(self, addr):
        return self.spi.read_reg(addr) if self.spi else self.chip.read_reg(addr)

    async def write_imem(self, core, addr, words):
        if self.spi:
            self.spi.write_imem(core, addr, words)
        else:
            self.chip.load_imem(core, words, addr)

    async def push(self, core, words):
        if self.spi:
            self.spi.push_tx(core, list(words))
        else:
            for w in words:
                self.chip.push_tx(core, w)

    async def pop(self, core, n):
        if self.spi:
            return self.spi.pop_rx(core, n)
        out = []
        for _ in range(n):
            v = self.chip.pop_rx(core)
            out.append(0 if v is None else v)
        return out

    async def status(self):
        return self.spi.status() if self.spi else self.chip.host_status()

    async def wait(self, cycles):
        self.bench.tick(cycles)


class CocotbHost(HostBase):
    """RTL host: wraps test/pemu_host.PemuHost (bit-banged SPI on the real pins)."""

    def __init__(self, pemu_host):
        self.h = pemu_host
        self.dut = pemu_host.dut
        self.clk_hz = int(round(1e9 / pemu_host.period_ns))

    async def write_reg(self, addr, value):
        await self.h.write_reg(addr, value)

    async def read_reg(self, addr):
        return await self.h.read_reg(addr)

    async def write_imem(self, core, addr, words):
        await self.h.write_imem(core, addr, list(words))

    async def push(self, core, words):
        await self.h.push(core, list(words))

    async def pop(self, core, n):
        return await self.h.pop(core, n)

    async def status(self):
        return await self.h.status()

    async def wait(self, cycles):
        from cocotb.triggers import ClockCycles
        await ClockCycles(self.dut.clk, cycles)
