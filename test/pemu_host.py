"""Reusable cocotb host-SPI driver for PEMU (docs/ARCHITECTURE.md §5).

Bit-bangs HOST_CS_N = ui[7], HOST_SCK = ui[6], HOST_MOSI = ui[5] and samples
HOST_MISO = uo[7].  SPI mode 0, MSB first.  The SCK half period is
`half_cycles` system clocks (spec minimum: SCK <= clk/8, i.e. half_cycles >= 4).

ui[4:0] are general-purpose inputs of the pin space (pins 16..20); since the
driver owns ui_in, set them with `set_ui_low()`.

Usage:
    host = PemuHost(dut)
    await host.init()
    await host.load(core=0, words=[...])
    await host.start(0)
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

# ---- register map
CTRL, STATUS, CLKDIV_INT, CLKDIV_FRAC, PINBASE, SHIFTCFG = 0, 1, 2, 3, 4, 5
CRC_POLY_LO, CRC_POLY_HI, CRC_CFG, CODEC, DBG_SEL, DBG_DATA, TXF_DROPS = 6, 7, 8, 9, 0xA, 0xB, 0xC
PIN_OWNER0, PIN_OWNER1, DIFF_EN, EVENTS, GCTRL, ID, TIMESTAMP, CAPS = range(0x40, 0x48)

# DBG_SEL values
DBG_OSR, DBG_ISR, DBG_CRC_LO, DBG_CRC_HI, DBG_LR, DBG_COUNTS, DBG_LEVELS = 8, 9, 10, 11, 12, 13, 14


def shiftcfg(out_lsb=0, in_lsb=0, autopull=0, autopush=0, pull_thresh=0,
             push_thresh=0, open_drain=0, crc_auto=0):
    return ((out_lsb & 1) | (in_lsb & 1) << 1 | (autopull & 1) << 2 | (autopush & 1) << 3
            | (pull_thresh & 15) << 4 | (push_thresh & 15) << 8 | (open_drain & 1) << 12
            | (crc_auto & 1) << 13)


def codec(nrzi_tx=0, nrzi_rx=0, stuff_tx=0, stuff_rx=0, stuff_mode=0, run=6):
    return ((nrzi_tx & 1) | (nrzi_rx & 1) << 1 | (stuff_tx & 1) << 2 | (stuff_rx & 1) << 3
            | (stuff_mode & 1) << 4 | ((run - 1) & 7) << 5)


def crccfg(width, reflect=0, init_ones=0):
    return ((width - 1) & 31) | (reflect & 1) << 5 | (init_ones & 1) << 6


class PemuHost:
    def __init__(self, dut, period_ns=20, half_cycles=4):
        self.dut = dut
        self.period_ns = period_ns
        self.half = half_cycles
        self.cs, self.sck, self.mosi = 1, 0, 0
        self.ui_low = 0

    # ------------------------------------------------------------ low level
    def _drive(self):
        self.dut.ui_in.value = ((self.cs << 7) | (self.sck << 6) | (self.mosi << 5)
                                | (self.ui_low & 0x1F))

    def set_ui_low(self, val):
        """Drive ui[4:0] (pin-space indices 16..20)."""
        self.ui_low = val & 0x1F
        self._drive()

    async def _wait_half(self, n=1):
        await Timer(self.half * self.period_ns * n, unit="ns")

    async def init(self, start_clock=True):
        """Start the clock (optional) and reset the chip."""
        dut = self.dut
        if start_clock:
            cocotb.start_soon(Clock(dut.clk, self.period_ns, unit="ns").start())
        dut.ena.value = 1
        dut.uio_in.value = 0
        self.cs, self.sck, self.mosi = 1, 0, 0
        self._drive()
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)
        await FallingEdge(dut.clk)

    async def xfer(self, data):
        """One CS-framed transfer; returns the MISO bytes."""
        out = []
        await FallingEdge(self.dut.clk)
        self.cs = 0
        self._drive()
        await self._wait_half()
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self.mosi = (byte >> i) & 1
                self._drive()
                await self._wait_half()
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> 7) & 1)
                self.sck = 1
                self._drive()
                await self._wait_half()
                self.sck = 0
                self._drive()
            out.append(rx)
        await self._wait_half()
        self.cs = 1
        self.mosi = 0
        self._drive()
        await self._wait_half(2)
        return out

    # ------------------------------------------------------------ commands
    async def write_reg(self, addr, val):
        await self.xfer([0x01, addr & 0xFF, (val >> 8) & 0xFF, val & 0xFF])

    async def read_reg(self, addr):
        r = await self.xfer([0x02, addr & 0xFF, 0, 0, 0])
        return (r[3] << 8) | r[4]

    async def write_imem(self, core, addr, words):
        b = [0x03, core, addr]
        for w in words:
            b += [(w >> 8) & 0xFF, w & 0xFF]
        await self.xfer(b)

    async def read_imem(self, core, addr, n):
        r = await self.xfer([0x04, core, addr, 0] + [0] * (2 * n))
        return [(r[4 + 2 * i] << 8) | r[5 + 2 * i] for i in range(n)]

    async def push(self, core, words):
        b = [0x05, core]
        for w in words:
            b += [(w >> 8) & 0xFF, w & 0xFF]
        await self.xfer(b)

    async def pop(self, core, n):
        r = await self.xfer([0x06, core, 0] + [0] * (2 * n))
        return [(r[3 + 2 * i] << 8) | r[4 + 2 * i] for i in range(n)]

    async def status(self):
        r = await self.xfer([0x07, 0, 0])
        return r[2]

    # ------------------------------------------------------------ helpers
    @staticmethod
    def creg(core, off):
        return (core << 4) | off

    async def wcore(self, core, off, val):
        await self.write_reg(self.creg(core, off), val)

    async def rcore(self, core, off):
        return await self.read_reg(self.creg(core, off))

    async def load(self, core, words, addr=0, start_pc=0, cfg=None):
        """Stop the core, write IMEM, apply {offset: value} config, restart at start_pc."""
        await self.wcore(core, CTRL, (start_pc << 8))
        await self.write_imem(core, addr, words)
        for off, val in (cfg or {}).items():
            await self.wcore(core, off, val)
        await self.wcore(core, CTRL, (start_pc << 8) | 0x2)   # RESTART, EN=0

    async def start(self, core, start_pc=0, restart=False):
        await self.wcore(core, CTRL, (start_pc << 8) | (0x2 if restart else 0) | 0x1)

    async def stop(self, core, start_pc=0):
        await self.wcore(core, CTRL, start_pc << 8)

    async def step(self, core, start_pc=0, restart=False):
        await self.wcore(core, CTRL, (start_pc << 8) | (0x2 if restart else 0) | 0x4)

    async def gctrl(self, set_mask=0, clr_mask=0, soft_reset=False):
        await self.write_reg(GCTRL, (set_mask & 0xF) | (clr_mask & 0xF) << 4 | (int(soft_reset) << 8))

    async def read_status(self, core):
        v = await self.rcore(core, STATUS)
        return dict(pc=v & 0xFF, z=(v >> 8) & 1, c=(v >> 9) & 1, s=(v >> 10) & 1,
                    e=(v >> 11) & 1, halted=(v >> 12) & 1, waiting=(v >> 13) & 1, raw=v)

    async def read_dbg(self, core, sel):
        await self.wcore(core, DBG_SEL, sel)
        return await self.rcore(core, DBG_DATA)

    async def write_gpr(self, core, r, val):
        await self.wcore(core, DBG_SEL, r)
        await self.wcore(core, DBG_DATA, val)

    async def read_gprs(self, core, regs=range(8)):
        return [await self.read_dbg(core, r) for r in regs]

    async def wait_halt(self, core, max_polls=200):
        for _ in range(max_polls):
            st = await self.read_status(core)
            if st["halted"]:
                return st
        raise AssertionError(f"core {core} did not halt")
