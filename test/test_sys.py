# SPDX-License-Identifier: Apache-2.0
"""PEMU system-level unit tests: WAIT (level/edge/timeout), TSTB, events,
EVWAITC arbitration, chain FIFO, GCTRL, soft reset, clock divider, IMEM
readback of a running core."""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

from pemu_host import *  # noqa: F401,F403
from pemu_isa import *   # noqa: F401,F403


async def setup(dut):
    host = PemuHost(dut)
    await host.init()
    return host


def uo0(dut):
    return int(dut.uo_out.value) & 1


@cocotb.test()
async def test_wait_level_latency(dut):
    """WAIT level on ui[0]: pin change -> SET visible after exactly 4 clocks."""
    host = await setup(dut)
    await host.load(0, [WAIT(16, 1), SET(8), HALT()])
    await host.start(0)
    await ClockCycles(dut.clk, 20)
    st = await host.read_status(0)
    assert st["waiting"] == 1 and st["pc"] == 0
    assert uo0(dut) == 0
    await FallingEdge(dut.clk)
    host.set_ui_low(1)
    n = 0
    while uo0(dut) == 0:
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        n += 1
        assert n < 20
    assert n == 4, n          # 2 sync flops + WAIT tick + SET tick
    await host.wait_halt(0)
    host.set_ui_low(0)


@cocotb.test()
async def test_wait_edge(dut):
    """Edge WAIT needs pin != level first, even if the pin already equals level."""
    host = await setup(dut)
    host.set_ui_low(0b10)                         # pin 17 high
    await host.load(0, [WAIT(17, 1, edge=True), SET(8), HALT()])
    await host.start(0)
    await ClockCycles(dut.clk, 30)
    assert (await host.read_status(0))["waiting"] == 1
    host.set_ui_low(0b00)
    await ClockCycles(dut.clk, 10)
    assert (await host.read_status(0))["waiting"] == 1 and uo0(dut) == 0
    host.set_ui_low(0b10)
    await ClockCycles(dut.clk, 10)
    assert uo0(dut) == 1
    st = await host.read_status(0)
    assert st["halted"] == 1 and st["c"] == 0
    # falling-edge wait
    await host.load(0, [WAIT(17, 0, edge=True), CLR(8), HALT()])
    await host.start(0)
    await ClockCycles(dut.clk, 10)
    assert uo0(dut) == 1
    host.set_ui_low(0)
    await ClockCycles(dut.clk, 10)
    assert uo0(dut) == 0


@cocotb.test()
async def test_wait_timeout(dut):
    """WAIT with timeout: r7 counts waiting ticks; C=1 on timeout, C=0 on success;
    exact durations measured with TIMESTAMP."""
    host = await setup(dut)
    prog = [LDI(7, 10), MOVR(2, "TIMESTAMP"), WAIT(17, 1, timeout=True),
            MOVR(3, "TIMESTAMP"), MOVR(0, "FLAGS"), HALT()]
    host.set_ui_low(0)
    await host.load(0, prog)
    await host.start(0)
    await host.wait_halt(0)
    r = await host.read_gprs(0)
    assert (r[3] - r[2]) & 0xFFFF == 11, r       # 10 waiting ticks + 1
    assert r[0] & 2 and r[7] == 0
    # success on the first tick: 1 tick, r7 untouched, C=0
    host.set_ui_low(0b10)
    await host.load(0, prog)
    await host.write_gpr(0, 0, 0)
    await host.start(0)
    await host.wait_halt(0)
    r = await host.read_gprs(0)
    assert (r[3] - r[2]) & 0xFFFF == 2 and (r[0] & 2) == 0 and r[7] == 10, r
    # delay field applies after the wait completes
    prog[2] = WAIT(17, 1, timeout=True, d=5)
    await host.load(0, prog)
    await host.start(0)
    await host.wait_halt(0)
    r = await host.read_gprs(0)
    assert (r[3] - r[2]) & 0xFFFF == 7, r
    host.set_ui_low(0)


@cocotb.test()
async def test_tstb(dut):
    """TSTB p: C <- pin, Z <- !pin (with PINBASE relative addressing)."""
    host = await setup(dut)
    host.set_ui_low(0b00100)                      # pin 18 high
    await host.load(0, [TSTB(2), MOVR(0, "FLAGS"), TSTB(3), MOVR(1, "FLAGS"), HALT()],
                    cfg={PINBASE: 16})
    await host.start(0)
    await host.wait_halt(0)
    r = await host.read_gprs(0, range(2))
    assert r[0] & 3 == 0b10 and r[1] & 3 == 0b01, r
    host.set_ui_low(0)


@cocotb.test()
async def test_events(dut):
    """EVSET/EVWAIT between cores, host EVENTS R/W, MOV EVENTS, EVWAIT level 0."""
    host = await setup(dut)
    await host.load(0, [EVWAIT(3, 1), SET(8), EVWAIT(3, 0), CLR(8), HALT()])
    await host.load(1, [DELAY(30), EVSET(3), LDI(0, 0x88), MOVW("EVENTS", 0), HALT()])
    await host.gctrl(set_mask=0b11)
    await host.wait_halt(1)
    assert uo0(dut) == 1
    assert await host.read_reg(EVENTS) == 0x88
    await ClockCycles(dut.clk, 10)
    assert (await host.read_status(0))["waiting"] == 1
    await host.write_reg(EVENTS, 0x01)
    await host.wait_halt(0)
    assert uo0(dut) == 0
    await host.load(2, [EVCLR(0), EVSET(5), HALT()])
    await host.start(2)
    await host.wait_halt(2)
    assert await host.read_reg(EVENTS) == 0x20


@cocotb.test()
async def test_evwaitc_arbitration(dut):
    """Three cores EVWAITC the same event: each host set releases exactly one,
    lowest core index first, and the event is consumed."""
    host = await setup(dut)
    await host.write_reg(EVENTS, 0)
    for c in (1, 2, 3):
        await host.load(c, [EVWAITC(2), HALT()])
    await host.gctrl(set_mask=0b1110)
    await ClockCycles(dut.clk, 10)
    order = []
    for _ in range(3):
        await host.write_reg(EVENTS, 0x04)
        await ClockCycles(dut.clk, 5)
        assert await host.read_reg(EVENTS) == 0
        halted = [c for c in (1, 2, 3) if (await host.read_status(c))["halted"]]
        order.append(halted)
    assert order == [[1], [1, 2], [1, 2, 3]], order


@cocotb.test()
async def test_chain(dut):
    """Core 0 -> CHAIN -> core 1 TXF -> core 1 -> RXF -> host; core 3 wraps to core 0."""
    host = await setup(dut)
    await host.load(0, [MOVR(0, "TXF"), ADDI(0, 1), MOVW("CHAIN", 0), JMP(0)])
    await host.load(1, [MOVR(0, "TXF"), ADDI(0, 0x10), MOVW("RXF", 0), JMP(0)])
    await host.push(0, [0x100, 0x200, 0x300, 0x400])
    await host.gctrl(set_mask=0b11)
    await ClockCycles(dut.clk, 60)
    assert await host.pop(1, 4) == [0x111, 0x211, 0x311, 0x411]
    # back-pressure: core 1 stopped, core 0 fills core 1's TXF and then stalls
    await host.stop(1)
    await host.push(0, [1, 2, 3, 4])
    await ClockCycles(dut.clk, 60)
    await host.push(0, [5])
    await ClockCycles(dut.clk, 60)
    assert await host.read_dbg(1, DBG_LEVELS) & 7 == 4
    st = await host.read_status(0)
    assert st["waiting"] == 1 and st["pc"] == 2          # stalled on CHAIN
    # wrap-around 3 -> 0
    await host.gctrl(soft_reset=True)
    await host.load(3, [LDI(0, 0x55), MOVW("CHAIN", 0), HALT()])
    await host.start(3)
    await host.wait_halt(3)
    assert await host.read_dbg(0, DBG_LEVELS) & 7 == 1


@cocotb.test()
async def test_gctrl_sync_and_soft_reset(dut):
    """GCTRL starts 4 cores in the same cycle; soft reset stops them, flushes
    FIFOs and restarts PCs; GPRs survive."""
    host = await setup(dut)
    await host.write_reg(PIN_OWNER0, 0b11_10_01_00)      # pin k -> core k
    for c in range(4):
        await host.load(c, [DRV(c), TGL(c), JMP(1)])
    await host.gctrl(set_mask=0xF)
    assert await host.read_reg(GCTRL) & 0xF == 0xF
    seen = set()
    for _ in range(40):
        await FallingEdge(dut.clk)
        seen.add(int(dut.uio_out.value) & 0xF)
    assert seen == {0x0, 0xF}, seen
    await host.write_gpr(2, 5, 0x1234)
    await host.push(2, [1, 2])
    await host.gctrl(soft_reset=True)
    assert await host.read_reg(GCTRL) & 0xF == 0
    assert await host.read_dbg(2, DBG_LEVELS) == 0
    assert (await host.read_status(2))["pc"] == 0
    assert await host.read_dbg(2, 5) == 0x1234
    await host.gctrl(set_mask=0b0101)
    await host.gctrl(clr_mask=0b0001)
    assert await host.read_reg(GCTRL) & 0xF == 0b0100
    await host.gctrl(clr_mask=0xF)


async def toggle_intervals(dut, n=24):
    edges, last, t = [], uo0(dut), 0
    while len(edges) < n:
        await FallingEdge(dut.clk)
        t += 1
        v = uo0(dut)
        if v != last:
            edges.append(t)
            last = v
    return [b - a for a, b in zip(edges, edges[1:])]


@cocotb.test()
async def test_clock_divider(dut):
    """Integer and fractional CLKDIV: TGL+JMP loop = 2 ticks per toggle."""
    host = await setup(dut)
    prog = [TGL(8), JMP(0)]
    for div_int, div_frac, expect in [(0, 0, {2}), (1, 0, {2}), (3, 0, {6}),
                                      (2, 128, {5}), (2, 64, {4, 5})]:
        await host.load(0, prog, cfg={CLKDIV_INT: div_int, CLKDIV_FRAC: div_frac})
        await host.start(0)
        iv = await toggle_intervals(dut)
        await host.stop(0)
        assert set(iv[1:]) == expect, (div_int, div_frac, iv)
        avg = sum(iv[1:]) / len(iv[1:])
        eff = max(div_int, 1) + div_frac / 256
        assert abs(avg - 2 * eff) < 0.2, (avg, eff)


@cocotb.test()
async def test_imem_read_running(dut):
    """IMEM can be read back while the core runs (each word steals one clock)."""
    host = await setup(dut)
    prog = [TGL(8), JMP(0)] + [0x1000 | i for i in range(10)]
    await host.load(0, prog)
    await host.start(0)
    assert await host.read_imem(0, 0, len(prog)) == prog
    await ClockCycles(dut.clk, 10)
    assert (await host.read_status(0))["pc"] in (0, 1)
    await host.stop(0)
