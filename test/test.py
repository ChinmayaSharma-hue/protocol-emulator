# SPDX-FileCopyrightText: © 2026 PEMU authors
# SPDX-License-Identifier: Apache-2.0
"""PEMU smoke tests: host SPI, registers, IMEM, a first program on the pins.

More unit tests live in test_isa.py, test_shift.py and test_sys.py (all listed
in COCOTB_TEST_MODULES in the Makefile).
"""

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from pemu_host import *  # noqa: F401,F403
from pemu_isa import *   # noqa: F401,F403


async def setup(dut):
    host = PemuHost(dut)
    await host.init()
    return host


def uio(dut):
    return int(dut.uio_out.value), int(dut.uio_oe.value)


def uo(dut):
    return int(dut.uo_out.value)


@cocotb.test()
async def test_project(dut):
    """ID/CAPS readback, MISO idle low, register write/read."""
    host = await setup(dut)
    assert (uo(dut) >> 7) == 0, "MISO must be 0 with CS_N high"
    assert await host.read_reg(ID) == 0x5E10
    assert await host.read_reg(CAPS) == (16 << 4) | 4
    for c in range(4):
        await host.wcore(c, CLKDIV_INT, 0x1234 + c)
        await host.wcore(c, CRC_POLY_HI, 0xBEEF - c)
    for c in range(4):
        assert await host.rcore(c, CLKDIV_INT) == 0x1234 + c
        assert await host.rcore(c, CRC_POLY_HI) == 0xBEEF - c
    await host.write_reg(DIFF_EN, 0xA5)
    assert await host.read_reg(DIFF_EN) == 0xA5
    assert await host.rcore(0, 0xD) == 0      # reserved reads 0
    t0 = await host.read_reg(TIMESTAMP)
    t1 = await host.read_reg(TIMESTAMP)
    assert 0 < ((t1 - t0) & 0xFFFF) < 2000


@cocotb.test()
async def test_imem_readback(dut):
    """IMEM write with auto-increment and readback for every core."""
    host = await setup(dut)
    import random
    rnd = random.Random(1)
    data = {c: [rnd.randrange(65536) for _ in range(64)] for c in range(4)}
    for c in range(4):
        await host.write_imem(c, 0, data[c])
    for c in range(4):
        assert await host.read_imem(c, 0, 64) == data[c]
    assert await host.read_imem(2, 60, 6) == data[2][60:] + data[2][:2]   # wraps at depth


@cocotb.test()
async def test_first_program(dut):
    """Load a program over SPI, run it, watch uio/uo pins toggle with exact timing."""
    host = await setup(dut)
    prog = [
        DRV(0), DRV(1),          # 0,1
        SET(0), CLR(0, d=2),     # 2,3: pin0 high for 1 tick, low for 3
        TGL(8),                  # 4: uo[0] toggles every loop
        JMP(2),                  # 5
    ]
    await host.load(0, prog)
    await host.start(0)
    await ClockCycles(dut.clk, 20)
    # Loop length = SET(1) + CLR(3) + TGL(1) + JMP(1) = 6 ticks
    samples = []
    for _ in range(36):
        await FallingEdge(dut.clk)
        o, oe = uio(dut)
        assert oe & 3 == 3
        samples.append((o & 1, uo(dut) & 1))
    pin0 = [s[0] for s in samples]
    # find a rising edge and check the 1/5 duty pattern
    i = next(i for i in range(1, 30) if pin0[i] and not pin0[i - 1])
    assert pin0[i:i + 12] == [1, 0, 0, 0, 0, 0] * 2, pin0
    uo0 = [s[1] for s in samples]
    edges = [j for j in range(1, len(uo0)) if uo0[j] != uo0[j - 1]]
    assert len(edges) >= 4 and all(b - a == 6 for a, b in zip(edges, edges[1:])), uo0
    assert (edges[0] - i) % 6 == 4, (edges, i)       # TGL executes 4 ticks after SET
    st = await host.read_status(0)
    assert st["halted"] == 0
    await host.stop(0)
    st = await host.read_status(0)
    assert st["halted"] == 1


@cocotb.test()
async def test_ownership_and_diff(dut):
    """Only the owner's out/oe reaches the pad; DIFF_EN makes pin 2k+1 = ~pin 2k."""
    host = await setup(dut)
    # core 1 drives pins 0..3 high with oe, core 0 drives them low
    await host.load(1, [DRV(0), DRV(1), DRV(2), DRV(3), SET(0), SET(1), SET(2), SET(3), HALT()])
    await host.load(0, [DRV(0), DRV(1), DRV(2), DRV(3), CLR(0), CLR(1), CLR(2), CLR(3), HALT()])
    await host.gctrl(set_mask=0b0011)
    await host.wait_halt(0)
    await host.wait_halt(1)
    o, oe = uio(dut)
    assert (o & 0xF, oe & 0xF) == (0x0, 0xF)          # core 0 owns by default
    await host.write_reg(PIN_OWNER0, 0b01_01_00_01)    # pins 0,2,3 -> core 1; pin 1 -> core 0
    o, oe = uio(dut)
    assert (o & 0xF) == 0b1101
    await host.write_reg(DIFF_EN, 0b11)                # pairs (0,1), (2,3)
    o, oe = uio(dut)
    assert (o & 0xF) == 0b0101 and (oe & 0xF) == 0xF
    # uo pin pairs: pair 4 = pins 8/9 = uo[0]/uo[1]
    await host.load(2, [SET(8), CLR(9), HALT()])
    await host.write_reg(PIN_OWNER1, 0b10_10)          # pins 8,9 -> core 2
    await host.start(2)
    await host.wait_halt(2)
    assert uo(dut) & 3 == 0b01
    await host.write_reg(DIFF_EN, 0x10)
    assert uo(dut) & 3 == 0b01
    await host.write_reg(PIN_OWNER1, 0)                # back to core 0 (out=0) -> pair = 0,1
    assert uo(dut) & 3 == 0b10
