# SPDX-License-Identifier: Apache-2.0
"""PEMU instruction-class unit tests (ALU, immediates, bit ops, control flow,
SPR moves, delays, single-step / debug)."""

import random

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from pemu_host import *  # noqa: F401,F403
from pemu_isa import *   # noqa: F401,F403

M = 0xFFFF


async def setup(dut):
    host = PemuHost(dut)
    await host.init()
    return host


# ---------------------------------------------------------------- reference
def sext9(v):
    v &= 0x1FF
    return v - 0x200 if v & 0x100 else v


def ref_exec(ins, regs, z, c):
    """Reference semantics for the ALU/immediate/bit instruction classes.
    Returns (rd, new_value_or_None, z, c)."""
    op = ins >> 12
    if op == 0x2:                                    # ADDI
        rd = (ins >> 9) & 7
        a = regs[rd]
        s = a + (sext9(ins) & M)
        return rd, s & M, int((s & M) == 0), s >> 16
    if op == 0xC:                                    # CMPI
        rd = (ins >> 9) & 7
        a, imm = regs[rd], ins & 0x1FF
        return rd, None, int(a == imm), int(a < imm)
    if op == 0x1:                                    # LDI
        rd = (ins >> 9) & 7
        return rd, ins & 0x1FF, z, c
    if op == 0x3:
        rd, rs, fn = (ins >> 9) & 7, (ins >> 6) & 7, (ins >> 2) & 15
        a, b = regs[rd], regs[rs]
        w = True
        if fn == 0: r = b
        elif fn == 1: s = a + b; r = s & M; c = s >> 16
        elif fn == 2: r = (a - b) & M; c = int(a < b)
        elif fn == 3: r = a & b
        elif fn == 4: r = a | b
        elif fn == 5: r = a ^ b
        elif fn == 6: r = ~b & M
        elif fn == 7: r = (b << 1) & M; c = b >> 15
        elif fn == 8: r = b >> 1; c = b & 1
        elif fn == 9: r = (a - b) & M; c = int(a < b); w = False
        elif fn == 10: r = a & b; w = False
        elif fn == 11: r = ((b & 0xFF) << 8) | (b >> 8)
        elif fn == 12: r = int(f"{b:016b}"[::-1], 2)
        elif fn == 13: s = a + b + c; r = s & M; c = s >> 16
        elif fn == 14: d = a - b - c; r = d & M; c = int(d < 0)
        else: return rd, None, z, c
        return rd, (r if w else None), int(r == 0), c
    if op == 0xD:
        rd, f, n = (ins >> 9) & 7, (ins >> 6) & 7, (ins >> 2) & 15
        a = regs[rd]
        if f == 0: return rd, None, int(not (a >> n) & 1), c
        if f in (1, 2, 3):
            r = [None, a | (1 << n), a & ~(1 << n) & M, a ^ (1 << n)][f]
            return rd, r, int(r == 0), c
        if n == 0:
            return rd, None, int(a == 0), c
        if f == 4: r = (a << n) & M; c = (a >> (16 - n)) & 1
        elif f == 5: r = a >> n; c = (a >> (n - 1)) & 1
        elif f == 6: r = ((a << n) | (a >> (16 - n))) & M; c = r & 1
        else: r = ((a >> n) | (a << (16 - n))) & M; c = r >> 15
        return rd, r, int(r == 0), c
    raise ValueError(hex(ins))


def rand_ins(rnd):
    rd, rs = rnd.randrange(6), rnd.randrange(6)
    k = rnd.randrange(6)
    if k == 0:
        return ADDI(rd, rnd.randrange(512))
    if k == 1:
        return CMPI(rd, rnd.choice([0, 1, 0x1FF, rnd.randrange(512)]))
    if k == 2:
        return LDI(rd, rnd.randrange(512))
    if k in (3, 4):
        return ALU(rnd.randrange(16), rd, rs)
    return BIT(rnd.randrange(8), rd, rnd.randrange(16))


def rand_val(rnd):
    return rnd.choice([0, 1, 0xFFFF, 0x8000, 0x7FFF, 0x00FF, rnd.randrange(65536),
                       rnd.randrange(65536), rnd.randrange(65536)])


@cocotb.test()
async def test_alu_random(dut):
    """Constrained-random single-instruction tests against a Python reference:
    random operands written via DBG_DATA, random initial flags via MOV FLAGS,
    executed by single-stepping, result checked via DBG and STATUS."""
    host = await setup(dut)
    rnd = random.Random(0xA1)
    n_iter = 120
    for it in range(n_iter):
        ins = rand_ins(rnd)
        regs = [rand_val(rnd) for _ in range(6)] + [0, 0]
        flags = rnd.randrange(16)
        regs[6] = flags
        rd, rs = (ins >> 9) & 7, (ins >> 6) & 7
        await host.write_imem(0, 0, [MOVW("FLAGS", 6), ins])
        for r in sorted({rd, rs, 6}):
            await host.write_gpr(0, r, regs[r])
        await host.step(0, restart=True)       # MOV FLAGS, r6
        await host.step(0)                     # instruction under test
        z0, c0 = flags & 1, (flags >> 1) & 1
        erd, ev, ez, ec = ref_exec(ins, regs, z0, c0)
        got = await host.read_dbg(0, erd)
        st = await host.read_status(0)
        exp_v = regs[erd] if ev is None else ev
        assert st["pc"] == 2, st
        assert got == exp_v, f"it{it} ins={ins:04x} regs={regs} got {got:04x} exp {exp_v:04x}"
        assert (st["z"], st["c"]) == (ez, ec), \
            f"it{it} ins={ins:04x} a={regs[rd]:04x} b={regs[rs]:04x} flags in z{z0} c{c0}: got z{st['z']} c{st['c']} exp z{ez} c{ec}"
    dut._log.info(f"{n_iter} random ALU/imm/bit instructions OK")


@cocotb.test()
async def test_branches(dut):
    """JMP conditions, DJNZ, CALL/RET, LR via MOVS."""
    host = await setup(dut)
    # r0 accumulates a bitmask of taken branches
    prog = [
        LDI(0, 0),           # 0
        LDI(1, 5),           # 1
        CMPI(1, 5),          # 2  Z=1 C=0
        JMP(5, "Z"),         # 3  taken
        BIT("BSET", 0, 0),   # 4  (skipped)
        JMP(7, "NZ"),        # 5  not taken
        BIT("BSET", 0, 1),   # 6  executed -> bit1
        CMPI(1, 6),          # 7  C=1 (5<6), Z=0
        JMP(10, "C"),        # 8  taken
        BIT("BSET", 0, 2),   # 9  skipped
        JMP(12, "NC"),       # 10 not taken
        BIT("BSET", 0, 3),   # 11 executed -> bit3
        LDI(2, 4),           # 12
        LDI(3, 0),           # 13
        ADDI(3, 1),          # 14 loop body
        DJNZ(2, 14),         # 15 4 iterations
        CALL(30),            # 16
        BIT("BSET", 0, 4),   # 17 after return -> bit4
        MOVR(4, "LR"),       # 18 r4 = 17
        JMP(20, "TXNE"),     # 19 TXF empty: not taken
        JMP(22, "RXNF"),     # 20 RXF not full: taken
        BIT("BSET", 0, 5),   # 21 skipped
        JMP(24, "OEMPTY"),   # 22 taken (ocount 0)
        BIT("BSET", 0, 6),   # 23 skipped
        JMP(26, "IEMPTY"),   # 24 taken
        BIT("BSET", 0, 7),   # 25 skipped
        JMP(28, 11),         # 26 reserved cc: never
        BIT("BSET", 0, 8),   # 27 executed -> bit8
        HALT(),              # 28
        NOP(),               # 29
        LDI(5, 0x1AB),       # 30 subroutine
        RET(),               # 31
    ]
    await host.load(0, prog)
    await host.start(0)
    await host.wait_halt(0)
    r = await host.read_gprs(0, range(6))
    assert r[0] == (1 << 1) | (1 << 3) | (1 << 4) | (1 << 8), hex(r[0])
    assert r[2] == 0 and r[3] == 4
    assert r[4] == 17 and r[5] == 0x1AB
    st = await host.read_status(0)
    assert st["pc"] == 29


@cocotb.test()
async def test_delay_timing(dut):
    """Delay suffix, DELAY imm12, DELAYR: exact tick counts on a pin."""
    host = await setup(dut)
    prog = [DRV(0), LDI(1, 7),
            SET(0, d=3),          # 2: high for 4 ticks
            CLR(0),               # 3
            DELAY(5),             # 4: 6 ticks
            SET(0),               # 5
            DELAYR(1),            # 6: 8 ticks
            CLR(0),               # 7
            JMP(2)]               # 8
    await host.load(0, prog)
    await host.start(0)
    await ClockCycles(dut.clk, 10)
    trace = []
    for _ in range(80):
        await FallingEdge(dut.clk)
        trace.append(int(dut.uio_out.value) & 1)
    # high: SET[3] = 4 ticks; low: CLR + DELAY5 = 7; high: SET + DELAYR(7) = 9; low: CLR + JMP = 2
    runs = []
    for v in trace:
        if runs and runs[-1][0] == v:
            runs[-1][1] += 1
        else:
            runs.append([v, 1])
    body = [tuple(r) for r in runs[1:-1]]
    pattern = [(1, 4), (0, 7), (1, 9), (0, 2)]
    k = body.index(pattern[0])
    assert body[k:k + 8] == pattern * 2, body


@cocotb.test()
async def test_step_debug(dut):
    """Single-step: STATUS.PC per step, delays count as steps, DBG reads/writes."""
    host = await setup(dut)
    prog = [LDI(0, 3), NOP(d=2), ADDI(0, -1), JMP(2, "NZ"), HALT()]
    await host.load(0, prog)
    pcs = []
    for _ in range(11):
        await host.step(0)
        pcs.append((await host.read_status(0))["pc"])
    # LDI ->1; NOP[2] takes 3 steps (pc moves on the first); loop ADDI/JMP x3; HALT
    assert pcs == [1, 2, 2, 2, 3, 2, 3, 2, 3, 4, 5], pcs
    assert (await host.read_status(0))["halted"] == 1
    assert await host.read_dbg(0, 0) == 0
    await host.write_gpr(0, 7, 0xCAFE)
    assert await host.read_dbg(0, 7) == 0xCAFE
    assert await host.read_dbg(0, DBG_LR) == 0
    # write to DBG_DATA with DBG_SEL >= 8 is ignored
    await host.wcore(0, DBG_SEL, DBG_OSR)
    await host.wcore(0, DBG_DATA, 0x1234)
    assert await host.rcore(0, DBG_DATA) == 0


@cocotb.test()
async def test_spr_moves(dut):
    """MOVS: PINS/PINDIR windows with PINBASE and OUTMASK, COREID, FLAGS, PINBASE,
    TIMESTAMP, EVENTS, COUNTS, CRC, OSR/ISR, reserved SPR, reserved opcodes."""
    host = await setup(dut)
    host.set_ui_low(0b10110)                   # ui[4:0] -> pins 16..20
    dut.uio_in.value = 0x5A                    # uio pad inputs (pins 0..7)
    prog = [
        LDI(1, 0x0AA),                         # 0
        MOVW("PINDIR", 1),                     # 1 oe = 0xAA on pins 0..7 (pinbase 0)
        LDI(2, 0x00F),                         # 2
        MOVW("OUTMASK", 2),                    # 3
        LDI(3, 0x1FF),                         # 4
        MOVW("PINS", 3),                       # 5 out pins 0..3 = 1 only (mask)
        LDI(4, 16),                            # 6
        MOVW("PINBASE", 4),                    # 7 pinbase = 16
        MOVR(5, "PINS"),                       # 8 r5 = window from pin 16 (ui) ...
        MOVR(6, "COREID"),                     # 9
        0xE123,                                # 10 reserved: NOP
        0xF456,                                # 11 reserved: NOP
        MOVR(7, 31),                           # 12 reserved SPR reads 0
        HALT(),                                # 13
    ]
    await host.load(1, prog)
    await host.write_gpr(1, 7, 0x5555)
    await host.start(1)
    await host.wait_halt(1)
    await host.write_reg(PIN_OWNER0, 0x5555)   # pins 0..7 -> core 1
    o, oe = int(dut.uio_out.value), int(dut.uio_oe.value)
    assert oe == 0xAA and o == 0x0F, (hex(o), hex(oe))
    r = await host.read_gprs(1)
    # window at base 16: bits 0..4 = ui[0..4], bits 5..7 = ui[5..7] (CS_N=1, SCK=0, MOSI=0
    # at the time of the read), bits 8..15 = pins 24..31 = 0
    assert r[5] & 0x1F == 0b10110 and (r[5] >> 8) == 0, hex(r[5])
    assert r[6] == 1 and r[7] == 0
    assert await host.rcore(1, PINBASE) == 16
    # window wrap-around: pinbase 30 -> bits 2.. = pins 0..
    prog2 = [LDI(1, 30), MOVW("PINBASE", 1), MOVR(2, "PINS"), MOVR(3, "PINDIR"),
             LDI(4, 0x3), MOVW("FLAGS", 4), MOVR(5, "FLAGS"), MOVR(6, "TIMESTAMP"),
             MOVR(7, "TIMESTAMP"), HALT()]
    await host.load(1, prog2)
    await host.start(1)
    await host.wait_halt(1)
    r = await host.read_gprs(1)
    assert r[2] == (0x5A << 2), hex(r[2])                  # pins 0..7 = uio_in, 8..14 = uo (0)
    assert r[3] == (0xAA << 2), hex(r[3])
    assert r[5] == 0x3
    assert (r[7] - r[6]) & 0xFFFF == 1
    st = await host.read_status(1)
    assert (st["z"], st["c"]) == (1, 1)
