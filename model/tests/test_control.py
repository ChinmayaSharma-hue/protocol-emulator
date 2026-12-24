"""Branches, calls, delays, HALT, divider, STEP/RESTART, PC wrap, reserved opcodes."""
import pytest

from conftest import P, make, run_halt, pin_trace


def pcs(chip, n, core=0):
    """PC executed (instruction issue) on each tick over n cycles; None = no issue."""
    seen = []
    chip.trace = lambda cyc, c, pc, ins, done: seen.append((cyc, c, pc, done)) if c == core else None
    chip.run(n)
    chip.trace = None
    return seen


@pytest.mark.parametrize("cond,flags,taken", [
    ("ALWAYS", {}, True), ("Z", {"z": 1}, True), ("Z", {"z": 0}, False),
    ("NZ", {"z": 0}, True), ("NZ", {"z": 1}, False), ("C", {"c": 1}, True),
    ("C", {"c": 0}, False), ("NC", {"c": 0}, True), ("NC", {"c": 1}, False),
    ("S", {"s": 1}, True), ("S", {"s": 0}, False), ("E", {"e": 1}, True),
    ("E", {"e": 0}, False), ("OCZ", {}, True), ("OCZ", {"ocount": 3}, False),
    ("ICZ", {}, True), ("ICZ", {"icount": 1}, False), ("TXNE", {}, False),
    ("TXNE", {"txf": [1]}, True), ("RXNF", {}, True), ("RXNF", {"rxf": [1, 2, 3, 4]}, False),
    ("11", {"z": 1, "c": 1}, False), ("15", {}, False),
])
def test_jmp_conditions(cond, flags, taken):
    chip = make("JMP %s, yes\nLDI r1, 1\nHALT\nyes: LDI r1, 2\nHALT" % cond, enable=False)
    core = chip.cores[0]
    for k, v in flags.items():
        setattr(core, k, list(v) if isinstance(v, list) else v)
    chip.enable(0)
    run_halt(chip)
    assert core.r[1] == (2 if taken else 1)
    if cond in ("S", "E"):
        assert getattr(core, cond.lower()) == 0       # tested flag is cleared


def test_every_instruction_one_tick_and_taken_branch_one_tick():
    chip = make("NOP\nJMP a\nNOP\na: LDI r0, 1\nHALT")
    seen = pcs(chip, 6)
    assert [(cyc, pc) for cyc, _, pc, _ in seen] == [(0, 0), (1, 1), (2, 3), (3, 4)]


def test_djnz_loop():
    chip = make("LDI r0, 3\nl: DJNZ r0, l\nHALT")
    assert run_halt(chip) == 1 + 3 + 1
    assert chip.cores[0].r[0] == 0


def test_djnz_wraps_from_zero():
    chip = make("DJNZ r0, 5\nHALT\n.org 5\nLDI r1, 9\nHALT")
    run_halt(chip)
    assert chip.cores[0].r[0] == 0xFFFF and chip.cores[0].r[1] == 9


def test_call_ret_lr():
    chip = make("CALL f\nLDI r2, 7\nHALT\nf: LDI r1, 5\nRET [2]\n")
    seen = pcs(chip, 10)
    assert [(cyc, pc) for cyc, _, pc, _ in seen] == [(0, 0), (1, 3), (2, 4), (5, 1), (6, 2)]
    c = chip.cores[0]
    assert c.lr == 1 and c.r[1] == 5 and c.r[2] == 7


def test_lr_spr_nested_call():
    src = """
        CALL a
        HALT
    a:  MOV r7, LR
        CALL b
        MOV LR, r7
        RET
    b:  LDI r1, 1
        RET
    """
    chip = make(src)
    run_halt(chip)
    assert chip.cores[0].r[1] == 1 and chip.cores[0].pc == 2


def test_delay_suffix_timing_on_pins():
    chip = make("DRV 0\nSET 0\nCLR 0 [2]\nSET 0\nHALT")
    assert pin_trace(chip, 7) == [0, 1, 0, 0, 0, 1, 1]


def test_delay_instr():
    chip = make("DELAY 10\nHALT")
    assert run_halt(chip) == 12
    chip = make("DELAY 0\nHALT")
    assert run_halt(chip) == 2


def test_delayr_full_16_bits():
    chip = make("DELAYR r1\nHALT", regs={1: 5})
    assert run_halt(chip) == 7
    chip = make("DELAYR r1\nHALT", regs={1: 5000})       # > 12 bits: full rd used
    assert run_halt(chip, max_cycles=6000) == 5002
    assert chip.cores[0].r[1] == 5000


def test_delayr_f1_reserved_is_nop():
    chip = make(".word 0x9300\nHALT", regs={1: 50})
    assert run_halt(chip) == 2


@pytest.mark.parametrize("word", [0xE000, 0xFFFF, 0x0900, 0x0F00, 0xA300, 0xAF00])
def test_reserved_execute_as_nop(word):
    chip = make(".word 0x%04X\nHALT" % word, regs={1: 3})
    before = [list(c.r) for c in chip.cores]
    assert run_halt(chip) == 2
    assert [list(c.r) for c in chip.cores] == before


def test_reserved_sys_takes_delay():
    chip = make(".word 0x0903\nHALT")
    assert run_halt(chip) == 5


def test_halt_and_resume():
    chip = make("LDI r1, 1\nHALT\nLDI r1, 2\nHALT")
    run_halt(chip)
    c = chip.cores[0]
    assert c.pc == 2 and c.status & (1 << 12)
    assert chip.read_reg(0x00) & 1 == 0
    chip.run(5)
    assert c.r[1] == 1 and c.pc == 2
    chip.enable(0)
    run_halt(chip)
    assert c.r[1] == 2 and c.pc == 4


def test_halt_delay_runs_after_reenable():
    chip = make("HALT [3]\nLDI r1, 1\nHALT")
    run_halt(chip)
    chip.enable(0)
    assert run_halt(chip) == 3 + 1 + 1


def test_pc_wraps_at_imem_depth():
    chip = P.Chip()
    chip.load_imem(0, [0x2201], addr=63)    # ADDI r1, 1 at 63
    chip.load_imem(0, [0x0100], addr=0)     # HALT at 0
    chip.write_reg(0x00, 1 | 2 | (63 << 8))      # START_PC only takes effect on RESTART
    chip.run_until(lambda c: not c.cores[0].en, 10)
    assert chip.cores[0].r[1] == 1 and chip.cores[0].pc == 1


def test_jump_target_masked_to_depth():
    chip = make("JMP 0x43\nHALT\nHALT\nLDI r1, 3\nHALT")     # 0x43 & 63 = 3
    run_halt(chip)
    assert chip.cores[0].r[1] == 3


def test_clock_divider_integer():
    chip = make("DRV 0\nl: TGL 0\nJMP l", enable=False)
    chip.write_reg(0x02, 3)
    chip.enable(0)
    tr = pin_trace(chip, 24)
    # ticks at cycles 0,3,6,...: DRV@0, TGL@3, JMP@6, TGL@9, ...
    assert tr == [0] * 3 + [1] * 6 + [0] * 6 + [1] * 6 + [0] * 3


@pytest.mark.parametrize("div_int,frac,pattern", [
    (0, 0, [1, 1, 1, 1]),
    (1, 0, [1, 1, 1, 1]),
    (2, 0, [1, 0, 1, 0, 1, 0]),
    (1, 128, [1, 1, 0, 1, 1, 0, 1, 1, 0]),
    (2, 64, [1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 1, 0, 1, 0, 1, 0, 0]),
])
def test_clock_divider_fractional(div_int, frac, pattern):
    chip = make("l: NOP\nJMP l", enable=False)
    chip.write_reg(0x02, div_int)
    chip.write_reg(0x03, frac)
    chip.enable(0)
    ticks = []
    chip.trace = lambda cyc, c, pc, ins, d: ticks.append(cyc)
    chip.run(len(pattern))
    assert [1 if i in ticks else 0 for i in range(len(pattern))] == pattern


def test_divider_frozen_while_disabled_reset_by_restart():
    chip = make("l: NOP\nJMP l", enable=False)
    chip.write_reg(0x02, 4)
    chip.enable(0)
    chip.run(2)                     # tick @0, cnt 3 -> 2
    chip.disable(0)
    chip.run(3)                     # frozen (v1.1)
    chip.enable(0)
    ticks = []
    chip.trace = lambda cyc, c, pc, ins, d: ticks.append(cyc - 5)
    chip.run(9)
    assert ticks == [2, 6]
    chip.restart_core(0)            # RESTART resets cnt/acc: next cycle ticks
    ticks.clear()
    chip.run(5)
    assert ticks == [9, 13]


def test_step_lands_in_next_cycle_and_restart_then_step():
    chip = make("LDI r1, 1\nLDI r1, 2\nHALT", enable=False)
    chip.inject_host(reg_write=(0x00, 4))
    chip.run(1)
    assert chip.cores[0].r[1] == 0               # write cycle: no tick yet
    chip.run(1)
    assert chip.cores[0].r[1] == 1
    chip.run(3)
    assert chip.cores[0].r[1] == 1               # exactly one tick
    chip.inject_host(reg_write=(0x00, 2 | 4 | (1 << 8)))
    chip.run(2)
    assert chip.cores[0].r[1] == 2 and chip.cores[0].pc == 2


def test_step_while_disabled():
    chip = make("LDI r1, 1\nLDI r1, 2\nDELAY 2\nLDI r1, 3", enable=False)
    c = chip.cores[0]
    chip.single_step(0)
    assert c.r[1] == 1 and c.pc == 1
    chip.single_step(0)
    assert c.r[1] == 2 and c.pc == 2
    for _ in range(3):              # DELAY 2 = 3 ticks
        chip.single_step(0)
    assert c.pc == 3 and c.r[1] == 2
    chip.single_step(0)
    assert c.r[1] == 3 and not c.en


def test_step_ignored_while_enabled_divided():
    chip = make("l: ADDI r1, 1\nJMP l", enable=False)
    chip.write_reg(0x02, 100)
    chip.enable(0)
    chip.run(1)                     # first tick
    chip.inject_host(reg_write=(0x00, 1 | 4))
    chip.run(1)
    assert chip.cores[0].r[1] == 1


def test_restart_keeps_gprs_clears_flags():
    chip = make("LDI r1, 9\nCMP r1, r1\nl: JMP l\n.org 10\nLDI r2, 4\nHALT")
    chip.run(5)
    c = chip.cores[0]
    assert c.z == 1 and c.r[1] == 9
    chip.write_reg(0x00, 1 | 2 | (10 << 8))      # EN | RESTART, START_PC = 10
    assert c.pc == 10 and c.z == 0 and c.r[1] == 9
    run_halt(chip)
    assert c.r[2] == 4


def test_restart_suppresses_tick_in_same_cycle():
    chip = make("l: ADDI r1, 1\nJMP l")
    chip.inject_host(reg_write=(0x00, 1 | 2))
    chip.run(1)
    assert chip.cores[0].r[1] == 0 and chip.cores[0].pc == 0
    chip.run(1)
    assert chip.cores[0].r[1] == 1


def test_host_ctrl_write_beats_halt_same_cycle():
    chip = make("HALT\nLDI r1, 5\nHALT")
    chip.inject_host(reg_write=(0x00, 1))
    chip.run(1)
    assert chip.cores[0].en == 1
    run_halt(chip)
    assert chip.cores[0].r[1] == 5


def test_gctrl_set_clear_and_soft_reset():
    chip = P.Chip()
    for k in range(4):
        chip.load_program(k, "l: ADDI r1, 1\nJMP l")
    chip.write_reg(0x44, 0b1011)
    assert [c.en for c in chip.cores] == [1, 1, 0, 1]
    chip.run(4)
    assert [c.r[1] for c in chip.cores] == [2, 2, 0, 2]
    chip.write_reg(0x44, 0b0010 << 4)
    assert [c.en for c in chip.cores] == [1, 0, 0, 1]
    assert chip.read_reg(0x44) == 0b1001          # GCTRL reads back EN bits
    chip.cores[2].txf = [1]
    chip.cores[2].tx_drops = 3
    chip.write_reg(0x44, 0x101 | (1 << 4))       # soft reset + set 0 + clear 0 -> clear wins
    assert [c.en for c in chip.cores] == [0, 0, 0, 0]
    assert [c.r[1] for c in chip.cores] == [2, 2, 0, 2]      # GPRs kept (soft reset = RESTART)
    assert chip.cores[2].txf == [] and chip.cores[2].tx_drops == 0
    assert all(c.pc == 0 for c in chip.cores)
    assert chip.cores[0].imem[0] == 0x2201       # IMEM survives soft reset


def test_soft_reset_keeps_config():
    chip = make("SET 0\nDRV 0\nl: JMP l")
    chip.write_reg(0x05, 0x1234)
    chip.write_reg(0x04, 7)
    chip.run(3)
    chip.cores[0].isr = 5
    chip.write_reg(0x44, 0x100)
    assert chip.read_reg(0x05) == 0x1234 and chip.read_reg(0x04) == 7
    assert chip.outputs == (0, 0x80, 0x80)       # pin shadows are not reset
    assert chip.cores[0].isr == 0 and chip.cores[0].pc == 0


def test_trace_reports_stalls():
    chip = make("PULL\nHALT")
    seen = pcs(chip, 3)
    assert [d for *_, d in seen] == [False, False, False]
    assert chip.cores[0].status & (1 << 13)
