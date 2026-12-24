"""Pin ops, pin space map, ownership, differential pairs, synchronizers, PINS/PINDIR SPRs,
WAIT/TSTB."""
import pytest

from conftest import P, make, run_halt, pin_trace

SAMPLE_LOOP = "\n".join(["MOV r1, PINS"] * 64)      # fills IMEM; PC wraps -> 1 sample/tick


def test_reset_outputs():
    chip = P.Chip()
    assert chip.outputs == (0, 0, 0)
    assert chip.step(0xFF, 0xFF) == (0, 0, 0)


@pytest.mark.parametrize("op,out,oe", [
    ("SET", 1, 0), ("CLR", 0, 0), ("DRV", 0, 1), ("HIZ", 0, 0), ("TGL", 1, 0)])
def test_pin_ops_shadow(op, out, oe):
    chip = make("%s 3\nHALT" % op)
    run_halt(chip)
    c = chip.cores[0]
    assert ((c.out >> 3) & 1, (c.oe >> 3) & 1) == (out, oe)


def test_uio_and_uo_mapping():
    chip = make("DRV 2\nSET 2\nSET 8\nSET 14\nTGL 9\nTGL 9\nTGL 10\nHALT")
    run_halt(chip)
    uo, uio, oe = chip.outputs
    assert uio == 0b100 and oe == 0b100
    assert uo == 0b1000001 | 0b100            # uo0 (pin 8), uo6 (pin 14), uo2 (pin 10)


def test_out_only_and_in_only_pins():
    chip = make("SET 15\nDRV 15\nSET 16\nDRV 20\nSET 31\nHALT")
    run_halt(chip)
    c = chip.cores[0]
    assert c.out == 0 and c.oe == 0
    assert chip.outputs == (0, 0, 0)


def test_pinbase_relative_and_wrap():
    chip = make("SET 3\nDRV 3\nHALT", enable=False)
    chip.write_reg(0x04, 30)                  # (30 + 3) mod 32 = 1
    chip.enable(0)
    run_halt(chip)
    assert chip.outputs[1] == 0b10 and chip.outputs[2] == 0b10


def test_pinbase_spr():
    chip = make("LDI r1, 37\nMOV PINBASE, r1\nMOV r2, PINBASE\nSET 0\nHALT")
    run_halt(chip)
    assert chip.cores[0].r[2] == 5 and chip.read_reg(0x04) == 5
    assert chip.cores[0].out == 1 << 5


def test_ownership():
    chip = P.Chip()
    chip.load_program(0, "SET 0\nDRV 0\nSET 8\nHALT")
    chip.load_program(1, "CLR 0\nDRV 0\nSET 1\nDRV 1\nSET 9\nHALT")
    chip.write_reg(0x44, 0b11)
    chip.run(10)
    uo, uio, oe = chip.outputs
    assert (uio, oe) == (0b01, 0b01)          # pin 1 owned by core 0 (shadow 0, oe 0)
    assert uo == 0b01
    chip.write_reg(0x40, (1 << 0) | (1 << 2))  # pins 0,1 -> core 1
    chip.write_reg(0x41, 1 << 2)               # pin 9 -> core 1
    uo, uio, oe = chip.outputs
    assert (uio, oe) == (0b10, 0b11)
    assert uo == 0b11


def test_pin_owner_register_masks():
    chip = P.Chip()
    chip.write_reg(0x41, 0xFFFF)
    assert chip.read_reg(0x41) == 0x3FFF
    chip.write_reg(0x40, 0xFFFF)
    assert chip.read_reg(0x40) == 0xFFFF


@pytest.mark.parametrize("pair", range(7))
def test_diff_pairs(pair):
    a = 2 * pair
    chip = make("SET %d\nDRV %d\nSET %d\nDRV %d\nHALT" % (a, a, a + 1, a + 1))
    run_halt(chip)
    chip.write_reg(0x42, 1 << pair)
    out, oe = chip._pads()
    assert (out >> a) & 3 == 0b01             # pin a+1 = ~pin a
    if a < 8:
        assert (oe >> a) & 3 == 0b11
    chip.write_reg(0x0, 0)                   # (core stays halted)
    chip.cores[0].oe &= ~(1 << a)
    out, oe = chip._pads()
    assert (oe >> a) & 3 == 0                 # oe of the odd pin follows pin a
    chip.cores[0].out &= ~(1 << a)
    out, oe = chip._pads()
    assert (out >> a) & 3 == 0b10


def test_diff_pair_follows_even_pin_owner():
    chip = P.Chip()
    chip.load_program(0, "SET 0\nDRV 0\nHALT")
    chip.load_program(1, "SET 1\nDRV 1\nHALT")    # would drive pin 1 high
    chip.write_reg(0x40, 1 << 2)                   # pin 1 owned by core 1
    chip.write_reg(0x42, 1)
    chip.write_reg(0x44, 3)
    chip.run(5)
    assert chip.outputs[1] & 3 == 0b01 and chip.outputs[2] & 3 == 0b11


def test_input_sync_latency_two_cycles():
    chip = make(SAMPLE_LOOP, enable=False)
    chip.write_reg(0x04, 16)                  # window bit 0 = ui[0]
    chip.enable(0)
    chip.run(3, ui_in=0x80)
    hist = []
    for k in range(5):
        chip.step(0x81 if k >= 1 else 0x80, 0)
        hist.append(chip.cores[0].r[1] & 1)
    # input presented at step 1 is seen by the instruction executing at step 3
    assert hist == [0, 0, 0, 1, 1]


def test_pins_window_map():
    chip = make(SAMPLE_LOOP)
    chip.run(3, ui_in=0b10110101, uio_in=0x5A)
    chip.run(1)
    # window @ PINBASE 0: bits 0..7 uio_in, 8..14 uo (driven 0), 15 zero
    assert chip.cores[0].r[1] == 0x5A
    chip.write_reg(0x04, 16)
    chip.run(1)
    assert chip.cores[0].r[1] == 0b10110101           # ui[0..7] at 16..23, 24..31 read 0
    chip.write_reg(0x04, 28)
    chip.run(1)
    assert chip.cores[0].r[1] == (0x5A << 4)          # wraps: bits 4..11 = pins 0..7


def test_uo_pins_read_back_driven_value_synchronized():
    chip = P.Chip()
    chip.load_program(0, "SET 8\nDRV 8\nl: JMP l")
    chip.load_program(1, SAMPLE_LOOP)
    chip.write_reg(0x14, 8)
    chip.write_reg(0x44, 0b11)
    hist = []
    for _ in range(5):
        chip.run(1)
        hist.append(chip.cores[1].r[1] & 1)
    # SET at step 0 -> pad high after step 0 = presented at step 1 -> visible at step 3
    assert hist == [0, 0, 0, 1, 1]


def test_mov_pins_with_outmask_and_pindir():
    src = """
        LDI r1, 0x0F0
        MOV OUTMASK, r1
        LDI r2, 0x1FF
        MOV PINS, r2
        MOV PINDIR, r2
        MOV r3, PINDIR
        MOV r4, OUTMASK
        HALT
    """
    chip = make(src)
    run_halt(chip)
    c = chip.cores[0]
    assert c.out == 0x0F0 and c.oe == 0x0F0
    assert c.r[3] == 0x0F0 and c.r[4] == 0x0F0


def test_mov_pins_relative_window():
    chip = make("LDI r1, 0x1FF\nMOV PINS, r1\nMOV PINDIR, r1\nMOV r2, PINDIR\nHALT", enable=False)
    chip.write_reg(0x04, 10)
    chip.enable(0)
    run_halt(chip)
    c = chip.cores[0]
    assert c.out == (0x1F << 10) and c.oe == (0x1F << 10)     # pins 10..14 only
    assert c.r[2] == 0x1F


def test_tstb():
    chip = make("TSTB 16\nMOV r1, FLAGS\nTSTB 17\nMOV r2, FLAGS\nHALT", enable=False)
    chip.run(3, ui_in=0x81)
    chip.enable(0)
    run_halt(chip)
    c = chip.cores[0]
    assert c.r[1] & 3 == 0b10 and c.r[2] & 3 == 0b01


# --------------------------------------------------------------------------- WAIT
def _settle(chip, ui):
    chip.run(3, ui_in=ui)


def test_wait_level_already_true_one_tick():
    chip = make("WAIT 16, 1\nHALT", enable=False)
    _settle(chip, 0x81)
    chip.enable(0)
    assert run_halt(chip) == 2
    assert chip.cores[0].c == 0


def test_wait_level_and_delay():
    chip = make("WAIT 16, 0 [3]\nHALT", enable=False)
    _settle(chip, 0x80)
    chip.enable(0)
    assert run_halt(chip) == 5


def test_wait_level_becomes_true():
    chip = make("WAIT 16, 1\nHALT", enable=False)
    _settle(chip, 0x80)
    chip.enable(0)
    chip.run(10)
    assert chip.cores[0].waiting and chip.read_reg(0x01) & (1 << 13)
    n = run_halt(chip, ui_in=0x81)
    assert n == 2 + 1 + 1     # 2 sync cycles, WAIT completes, HALT


def test_wait_edge_requires_opposite_level_first():
    chip = make("WAIT 16, RISE\nHALT", enable=False)
    _settle(chip, 0x81)
    chip.enable(0)
    chip.run(20)
    assert chip.cores[0].en                  # level high from the start: no edge
    chip.run(3, ui_in=0x80)
    n = run_halt(chip, ui_in=0x81)
    assert n == 4


def test_wait_edge_minimum_two_ticks():
    chip = make("WAIT 16, FALL\nHALT", enable=False)
    _settle(chip, 0x81)
    chip.enable(0)
    chip.step(0x80, 0)          # sync: core sees it at its 3rd tick
    chip.step(0x80, 0)
    n = run_halt(chip, ui_in=0x80)
    assert n + 2 == 4           # ticks: 1 (high) 2 (high) 3 (low -> done) 4 HALT


def test_wait_edge_first_tick_low_then_high():
    chip = make("WAIT 16, RISE\nHALT", enable=False)
    _settle(chip, 0x80)
    chip.enable(0)
    chip.step(0x81, 0)
    n = run_halt(chip, ui_in=0x81)
    # tick0 sample 0 (prev), tick1 0, tick2 sees 1 -> done, tick3 HALT
    assert n + 1 == 4


def test_wait_timeout():
    chip = make("WAIT 16, 1, TO\nHALT", regs={7: 5}, enable=False)
    _settle(chip, 0x80)
    chip.enable(0)
    assert run_halt(chip) == 6
    c = chip.cores[0]
    assert c.c == 1 and c.r[7] == 0


def test_wait_timeout_success_clears_c():
    chip = make("WAIT 16, 1, TO [1]\nHALT", regs={7: 100}, enable=False)
    chip.cores[0].c = 1
    _settle(chip, 0x80)
    chip.enable(0)
    chip.run(10)
    n = run_halt(chip, ui_in=0x81)
    c = chip.cores[0]
    assert c.c == 0
    assert c.r[7] == 100 - 12           # 10 + 2 sync waiting ticks decremented r7
    assert n == 2 + 1 + 1 + 1


def test_wait_timeout_r7_zero_means_65536():
    chip = make("WAIT 16, 1, TO\nHALT", regs={7: 0}, enable=False)
    _settle(chip, 0x80)
    chip.enable(0)
    chip.run(100)
    assert chip.cores[0].en and chip.cores[0].r[7] == 0x10000 - 100


def test_wait_without_timeout_clears_c():
    chip = make("WAIT 16, 1\nHALT", enable=False)
    chip.cores[0].c = 1
    _settle(chip, 0x81)
    chip.enable(0)
    run_halt(chip)
    assert chip.cores[0].c == 0 and chip.cores[0].r[7] == 0


def test_wait_on_pinbase_relative_pin():
    chip = make("WAIT 0, 1\nHALT", enable=False)
    chip.write_reg(0x04, 20)                  # pin 0 -> ui[4]
    _settle(chip, 0x80 | 0x10)
    chip.enable(0)
    assert run_halt(chip) == 2


def test_open_drain_outb():
    import pemu_iss as P2
    chip = make("LDI r1, 0b0110\nMOV OSR, r1\nOUTB 0\nOUTB 0\nOUTB 0\nOUTB 0\nHALT", enable=False)
    chip.write_reg(0x05, P2.shiftcfg(out_lsb=True, open_drain=True, pull_thresh=4))
    chip.enable(0)
    oes = []
    for _ in range(7):
        uo, uio, oe = chip.run(1)
        oes.append(oe & 1)
        assert uio & 1 == 0
    # bits LSB first 0,1,1,0 -> oe = ~bit
    assert oes[2:6] == [1, 0, 0, 1]
