"""Every ALU / immediate / bit-op instruction with hand-computed results and flags."""
import pytest

from conftest import P, make, run_halt


def exec1(text, r1=0, r2=0, z=0, c=0):
    chip = make(text + "\nHALT", regs={1: r1, 2: r2}, enable=False)
    core = chip.cores[0]
    core.z, core.c = z, c
    chip.enable(0)
    assert run_halt(chip) == 2          # every one of these takes exactly one tick
    return core.r[1], core.r[2], core.z, core.c


# (instruction, r1, r2, z_in, c_in) -> (r1, z, c)
CASES = [
    ("ADD r1, r2", 0xFFFF, 1, 0, 0, 0x0000, 1, 1),
    ("ADD r1, r2", 0x1234, 0x1111, 1, 1, 0x2345, 0, 0),
    ("SUB r1, r2", 5, 7, 0, 0, 0xFFFE, 0, 1),
    ("SUB r1, r2", 7, 7, 0, 1, 0, 1, 0),
    ("AND r1, r2", 0xF0F0, 0x0FF0, 1, 1, 0x00F0, 0, 1),
    ("AND r1, r2", 0xF000, 0x0FFF, 0, 0, 0, 1, 0),
    ("OR r1, r2", 0x00F0, 0x0F00, 1, 1, 0x0FF0, 0, 1),
    ("XOR r1, r2", 0xAAAA, 0xAAAA, 0, 1, 0, 1, 1),
    ("NOT r1, r2", 0x1111, 0x00FF, 1, 0, 0xFF00, 0, 0),
    ("NOT r1, r2", 0, 0xFFFF, 0, 1, 0, 1, 1),
    ("SHL r1, r2", 0, 0x8001, 0, 0, 0x0002, 0, 1),
    ("SHL r1, r2", 0, 0x4000, 1, 1, 0x8000, 0, 0),
    ("SHR r1, r2", 0, 0x8001, 0, 0, 0x4000, 0, 1),
    ("SHR r1, r2", 0, 0x0001, 0, 0, 0, 1, 1),
    ("CMP r1, r2", 3, 5, 1, 0, 3, 0, 1),
    ("CMP r1, r2", 5, 5, 0, 1, 5, 1, 0),
    ("CMP r1, r2", 9, 5, 1, 1, 9, 0, 0),
    ("TST r1, r2", 0x0F, 0xF0, 0, 1, 0x0F, 1, 1),
    ("TST r1, r2", 0x18, 0x10, 1, 0, 0x18, 0, 0),
    ("SWAPB r1, r2", 0, 0x1234, 1, 1, 0x3412, 0, 1),
    ("BREV r1, r2", 0, 0x0001, 0, 0, 0x8000, 0, 0),
    ("BREV r1, r2", 0, 0x1234, 0, 0, 0x2C48, 0, 0),
    ("ADC r1, r2", 0xFFFF, 0, 0, 1, 0, 1, 1),
    ("ADC r1, r2", 1, 2, 0, 1, 4, 0, 0),
    ("SBC r1, r2", 5, 5, 0, 1, 0xFFFF, 0, 1),
    ("SBC r1, r2", 5, 4, 0, 1, 0, 1, 0),
    ("MOV r1, r2", 7, 0, 0, 1, 0, 1, 1),
    ("MOV r1, r2", 0, 9, 1, 0, 9, 0, 0),
    (".word 0x32BC", 3, 4, 1, 1, 3, 1, 1),          # ALU fn 15 reserved: no effect
    ("ADDI r1, -1", 0, 0, 0, 0, 0xFFFF, 0, 0),
    ("ADDI r1, -1", 1, 0, 0, 0, 0, 1, 1),
    ("ADDI r1, 255", 0xFF01, 0, 1, 1, 0x0000, 1, 1),
    ("ADDI r1, 3", 4, 0, 1, 1, 7, 0, 0),
    ("LDI r1, 0x155", 0xFFFF, 0, 1, 1, 0x155, 1, 1),   # no flags touched
    ("CMPI r1, 10", 10, 0, 0, 1, 10, 1, 0),
    ("CMPI r1, 10", 9, 0, 1, 0, 9, 0, 1),
    ("CMPI r1, 511", 0xFFFF, 0, 1, 1, 0xFFFF, 0, 0),
    ("BTST r1, 3", 8, 0, 1, 1, 8, 0, 1),
    ("BTST r1, 3", 0xFFF7, 0, 0, 0, 0xFFF7, 1, 0),
    ("BSET r1, 0", 0, 0, 1, 1, 1, 0, 1),
    ("BCLR r1, 0", 1, 0, 0, 0, 0, 1, 0),
    ("BINV r1, 15", 0x8000, 0, 0, 1, 0, 1, 1),
    ("BINV r1, 15", 0x0000, 0, 1, 0, 0x8000, 0, 0),
    ("SHLI r1, 4", 0x1234, 0, 1, 0, 0x2340, 0, 1),
    ("SHLI r1, 15", 0x0003, 0, 0, 0, 0x8000, 0, 1),
    ("SHRI r1, 4", 0x1234, 0, 1, 1, 0x0123, 0, 0),
    ("SHRI r1, 1", 0x0001, 0, 0, 0, 0, 1, 1),
    ("ROLI r1, 4", 0x1234, 0, 1, 0, 0x2341, 0, 1),
    ("ROLI r1, 1", 0x8000, 0, 0, 0, 0x0001, 0, 1),
    ("RORI r1, 4", 0x1234, 0, 1, 1, 0x4123, 0, 0),
    ("RORI r1, 1", 0x0001, 0, 0, 0, 0x8000, 0, 1),
    ("SHLI r1, 0", 0, 0, 0, 1, 0, 1, 1),           # n=0: no-op that sets Z, C kept
    ("RORI r1, 0", 5, 0, 1, 0, 5, 0, 0),
    ("DJNZ r1, 0", 1, 0, 1, 1, 0, 1, 1),           # DJNZ: no flags (not taken -> HALT)
]


@pytest.mark.parametrize("text,r1,r2,zi,ci,er1,ez,ec", CASES)
def test_alu(text, r1, r2, zi, ci, er1, ez, ec):
    got_r1, got_r2, z, c = exec1(text, r1, r2, zi, ci)
    assert (got_r1, z, c) == (er1, ez, ec)
    assert got_r2 == r2


def test_alu_same_register():
    r1, _, z, c = exec1("ADD r1, r1", 0x8000, 0)
    assert (r1, z, c) == (0, 1, 1)


def test_movs_read_flags_untouched():
    chip = make("MOV r1, COREID\nHALT", core=2, own=0, enable=False)
    chip.cores[2].z = chip.cores[2].c = 1
    chip.write_gpr(2, 1, 0xFFFF)
    chip.enable(2)
    run_halt(chip, 2)
    c = chip.cores[2]
    assert (c.r[1], c.z, c.c) == (2, 1, 1)


def test_flags_spr_roundtrip():
    chip = make("LDI r1, 0b1010\nMOV FLAGS, r1\nMOV r2, FLAGS\nHALT")
    run_halt(chip)
    c = chip.cores[0]
    assert (c.z, c.c, c.s, c.e) == (0, 1, 0, 1)
    assert c.r[2] == 0b1010
