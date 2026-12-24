"""Known-answer CRC tests ('123456789' check values from the CRC catalogue), computed with
the spec's bitwise engine in Python and on the chip through CRC_AUTO (OUTB and INB) and CRCC."""
import pytest

from conftest import P, make, run_halt

CHECK = b"123456789"

# name: (width, normal poly, reflected, init_ones, xorout, check)
CRCS = {
    "CRC-5/USB": (5, 0x05, True, True, 0x1F, 0x19),
    "CRC-16/USB": (16, 0x8005, True, True, 0xFFFF, 0xB4C8),
    "CRC-15/CAN": (15, 0x4599, False, False, 0, 0x059E),
    "CRC-32/ETH": (32, 0x04C11DB7, True, True, 0xFFFFFFFF, 0xCBF43926),
    "CRC-16/XMODEM": (16, 0x1021, False, False, 0, 0x31C3),
    "CRC-8/SMBUS": (8, 0x07, False, False, 0, 0xF4),
}


def spec_poly(w, poly, refl):
    """Poly as programmed: normal representation, or reflected when REFLECT=1."""
    return P.reflect_bits(poly, w) if refl else poly


def bits_of(data, refl):
    for byte in data:
        rng = range(8) if refl else range(7, -1, -1)
        for i in rng:
            yield (byte >> i) & 1


@pytest.mark.parametrize("name", sorted(CRCS))
def test_engine_kat(name):
    w, poly, refl, ones, xo, check = CRCS[name]
    crc = (1 << w) - 1 if ones else 0
    for b in bits_of(CHECK, refl):
        crc = P.crc_feed(crc, b, spec_poly(w, poly, refl), w, refl)
    assert crc ^ xo == check


def configure(chip, core, name, shift_extra=0):
    w, poly, refl, ones, xo, check = CRCS[name]
    p = spec_poly(w, poly, refl)
    chip.write_reg(core * 16 + 6, p & 0xFFFF)
    chip.write_reg(core * 16 + 7, p >> 16)
    chip.write_reg(core * 16 + 8, P.crc_cfg(w, refl, ones))
    chip.write_reg(core * 16 + 5, P.shiftcfg(out_lsb=refl, in_lsb=refl, pull_thresh=8,
                                             crc_auto=True) | shift_extra)


def feed_and_run(chip, data, core=0, max_cycles=20000):
    data = list(data)
    for _ in range(max_cycles):
        c = chip.cores[core]
        if not c.en:
            return
        if data and len(c.txf) < 4:
            chip.push_tx(core, data.pop(0))
        chip.run(1)
    raise AssertionError("timeout")


OUTB_PROG = """
        CRCINIT
        LDI r2, 9
byte:   PULL
bit:    OUTB 15
        JNOCZ bit
        DJNZ r2, byte
        MOV r0, CRC_LO
        MOV RXF, r0
        MOV r0, CRC_HI
        MOV RXF, r0
        HALT
""".replace("JNOCZ bit", "JOCZ next\n        JMP bit\nnext:   NOP")


@pytest.mark.parametrize("name", ["CRC-5/USB", "CRC-16/USB", "CRC-15/CAN", "CRC-32/ETH",
                                  "CRC-8/SMBUS"])
def test_chip_kat_outb(name):
    w, poly, refl, ones, xo, check = CRCS[name]
    chip = make(OUTB_PROG, enable=False)
    configure(chip, 0, name)
    chip.enable(0)
    feed_and_run(chip, CHECK)
    lo, hi = chip.pop_rx(0), chip.pop_rx(0)
    assert ((hi << 16) | lo) ^ xo == check


CRCC_PROG = """
        CRCINIT
        LDI r2, 9
byte:   MOV r0, TXF
        LDI r1, 8
bit:    SHR r0, r0          ; C = next bit, LSB first
        CRCC
        DJNZ r1, bit
        DJNZ r2, byte
        MOV r0, CRC_LO
        MOV RXF, r0
        MOV r0, CRC_HI
        MOV RXF, r0
        HALT
"""


def test_chip_kat_crcc_crc32():
    chip = make(CRCC_PROG, enable=False)
    configure(chip, 0, "CRC-32/ETH")
    chip.write_reg(0x05, 0)                      # CRC_AUTO off: only CRCC feeds
    chip.enable(0)
    feed_and_run(chip, CHECK)
    lo, hi = chip.pop_rx(0), chip.pop_rx(0)
    assert ((hi << 16) | lo) ^ 0xFFFFFFFF == 0xCBF43926


@pytest.mark.parametrize("name", ["CRC-16/USB", "CRC-15/CAN", "CRC-5/USB"])
def test_chip_kat_inb_loopback(name):
    """Core 0 serialises the check string onto uio0; core 1 deserialises it with INB +
    CRC_AUTO in lockstep (both started by one GCTRL write) and reports its CRC."""
    w, poly, refl, ones, xo, check = CRCS[name]
    tx = """
            DRV 0
    bit:    OUTB 0 [1]          ; autopull, 3 ticks per bit
            JMP bit
    """
    rx = """
            CRCINIT
            LDI r2, 72
            DELAY 2             ; sample in the middle of each 3-cycle bit
    bit:    INB 0 [1]
            DJNZ r2, bit
            MOV r0, CRC_LO
            MOV RXF, r0
            MOV r0, CRC_HI
            MOV RXF, r0
            HALT
    """
    chip = P.Chip()
    chip.load_program(0, tx)
    chip.load_program(1, rx)
    chip.set_owner(1, 0)
    configure(chip, 1, name)
    chip.write_reg(0x05, P.shiftcfg(out_lsb=refl, pull_thresh=8, autopull=True))
    data = list(CHECK)
    for _ in range(4):
        chip.push_tx(0, data.pop(0))
    chip.write_reg(0x44, 0b11)
    b = P.Bench(chip)
    for _ in range(2000):
        if data and len(chip.cores[0].txf) < 4:
            chip.push_tx(0, data.pop(0))
        b.tick()
        if not chip.cores[1].en:
            break
    assert not chip.cores[1].en
    lo, hi = chip.pop_rx(1), chip.pop_rx(1)
    assert ((hi << 16) | lo) ^ xo == check
