import json
import os
import subprocess
import sys

import pytest

from conftest import ROOT
from pemu_asm import assemble, disassemble, listing, AsmError


def one(text):
    r = assemble(text, depth=256)["imem"]
    assert len(r) == 1
    return r[0]


# Hand-encoded from the bit layouts in ARCHITECTURE.md section 6.
ENCODINGS = [
    ("NOP", 0x0000), ("NOP [15]", 0x000F), ("HALT", 0x0100), ("RET", 0x0200),
    ("RET [2]", 0x0202), ("PULL", 0x0380), ("PULL block", 0x0380), ("PULL nb", 0x0300),
    ("PULL [3]", 0x0383), ("PULLNB", 0x0300), ("PUSH", 0x0480), ("PUSH NB", 0x0400),
    ("EVSET 3", 0x0530), ("EVCLR 7", 0x0670), ("EVWAIT 2, 1", 0x07A0),
    ("EVWAIT 2, 0", 0x0720), ("EVWAITC 5", 0x0850), ("EVSET 1 [4]", 0x0514),
    ("LDI r3, 0x1FF", 0x17FF), ("LDI r0, 0", 0x1000), ("MOV r1, 5", 0x1205),
    ("ADDI r1, -1", 0x23FF), ("ADDI r0, 255", 0x20FF), ("ADDI r0, -256", 0x2100),
    ("SUBI r2, 5", 0x25FB), ("INC r0", 0x2001), ("DEC r0", 0x21FF), ("ADD r1, 5", 0x2205),
    ("SUB r1, 1", 0x23FF),
    ("MOV r1, r2", 0x3280), ("ADD r1, r2", 0x3284), ("SUB r1, r2", 0x3288),
    ("AND r1, r2", 0x328C), ("OR r1, r2", 0x3290), ("XOR r1, r2", 0x3294),
    ("NOT r1, r2", 0x3298), ("NOT r3", 0x36D8), ("SHL r1, r2", 0x329C),
    ("SHR r1, r2", 0x32A0), ("CMP r1, r2", 0x32A4), ("TST r1, r2", 0x32A8),
    ("SWAPB r1, r2", 0x32AC), ("BREV r1, r2", 0x32B0), ("ADC r1, r2", 0x32B4),
    ("SBC r7, r7", 0x3FF8),
    ("JMP 5", 0x4005), ("JMP ALWAYS, 5", 0x4005), ("JZ 5", 0x4105), ("JMP NZ, 7", 0x4207),
    ("JC 1", 0x4301), ("JNC 1", 0x4401), ("JTXNE 2", 0x4502), ("JRXNF 2", 0x4602),
    ("JOCZ 3", 0x4703), ("JICZ 3", 0x4803), ("JS 4", 0x4904), ("JE 0x3F", 0x4A3F),
    ("JMP 12, 1", 0x4C01), ("JMP E, 255", 0x4AFF),
    ("DJNZ r2, 10", 0x540A), ("CALL 0x20", 0x5120),
    ("CLR 0", 0x6000), ("SET 3 [2]", 0x6232), ("TGL 31", 0x65F0), ("HIZ 1", 0x6610),
    ("DRV 2", 0x6820), ("OUTB 4", 0x6A40), ("INB 5", 0x6C50), ("TSTB 6 [15]", 0x6E6F),
    ("WAIT 4, 1", 0x7480), ("WAIT 4, HIGH", 0x7480), ("WAIT 4, LOW", 0x7080),
    ("WAIT 4, RISE", 0x7C80), ("WAIT 4, FALL, TO [1]", 0x7891), ("WAITE 4, 1, TO", 0x7C90),
    ("WAIT 31, 0, timeout [15]", 0x73FF),
    ("DELAY 4095", 0x8FFF), ("DELAY 0", 0x8000), ("DELAYR r5", 0x9A00),
    ("CRCINIT", 0xA000), ("CRCC", 0xA100), ("STUFFRST", 0xA200),
    ("MOV r1, PINS", 0xB100), ("MOV CHAIN, r2", 0xBA80), ("MOV r3, LR", 0xB378),
    ("MOV SPR17, r0", 0xB888), ("MOV r0, TIMESTAMP", 0xB048), ("MOVS r0, txf", 0xB028),
    ("MOV OSR, r4", 0xBC18), ("MOV r2, counts", 0xB270),
    ("CMPI r7, 511", 0xCFFF), ("CMP r1, 5", 0xC205),
    ("BTST r1, 15", 0xD23C), ("BSET r0, 0", 0xD040), ("BCLR r0, 1", 0xD084),
    ("BINV r0, 2", 0xD0C8), ("SHLI r0, 3", 0xD10C), ("SHRI r0, 3", 0xD14C),
    ("ROLI r0, 1", 0xD184), ("RORI r0, 1", 0xD1C4),
]


@pytest.mark.parametrize("text,word", ENCODINGS)
def test_encoding(text, word):
    assert one(text) == word


@pytest.mark.parametrize("text,word", ENCODINGS)
def test_disasm_of_encoding(text, word):
    assert one(disassemble(word)) == word


def test_roundtrip_all_words():
    """disassemble() is total and exact over the whole 16-bit space."""
    canonical = 0
    for w in range(65536):
        t = disassemble(w)
        assert assemble(t, depth=256)["imem"] == [w], (hex(w), t)
        if not t.startswith(".word"):
            canonical += 1
    assert canonical > 30000


def test_reserved_disassemble_as_word():
    assert disassemble(0xE000) == ".word 0xE000"
    assert disassemble(0xF123) == ".word 0xF123"
    assert disassemble(0x0900) == ".word 0x0900"       # SYS 9
    assert disassemble(0x32BC) == ".word 0x32BC"       # ALU fn 15
    assert disassemble(0x9100) == ".word 0x9100"       # DELAYR f=1
    assert disassemble(0xA300) == ".word 0xA300"       # CRCR
    assert disassemble(0x0010) == ".word 0x0010"       # NOP with don't-care bits


def test_labels_equ_org_word():
    src = """
    ; a comment
    .equ TX, 3
    .equ BIT, 1 << 2 | 1
    start:  SET TX [2]   ; trailing comment
    loop:   DJNZ r1, loop
            JMP start
    .org 0x10
    tail:   .word 0x1234, -1, BIT
    a: b: NOP
    """
    r = assemble(src)
    assert r["imem"][0] == 0x6232
    assert r["imem"][1] == 0x5201
    assert r["imem"][2] == 0x4000
    assert r["imem"][3:16] == [0] * 13
    assert r["imem"][16:19] == [0x1234, 0xFFFF, 5]
    assert r["imem"][19] == 0
    assert r["labels"] == {"start": 0, "loop": 1, "tail": 16, "a": 19, "b": 19}


def test_forward_label_and_expression_target():
    r = assemble("JMP end+1\nNOP\nend: NOP\nNOP")
    assert r["imem"][0] == 0x4003


def test_cfg_directive():
    r = assemble("""
    .equ T, 8
    .cfg SHIFTCFG 0x2005 | (T << 4)
    .cfg CRC_POLY, 0x04C11DB7
    .cfg own 0b11
    .cfg CLKDIV_INT 25
    NOP
    """)
    assert r["cfg"] == {"SHIFTCFG": 0x2085, "CRC_POLY_LO": 0x1DB7, "CRC_POLY_HI": 0x04C1,
                        "OWN": 3, "CLKDIV_INT": 25}


def test_reg_alias_and_literals():
    r = assemble(".reg cnt, r3\nLDI cnt, 'A'\nLDI cnt, 0b101\nLDI r0, 0o17\nDJNZ cnt, 0")
    assert r["imem"] == [0x1600 | 65, 0x1605, 0x100F, 0x5600]


@pytest.mark.parametrize("src,msg", [
    ("NOP\nFOO r1", "line 2: unknown mnemonic"),
    ("LDI r1, 512", "line 1: LDI immediate 512 out of range"),
    ("ADDI r1, 256", "out of range"),
    ("LDI r1, 3 [2]", "does not take a [delay]"),
    ("SET 3 [16]", "delay 16 out of range"),
    ("JMP nowhere", "undefined symbol 'nowhere'"),
    ("a: NOP\na: NOP", "line 2: symbol 'a' redefined"),
    (".org 63\nNOP\nNOP", "line 3: address 64 beyond IMEM depth"),
    ("LDI r8, 1", "expected register"),
    ("SET 32", "pin 32 out of range"),
    ("WAIT 3", "WAIT expects"),
    ("WAIT 3, 1, FOO", "third WAIT operand"),
    ("MOV PINS, 5", "needs a register"),
    (".cfg FOO 1", "unknown .cfg register"),
    (".bogus 1", "unknown directive"),
    ("NOP\n.org 0\nHALT", "line 3: address 0 already used"),
    ("ADD r1, r2, r3", "expects 2 operand"),
    ("LDI r1, (3", "missing ')'"),
    ("Z: NOP", "reserved word"),
    ("ADC r1, 3", "expects two registers"),
])
def test_errors(src, msg):
    with pytest.raises(AsmError) as ei:
        assemble(src)
    assert msg in str(ei.value)


def test_listing():
    lst = listing("start: SET 1\nJMP start")
    assert lst.splitlines()[0].startswith("00: 6210")
    assert "JMP start" in lst.splitlines()[1]


def test_cli(tmp_path):
    src = tmp_path / "p.s"
    src.write_text(".cfg SHIFTCFG 5\nSET 1\nHALT\n")
    out = tmp_path / "p.json"
    py = sys.executable
    subprocess.check_call([py, os.path.join(ROOT, "asm", "pemu_asm.py"), str(src), "-o", str(out)])
    data = json.loads(out.read_text())
    assert data == {"imem": [0x6210, 0x0100], "cfg": {"SHIFTCFG": 5}}
    assert (tmp_path / "p.hex").read_text() == "6210\n0100\n"
    txt = subprocess.check_output([py, os.path.join(ROOT, "asm", "pemu_asm.py"), "--disasm",
                                   str(tmp_path / "p.hex")]).decode()
    assert "SET 1" in txt and "HALT" in txt
    bad = tmp_path / "bad.s"
    bad.write_text("NOP\nBAD\n")
    p = subprocess.run([py, os.path.join(ROOT, "asm", "pemu_asm.py"), str(bad)],
                       stderr=subprocess.PIPE)
    assert p.returncode == 1 and b"line 2" in p.stderr
