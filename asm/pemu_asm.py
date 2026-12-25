#!/usr/bin/env python3
"""PEMU assembler / disassembler (docs/ARCHITECTURE.md section 6).

Python 3.9+, stdlib only.

API
---
    assemble(text, depth=64) -> {"imem": [int, ...], "cfg": {name: int},
                                  "labels": {name: addr}, "srcmap": {addr: line}}
    disassemble(word) -> str           (always re-assembles to the same word)
    listing(text) -> str               (addr / word / source listing)

CLI
---
    pemu_asm.py prog.s [-o prog.json] [--depth 64] [--listing]
        writes prog.json ({"imem","cfg"}) and prog.hex (one 4-digit hex word per line)
    pemu_asm.py --disasm prog.hex|prog.json

Syntax summary
--------------
    ; comment                    label:   (case sensitive)
    .org  expr                   .equ NAME, expr      .reg NAME, rN
    .word expr[, expr...]        .cfg REG value       (REG: CTRL, CLKDIV_INT, CLKDIV_FRAC,
                                  PINBASE, SHIFTCFG, CRC_POLY_LO, CRC_POLY_HI, CRC_CFG, CODEC,
                                  PIN_OWNER0, PIN_OWNER1, DIFF_EN, EVENTS, plus pseudo regs
                                  CRC_POLY (32-bit, split into LO/HI) and OWN (mask of physical
                                  pins 0..14 the loading core should own))
    Delay suffix "[n]" (0..15) on SYS, PIN and WAIT instructions:  SET 3 [2]
    Expressions: + - * / % << >> & | ^ ~ ( ), literals 123 0x7B 0b1111011 0o173 'A'

Mnemonics (case insensitive) -- see README / spec for semantics:
    NOP HALT RET  PULL [NB]  PUSH [NB]  EVSET n  EVCLR n  EVWAIT n, l  EVWAITC n
    LDI rd, u9   ADDI rd, s9   SUBI rd, u   INC rd   DEC rd   CMPI rd, u9
    MOV ADD SUB AND OR XOR NOT SHL SHR CMP TST SWAPB BREV ADC SBC   rd, rs
        (NOT/SHL/SHR/SWAPB/BREV rd == rd, rd;  MOV rd, imm -> LDI;  ADD/SUB rd, imm -> ADDI;
         CMP rd, imm -> CMPI;  MOV rd, SPR / MOV SPR, rs -> MOVS)
    JMP [cc,] tgt  (cc: ALWAYS Z NZ C NC TXNE RXNF OCZ ICZ S E or 0..15)
    JZ JNZ JC JNC JTXNE JRXNF JOCZ JICZ JS JE tgt      DJNZ rd, tgt      CALL tgt
    CLR SET TGL HIZ DRV OUTB INB TSTB  p
    WAIT p, l|HIGH|LOW|RISE|FALL [, TO]     WAITE p, l [, TO]   (TO = timeout via r7)
    DELAY u12   DELAYR rd   CRCINIT  CRCC  STUFFRST
    BTST BSET BCLR BINV SHLI SHRI ROLI RORI  rd, n
    SPRs: PINS PINDIR OUTMASK OSR ISR TXF RXF CRC_LO CRC_HI TIMESTAMP EVENTS PINBASE
          FLAGS COREID COUNTS LR CHAIN, or SPRn (n = 0..31)
"""

import json
import os
import re
import sys

__all__ = ["assemble", "disassemble", "listing", "AsmError", "CFG_REGS", "SPRS", "CONDS"]

IMEM_DEPTH = 64


class AsmError(Exception):
    pass


# ---------------------------------------------------------------------------
# Tables
# ---------------------------------------------------------------------------
SYS_OPS = {"NOP": 0, "HALT": 1, "RET": 2, "PULL": 3, "PUSH": 4, "EVSET": 5,
           "EVCLR": 6, "EVWAIT": 7, "EVWAITC": 8}
ALU_FN = {"MOV": 0, "ADD": 1, "SUB": 2, "AND": 3, "OR": 4, "XOR": 5, "NOT": 6,
          "SHL": 7, "SHR": 8, "CMP": 9, "TST": 10, "SWAPB": 11, "BREV": 12,
          "ADC": 13, "SBC": 14}
ALU_NAMES = {v: k for k, v in ALU_FN.items()}
ALU_UNARY = {"NOT", "SHL", "SHR", "SWAPB", "BREV"}
CONDS = {"ALWAYS": 0, "AL": 0, "Z": 1, "NZ": 2, "C": 3, "NC": 4, "TXNE": 5,
         "RXNF": 6, "OCZ": 7, "ICZ": 8, "S": 9, "E": 10}
COND_NAMES = ["", "Z", "NZ", "C", "NC", "TXNE", "RXNF", "OCZ", "ICZ", "S", "E"]
JCC_ALIASES = {"J" + n: v for n, v in CONDS.items() if n not in ("ALWAYS", "AL")}
PIN_OPS = {"CLR": 0, "SET": 1, "TGL": 2, "HIZ": 3, "DRV": 4, "OUTB": 5, "INB": 6, "TSTB": 7}
PIN_NAMES = {v: k for k, v in PIN_OPS.items()}
BIT_OPS = {"BTST": 0, "BSET": 1, "BCLR": 2, "BINV": 3, "SHLI": 4, "SHRI": 5,
           "ROLI": 6, "RORI": 7}
BIT_NAMES = {v: k for k, v in BIT_OPS.items()}
CRC_OPS = {"CRCINIT": 0, "CRCC": 1, "STUFFRST": 2}
CRC_NAMES = {v: k for k, v in CRC_OPS.items()}
SPRS = {"PINS": 0, "PINDIR": 1, "OUTMASK": 2, "OSR": 3, "ISR": 4, "TXF": 5, "RXF": 6,
        "CRC_LO": 7, "CRC_HI": 8, "TIMESTAMP": 9, "EVENTS": 10, "PINBASE": 11,
        "FLAGS": 12, "COREID": 13, "COUNTS": 14, "LR": 15, "CHAIN": 16}
SPR_NAMES = {v: k for k, v in SPRS.items()}

# .cfg register names -> ("core", offset) or ("global", address) or ("pseudo", name)
CFG_REGS = {
    "CTRL": ("core", 0x0), "CLKDIV_INT": ("core", 0x2), "CLKDIV_FRAC": ("core", 0x3),
    "PINBASE": ("core", 0x4), "SHIFTCFG": ("core", 0x5), "CRC_POLY_LO": ("core", 0x6),
    "CRC_POLY_HI": ("core", 0x7), "CRC_CFG": ("core", 0x8), "CODEC": ("core", 0x9),
    "DBG_SEL": ("core", 0xA),
    "PIN_OWNER0": ("global", 0x40), "PIN_OWNER1": ("global", 0x41),
    "DIFF_EN": ("global", 0x42), "EVENTS": ("global", 0x43),
    "CRC_POLY": ("pseudo", None), "OWN": ("pseudo", None),
}

DELAY_OK = ("sys", "pin", "wait")
RESERVED_WORDS = (set(SPRS) | set(CONDS) | {"R%d" % i for i in range(8)} |
                  {"TO", "TIMEOUT", "NB", "BLOCK", "RISE", "FALL", "HIGH", "LOW"})


# ---------------------------------------------------------------------------
# Expression evaluation
# ---------------------------------------------------------------------------
_TOK = re.compile(r"\s*(?:(0[xX][0-9a-fA-F_]+|0[bB][01_]+|0[oO][0-7_]+|\d[\d_]*)"
                  r"|('(?:\\.|[^'])')|([A-Za-z_.$][\w.$]*)|(<<|>>|[-+*/%&|^~()]))")


class _Undefined(Exception):
    pass


def _tokenize(s):
    pos, out = 0, []
    s = s.rstrip()
    while pos < len(s):
        m = _TOK.match(s, pos)
        if not m or m.end() == pos:
            raise AsmError("bad character in expression %r" % s[pos:])
        pos = m.end()
        num, ch, ident, op = m.groups()
        if num is not None:
            out.append(("n", int(num.replace("_", ""), 0)))
        elif ch is not None:
            body = ch[1:-1]
            if body.startswith("\\"):
                body = {"n": "\n", "r": "\r", "t": "\t", "0": "\0", "\\": "\\", "'": "'"}.get(
                    body[1], body[1])
            out.append(("n", ord(body)))
        elif ident is not None:
            out.append(("i", ident))
        else:
            out.append(("o", op))
    return out


_BIN_PREC = [("|",), ("^",), ("&",), ("<<", ">>"), ("+", "-"), ("*", "/", "%")]


def eval_expr(text, symbols):
    toks = _tokenize(text)
    if not toks:
        raise AsmError("missing expression")
    pos = [0]

    def peek():
        return toks[pos[0]] if pos[0] < len(toks) else (None, None)

    def take():
        t = peek()
        pos[0] += 1
        return t

    def primary():
        kind, val = take()
        if kind == "n":
            return val
        if kind == "i":
            if val in symbols:
                return symbols[val]
            raise _Undefined(val)
        if kind == "o" and val == "(":
            v = binary(0)
            k2, v2 = take()
            if v2 != ")":
                raise AsmError("missing ')' in expression %r" % text)
            return v
        if kind == "o" and val in ("-", "+", "~"):
            v = primary()
            return -v if val == "-" else (~v if val == "~" else v)
        raise AsmError("bad expression %r" % text)

    def binary(level):
        if level == len(_BIN_PREC):
            return primary()
        v = binary(level + 1)
        while True:
            kind, op = peek()
            if kind != "o" or op not in _BIN_PREC[level]:
                return v
            take()
            rhs = binary(level + 1)
            if op == "|": v |= rhs
            elif op == "^": v ^= rhs
            elif op == "&": v &= rhs
            elif op == "<<": v <<= rhs
            elif op == ">>": v >>= rhs
            elif op == "+": v += rhs
            elif op == "-": v -= rhs
            elif op == "*": v *= rhs
            elif op in ("/", "%"):
                if rhs == 0:
                    raise AsmError("division by zero in %r" % text)
                v = v // rhs if op == "/" else v % rhs

    v = binary(0)
    if pos[0] != len(toks):
        raise AsmError("unexpected %r in expression %r" % (toks[pos[0]][1], text))
    return v


# ---------------------------------------------------------------------------
# Line parsing
# ---------------------------------------------------------------------------
_LABEL = re.compile(r"^\s*([A-Za-z_.$][\w.$]*)\s*:(?!:)")
_DELAY = re.compile(r"\[([^\[\]]*)\]\s*$")


def _split_operands(s):
    s = s.strip()
    if not s:
        return []
    out, depth, cur, quote = [], 0, "", False
    for ch in s:
        if ch == "'":
            quote = not quote
        if not quote:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
            elif ch == "," and depth == 0:
                out.append(cur.strip())
                cur = ""
                continue
        cur += ch
    out.append(cur.strip())
    if any(o == "" for o in out):
        raise AsmError("empty operand")
    return out


class _Item(object):
    __slots__ = ("line", "addr", "mn", "ops", "delay", "src")

    def __init__(self, line, addr, mn, ops, delay, src):
        self.line, self.addr, self.mn, self.ops, self.delay, self.src = \
            line, addr, mn, ops, delay, src


class _Ctx(object):
    def __init__(self, symbols, regalias, depth):
        self.sym = symbols
        self.regalias = regalias
        self.depth = depth

    # --- operand helpers -------------------------------------------------
    def is_reg(self, op):
        u = op.strip()
        return bool(re.match(r"^[rR][0-7]$", u)) or u in self.regalias

    def reg(self, op):
        u = op.strip()
        if re.match(r"^[rR][0-7]$", u):
            return int(u[1])
        if u in self.regalias:
            return self.regalias[u]
        raise AsmError("expected register r0..r7, got %r" % op)

    @staticmethod
    def spr(op):
        u = op.strip().upper()
        if u in SPRS:
            return SPRS[u]
        m = re.match(r"^SPR(\d+)$", u)
        if m and int(m.group(1)) < 32:
            return int(m.group(1))
        return None

    def val(self, op, lo, hi, what="value"):
        try:
            v = eval_expr(op, self.sym)
        except _Undefined as e:
            raise AsmError("undefined symbol %r" % str(e))
        if not lo <= v <= hi:
            raise AsmError("%s %d out of range %d..%d" % (what, v, lo, hi))
        return v

    def target(self, op):
        return self.val(op, 0, 255, "jump target")


def _need(ops, n, mn):
    if len(ops) != n:
        raise AsmError("%s expects %d operand(s), got %d" % (mn, n, len(ops)))


def _encode(mn, ops, ctx):
    """Return (word, kind) where kind in sys/pin/wait/other (for delay legality)."""
    # ---- SYS ------------------------------------------------------------
    if mn in ("PULLNB", "PUSHNB"):
        mn, ops = mn[:4], ops + ["NB"]
    if mn in SYS_OPS:
        sub = SYS_OPS[mn]
        low = 0
        if mn in ("NOP", "HALT", "RET"):
            _need(ops, 0, mn)
        elif mn in ("PULL", "PUSH"):
            if len(ops) == 0 or (len(ops) == 1 and ops[0].upper() == "BLOCK"):
                low = 0x80
            elif len(ops) == 1 and ops[0].upper() == "NB":
                low = 0
            else:
                raise AsmError("%s takes no operand, NB or BLOCK" % mn)
        elif mn in ("EVSET", "EVCLR", "EVWAITC"):
            _need(ops, 1, mn)
            low = ctx.val(ops[0], 0, 7, "event number") << 4
        elif mn == "EVWAIT":
            _need(ops, 2, mn)
            low = (ctx.val(ops[0], 0, 7, "event number") << 4) | \
                  (ctx.val(ops[1], 0, 1, "event level") << 7)
        return (sub << 8) | low, "sys"
    # ---- immediates ---------------------------------------------------------
    if mn == "LDI":
        _need(ops, 2, mn)
        return 0x1000 | (ctx.reg(ops[0]) << 9) | ctx.val(ops[1], 0, 511, "LDI immediate"), "other"
    if mn in ("ADDI", "SUBI", "INC", "DEC"):
        if mn in ("INC", "DEC"):
            _need(ops, 1, mn)
            imm = 1 if mn == "INC" else -1
        else:
            _need(ops, 2, mn)
            if mn == "ADDI":
                imm = ctx.val(ops[1], -256, 255, "ADDI immediate")
            else:
                imm = -ctx.val(ops[1], -255, 256, "SUBI immediate")
        return 0x2000 | (ctx.reg(ops[0]) << 9) | (imm & 0x1FF), "other"
    if mn == "CMPI":
        _need(ops, 2, mn)
        return 0xC000 | (ctx.reg(ops[0]) << 9) | ctx.val(ops[1], 0, 511, "CMPI immediate"), "other"
    # ---- MOV / MOVS --------------------------------------------------------
    if mn in ("MOV", "MOVS"):
        _need(ops, 2, mn)
        s0, s1 = ctx.spr(ops[0]), ctx.spr(ops[1])
        if s1 is not None and ctx.is_reg(ops[0]):
            return 0xB000 | (ctx.reg(ops[0]) << 8) | (s1 << 3), "other"
        if s0 is not None and ctx.is_reg(ops[1]):
            return 0xB800 | (ctx.reg(ops[1]) << 8) | (s0 << 3), "other"
        if mn == "MOVS":
            raise AsmError("MOVS needs one register and one SPR operand")
        if s0 is not None or s1 is not None:
            raise AsmError("MOV with an SPR needs a register as the other operand")
        if not ctx.is_reg(ops[1]):
            return _encode("LDI", ops, ctx)
    # ---- ALU ---------------------------------------------------------------
    if mn in ALU_FN:
        if mn in ALU_UNARY and len(ops) == 1:
            ops = [ops[0], ops[0]]
        _need(ops, 2, mn)
        if not ctx.is_reg(ops[1]):
            if mn == "ADD":
                return _encode("ADDI", ops, ctx)
            if mn == "SUB":
                return _encode("SUBI", ops, ctx)
            if mn == "CMP":
                return _encode("CMPI", ops, ctx)
            raise AsmError("%s expects two registers" % mn)
        return 0x3000 | (ctx.reg(ops[0]) << 9) | (ctx.reg(ops[1]) << 6) | (ALU_FN[mn] << 2), "other"
    # ---- jumps -------------------------------------------------------------
    if mn in JCC_ALIASES:
        _need(ops, 1, mn)
        return 0x4000 | (JCC_ALIASES[mn] << 8) | ctx.target(ops[0]), "other"
    if mn == "JMP":
        if len(ops) == 1:
            return 0x4000 | ctx.target(ops[0]), "other"
        _need(ops, 2, mn)
        c = ops[0].strip().upper()
        cc = CONDS[c] if c in CONDS else ctx.val(ops[0], 0, 15, "condition")
        return 0x4000 | (cc << 8) | ctx.target(ops[1]), "other"
    if mn == "DJNZ":
        _need(ops, 2, mn)
        return 0x5000 | (ctx.reg(ops[0]) << 9) | ctx.target(ops[1]), "other"
    if mn == "CALL":
        _need(ops, 1, mn)
        return 0x5100 | ctx.target(ops[0]), "other"
    # ---- pins --------------------------------------------------------------
    if mn in PIN_OPS:
        _need(ops, 1, mn)
        return 0x6000 | (PIN_OPS[mn] << 9) | (ctx.val(ops[0], 0, 31, "pin") << 4), "pin"
    if mn in ("WAIT", "WAITE"):
        if len(ops) not in (2, 3):
            raise AsmError("%s expects pin, level[, TO]" % mn)
        p = ctx.val(ops[0], 0, 31, "pin")
        lv = ops[1].strip().upper()
        e = 1 if mn == "WAITE" else 0
        if lv in ("RISE", "FALL"):
            if mn == "WAITE":
                raise AsmError("use WAIT p, RISE/FALL or WAITE p, 1/0")
            e, l = 1, 1 if lv == "RISE" else 0
        elif lv in ("HIGH", "LOW"):
            l = 1 if lv == "HIGH" else 0
        else:
            l = ctx.val(ops[1], 0, 1, "level")
        t = 0
        if len(ops) == 3:
            if ops[2].strip().upper() not in ("TO", "TIMEOUT"):
                raise AsmError("third WAIT operand must be TO (timeout via r7)")
            t = 1
        return 0x7000 | (e << 11) | (l << 10) | (p << 5) | (t << 4), "wait"
    # ---- delays ------------------------------------------------------------
    if mn == "DELAY":
        _need(ops, 1, mn)
        return 0x8000 | ctx.val(ops[0], 0, 4095, "DELAY count"), "other"
    if mn == "DELAYR":
        _need(ops, 1, mn)
        return 0x9000 | (ctx.reg(ops[0]) << 9), "other"
    if mn in CRC_OPS:
        _need(ops, 0, mn)
        return 0xA000 | (CRC_OPS[mn] << 8), "other"
    if mn in BIT_OPS:
        _need(ops, 2, mn)
        return 0xD000 | (ctx.reg(ops[0]) << 9) | (BIT_OPS[mn] << 6) | \
            (ctx.val(ops[1], 0, 15, "bit/shift amount") << 2), "other"
    raise AsmError("unknown mnemonic %r" % mn)


# ---------------------------------------------------------------------------
# Assembler
# ---------------------------------------------------------------------------
def _parse_directive_ops(rest):
    rest = rest.strip()
    if "," in rest:
        return _split_operands(rest)
    parts = rest.split(None, 1)
    return parts


def assemble(text, depth=IMEM_DEPTH):
    """Assemble source text. Returns dict with imem, cfg, labels, srcmap."""
    symbols = {}
    regalias = {}
    labels = {}
    items = []
    cfg_items = []
    addr = 0
    lines = text.splitlines()

    def err(n, msg):
        raise AsmError("line %d: %s" % (n, msg))

    def define(n, name, value):
        if name.upper() in RESERVED_WORDS or name.upper() in _ALL_MNEMONICS:
            err(n, "symbol %r is a reserved word" % name)
        if name in symbols or name in regalias:
            err(n, "symbol %r redefined" % name)
        symbols[name] = value

    # ---- pass 1 -----------------------------------------------------------
    for n, raw in enumerate(lines, 1):
        line = raw.split(";", 1)[0].rstrip()
        while True:
            m = _LABEL.match(line)
            if not m:
                break
            define(n, m.group(1), addr)
            labels[m.group(1)] = addr
            line = line[m.end():]
        line = line.strip()
        if not line:
            continue
        parts = line.split(None, 1)
        mn = parts[0].upper()
        rest = parts[1] if len(parts) > 1 else ""
        try:
            if mn.startswith("."):
                ops = _parse_directive_ops(rest)
                if mn == ".ORG":
                    if len(ops) != 1:
                        raise AsmError(".org expects one address")
                    addr = _Ctx(symbols, regalias, depth).val(ops[0], 0, depth - 1, ".org address")
                elif mn in (".EQU", ".SET", ".DEFINE"):
                    if len(ops) != 2:
                        raise AsmError(".equ expects NAME, value")
                    try:
                        v = eval_expr(ops[1], symbols)
                    except _Undefined as e:
                        raise AsmError(".equ uses undefined symbol %r (define it first)" % str(e))
                    define(n, ops[0], v)
                elif mn == ".REG":
                    if len(ops) != 2 or not re.match(r"^[rR][0-7]$", ops[1].strip()):
                        raise AsmError(".reg expects NAME, rN")
                    if ops[0].upper() in RESERVED_WORDS or ops[0] in symbols:
                        raise AsmError("bad or duplicate register alias %r" % ops[0])
                    regalias[ops[0]] = int(ops[1].strip()[1])
                elif mn == ".WORD":
                    ops = _split_operands(rest)
                    if not ops:
                        raise AsmError(".word expects at least one value")
                    for o in ops:
                        items.append(_Item(n, addr, ".WORD", [o], None, raw))
                        addr += 1
                elif mn == ".CFG":
                    if len(ops) != 2:
                        raise AsmError(".cfg expects REG value")
                    reg = ops[0].strip().upper()
                    if reg not in CFG_REGS:
                        raise AsmError("unknown .cfg register %r (known: %s)" %
                                       (ops[0], ", ".join(sorted(CFG_REGS))))
                    cfg_items.append((n, reg, ops[1]))
                else:
                    raise AsmError("unknown directive %s" % parts[0])
                continue
            dm = _DELAY.search(rest)
            delay = None
            if dm:
                delay = dm.group(1)
                rest = rest[:dm.start()]
            ops = _split_operands(rest)
            items.append(_Item(n, addr, mn, ops, delay, raw))
            addr += 1
        except AsmError as e:
            err(n, str(e))

    # ---- pass 2 -----------------------------------------------------------
    ctx = _Ctx(symbols, regalias, depth)
    mem = {}
    srcmap = {}
    for it in items:
        try:
            if it.addr >= depth:
                raise AsmError("address %d beyond IMEM depth %d" % (it.addr, depth))
            if it.addr in mem:
                raise AsmError("address %d already used (line %d)" % (it.addr, srcmap[it.addr]))
            if it.mn == ".WORD":
                w = ctx.val(it.ops[0], -32768, 65535, ".word value") & 0xFFFF
            else:
                w, kind = _encode(it.mn, it.ops, ctx)
                if it.delay is not None:
                    if kind not in DELAY_OK:
                        raise AsmError("%s does not take a [delay] suffix" % it.mn)
                    w |= ctx.val(it.delay, 0, 15, "delay")
            mem[it.addr] = w
            srcmap[it.addr] = it.line
        except AsmError as e:
            err(it.line, str(e))

    cfg = {}
    for n, reg, vtxt in cfg_items:
        try:
            kind = CFG_REGS[reg][0]
            if reg == "CRC_POLY":
                v = ctx.val(vtxt, 0, 0xFFFFFFFF, "CRC_POLY")
                cfg["CRC_POLY_LO"] = v & 0xFFFF
                cfg["CRC_POLY_HI"] = v >> 16
            elif reg == "OWN":
                cfg["OWN"] = ctx.val(vtxt, 0, 0x7FFF, "OWN pin mask")
            else:
                cfg[reg] = ctx.val(vtxt, 0, 0xFFFF, ".cfg value")
        except AsmError as e:
            err(n, str(e))

    size = (max(mem) + 1) if mem else 0
    imem = [mem.get(a, 0) for a in range(size)]
    return {"imem": imem, "cfg": cfg, "labels": labels, "srcmap": srcmap}


_ALL_MNEMONICS = (set(SYS_OPS) | set(ALU_FN) | set(JCC_ALIASES) | set(PIN_OPS) |
                  set(BIT_OPS) | set(CRC_OPS) |
                  {"LDI", "ADDI", "SUBI", "INC", "DEC", "CMPI", "MOVS", "JMP", "DJNZ",
                   "CALL", "WAIT", "WAITE", "DELAY", "DELAYR", "PULLNB", "PUSHNB"})


# ---------------------------------------------------------------------------
# Disassembler
# ---------------------------------------------------------------------------
def _dly(text, d):
    return "%s [%d]" % (text, d) if d else text


def _decode(w):
    op = w >> 12
    if op == 0x0:
        sub, d, b7, n = (w >> 8) & 15, w & 15, (w >> 7) & 1, (w >> 4) & 7
        mid = (w >> 4) & 15
        if sub in (0, 1, 2):
            if mid:
                return None
            return _dly(["NOP", "HALT", "RET"][sub], d)
        if sub in (3, 4):
            if n:
                return None
            name = "PULL" if sub == 3 else "PUSH"
            return _dly(name if b7 else name + " NB", d)
        if sub in (5, 6, 8):
            if b7:
                return None
            return _dly("%s %d" % ({5: "EVSET", 6: "EVCLR", 8: "EVWAITC"}[sub], n), d)
        if sub == 7:
            return _dly("EVWAIT %d, %d" % (n, b7), d)
        return None
    rd = (w >> 9) & 7
    if op == 0x1:
        return "LDI r%d, %d" % (rd, w & 0x1FF)
    if op == 0x2:
        imm = w & 0x1FF
        if imm & 0x100:
            imm -= 0x200
        return "ADDI r%d, %d" % (rd, imm)
    if op == 0x3:
        fn = (w >> 2) & 15
        if fn == 15 or (w & 3):
            return None
        return "%s r%d, r%d" % (ALU_NAMES[fn], rd, (w >> 6) & 7)
    if op == 0x4:
        cc, t = (w >> 8) & 15, w & 0xFF
        if cc == 0:
            return "JMP %d" % t
        if cc <= 10:
            return "JMP %s, %d" % (COND_NAMES[cc], t)
        return "JMP %d, %d" % (cc, t)
    if op == 0x5:
        if w & 0x100:
            if rd:
                return None
            return "CALL %d" % (w & 0xFF)
        return "DJNZ r%d, %d" % (rd, w & 0xFF)
    if op == 0x6:
        return _dly("%s %d" % (PIN_NAMES[(w >> 9) & 7], (w >> 4) & 31), w & 15)
    if op == 0x7:
        e, l, p, t = (w >> 11) & 1, (w >> 10) & 1, (w >> 5) & 31, (w >> 4) & 1
        lv = ("RISE" if l else "FALL") if e else str(l)
        return _dly("WAIT %d, %s%s" % (p, lv, ", TO" if t else ""), w & 15)
    if op == 0x8:
        return "DELAY %d" % (w & 0xFFF)
    if op == 0x9:
        if w & 0x1FF:
            return None
        return "DELAYR r%d" % rd
    if op == 0xA:
        s = (w >> 8) & 15
        if s > 2 or (w & 0xFF):
            return None
        return CRC_NAMES[s]
    if op == 0xB:
        if w & 7:
            return None
        r, spr = (w >> 8) & 7, (w >> 3) & 31
        sname = SPR_NAMES.get(spr, "SPR%d" % spr)
        if w & 0x800:
            return "MOV %s, r%d" % (sname, r)
        return "MOV r%d, %s" % (r, sname)
    if op == 0xC:
        return "CMPI r%d, %d" % (rd, w & 0x1FF)
    if op == 0xD:
        if w & 3:
            return None
        return "%s r%d, %d" % (BIT_NAMES[(w >> 6) & 7], rd, (w >> 2) & 15)
    return None


def disassemble(word):
    """Disassemble one 16-bit word. Non-canonical/reserved words become '.word 0xNNNN'."""
    word &= 0xFFFF
    text = _decode(word)
    if text is not None:
        try:
            if assemble(text, depth=256)["imem"] == [word]:
                return text
        except AsmError:
            pass
    return ".word 0x%04X" % word


def listing(text, depth=IMEM_DEPTH):
    res = assemble(text, depth)
    src = text.splitlines()
    out = []
    for a, w in enumerate(res["imem"]):
        ln = res["srcmap"].get(a)
        out.append("%02X: %04X   %s" % (a, w, src[ln - 1].strip() if ln else ""))
    return "\n".join(out)


def to_hex(imem):
    return "".join("%04X\n" % w for w in imem)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="PEMU assembler")
    ap.add_argument("src", help="assembly source (or .hex/.json with --disasm)")
    ap.add_argument("-o", "--output", help="output JSON (a .hex is written next to it)")
    ap.add_argument("--depth", type=int, default=IMEM_DEPTH)
    ap.add_argument("--listing", action="store_true", help="print a listing")
    ap.add_argument("--disasm", action="store_true", help="disassemble a .hex or .json")
    a = ap.parse_args(argv)
    with open(a.src) as f:
        text = f.read()
    if a.disasm:
        if a.src.endswith(".json"):
            words = json.loads(text)["imem"]
        else:
            words = [int(x, 16) for x in text.split()]
        for i, w in enumerate(words):
            print("%02X: %04X   %s" % (i, w, disassemble(w)))
        return 0
    try:
        res = assemble(text, a.depth)
    except AsmError as e:
        sys.stderr.write("%s: %s\n" % (a.src, e))
        return 1
    if a.listing:
        print(listing(text, a.depth))
    out = {"imem": res["imem"], "cfg": res["cfg"]}
    if a.output:
        with open(a.output, "w") as f:
            json.dump(out, f, indent=1)
        with open(os.path.splitext(a.output)[0] + ".hex", "w") as f:
            f.write(to_hex(res["imem"]))
    elif not a.listing:
        print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
