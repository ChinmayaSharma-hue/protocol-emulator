"""Minimal PEMU instruction encoder for RTL unit tests (docs/ARCHITECTURE.md §6).

This is deliberately tiny and independent of asm/pemu_asm.py so the RTL tests
do not depend on the assembler; firmware tests should use the real assembler.
"""

# ---- SYS
def NOP(d=0):            return 0x0000 | (d & 0xF)
def HALT(d=0):           return 0x0100 | (d & 0xF)
def RET(d=0):            return 0x0200 | (d & 0xF)
def PULL(block=True, d=0): return 0x0300 | (0x80 if block else 0) | (d & 0xF)
def PUSH(block=True, d=0): return 0x0400 | (0x80 if block else 0) | (d & 0xF)
def EVSET(n, d=0):       return 0x0500 | ((n & 7) << 4) | (d & 0xF)
def EVCLR(n, d=0):       return 0x0600 | ((n & 7) << 4) | (d & 0xF)
def EVWAIT(n, l=1, d=0): return 0x0700 | ((l & 1) << 7) | ((n & 7) << 4) | (d & 0xF)
def EVWAITC(n, d=0):     return 0x0800 | ((n & 7) << 4) | (d & 0xF)

# ---- immediates
def LDI(rd, imm):  return 0x1000 | (rd << 9) | (imm & 0x1FF)
def ADDI(rd, imm): return 0x2000 | (rd << 9) | (imm & 0x1FF)
def CMPI(rd, imm): return 0xC000 | (rd << 9) | (imm & 0x1FF)

# ---- ALU
ALU_FN = dict(MOV=0, ADD=1, SUB=2, AND=3, OR=4, XOR=5, NOT=6, SHL=7, SHR=8,
              CMP=9, TST=10, SWAPB=11, BREV=12, ADC=13, SBC=14)
def ALU(fn, rd, rs):
    if isinstance(fn, str):
        fn = ALU_FN[fn]
    return 0x3000 | (rd << 9) | (rs << 6) | (fn << 2)
def MOV(rd, rs): return ALU(0, rd, rs)

# ---- control flow
CC = dict(AL=0, Z=1, NZ=2, C=3, NC=4, TXNE=5, RXNF=6, OEMPTY=7, IEMPTY=8, S=9, E=10)
def JMP(tgt, cc=0):
    if isinstance(cc, str):
        cc = CC[cc]
    return 0x4000 | (cc << 8) | (tgt & 0xFF)
def DJNZ(rd, tgt): return 0x5000 | (rd << 9) | (tgt & 0xFF)
def CALL(tgt):     return 0x5100 | (tgt & 0xFF)

# ---- pins
def _pin(o, p, d): return 0x6000 | (o << 9) | ((p & 31) << 4) | (d & 0xF)
def CLR(p, d=0):  return _pin(0, p, d)
def SET(p, d=0):  return _pin(1, p, d)
def TGL(p, d=0):  return _pin(2, p, d)
def HIZ(p, d=0):  return _pin(3, p, d)
def DRV(p, d=0):  return _pin(4, p, d)
def OUTB(p, d=0): return _pin(5, p, d)
def INB(p, d=0):  return _pin(6, p, d)
def TSTB(p, d=0): return _pin(7, p, d)
def WAIT(p, level, edge=False, timeout=False, d=0):
    return (0x7000 | (int(edge) << 11) | ((level & 1) << 10) | ((p & 31) << 5)
            | (int(timeout) << 4) | (d & 0xF))

# ---- delay
def DELAY(n):   return 0x8000 | (n & 0xFFF)
def DELAYR(rd): return 0x9000 | (rd << 9)

# ---- CRC / codec
def CRCINIT():  return 0xA000
def CRCC():     return 0xA100
def STUFFRST(): return 0xA200

# ---- SPR moves
SPR = dict(PINS=0, PINDIR=1, OUTMASK=2, OSR=3, ISR=4, TXF=5, RXF=6, CRC_LO=7,
           CRC_HI=8, TIMESTAMP=9, EVENTS=10, PINBASE=11, FLAGS=12, COREID=13,
           COUNTS=14, LR=15, CHAIN=16)
def _spr(s): return SPR[s] if isinstance(s, str) else s
def MOVR(rd, spr): return 0xB000 | (rd << 8) | (_spr(spr) << 3)        # rd <- spr
def MOVW(spr, rs): return 0xB800 | (rs << 8) | (_spr(spr) << 3)        # spr <- rs

# ---- bit / shift immediate
BIT_FN = dict(BTST=0, BSET=1, BCLR=2, BINV=3, SHLI=4, SHRI=5, ROLI=6, RORI=7)
def BIT(fn, rd, b):
    if isinstance(fn, str):
        fn = BIT_FN[fn]
    return 0xD000 | (rd << 9) | (fn << 6) | ((b & 15) << 2)
