#!/usr/bin/env python3
"""PEMU cycle-accurate golden model (docs/ARCHITECTURE.md is the contract).

Python 3.9+, stdlib only.

Timing convention (one call of Chip.step == one rising edge of clk):
  * ``step(ui_in, uio_in)`` presents the input pads *before* the edge, computes the
    edge from pre-edge state only (like synchronous RTL), and returns the output pads
    *after* the edge: ``(uo_out, uio_out, uio_oe)``. Outputs depend on registers only.
  * Every readable pin goes through a 2-FF synchronizer: a value presented at step k
    is seen by core logic / the SPI slave during step k+2.
  * A pin written by a core tick during step k is visible in the outputs of step k.

See model/README.md for usage and docs/ARCHITECTURE.md "Change log" for every
ambiguity resolved by this model.
"""

import os
import sys

NUM_CORES = 4
IMEM_DEPTH = 64
PC_MASK = IMEM_DEPTH - 1
FIFO_DEPTH = 4
ID_VALUE = 0x5E10
CAPS_VALUE = NUM_CORES | ((IMEM_DEPTH // 4) << 4)
NUM_OUT_PINS = 15               # physical pins 0..14 are output capable
OUT_PIN_MASK = (1 << NUM_OUT_PINS) - 1

# per-core register offsets
R_CTRL, R_STATUS, R_CLKDIV_INT, R_CLKDIV_FRAC, R_PINBASE, R_SHIFTCFG = 0, 1, 2, 3, 4, 5
R_CRC_POLY_LO, R_CRC_POLY_HI, R_CRC_CFG, R_CODEC, R_DBG_SEL, R_DBG_DATA = 6, 7, 8, 9, 0xA, 0xB
R_TXF_DROPS = 0xC
# globals
R_PIN_OWNER0, R_PIN_OWNER1, R_DIFF_EN, R_EVENTS, R_GCTRL, R_ID, R_TIMESTAMP, R_CAPS = \
    0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47

CORE_REG_NAMES = {"CTRL": 0, "STATUS": 1, "CLKDIV_INT": 2, "CLKDIV_FRAC": 3, "PINBASE": 4,
                  "SHIFTCFG": 5, "CRC_POLY_LO": 6, "CRC_POLY_HI": 7, "CRC_CFG": 8,
                  "CODEC": 9, "DBG_SEL": 0xA, "DBG_DATA": 0xB, "TXF_DROPS": 0xC}
GLOBAL_REG_NAMES = {"PIN_OWNER0": 0x40, "PIN_OWNER1": 0x41, "DIFF_EN": 0x42, "EVENTS": 0x43,
                    "GCTRL": 0x44, "ID": 0x45, "TIMESTAMP": 0x46, "CAPS": 0x47}

# SPR numbers
SPR_PINS, SPR_PINDIR, SPR_OUTMASK, SPR_OSR, SPR_ISR, SPR_TXF, SPR_RXF = 0, 1, 2, 3, 4, 5, 6
SPR_CRC_LO, SPR_CRC_HI, SPR_TIMESTAMP, SPR_EVENTS, SPR_PINBASE, SPR_FLAGS = 7, 8, 9, 10, 11, 12
SPR_COREID, SPR_COUNTS, SPR_LR, SPR_CHAIN = 13, 14, 15, 16

# SHIFTCFG / CODEC / CRC_CFG bits
SC_OUT_LSB, SC_IN_LSB, SC_AUTOPULL, SC_AUTOPUSH = 1, 2, 4, 8
SC_OPEN_DRAIN, SC_CRC_AUTO = 1 << 12, 1 << 13
CD_NRZI_TX, CD_NRZI_RX, CD_STUFF_TX, CD_STUFF_RX, CD_STUFF_MODE = 1, 2, 4, 8, 16


# ---------------------------------------------------------------------------
# Config field builders (handy for firmware / tests)
# ---------------------------------------------------------------------------
def shiftcfg(out_lsb=False, in_lsb=False, autopull=False, autopush=False,
             pull_thresh=16, push_thresh=16, open_drain=False, crc_auto=False):
    return ((SC_OUT_LSB if out_lsb else 0) | (SC_IN_LSB if in_lsb else 0) |
            (SC_AUTOPULL if autopull else 0) | (SC_AUTOPUSH if autopush else 0) |
            ((pull_thresh & 15) << 4) | ((push_thresh & 15) << 8) |
            (SC_OPEN_DRAIN if open_drain else 0) | (SC_CRC_AUTO if crc_auto else 0))


def crc_cfg(width, reflect=False, init_ones=False):
    assert 1 <= width <= 32
    return (width - 1) | (32 if reflect else 0) | (64 if init_ones else 0)


def codec(nrzi_tx=False, nrzi_rx=False, stuff_tx=False, stuff_rx=False,
          stuff_identical=False, run=6):
    assert 1 <= run <= 8
    return ((CD_NRZI_TX if nrzi_tx else 0) | (CD_NRZI_RX if nrzi_rx else 0) |
            (CD_STUFF_TX if stuff_tx else 0) | (CD_STUFF_RX if stuff_rx else 0) |
            (CD_STUFF_MODE if stuff_identical else 0) | ((run - 1) << 5))


def reflect_bits(v, width):
    r = 0
    for i in range(width):
        if (v >> i) & 1:
            r |= 1 << (width - 1 - i)
    return r


def crc_feed(crc, bit, poly, width, reflect):
    """One step of the bitwise CRC engine exactly as spec 6.1 (result masked to width)."""
    mask = (1 << width) - 1
    if reflect:
        fb = (crc ^ bit) & 1
        crc >>= 1
    else:
        fb = ((crc >> (width - 1)) ^ bit) & 1
        crc <<= 1
    if fb:
        crc ^= poly
    return crc & mask


def _rotr32(v, n):
    n &= 31
    v &= 0xFFFFFFFF
    return ((v >> n) | (v << (32 - n))) & 0xFFFFFFFF


def _rotl32(v, n):
    return _rotr32(v, (32 - n) & 31)


def _brev16(v):
    return reflect_bits(v, 16)


# ---------------------------------------------------------------------------
# Core
# ---------------------------------------------------------------------------
class Core(object):
    def __init__(self, chip, idx):
        self.chip = chip
        self.idx = idx
        self.imem = [0] * IMEM_DEPTH
        self.reset_config()
        self.reset_state()

    # --- reset ---------------------------------------------------------------
    def reset_config(self):
        self.start_pc = 0
        self.clkdiv_int = 0
        self.clkdiv_frac = 0
        self.pinbase = 0
        self.shiftcfg = 0
        self.crc_poly = 0
        self.crc_cfg = 0
        self.codec = 0
        self.dbg_sel = 0

    def reset_state(self):
        """Hardware/soft reset of architectural core state (config regs untouched)."""
        self.en = 0
        self.pc = self.start_pc & PC_MASK
        self.r = [0] * 8
        self.z = self.c = self.s = self.e = 0
        self.lr = 0
        self.osr = 0
        self.ocount = 0
        self.isr = 0
        self.icount = 0
        self.txf = []
        self.rxf = []
        self.crc = 0
        self.run = 0
        self.last = 1
        self.nrzi_tx = 1
        self.nrzi_rx = 1
        self.dly = 0
        self.waiting = 0
        self.prev = 0
        self.out = 0
        self.oe = 0
        self.outmask = 0xFFFF
        self.div_cnt = 0
        self.div_acc = 0
        self.tx_drops = 0       # TXF_DROPS (per-core reg 0xC), 8-bit saturating

    def restart(self):
        """CTRL.RESTART (v1.1): PC<-START_PC; clear flags, OSR/ISR and counts, delay, WAIT
        state, divider; run counter <- 0 and NRZI levels <- 1 (as STUFFRST). GPRs, LR, CRC,
        FIFOs, pin shadows and OUTMASK are kept."""
        self.pc = self.start_pc & PC_MASK
        self.z = self.c = self.s = self.e = 0
        self.osr = 0
        self.isr = 0
        self.ocount = 0
        self.icount = 0
        self.run = 0
        self.nrzi_tx = 1
        self.nrzi_rx = 1
        self.dly = 0
        self.waiting = 0
        self.prev = 0
        self.div_cnt = 0
        self.div_acc = 0

    # --- derived config --------------------------------------------------------
    @property
    def pull_thresh(self):
        return ((self.shiftcfg >> 4) & 15) or 16

    @property
    def push_thresh(self):
        return ((self.shiftcfg >> 8) & 15) or 16

    @property
    def crc_width(self):
        return (self.crc_cfg & 31) + 1

    @property
    def flags(self):
        return self.z | (self.c << 1) | (self.s << 2) | (self.e << 3)

    @property
    def status(self):
        return (self.pc | (self.z << 8) | (self.c << 9) | (self.s << 10) | (self.e << 11) |
                ((0 if self.en else 1) << 12) | (self.waiting << 13))

    def dbg(self, sel):
        """Value DBG_DATA returns for DBG_SEL = sel."""
        if sel < 8:
            return self.r[sel]
        return {8: self.osr, 9: self.isr, 10: self.crc & 0xFFFF, 11: (self.crc >> 16) & 0xFFFF,
                12: self.lr, 13: (self.ocount << 8) | self.icount,
                14: len(self.txf) | (len(self.rxf) << 4)}.get(sel, 0)

    # --- divider ---------------------------------------------------------------
    def div_tick(self):
        if self.div_cnt == 0:
            acc = self.div_acc + self.clkdiv_frac
            self.div_acc = acc & 0xFF
            self.div_cnt = (self.clkdiv_int or 1) - 1 + (acc >> 8)
            return True
        self.div_cnt -= 1
        return False

    # --- helpers -----------------------------------------------------------------
    def _load_osr(self, v):
        t = self.pull_thresh
        self.osr = v if (self.shiftcfg & SC_OUT_LSB) else ((v << (16 - t)) & 0xFFFF)
        self.ocount = t

    def _crc_feed(self, bit):
        self.crc = crc_feed(self.crc, bit, self.crc_poly, self.crc_width, bool(self.crc_cfg & 32))

    def _run_update(self, bit):
        if self.codec & CD_STUFF_MODE:
            if self.run and bit == self.last:
                self.run = (self.run + 1) & 15     # v1.3: 4-bit counter wraps (as RTL)
            else:
                self.run = 1
        else:
            self.run = ((self.run + 1) & 15) if bit else 0
        self.last = bit

    def _set_shadow(self, phys, out=None, oe=None):
        if phys >= NUM_OUT_PINS:
            return
        m = 1 << phys
        if out is not None:
            self.out = (self.out | m) if out else (self.out & ~m)
        if oe is not None:
            self.oe = (self.oe | m) if oe else (self.oe & ~m)

    def _setz(self, v):
        self.z = 1 if v == 0 else 0

    # --- one tick ----------------------------------------------------------------
    def tick(self, ctx):
        if self.dly:
            self.dly -= 1
            return
        pc = self.pc
        ins = self.imem[pc]
        op = ins >> 12
        npc = (pc + 1) & PC_MASK
        dly = 0
        done = True
        first = not self.waiting
        r = self.r
        rd = (ins >> 9) & 7

        if op == 0x0:                                   # SYS
            sub = (ins >> 8) & 15
            dly = ins & 15
            n = (ins >> 4) & 7
            if sub == 1:
                self.en = 0
            elif sub == 2:
                npc = self.lr & PC_MASK
            elif sub == 3:
                if self.txf:
                    self._load_osr(self.txf.pop(0))
                    if not ins & 0x80:
                        self.c = 0
                elif ins & 0x80:
                    done = False
                else:
                    self.c = 1
            elif sub == 4:
                if len(self.rxf) < FIFO_DEPTH:
                    self.rxf.append(self.isr)
                    self.isr = 0
                    self.icount = 0
                    if not ins & 0x80:
                        self.c = 0
                elif ins & 0x80:
                    done = False
                else:
                    self.c = 1
            elif sub == 5:
                ctx.ev_set |= 1 << n
            elif sub == 6:
                ctx.ev_clr |= 1 << n
            elif sub == 7:
                if ((ctx.events >> n) & 1) != ((ins >> 7) & 1):
                    done = False
            elif sub == 8:
                if (ctx.events >> n) & 1 and not (ctx.ev_claimed >> n) & 1:
                    ctx.ev_claimed |= 1 << n
                    ctx.ev_clr |= 1 << n
                else:
                    done = False
        elif op == 0x1:                                 # LDI
            r[rd] = ins & 0x1FF
        elif op == 0x2:                                 # ADDI
            imm = ins & 0x1FF
            if imm & 0x100:
                imm |= 0xFE00
            s = r[rd] + imm
            self.c = s >> 16
            r[rd] = s & 0xFFFF
            self._setz(r[rd])
        elif op == 0x3:                                 # ALU
            self._alu(rd, (ins >> 6) & 7, (ins >> 2) & 15)
        elif op == 0x4:                                 # JMP cc
            if self._cond((ins >> 8) & 15):
                npc = ins & PC_MASK
        elif op == 0x5:
            if ins & 0x100:                             # CALL
                self.lr = npc
                npc = ins & PC_MASK
            else:                                       # DJNZ
                v = (r[rd] - 1) & 0xFFFF
                r[rd] = v
                if v:
                    npc = ins & PC_MASK
        elif op == 0x6:                                 # PIN ops
            dly = ins & 15
            done = self._pin_op((ins >> 9) & 7, (ins >> 4) & 31, ctx)
        elif op == 0x7:                                 # WAIT
            dly = ins & 15
            e, l, t = (ins >> 11) & 1, (ins >> 10) & 1, (ins >> 4) & 1
            v = (ctx.pins >> ((self.pinbase + ((ins >> 5) & 31)) & 31)) & 1
            if e:
                cond = (not first) and self.prev != l and v == l
                self.prev = v
            else:
                cond = v == l
            if cond:
                self.c = 0
            else:
                done = False
                if t:
                    r[7] = (r[7] - 1) & 0xFFFF
                    if r[7] == 0:
                        self.c = 1
                        done = True
        elif op == 0x8:                                 # DELAY
            dly = ins & 0xFFF
        elif op == 0x9:                                 # DELAYR
            if not ins & 0x100:
                dly = r[rd]
        elif op == 0xA:                                 # CRC/codec
            s = (ins >> 8) & 15
            if s == 0:
                w = self.crc_width
                self.crc = ((1 << w) - 1) if (self.crc_cfg & 64) else 0
            elif s == 1:
                self._crc_feed(self.c)
            elif s == 2:
                self.run = 0
                self.nrzi_tx = 1
                self.nrzi_rx = 1
        elif op == 0xB:                                 # MOVS
            done = self._movs((ins >> 11) & 1, (ins >> 8) & 7, (ins >> 3) & 31, ctx)
        elif op == 0xC:                                 # CMPI
            imm = ins & 0x1FF
            self.c = 1 if r[rd] < imm else 0
            self._setz((r[rd] - imm) & 0xFFFF)
        elif op == 0xD:                                 # bit / shift imm
            self._bitop(rd, (ins >> 6) & 7, (ins >> 2) & 15)
        # 0xE, 0xF: NOP

        if done:
            self.waiting = 0
            self.pc = npc
            self.dly = dly
        else:
            self.waiting = 1
        if self.chip.trace is not None:
            self.chip.trace(self.chip.cycle, self.idx, pc, ins, done)

    # --- ALU -----------------------------------------------------------------------
    def _alu(self, d, s, fn):
        r = self.r
        a, b = r[d], r[s]
        res = None
        if fn == 0:
            res = b
        elif fn == 1:
            t = a + b
            self.c = t >> 16
            res = t & 0xFFFF
        elif fn == 2:
            self.c = 1 if a < b else 0
            res = (a - b) & 0xFFFF
        elif fn == 3:
            res = a & b
        elif fn == 4:
            res = a | b
        elif fn == 5:
            res = a ^ b
        elif fn == 6:
            res = ~b & 0xFFFF
        elif fn == 7:
            self.c = b >> 15
            res = (b << 1) & 0xFFFF
        elif fn == 8:
            self.c = b & 1
            res = b >> 1
        elif fn == 9:
            self.c = 1 if a < b else 0
            self._setz((a - b) & 0xFFFF)
            return
        elif fn == 10:
            self._setz(a & b)
            return
        elif fn == 11:
            res = ((b & 0xFF) << 8) | (b >> 8)
        elif fn == 12:
            res = _brev16(b)
        elif fn == 13:
            t = a + b + self.c
            self.c = t >> 16
            res = t & 0xFFFF
        elif fn == 14:
            t = a - b - self.c
            self.c = 1 if t < 0 else 0
            res = t & 0xFFFF
        else:
            return
        r[d] = res
        self._setz(res)

    def _bitop(self, d, f, n):
        v = self.r[d]
        if f == 0:
            self.z = 0 if (v >> n) & 1 else 1
            return
        if f == 1:
            v |= 1 << n
        elif f == 2:
            v &= ~(1 << n) & 0xFFFF
        elif f == 3:
            v ^= 1 << n
        elif n:
            if f == 4:
                self.c = (v >> (16 - n)) & 1
                v = (v << n) & 0xFFFF
            elif f == 5:
                self.c = (v >> (n - 1)) & 1
                v >>= n
            elif f == 6:
                v = ((v << n) | (v >> (16 - n))) & 0xFFFF
                self.c = v & 1
            else:
                v = ((v >> n) | (v << (16 - n))) & 0xFFFF
                self.c = v >> 15
        self.r[d] = v
        self._setz(v)

    def _cond(self, cc):
        if cc == 0:
            return True
        if cc == 1:
            return self.z == 1
        if cc == 2:
            return self.z == 0
        if cc == 3:
            return self.c == 1
        if cc == 4:
            return self.c == 0
        if cc == 5:
            return len(self.txf) > 0
        if cc == 6:
            return len(self.rxf) < FIFO_DEPTH
        if cc == 7:
            return self.ocount == 0
        if cc == 8:
            return self.icount == 0
        if cc == 9:
            v, self.s = self.s, 0
            return v == 1
        if cc == 10:
            v, self.e = self.e, 0
            return v == 1
        return False

    # --- pins / shift path -------------------------------------------------------------
    def _pin_op(self, o, p, ctx):
        phys = (self.pinbase + p) & 31
        if o == 0:
            self._set_shadow(phys, out=0)
        elif o == 1:
            self._set_shadow(phys, out=1)
        elif o == 2:
            self._set_shadow(phys, out=((self.out >> phys) & 1) ^ 1 if phys < 15 else 0)
        elif o == 3:
            self._set_shadow(phys, oe=0)
        elif o == 4:
            self._set_shadow(phys, oe=1)
        elif o == 5:
            return self._outb(phys)
        elif o == 6:
            return self._inb((ctx.pins >> phys) & 1)
        else:
            v = (ctx.pins >> phys) & 1
            self.c = v
            self.z = v ^ 1
        return True

    def _outb(self, phys):
        sc, cd = self.shiftcfg, self.codec
        n_run = ((cd >> 5) & 7) + 1
        mode1 = cd & CD_STUFF_MODE
        if (cd & CD_STUFF_TX) and self.run == n_run:
            line = (self.last ^ 1) if mode1 else 0
            if mode1:
                self.run = 1
                self.last = line
            else:
                self.run = 0
            self.s = 1
        else:
            if self.ocount == 0 and (sc & SC_AUTOPULL):
                if not self.txf:
                    return False                       # stall, no side effects
                self._load_osr(self.txf.pop(0))
            if sc & SC_OUT_LSB:
                bit = self.osr & 1
                self.osr >>= 1
            else:
                bit = self.osr >> 15
                self.osr = (self.osr << 1) & 0xFFFF
            if self.ocount == 0:
                bit = 0
            else:
                self.ocount -= 1
            line = bit
            if cd & CD_STUFF_TX:
                self._run_update(bit)
            if sc & SC_CRC_AUTO:
                self._crc_feed(bit)
        if cd & CD_NRZI_TX:
            if line == 0:
                self.nrzi_tx ^= 1
            lvl = self.nrzi_tx
        else:
            lvl = line
        if sc & SC_OPEN_DRAIN:
            self._set_shadow(phys, out=0, oe=lvl ^ 1)
        else:
            self._set_shadow(phys, out=lvl)
        return True

    def _inb(self, sample):
        sc, cd = self.shiftcfg, self.codec
        n_run = ((cd >> 5) & 7) + 1
        mode1 = cd & CD_STUFF_MODE
        discard = bool(cd & CD_STUFF_RX) and self.run == n_run
        nic = min(self.icount + 1, 16)
        if (not discard and (sc & SC_AUTOPUSH) and nic == self.push_thresh and
                len(self.rxf) >= FIFO_DEPTH):
            return False                               # stall before sampling
        if cd & CD_NRZI_RX:
            bit = 1 if sample == self.nrzi_rx else 0
            self.nrzi_rx = sample
        else:
            bit = sample
        if discard:
            expected = (self.last ^ 1) if mode1 else 0
            self.s = 1
            if bit != expected:
                self.e = 1
            if mode1:
                self.run = 1
                self.last = bit
            else:
                self.run = 0
            return True
        if sc & SC_IN_LSB:
            if self.icount < 16:            # v1.3: ISR[icount] <- bit (assign, not OR)
                self.isr = (self.isr & ~(1 << self.icount)) | (bit << self.icount)
        else:
            self.isr = ((self.isr << 1) | bit) & 0xFFFF
        self.icount = nic
        if cd & CD_STUFF_RX:
            self._run_update(bit)
        if sc & SC_CRC_AUTO:
            self._crc_feed(bit)
        if (sc & SC_AUTOPUSH) and self.icount == self.push_thresh:
            self.rxf.append(self.isr)
            self.isr = 0
            self.icount = 0
        return True

    # --- MOVS -------------------------------------------------------------------------
    def _movs(self, w, rr, spr, ctx):
        if not w:
            if spr == SPR_TXF:
                if not self.txf:
                    return False
                v = self.txf.pop(0)
            elif spr == SPR_PINS:
                v = _rotr32(ctx.pins, self.pinbase) & 0xFFFF
            elif spr == SPR_PINDIR:
                v = _rotr32(self.oe, self.pinbase) & 0xFFFF
            elif spr == SPR_OUTMASK:
                v = self.outmask
            elif spr == SPR_OSR:
                v = self.osr
            elif spr == SPR_ISR:
                v = self.isr
            elif spr == SPR_CRC_LO:
                v = self.crc & 0xFFFF
            elif spr == SPR_CRC_HI:
                v = (self.crc >> 16) & 0xFFFF
            elif spr == SPR_TIMESTAMP:
                v = ctx.timestamp
            elif spr == SPR_EVENTS:
                v = ctx.events
            elif spr == SPR_PINBASE:
                v = self.pinbase
            elif spr == SPR_FLAGS:
                v = self.flags
            elif spr == SPR_COREID:
                v = self.idx
            elif spr == SPR_COUNTS:
                v = (self.ocount << 8) | self.icount
            elif spr == SPR_LR:
                v = self.lr
            else:
                v = 0
            self.r[rr] = v
            return True
        v = self.r[rr]
        if spr == SPR_PINS or spr == SPR_PINDIR:
            m = _rotl32(self.outmask, self.pinbase)
            vv = _rotl32(v, self.pinbase)
            if spr == SPR_PINS:
                self.out = ((self.out & ~m) | (vv & m)) & OUT_PIN_MASK
            else:
                self.oe = ((self.oe & ~m) | (vv & m)) & OUT_PIN_MASK
        elif spr == SPR_OUTMASK:
            self.outmask = v
        elif spr == SPR_OSR:
            self._load_osr(v)
        elif spr == SPR_ISR:
            self.isr = v
            self.icount = 0
        elif spr == SPR_RXF:
            if len(self.rxf) >= FIFO_DEPTH:
                return False
            self.rxf.append(v)
        elif spr == SPR_CRC_LO:
            self.crc = (self.crc & 0xFFFF0000) | v
        elif spr == SPR_CRC_HI:
            self.crc = (self.crc & 0xFFFF) | (v << 16)
        elif spr == SPR_EVENTS:
            ctx.ev_set |= v & 0xFF            # v1.1: set rs bits, clear the others
            ctx.ev_clr |= ~v & 0xFF
        elif spr == SPR_PINBASE:
            self.pinbase = v & 31
        elif spr == SPR_FLAGS:
            self.z, self.c, self.s, self.e = v & 1, (v >> 1) & 1, (v >> 2) & 1, (v >> 3) & 1
        elif spr == SPR_LR:
            self.lr = v & 0xFF
        elif spr == SPR_CHAIN:
            dst = (self.idx + 1) % NUM_CORES
            if ctx.tx_lvl[dst] >= FIFO_DEPTH or ctx.host_push_core == dst:
                return False
            ctx.chain.append((dst, v))
        return True


class _TickCtx(object):
    __slots__ = ("pins", "events", "timestamp", "tx_lvl", "host_push_core",
                 "ev_set", "ev_clr", "ev_claimed", "chain")

    def __init__(self, pins, events, ts, tx_lvl, host_push_core):
        self.pins = pins
        self.events = events
        self.timestamp = ts
        self.tx_lvl = tx_lvl
        self.host_push_core = host_push_core
        self.ev_set = 0
        self.ev_clr = 0
        self.ev_claimed = 0
        self.chain = []


# ---------------------------------------------------------------------------
# Host SPI slave (oversampled, in the clk domain)
# ---------------------------------------------------------------------------
class _HostActions(object):
    __slots__ = ("reg_write", "imem_write", "push", "pop", "imem_read")

    def __init__(self):
        self.imem_read = None       # core whose IMEM port is stolen this cycle (cmd 0x04)
        self.reg_write = None       # (addr, value)
        self.imem_write = None      # (core, addr, word)
        self.push = None            # (core, word)
        self.pop = None             # core


class SpiSlave(object):
    def __init__(self):
        self.reset()
        self.sck_prev = 0

    def reset(self):
        self.bitcnt = 0
        self.shin = 0
        self.bytecnt = 0
        self.cmd = 0
        self.addr = 0
        self.core = 0
        self.hold = 0           # high byte being assembled / word being returned
        self.valid = 0          # cmd 0x06: peeked word is real (RXF was non-empty)
        self.tx_next = 0
        self.miso_sr = 0

    def cycle(self, chip, cs_n, sck, mosi, act):
        rise = sck and not self.sck_prev
        fall = (not sck) and self.sck_prev
        self.sck_prev = sck
        if cs_n:
            self.reset()
            return
        if rise:
            b = ((self.shin << 1) | mosi) & 0xFF
            self.shin = b
            self.bitcnt = (self.bitcnt + 1) & 7
            if self.bitcnt == 0:
                self._byte(chip, b, act)
        elif fall:
            if self.bitcnt == 0:
                self.miso_sr = self.tx_next
            else:
                self.miso_sr = (self.miso_sr << 1) & 0xFF

    def _byte(self, chip, b, act):
        i = self.bytecnt
        self.bytecnt += 1
        tx = 0
        cmd = self.cmd
        if i == 0:
            self.cmd = cmd = b
            if cmd == 0x07:
                tx = chip.host_status()
            self.tx_next = tx
            return
        if cmd == 0x01:
            if i == 1:
                self.addr = b
            elif i == 2:
                self.hold = b
            elif i == 3:
                act.reg_write = (self.addr, (self.hold << 8) | b)
        elif cmd == 0x02:
            if i == 1:
                self.addr = b
            elif i == 2:
                self.hold = chip.read_reg_raw(self.addr)
                tx = self.hold >> 8
            elif i == 3:
                tx = self.hold & 0xFF
        elif cmd == 0x03:
            if i == 1:
                self.core = b % NUM_CORES
            elif i == 2:
                self.addr = b
            elif i & 1:
                self.hold = b
            else:
                act.imem_write = (self.core, self.addr, (self.hold << 8) | b)
                self.addr = (self.addr + 1) & 0xFF
        elif cmd == 0x04:
            if i == 1:
                self.core = b % NUM_CORES
            elif i == 2:
                self.addr = b
            elif i & 1:
                self.hold = chip.cores[self.core].imem[self.addr & PC_MASK]
                act.imem_read = self.core
                self.addr = (self.addr + 1) & 0xFF
                tx = self.hold >> 8
            else:
                tx = self.hold & 0xFF
        elif cmd == 0x05:
            if i == 1:
                self.core = b % NUM_CORES
            elif not i & 1:
                self.hold = b
            else:
                act.push = (self.core, (self.hold << 8) | b)
        elif cmd == 0x06:
            if i == 1:
                self.core = b % NUM_CORES
            elif not i & 1:
                # peek the head; the pop is committed when the high byte has completed,
                # so raising CS_N after whole words never loses a word
                q = chip.cores[self.core].rxf
                self.valid = 1 if q else 0
                self.hold = q[0] if q else 0
                tx = self.hold >> 8
            else:
                if self.valid:
                    act.pop = self.core
                    self.valid = 0
                tx = self.hold & 0xFF
        elif cmd == 0x07:
            tx = chip.host_status()
        self.tx_next = tx


# ---------------------------------------------------------------------------
# Chip
# ---------------------------------------------------------------------------
class Chip(object):
    """Whole-chip model at the Tiny Tapeout pin boundary."""

    def __init__(self):
        self.cores = [Core(self, i) for i in range(NUM_CORES)]
        self.spi = SpiSlave()
        self.trace = None           # optional callable(cycle, core, pc, ins, completed)
        self.reset()

    # --- reset -------------------------------------------------------------------------
    def reset(self):
        """Equivalent of rst_n low: everything except IMEM contents returns to reset."""
        for c in self.cores:
            c.reset_config()
            c.reset_state()
        self.pin_owner0 = 0
        self.pin_owner1 = 0
        self.diff_en = 0
        self.events = 0
        self.timestamp = 0
        self.sync1 = 0
        self.sync2 = 0
        self.spi.reset()
        self.spi.sck_prev = 0
        self.cycle = 0
        self.last_inputs = (0x80, 0)
        self._inject = None
        self.step_pending = 0
        self._outputs = self._compute_outputs()

    # --- pads ----------------------------------------------------------------------------
    def owner(self, k):
        if k < 8:
            return (self.pin_owner0 >> (2 * k)) & 3
        return (self.pin_owner1 >> (2 * (k - 8))) & 3

    def _pads(self):
        out = oe = 0
        cores = self.cores
        for k in range(NUM_OUT_PINS):
            c = cores[self.owner(k)]
            out |= c.out & (1 << k)
            oe |= c.oe & (1 << k)
        d = self.diff_en
        if d:
            for j in range(7):
                if (d >> j) & 1:
                    a = 2 * j
                    b = a + 1
                    out = (out & ~(1 << b)) | ((((out >> a) & 1) ^ 1) << b)
                    oe = (oe & ~(1 << b)) | (((oe >> a) & 1) << b)
        return out, oe

    def _compute_outputs(self):
        out, oe = self._pads()
        # v1.3: MISO is gated combinationally by the raw (unsynchronised) CS_N pin, as in the
        # RTL (uo[7] = miso & ~ui[7]); the presented ui_in of this step is used.
        cs_raw = (self.last_inputs[0] >> 7) & 1
        uo = ((out >> 8) & 0x7F) | ((((self.spi.miso_sr >> 7) & 1) & (cs_raw ^ 1)) << 7)
        return (uo, out & 0xFF, oe & 0xFF)

    @property
    def outputs(self):
        return self._outputs

    # --- the clock edge ----------------------------------------------------------------------
    def step(self, ui_in=0, uio_in=0, rst_n=1):
        """One system clock. Returns (uo_out, uio_out, uio_oe) after the edge."""
        ui_in &= 0xFF
        uio_in &= 0xFF
        self.last_inputs = (ui_in, uio_in)
        if not rst_n:
            # v1.3: the input synchroniser has no reset (as RTL): it keeps sampling the pads
            # while rst_n is low, so the first cycles after reset see the real pin levels.
            pre_out, _ = self._pads()
            s1, s2 = uio_in | ((pre_out >> 8) << 8) | (ui_in << 16), self.sync1
            self.reset()
            self.sync1, self.sync2 = s1, s2
            self.last_inputs = (ui_in, uio_in)
            self._outputs = self._compute_outputs()
            return self._outputs
        pins = self.sync2
        pre_out, _ = self._pads()
        cores = self.cores

        # host SPI slave (reads pre-edge state; actions applied after the cores)
        act = _HostActions()
        self.spi.cycle(self, (pins >> 23) & 1, (pins >> 22) & 1, (pins >> 21) & 1, act)
        if self._inject is not None:
            for k in act.__slots__:
                v = getattr(self._inject, k)
                if v is not None:
                    setattr(act, k, v)
            self._inject = None

        tx_lvl = [len(c.txf) for c in cores]
        pop_ok = act.pop is not None and len(cores[act.pop].rxf) > 0
        restart_mask = 0
        step_mask = self.step_pending       # STEP written in the previous cycle
        self.step_pending = 0
        steal_mask = (1 << act.imem_read) if act.imem_read is not None else 0
        soft_reset = False
        if act.reg_write is not None:
            a, v = act.reg_write
            if a < 0x40 and (a & 15) == R_CTRL and v & 2:
                restart_mask |= 1 << (a >> 4)
            elif a == R_GCTRL and v & 0x100:
                soft_reset = True
        host_push_core = -1
        if act.push is not None:
            pc_, w = act.push
            if tx_lvl[pc_] < FIFO_DEPTH:
                host_push_core = pc_
            else:
                cores[pc_].tx_drops = min(cores[pc_].tx_drops + 1, 255)

        ctx = _TickCtx(pins, self.events, self.timestamp, tx_lvl, host_push_core)
        if not soft_reset:
            for c in cores:
                if (restart_mask >> c.idx) & 1 or (steal_mask >> c.idx) & 1:
                    continue
                if c.en:
                    tick = c.div_tick()
                else:
                    tick = (step_mask >> c.idx) & 1   # divider frozen while EN=0
                if tick:
                    c.tick(ctx)

        # resolve shared resources
        for dst, w in ctx.chain:
            cores[dst].txf.append(w)
        if host_push_core >= 0:
            cores[host_push_core].txf.append(act.push[1])
        if pop_ok:
            cores[act.pop].rxf.pop(0)
        self.events = ((self.events & ~ctx.ev_clr) | ctx.ev_set) & 0xFF
        if act.imem_write is not None:
            c_, a_, w_ = act.imem_write
            cores[c_].imem[a_ & PC_MASK] = w_
        if act.reg_write is not None:
            self._host_write(act.reg_write[0], act.reg_write[1], from_step=True)

        self.timestamp = (self.timestamp + 1) & 0xFFFF
        self.sync2 = self.sync1
        self.sync1 = uio_in | ((pre_out >> 8) << 8) | (ui_in << 16)
        self.cycle += 1
        self._outputs = self._compute_outputs()
        return self._outputs

    def run(self, n, ui_in=None, uio_in=None):
        """Step n cycles holding the inputs (defaults: last presented inputs)."""
        ui, uio = self.last_inputs
        if ui_in is not None:
            ui = ui_in
        if uio_in is not None:
            uio = uio_in
        out = self._outputs
        for _ in range(n):
            out = self.step(ui, uio)
        return out

    # --- register file ---------------------------------------------------------------------
    def host_status(self):
        v = 0
        for c in self.cores:
            if c.rxf:
                v |= 1 << c.idx
            if len(c.txf) >= FIFO_DEPTH:
                v |= 16 << c.idx
        return v

    def read_reg_raw(self, addr):
        addr &= 0xFF
        if addr < 0x40:
            c = self.cores[addr >> 4]
            o = addr & 15
            if o == R_CTRL:
                return c.en | (c.start_pc << 8)
            if o == R_STATUS:
                return c.status
            if o == R_CLKDIV_INT:
                return c.clkdiv_int
            if o == R_CLKDIV_FRAC:
                return c.clkdiv_frac
            if o == R_PINBASE:
                return c.pinbase
            if o == R_SHIFTCFG:
                return c.shiftcfg
            if o == R_CRC_POLY_LO:
                return c.crc_poly & 0xFFFF
            if o == R_CRC_POLY_HI:
                return c.crc_poly >> 16
            if o == R_CRC_CFG:
                return c.crc_cfg
            if o == R_CODEC:
                return c.codec
            if o == R_DBG_SEL:
                return c.dbg_sel
            if o == R_DBG_DATA:
                return c.dbg(c.dbg_sel)
            if o == R_TXF_DROPS:
                return c.tx_drops
            return 0
        return {R_PIN_OWNER0: self.pin_owner0, R_PIN_OWNER1: self.pin_owner1,
                R_DIFF_EN: self.diff_en, R_EVENTS: self.events, R_ID: ID_VALUE,
                R_GCTRL: sum(c.en << c.idx for c in self.cores),
                R_TIMESTAMP: self.timestamp, R_CAPS: CAPS_VALUE}.get(addr, 0)

    def _host_write(self, addr, v, from_step=False):
        addr &= 0xFF
        v &= 0xFFFF
        if addr < 0x40:
            c = self.cores[addr >> 4]
            o = addr & 15
            if o == R_CTRL:
                c.en = v & 1
                c.start_pc = v >> 8
                if v & 2:
                    c.restart()
                if v & 4:
                    # STEP: one forced tick in the *next* cycle (if EN=0 then)
                    self.step_pending |= 1 << c.idx
                    if not from_step:
                        self.step(*self.last_inputs)   # backdoor: consume it right away
            elif o == R_CLKDIV_INT:
                c.clkdiv_int = v
            elif o == R_CLKDIV_FRAC:
                c.clkdiv_frac = v & 0xFF
            elif o == R_PINBASE:
                c.pinbase = v & 31
            elif o == R_SHIFTCFG:
                c.shiftcfg = v & 0x3FFF
            elif o == R_CRC_POLY_LO:
                c.crc_poly = (c.crc_poly & 0xFFFF0000) | v
            elif o == R_CRC_POLY_HI:
                c.crc_poly = (c.crc_poly & 0xFFFF) | (v << 16)
            elif o == R_CRC_CFG:
                c.crc_cfg = v & 0x7F
            elif o == R_CODEC:
                c.codec = v & 0xFF
            elif o == R_DBG_SEL:
                c.dbg_sel = v & 15
            elif o == R_DBG_DATA:
                if c.dbg_sel < 8:
                    c.r[c.dbg_sel] = v
            elif o == R_TXF_DROPS:
                c.tx_drops = 0
            return
        if addr == R_PIN_OWNER0:
            self.pin_owner0 = v
        elif addr == R_PIN_OWNER1:
            self.pin_owner1 = v & 0x3FFF
        elif addr == R_DIFF_EN:
            self.diff_en = v & 0xFF
        elif addr == R_EVENTS:
            self.events = v & 0xFF
        elif addr == R_GCTRL:
            if v & 0x100:                     # v1.1 soft reset
                for c in self.cores:
                    c.en = 0
                    c.restart()
                    c.txf = []
                    c.rxf = []
                    c.tx_drops = 0
            for c in self.cores:
                if (v >> c.idx) & 1:
                    c.en = 1
                if (v >> (4 + c.idx)) & 1:
                    c.en = 0
        if not from_step:
            self._outputs = self._compute_outputs()

    def inject_host(self, reg_write=None, imem_write=None, push=None, pop=None):
        """Make the *next* step() behave exactly as if the SPI slave completed this action
        in that cycle (reg_write=(addr, v), imem_write=(core, addr, w), push=(core, w),
        pop=core). Pre-edge semantics, priorities and stalls are identical to SPI."""
        if self._inject is None:
            self._inject = _HostActions()
        for k, v in (("reg_write", reg_write), ("imem_write", imem_write),
                     ("push", push), ("pop", pop)):
            if v is not None:
                setattr(self._inject, k, v)

    # --- backdoor API ---------------------------------------------------------------------
    def write_reg(self, addr, value):
        """Backdoor host register write, effective as if done at the edge just before now.
        A CTRL write with STEP (and EN=0) runs one clock cycle immediately."""
        self._host_write(addr, value)
        self._outputs = self._compute_outputs()

    def read_reg(self, addr):
        return self.read_reg_raw(addr)

    def core_reg_addr(self, core, name_or_off):
        off = CORE_REG_NAMES[name_or_off] if isinstance(name_or_off, str) else name_or_off
        return core * 16 + off

    def write_core_reg(self, core, name, value):
        self.write_reg(self.core_reg_addr(core, name), value)

    def read_core_reg(self, core, name):
        return self.read_reg(self.core_reg_addr(core, name))

    def load_imem(self, core, words, addr=0):
        for i, w in enumerate(words):
            self.cores[core].imem[(addr + i) & PC_MASK] = w & 0xFFFF

    def apply_cfg(self, core, cfg):
        for name, v in cfg.items():
            if name == "OWN":
                self.set_owner(v, core)
            elif name in CORE_REG_NAMES:
                self.write_core_reg(core, name, v)
            elif name in GLOBAL_REG_NAMES:
                self.write_reg(GLOBAL_REG_NAMES[name], v)
            else:
                raise KeyError("unknown cfg register %r" % name)

    def load_program(self, core, prog, enable=False):
        """Load an assembler result (dict with imem/cfg) or source text into a core."""
        if isinstance(prog, str):
            prog = assemble(prog)
        self.load_imem(core, prog["imem"])
        self.apply_cfg(core, prog.get("cfg", {}))
        if enable:
            self.enable(core)
        return prog

    def set_owner(self, pin_mask, core):
        for k in range(NUM_OUT_PINS):
            if (pin_mask >> k) & 1:
                if k < 8:
                    self.pin_owner0 = (self.pin_owner0 & ~(3 << 2 * k)) | (core << 2 * k)
                else:
                    s = 2 * (k - 8)
                    self.pin_owner1 = (self.pin_owner1 & ~(3 << s)) | (core << s)
        self._outputs = self._compute_outputs()

    def enable(self, core, start_pc=None):
        c = self.cores[core]
        sp = c.start_pc if start_pc is None else start_pc
        self.write_reg(core * 16, 1 | (sp << 8))

    def disable(self, core):
        c = self.cores[core]
        self.write_reg(core * 16, c.start_pc << 8)

    def restart_core(self, core, enable=None):
        c = self.cores[core]
        en = c.en if enable is None else int(bool(enable))
        self.write_reg(core * 16, en | 2 | (c.start_pc << 8))

    def single_step(self, core):
        c = self.cores[core]
        self.write_reg(core * 16, 4 | (c.start_pc << 8))

    def push_tx(self, core, word):
        """Backdoor push into TXF (False and counted in TXF_DROPS if full)."""
        c = self.cores[core]
        if len(c.txf) >= FIFO_DEPTH:
            c.tx_drops = min(c.tx_drops + 1, 255)
            return False
        c.txf.append(word & 0xFFFF)
        return True

    def pop_rx(self, core):
        c = self.cores[core]
        return c.rxf.pop(0) if c.rxf else None

    def write_gpr(self, core, n, v):
        self.cores[core].r[n] = v & 0xFFFF

    def read_gpr(self, core, n):
        return self.cores[core].r[n]

    def run_until(self, cond, max_cycles=100000, ui_in=None, uio_in=None):
        """Step until cond(chip) is true; returns cycles stepped. Raises on timeout."""
        for i in range(max_cycles):
            if cond(self):
                return i
            self.run(1, ui_in, uio_in)
        if cond(self):
            return max_cycles
        raise TimeoutError("condition not reached in %d cycles" % max_cycles)

    # --- state inspection ---------------------------------------------------------------------
    def core_state(self, core):
        """Architecturally visible state, keyed like the RTL debug reads."""
        c = self.cores[core]
        d = {"STATUS": c.status, "PC": c.pc, "Z": c.z, "C": c.c, "S": c.s, "E": c.e,
             "halted": 0 if c.en else 1, "waiting": c.waiting}
        for sel, name in enumerate(["r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "OSR", "ISR",
                                    "CRC_LO", "CRC_HI", "LR", "COUNTS", "LEVELS"]):
            d[name] = c.dbg(sel)
        return d

    def debug_reads(self, core):
        """Tuple (STATUS, DBG_DATA for sel 0..14) -- compare directly with RTL host reads."""
        c = self.cores[core]
        return (c.status,) + tuple(c.dbg(s) for s in range(15))

    def snapshot(self):
        """Full internal state (model view) for debugging / differential checks."""
        cs = []
        for c in self.cores:
            cs.append({k: (list(v) if isinstance(v, list) else v) for k, v in vars(c).items()
                       if k not in ("chip", "imem")})
        return {"cores": cs, "pin_owner0": self.pin_owner0, "pin_owner1": self.pin_owner1,
                "diff_en": self.diff_en, "events": self.events, "timestamp": self.timestamp,
                "cycle": self.cycle, "outputs": self._outputs}


# ---------------------------------------------------------------------------
# Assembler import
# ---------------------------------------------------------------------------
_ASM_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "asm")
if _ASM_DIR not in sys.path:
    sys.path.insert(0, _ASM_DIR)
try:
    from pemu_asm import assemble, disassemble  # noqa: E402
except ImportError:                              # pragma: no cover
    assemble = disassemble = None


# ---------------------------------------------------------------------------
# Bench: board-level environment (pad resolution, host pins, device hooks)
# ---------------------------------------------------------------------------
class Bench(object):
    """Wraps a Chip with a simple board: host SPI pins, external drivers on ui[4:0] and
    uio[7:0] (wired-AND with the chip when both drive), optional pull-ups, and per-cycle
    device hooks ``hook(bench)`` called before every clock edge."""

    def __init__(self, chip=None):
        self.chip = chip or Chip()
        self.cs_n, self.sck, self.mosi = 1, 0, 0
        self.ui_ext = 0
        self.uio_ext = 0
        self.uio_ext_oe = 0
        self.pullup = 0
        self.hooks = []
        self.contention = 0
        self.record = None          # set to [] to record (uo, uio_out, uio_oe, uio_level)
        self.uo, self.uio_out, self.uio_oe = self.chip.outputs

    def uio_level(self, count=False):
        lvl = 0
        for k in range(8):
            m = 1 << k
            c_d, e_d = self.uio_oe & m, self.uio_ext_oe & m
            if c_d and e_d:
                v = self.uio_out & self.uio_ext & m
                if count and (self.uio_out ^ self.uio_ext) & m:
                    self.contention += 1
            elif c_d:
                v = self.uio_out & m
            elif e_d:
                v = self.uio_ext & m
            else:
                v = self.pullup & m
            lvl |= v
        return lvl

    def pin_level(self, phys):
        """Board-level value of a physical pin-space index."""
        if phys < 8:
            return (self.uio_level() >> phys) & 1
        if phys < 15:
            return (self.uo >> (phys - 8)) & 1
        if 16 <= phys < 24:
            return (self.ui() >> (phys - 16)) & 1
        return 0

    def ui(self):
        return ((self.ui_ext & 0x1F) | (self.mosi << 5) | (self.sck << 6) | (self.cs_n << 7))

    def tick(self, n=1):
        for _ in range(n):
            for h in self.hooks:
                h(self)
            lvl = self.uio_level(count=True)
            self.uo, self.uio_out, self.uio_oe = self.chip.step(self.ui(), lvl)
            if self.record is not None:
                self.record.append((self.uo, self.uio_out, self.uio_oe, lvl))


class HostDriver(object):
    """Front-door host: drives the SPI slave through the pins of a Bench (mode 0)."""

    def __init__(self, bench, half=4):
        assert half >= 4, "host SCK must be <= clk/8"
        self.b = bench
        self.half = half

    def xfer(self, data):
        b, h = self.b, self.half
        b.sck = 0
        b.cs_n = 0
        b.tick(h)
        rx = []
        for byte in data:
            v = 0
            for i in range(7, -1, -1):
                b.mosi = (byte >> i) & 1
                b.tick(h)
                v = (v << 1) | ((b.uo >> 7) & 1)      # sample MISO at the rising edge
                b.sck = 1
                b.tick(h)
                b.sck = 0
            rx.append(v)
        b.tick(h)
        b.cs_n = 1
        b.mosi = 0
        b.tick(h)
        return rx

    def write_reg(self, addr, value):
        self.xfer([0x01, addr & 0xFF, (value >> 8) & 0xFF, value & 0xFF])

    def read_reg(self, addr):
        r = self.xfer([0x02, addr & 0xFF, 0, 0, 0])
        return (r[3] << 8) | r[4]

    def write_imem(self, core, addr, words):
        d = [0x03, core, addr]
        for w in words:
            d += [(w >> 8) & 0xFF, w & 0xFF]
        self.xfer(d)

    def read_imem(self, core, addr, n):
        r = self.xfer([0x04, core, addr, 0] + [0] * (2 * n))
        return [(r[4 + 2 * i] << 8) | r[5 + 2 * i] for i in range(n)]

    def push_tx(self, core, words):
        d = [0x05, core]
        for w in words:
            d += [(w >> 8) & 0xFF, w & 0xFF]
        self.xfer(d)

    def pop_rx(self, core, n=1):
        r = self.xfer([0x06, core, 0] + [0] * (2 * n))
        return [(r[3 + 2 * i] << 8) | r[4 + 2 * i] for i in range(n)]

    def status(self):
        return self.xfer([0x07, 0])[1]

    def write_core_reg(self, core, name, value):
        off = CORE_REG_NAMES[name] if isinstance(name, str) else name
        self.write_reg(core * 16 + off, value)

    def read_core_reg(self, core, name):
        off = CORE_REG_NAMES[name] if isinstance(name, str) else name
        return self.read_reg(core * 16 + off)

    def dbg_read(self, core, sel):
        self.write_core_reg(core, "DBG_SEL", sel)
        return self.read_core_reg(core, "DBG_DATA")

    def load_program(self, core, prog):
        if isinstance(prog, str):
            prog = assemble(prog)
        self.write_imem(core, 0, prog["imem"])
        for name, v in prog.get("cfg", {}).items():
            if name == "OWN":
                o0, o1 = self.read_reg(R_PIN_OWNER0), self.read_reg(R_PIN_OWNER1)
                for k in range(NUM_OUT_PINS):
                    if (v >> k) & 1:
                        if k < 8:
                            o0 = (o0 & ~(3 << 2 * k)) | (core << 2 * k)
                        else:
                            o1 = (o1 & ~(3 << 2 * (k - 8))) | (core << 2 * (k - 8))
                self.write_reg(R_PIN_OWNER0, o0)
                self.write_reg(R_PIN_OWNER1, o1)
            elif name in CORE_REG_NAMES:
                self.write_core_reg(core, name, v)
            else:
                self.write_reg(GLOBAL_REG_NAMES[name], v)
        return prog
