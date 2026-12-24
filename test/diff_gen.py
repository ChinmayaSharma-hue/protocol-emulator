# SPDX-License-Identifier: Apache-2.0
"""Constrained-random stimulus for the PEMU RTL-vs-golden-model lock-step test.

Pure Python (no cocotb): used by test/test_diff.py and runnable model-only with
`python test/diff_gen.py` (generator / coverage smoke test without a simulator).

Pieces:
  * ProgGen     - random but meaningful 64-word programs (all instruction classes,
                  resolved labels, bounded loops, timeouts, subroutines).
  * Scenario    - one random chip configuration + programs + run length.
  * HostSched   - per-cycle host SPI bit-banger with a random action mix that picks
                  actions using the (lock-stepped) model as an oracle.
  * PinStim     - random stimulus on ui[4:0] and on uio pins the chip is not driving.
  * Coverage    - functional coverage collected from the model while it runs.
"""

import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for _p in (HERE, os.path.join(ROOT, "model"), os.path.join(ROOT, "asm")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import pemu_iss as P                       # noqa: E402
from pemu_asm import disassemble           # noqa: E402
from pemu_isa import (NOP, HALT, RET, PULL, PUSH, EVSET, EVCLR, EVWAIT, EVWAITC,  # noqa: E402
                      LDI, ADDI, CMPI, ALU, JMP, DJNZ, CALL, CLR, SET, TGL, HIZ, DRV,
                      OUTB, INB, TSTB, WAIT, DELAY, DELAYR, MOVR, MOVW, BIT)

DEPTH = P.IMEM_DEPTH
LOOP_REG = 6                               # reserved for DJNZ loops (never written elsewhere)
GPR_W = [0, 1, 2, 3, 4, 5, 7]

# register offsets
CTRL, STATUS, CLKDIV_INT, CLKDIV_FRAC, PINBASE, SHIFTCFG = 0, 1, 2, 3, 4, 5
CRC_POLY_LO, CRC_POLY_HI, CRC_CFG, CODEC, DBG_SEL, DBG_DATA, TXF_DROPS = 6, 7, 8, 9, 10, 11, 12
PIN_OWNER0, PIN_OWNER1, DIFF_EN, EVENTS, GCTRL = 0x40, 0x41, 0x42, 0x43, 0x44


def wchoice(rnd, table):
    """table: list of (weight, value)."""
    tot = sum(w for w, _ in table)
    x = rnd.random() * tot
    for w, v in table:
        x -= w
        if x < 0:
            return v
    return table[-1][1]


# ---------------------------------------------------------------------------
# Program generator
# ---------------------------------------------------------------------------
class ProgGen(object):
    def __init__(self, rnd, pinbase, style, chain_ok=True):
        self.rnd = rnd
        self.chain_ok = chain_ok
        self.pinbase = pinbase
        self.style = style            # dict of weight multipliers per block kind
        self.items = []               # int | (fn(labels) -> word)
        self.labels = {}
        self.nlab = 0
        self.subs = []

    # ---- operands
    def rd(self):
        return self.rnd.choice(GPR_W)

    def rs(self):
        return self.rnd.randrange(8)

    def d4(self):
        r = self.rnd.random()
        return 0 if r < 0.6 else (self.rnd.randrange(1, 4) if r < 0.9 else self.rnd.randrange(16))

    def pin(self, kind="any"):
        r = self.rnd
        if r.random() < 0.15:
            return r.randrange(32)
        if kind == "out":
            phys = r.randrange(15)
        elif kind == "in":
            phys = r.choice([0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 8, 9, 21, 22])
        else:
            phys = r.choice(list(range(15)) + [16, 17, 18, 19, 20, 21, 22, 23])
        return (phys - self.pinbase) & 31

    def newlab(self):
        self.nlab += 1
        return "L%d" % self.nlab

    def here(self, lab):
        self.labels[lab] = len(self.items)

    def jmp(self, cc, lab):
        self.items.append(lambda L, cc=cc, lab=lab: JMP(L[lab], cc))

    # ---- simple (straight-line, no control flow) instructions
    def simple(self):
        r = self.rnd
        k = wchoice(r, [(5, "alu"), (3, "imm"), (3, "bit"), (4, "pin"), (3, "outb"), (3, "inb"),
                        (2, "spr_r"), (2, "spr_w"), (1, "crc"), (1, "ev"), (1, "fifo_nb"),
                        (1, "sysnop"), (0.3, "rsvd"), (0.4, "raw")])
        if k == "alu":
            return ALU(r.randrange(16), self.rd(), self.rs())
        if k == "imm":
            f = r.choice([LDI, ADDI, CMPI])
            return f(self.rd(), r.randrange(512))
        if k == "bit":
            return BIT(r.randrange(8), self.rd(), r.randrange(16))
        if k == "pin":
            f = r.choice([CLR, SET, TGL, HIZ, DRV, TSTB])
            return f(self.pin("in" if f is TSTB else "out"), self.d4())
        if k == "outb":
            return OUTB(self.pin("out"), self.d4())
        if k == "inb":
            return INB(self.pin("in"), self.d4())
        if k == "spr_r":
            spr = r.choice([0, 1, 2, 3, 4, 7, 8, 9, 10, 11, 12, 13, 14, 15, 6, 16, r.randrange(17, 32)])
            return MOVR(self.rd(), spr)
        if k == "spr_w":
            spr = r.choice([0, 1, 2, 2, 3, 4, 7, 8, 10, 11, 12, 15, 5, 9, 13, 14, r.randrange(17, 32)]
                           + ([16] if self.chain_ok else []))
            return MOVW(spr, self.rs())
        if k == "crc":
            return 0xA000 | (r.choice([0, 1, 1, 2, 3, r.randrange(16)]) << 8)
        if k == "ev":
            n = r.randrange(8)
            return r.choice([EVSET, EVCLR])(n, self.d4())
        if k == "fifo_nb":
            return r.choice([PULL, PUSH])(False, self.d4())
        if k == "rsvd":
            c = r.randrange(3)
            if c == 2:
                return 0x303C | (self.rd() << 9) | (self.rs() << 6)      # ALU fn 15
            return (0xE000, 0xF000)[c] | r.randrange(0x1000)
        if k == "sysnop":
            return 0x0000 | (r.choice([0, 9, 10, 11, 12, 13, 14, 15]) << 8) | self.d4()
        # raw: random word, but avoid unbounded/huge things
        while True:
            w = r.randrange(65536)
            op = w >> 12
            if op == 0x7 and not (w >> 4) & 1:
                continue                      # WAIT without timeout
            if op == 0x0 and ((w >> 8) & 15) in (1, 2, 3, 4, 7, 8):
                continue                      # HALT/RET/blocking/event waits
            if op in (0x4, 0x5, 0x9):
                continue                      # control flow / DELAYR on junk
            if op == 0xB and (w >> 11) & 1 and ((w >> 3) & 31) in (6, 15, 16):
                continue
            if op == 0xB and not (w >> 11) & 1 and (((w >> 8) & 7) == LOOP_REG or ((w >> 3) & 31) == 5):
                continue
            if op in (0x1, 0x2, 0x3, 0xD, 0xC) and ((w >> 9) & 7) == LOOP_REG:
                continue
            if op == 0x8:
                w &= 0x803F
            return w

    # ---- blocks
    def block(self):
        r = self.rnd
        st = self.style
        k = wchoice(r, [(8, "simple"), (4, "jcc"), (2 * st.get("loop", 1), "loop"),
                        (1, "call"), (2 * st.get("wait", 1), "wait_to"),
                        (0.5 * st.get("wait", 1), "wait_nt"), (1.5, "delay"),
                        (1 * st.get("shift", 1), "outb_burst"), (1 * st.get("shift", 1), "inb_burst"),
                        (2 * st.get("fifo", 1), "fifo"), (1.5 * st.get("ev", 1), "ev"),
                        (0.3, "halt"), (0.5, "lrjmp")])
        out = []
        if k == "simple":
            return [self.simple() for _ in range(r.randrange(1, 4))]
        if k == "jcc":
            lab = self.newlab()
            body = [self.simple() for _ in range(r.randrange(1, 4))]
            cc = r.randrange(16)
            return [lambda L, cc=cc, lab=lab: JMP(L[lab], cc)] + body + [("label", lab)]
        if k == "loop":
            lab = self.newlab()
            body = [self.simple() for _ in range(r.randrange(1, 4))]
            if r.random() < 0.3:
                body.append(r.choice([OUTB, INB])(self.pin(), self.d4()))
            return ([LDI(LOOP_REG, r.randrange(1, 7)), ("label", lab)] + body +
                    [lambda L, lab=lab: DJNZ(LOOP_REG, L[lab])])
        if k == "call":
            lab = "S%d" % len(self.subs)
            self.subs.append(lab)
            return [lambda L, lab=lab: CALL(L[lab])]
        if k == "wait_to":
            e = r.random() < 0.4
            return [LDI(7, r.choice([1, 2, 3, r.randrange(1, 40), r.randrange(1, 200)])),
                    WAIT(self.pin("in"), r.randrange(2), edge=e, timeout=True, d=self.d4())]
        if k == "wait_nt":
            phys = r.choice([16, 17, 18, 19, 20, 0, 1, 2, 3])
            return [WAIT((phys - self.pinbase) & 31, r.randrange(2), edge=r.random() < 0.4,
                         d=self.d4())]
        if k == "delay":
            if r.random() < 0.6:
                return [DELAY(r.choice([0, 1, 2, r.randrange(30), r.randrange(300)]))]
            reg = self.rd()
            return [LDI(reg, r.randrange(40)), DELAYR(reg) | (0x100 if r.random() < 0.1 else 0)]
        if k == "outb_burst":
            p, d = self.pin("out"), self.d4()
            return [OUTB(p, d) for _ in range(r.randrange(2, 6))]
        if k == "inb_burst":
            p, d = self.pin("in"), self.d4()
            return [INB(p, d) for _ in range(r.randrange(2, 6))]
        if k == "fifo":
            c = r.randrange(5)
            if c == 0:
                return [PULL(r.random() < 0.6, self.d4())]
            if c == 1:
                return [PUSH(r.random() < 0.6, self.d4())]
            if c == 2:
                return [MOVR(self.rd(), "TXF")]
            if c == 3:
                return [MOVW("RXF", self.rs())]
            if self.chain_ok:
                return [MOVW("CHAIN", self.rs())]
            return [PUSH(False, self.d4())]
        if k == "ev":
            n = r.randrange(8)
            c = r.randrange(4)
            if c == 0:
                return [EVSET(n, self.d4())]
            if c == 1:
                return [EVCLR(n, self.d4())]
            if c == 2:
                return [EVWAIT(n, r.randrange(2), self.d4())]
            return [EVWAITC(n, self.d4())]
        if k == "halt":
            return [HALT(self.d4())]
        # lrjmp: MOV LR, rs ; RET  -> data-dependent jump anywhere in IMEM
        reg = self.rd()
        return [LDI(reg, r.randrange(DEPTH)), MOVW("LR", reg), RET(self.d4())]
        return out

    def emit(self, blk):
        for it in blk:
            if isinstance(it, tuple) and it[0] == "label":
                self.here(it[1])
            else:
                self.items.append(it)

    def gen(self):
        r = self.rnd
        # prologue: seed a few registers
        for reg in r.sample(GPR_W, r.randrange(0, 4)):
            self.items.append(LDI(reg, r.randrange(512)))
        budget = DEPTH - 2 - 12
        while True:
            blk = self.block()
            n = sum(1 for it in blk if not (isinstance(it, tuple) and it[0] == "label"))
            if len(self.items) + n > budget:
                break
            self.emit(blk)
        # epilogue
        ep = wchoice(r, [(6, "loop"), (2, "halt"), (1, "rand")])
        if ep == "halt":
            self.items.append(HALT(self.d4()))
        if ep == "rand":
            self.items.append(JMP(r.randrange(len(self.items) + 1)))
        else:
            self.items.append(JMP(0))
        # subroutines
        for lab in self.subs:
            if len(self.items) >= DEPTH - 1:
                self.labels[lab] = r.randrange(len(self.items))
                continue
            self.here(lab)
            for _ in range(r.randrange(0, 3)):
                if len(self.items) < DEPTH - 1:
                    self.items.append(self.simple())
            self.items.append(RET(self.d4()))
        while len(self.items) < DEPTH:
            self.items.append(self.simple() if r.random() < 0.5 else JMP(0))
        words = []
        for it in self.items[:DEPTH]:
            words.append(it(self.labels) if callable(it) else it)
        return [w & 0xFFFF for w in words]


def disasm_prog(words):
    return "\n".join("  %02X: %04X  %s" % (a, w, disassemble(w)) for a, w in enumerate(words))


# ---------------------------------------------------------------------------
# Scenario: configuration + programs
# ---------------------------------------------------------------------------
class Scenario(object):
    def __init__(self, rnd, index):
        self.index = index
        r = rnd
        self.cores_used = sorted(r.sample(range(4), wchoice(r, [(2, 1), (2, 2), (1, 3), (3, 4)])))
        self.regs = []                      # (addr, value) host writes in order
        self.progs = {}
        style = {k: r.choice([0.3, 1, 1, 3]) for k in ("loop", "wait", "shift", "fifo", "ev")}
        for c in self.cores_used:
            pb = r.choice([0, 0, 0, r.randrange(32), 16, 8])
            cfg = {}
            cfg[CLKDIV_INT] = wchoice(r, [(5, 0), (3, 1), (2, 2), (1, 3), (0.5, 7), (0.2, 300)])
            cfg[CLKDIV_FRAC] = wchoice(r, [(5, 0), (1, 1), (1, 64), (1, 128), (1, 200), (1, 255)])
            cfg[PINBASE] = pb
            sc = 0
            if r.random() < 0.5: sc |= 1
            if r.random() < 0.5: sc |= 2
            if r.random() < 0.5: sc |= 4
            if r.random() < 0.5: sc |= 8
            sc |= r.choice([0, 0, r.randrange(16), 8, 1, 4]) << 4
            sc |= r.choice([0, 0, r.randrange(16), 8, 1, 4]) << 8
            if r.random() < 0.25: sc |= 1 << 12
            if r.random() < 0.5: sc |= 1 << 13
            cfg[SHIFTCFG] = sc
            if r.random() < 0.8:
                w = r.choice([5, 8, 16, 16, 32, r.randrange(1, 33)])
                cfg[CRC_CFG] = (w - 1) | (32 if r.random() < 0.5 else 0) | (64 if r.random() < 0.5 else 0)
                poly = r.randrange(1 << 32)
                cfg[CRC_POLY_LO] = poly & 0xFFFF
                cfg[CRC_POLY_HI] = poly >> 16
            if r.random() < 0.8:
                cfg[CODEC] = r.randrange(256)
            for off, v in cfg.items():
                if v or r.random() < 0.2:
                    self.regs.append((c * 16 + off, v))
            self.progs[c] = ProgGen(r, pb, style, ((c + 1) % 4) in self.cores_used).gen()
            self.regs.append((c * 16 + CTRL, 0x2))       # RESTART at START_PC 0
            for g in r.sample(GPR_W, r.randrange(0, 3)):
                self.regs.append((c * 16 + DBG_SEL, g))
                self.regs.append((c * 16 + DBG_DATA, r.randrange(65536)))
        own0 = own1 = 0
        for k in range(15):
            o = r.choice(self.cores_used)
            if k < 8:
                own0 |= o << (2 * k)
            else:
                own1 |= o << (2 * (k - 8))
        self.regs += [(PIN_OWNER0, own0), (PIN_OWNER1, own1)]
        if r.random() < 0.4:
            self.regs.append((DIFF_EN, r.randrange(256) & r.randrange(256)))
        if r.random() < 0.5:
            self.regs.append((EVENTS, r.randrange(256)))
        en = 0
        for c in self.cores_used:
            en |= 1 << c
        self.start_mask = en
        self.backdoor_imem = r.random() < 0.75
        self.run_cycles = None              # set by caller
        self.pin_rate = r.choice([0.002, 0.02, 0.1, 0.4])
        self.host_rate = r.choice([0.3, 1, 1, 3])       # host traffic intensity
        self.half = r.choice([4, 4, 4, 5, 6, 9])
        self.diff_en = any(a == DIFF_EN and v for a, v in self.regs)
        self.owner_nonzero = own0 != 0 or own1 != 0

    def cover(self, cov):
        if self.diff_en:
            cov.hit("pins", "diff_en")
        if self.owner_nonzero:
            cov.hit("pins", "owner_nonzero")
        if len(self.cores_used) > 1:
            cov.hit("pins", "multi_core")

    def describe(self):
        lines = ["scenario %d: cores %s start_mask=%x backdoor_imem=%s pin_rate=%s host_rate=%s half=%d"
                 % (self.index, self.cores_used, self.start_mask, self.backdoor_imem,
                    self.pin_rate, self.host_rate, self.half)]
        lines.append("  host writes: " + " ".join("%02X=%04X" % (a, v) for a, v in self.regs))
        for c, w in self.progs.items():
            lines.append(" core %d program:" % c)
            lines.append(disasm_prog(w))
        return "\n".join(lines)


# ---------------------------------------------------------------------------
# Host SPI: transactions -> per-cycle waveforms
# ---------------------------------------------------------------------------
def b_write_reg(a, v):
    return [0x01, a & 0xFF, (v >> 8) & 0xFF, v & 0xFF]


def b_read_reg(a):
    return [0x02, a & 0xFF, 0, 0, 0]


def b_write_imem(core, addr, words):
    b = [0x03, core, addr]
    for w in words:
        b += [(w >> 8) & 0xFF, w & 0xFF]
    return b


def b_read_imem(core, addr, n):
    return [0x04, core, addr, 0] + [0] * (2 * n)


def b_push(core, words):
    b = [0x05, core]
    for w in words:
        b += [(w >> 8) & 0xFF, w & 0xFF]
    return b


def b_pop(core, n):
    return [0x06, core, 0] + [0] * (2 * n)


def b_status():
    return [0x07, 0, 0]


def waveform(data, half, trunc_bits=None):
    """List of (cs_n, sck, mosi, sample) per cycle. `sample` marks the cycle after which MISO
    is sampled (just before SCK rises), as test/pemu_host.py does."""
    wf = [(0, 0, 0, False)] * half
    nbits = 0
    for byte in data:
        for i in range(7, -1, -1):
            if trunc_bits is not None and nbits >= trunc_bits:
                break
            m = (byte >> i) & 1
            wf += [(0, 0, m, False)] * (half - 1) + [(0, 0, m, True)]
            wf += [(0, 1, m, False)] * half
            nbits += 1
    wf += [(0, 0, 0, False)] * half
    wf += [(1, 0, 0, False)] * (2 * half)
    return wf


class HostSched(object):
    """Generates the host SPI pin waveform cycle by cycle, choosing random actions."""

    def __init__(self, rnd, chip, cov, scen, log):
        self.rnd = rnd
        self.chip = chip                    # lock-stepped model (oracle for choosing actions)
        self.cov = cov
        self.scen = scen
        self.log = log
        self.queue = []                     # pending transactions (bytes, trunc, tag)
        self.wf = []
        self.pos = 0
        self.gap = 0
        self.rx_bits = []
        self.cur = None
        self.idle = (1, 0, 0)
        self.mode = "setup"
        self.actions = 0

    def enqueue(self, data, tag, trunc=None):
        self.queue.append((data, trunc, tag))

    def busy(self):
        return self.pos < len(self.wf) or bool(self.queue)

    def pins(self, miso):
        """Called once per cycle with MISO observed after the previous edge."""
        if self.pos < len(self.wf):
            cs, sck, mosi, smp = self.wf[self.pos]
            if self.pos > 0 and self.wf[self.pos - 1][3]:
                self.rx_bits.append(miso)
            self.pos += 1
            if self.pos == len(self.wf):
                self._finish()
            return cs, sck, mosi
        if self.gap > 0:
            self.gap -= 1
            return self.idle
        if not self.queue and self.mode == "run":
            script = getattr(self.scen, "script", None)
            if script is None:
                self._choose()
            elif script:
                gap, data, tag = script.pop(0)
                if gap:
                    self.gap = gap
                    script.insert(0, (0, data, tag))
                    return self.idle
                self.enqueue(data, tag)
        if self.queue:
            data, trunc, tag = self.queue.pop(0)
            half = self.scen.half if self.mode == "run" else 4
            self.wf = waveform(data, half, trunc)
            self.pos = 0
            self.rx_bits = []
            self.cur = (data, trunc, tag)
            self.log.append((self.chip.cycle, tag, data if len(data) <= 12 else data[:12] + ["..."]))
            return self.pins(miso)
        return self.idle

    def _finish(self):
        data, trunc, tag = self.cur
        b = self.rx_bits
        rx = [int("".join(str(x) for x in b[i:i + 8]), 2) for i in range(0, len(b) - 7, 8)]
        self.cov.hit("host", tag)
        self.cov.host_rx(tag, data, rx)
        r = self.rnd
        self.gap = r.choice([0, 1, 3, 10, 30, 100]) if self.mode == "run" else 0
        if self.mode == "run":
            self.gap = int(self.gap / self.scen.host_rate)

    # ---- action menu
    def _choose(self):
        r = self.rnd
        chip = self.chip
        cores = self.scen.cores_used
        c = r.choice(cores) if r.random() < 0.9 else r.randrange(4)
        cs = chip.cores[c]
        self.actions += 1
        a = wchoice(r, [(10, "push"), (8, "pop"), (2, "status"), (3, "rdreg"), (4, "dbg"),
                        (1, "wgpr"), (2, "rdimem"), (1, "events"), (1, "gctrl"), (0.15, "softrst"),
                        (1, "restart"), (0.7, "stop"), (1.5, "step"), (0.6, "cfg"), (0.3, "pins"),
                        (0.5, "drops"), (0.6, "wimem"), (0.3, "junk"), (0.4, "trunc"),
                        (1, "dump")])
        if a == "push":
            if len(cs.txf) >= 4:
                self.cov.hit("host", "push_drop")
            self.enqueue(b_push(c, [r.randrange(65536) for _ in range(r.randrange(1, 4))]), "push")
        elif a == "pop":
            self.enqueue(b_pop(c, r.randrange(1, 4)), "pop")
        elif a == "status":
            self.enqueue(b_status(), "status")
        elif a == "rdreg":
            addr = r.choice([c * 16 + r.randrange(16), 0x40 + r.randrange(8), r.randrange(256)])
            self.enqueue(b_read_reg(addr), "rdreg")
        elif a == "dbg":
            self.enqueue(b_write_reg(c * 16 + DBG_SEL, r.randrange(16)), "wreg")
            self.enqueue(b_read_reg(c * 16 + DBG_DATA), "rdreg")
        elif a == "wgpr":
            self.enqueue(b_write_reg(c * 16 + DBG_SEL, r.choice(GPR_W + [8, 12])), "wreg")
            self.enqueue(b_write_reg(c * 16 + DBG_DATA, r.randrange(65536)), "wgpr")
        elif a == "rdimem":
            self.enqueue(b_read_imem(c, r.randrange(DEPTH), r.randrange(1, 4)),
                         "rdimem_run" if cs.en else "rdimem")
            if cs.en:
                self.cov.hit("clk", "steal")
        elif a == "events":
            self.enqueue(b_write_reg(EVENTS, r.randrange(256)), "events")
        elif a == "gctrl":
            v = r.randrange(16) | (r.randrange(16) << 4 if r.random() < 0.5 else 0)
            self.enqueue(b_write_reg(GCTRL, v), "gctrl")
        elif a == "softrst":
            self.enqueue(b_write_reg(GCTRL, 0x100 | (self.scen.start_mask if r.random() < 0.7 else 0)),
                         "softrst")
        elif a == "restart":
            sp = r.choice([0, 0, r.randrange(DEPTH)])
            self.enqueue(b_write_reg(c * 16 + CTRL, (sp << 8) | 2 | (1 if r.random() < 0.8 else 0)),
                         "restart")
        elif a == "stop":
            self.enqueue(b_write_reg(c * 16 + CTRL, cs.start_pc << 8), "stop")
        elif a == "step":
            if cs.en and r.random() < 0.5:
                self.enqueue(b_write_reg(c * 16 + CTRL, cs.start_pc << 8), "stop")
            for _ in range(r.randrange(1, 5)):
                self.enqueue(b_write_reg(c * 16 + CTRL, (cs.start_pc << 8) | 4 |
                                         (2 if r.random() < 0.1 else 0)), "step")
            if r.random() < 0.7:
                self.enqueue(b_write_reg(c * 16 + CTRL, (cs.start_pc << 8) | 1), "start")
        elif a == "cfg":
            off = r.choice([CLKDIV_INT, CLKDIV_FRAC, PINBASE, SHIFTCFG, CRC_POLY_LO, CRC_POLY_HI,
                            CRC_CFG, CODEC, 13, 14, 15])
            v = r.randrange(65536)
            if off == CLKDIV_INT:
                v = r.choice([0, 1, 2, 3])
            self.enqueue(b_write_reg(c * 16 + off, v), "cfg")
        elif a == "pins":
            self.enqueue(b_write_reg(r.choice([PIN_OWNER0, PIN_OWNER1, DIFF_EN]), r.randrange(65536)),
                         "pins")
        elif a == "drops":
            self.enqueue(b_push(c, [r.randrange(65536) for _ in range(r.randrange(3, 7))]), "push")
            self.enqueue(b_read_reg(c * 16 + TXF_DROPS), "rdreg")
            if r.random() < 0.5:
                self.enqueue(b_write_reg(c * 16 + TXF_DROPS, 0), "wreg")
        elif a == "wimem":
            # spec: stop the core while its IMEM is written
            words = [ProgGen(r, cs.pinbase, {}).simple() for _ in range(r.randrange(1, 4))]
            self.enqueue(b_write_reg(c * 16 + CTRL, cs.start_pc << 8), "stop")
            self.enqueue(b_write_imem(c, r.randrange(DEPTH), words), "wimem")
            self.enqueue(b_write_reg(c * 16 + CTRL, (cs.start_pc << 8) | 2 | 1), "restart")
        elif a == "junk":
            self.enqueue([r.choice([0x00, 0x08, 0x55, 0xFF, r.randrange(256)])] +
                         [r.randrange(256) for _ in range(r.randrange(4))], "junk")
        elif a == "trunc":
            gen = r.choice([lambda: b_write_reg(c * 16 + DBG_SEL, r.randrange(16)),
                            lambda: b_pop(c, 2), lambda: b_push(c, [1, 2]),
                            lambda: b_read_imem(c, 0, 2), lambda: b_read_reg(c * 16 + STATUS)])
            data = gen()
            self.enqueue(data, "trunc", trunc=r.randrange(1, 8 * len(data)))
        elif a == "dump":
            # full internal-state readback of one core through SPI
            self.enqueue(b_read_reg(c * 16 + STATUS), "rdreg")
            for sel in range(16):
                self.enqueue(b_write_reg(c * 16 + DBG_SEL, sel), "wreg")
                self.enqueue(b_read_reg(c * 16 + DBG_DATA), "rdreg")
            self.cov.hit("host", "dump")


class PinStim(object):
    def __init__(self, rnd, rate):
        self.rnd = rnd
        self.rate = rate
        self.ui_low = rnd.randrange(32)
        self.uio_ext = rnd.randrange(256)

    def next(self, uio_out, uio_oe):
        r = self.rnd
        if r.random() < self.rate:
            self.ui_low ^= 1 << r.randrange(5)
        if r.random() < self.rate:
            self.uio_ext ^= 1 << r.randrange(8)
        if r.random() < self.rate * 0.05:
            self.ui_low = r.randrange(32)
            self.uio_ext = r.randrange(256)
        return self.ui_low, (uio_out & uio_oe) | (self.uio_ext & ~uio_oe & 0xFF)


# ---------------------------------------------------------------------------
# Coverage (collected from the model)
# ---------------------------------------------------------------------------
SYS_NAMES = ["NOP", "HALT", "RET", "PULL", "PUSH", "EVSET", "EVCLR", "EVWAIT", "EVWAITC"]
ALU_NAMES = ["MOV", "ADD", "SUB", "AND", "OR", "XOR", "NOT", "SHL", "SHR", "CMP", "TST", "SWAPB",
             "BREV", "ADC", "SBC", "rsvd15"]
CC_NAMES = ["AL", "Z", "NZ", "C", "NC", "TXNE", "RXNF", "OCZ", "ICZ", "S", "E"]
PIN_NAMES = ["CLR", "SET", "TGL", "HIZ", "DRV", "OUTB", "INB", "TSTB"]
BIT_NAMES = ["BTST", "BSET", "BCLR", "BINV", "SHLI", "SHRI", "ROLI", "RORI"]
SPR_NAMES = ["PINS", "PINDIR", "OUTMASK", "OSR", "ISR", "TXF", "RXF", "CRC_LO", "CRC_HI",
             "TIMESTAMP", "EVENTS", "PINBASE", "FLAGS", "COREID", "COUNTS", "LR", "CHAIN"]


def coverage_goals():
    g = {}
    g["op"] = ["%X" % i for i in range(16)]
    g["sys"] = SYS_NAMES + ["PULL_nb", "PUSH_nb", "rsvd"]
    g["alu"] = ALU_NAMES
    g["jmp"] = ["%s_%s" % (n, t) for n in CC_NAMES for t in ("T", "N")
                if not (n == "AL" and t == "N")] + ["rsvd_N"]
    g["djnz"] = ["DJNZ_T", "DJNZ_N", "CALL"]
    g["pin"] = PIN_NAMES + ["pin>=15"]
    g["bit"] = BIT_NAMES + ["shift_n0"]
    g["wait"] = ["%s%d%s_%s" % ("E" if e else "L", l, "T" if t else "", o)
                 for e in (0, 1) for l in (0, 1) for t in (0, 1)
                 for o in (("first", "later", "timeout") if t else ("first", "later"))
                 if not (e and o == "first")]
    g["delay"] = ["DELAY", "DELAYR", "DELAYR_f1"]
    g["crc"] = ["CRCINIT", "CRCC", "STUFFRST", "CRCR_rsvd"]
    g["movs_r"] = SPR_NAMES + ["rsvd"]
    g["movs_w"] = SPR_NAMES + ["rsvd"]
    g["stall"] = ["WAIT", "EVWAIT", "EVWAITC", "PULL", "PUSH", "MOV_TXF", "MOV_RXF", "CHAIN",
                  "CHAIN_hostconflict", "OUTB_autopull", "INB_autopush"]
    g["outb"] = ["msb", "lsb", "nrzi", "stuff0_ins", "stuff1_ins", "opendrain", "crc_auto",
                 "autopull", "empty_osr"]
    g["inb"] = ["msb", "lsb", "nrzi", "destuff0", "destuff1", "destuff_err", "crc_auto",
                "autopush", "icount_sat"]
    g["crcmode"] = ["normal", "reflect", "w<16", "w>16"]
    g["clk"] = ["div1", "divN", "frac", "step_tick", "steal"]
    g["host"] = ["wreg", "rdreg", "wimem", "rdimem", "rdimem_run", "push", "pop", "status",
                 "junk", "trunc", "events", "gctrl", "softrst", "restart", "stop", "step",
                 "start", "cfg", "pins", "wgpr", "dump", "push_drop", "pop_empty", "pop_data"]
    g["pins"] = ["diff_en", "owner_nonzero", "multi_core"]
    g["directed"] = list(DIRECTED_NAMES)
    return g


DIRECTED_NAMES = ["stuff_run_wrap", "imem_read_steal", "imem_write_live", "restart_cycle",
                  "crc_raw_write", "single_step", "gctrl_priority", "evwaitc_tie", "chain_vs_host",
                  "osr_drain"]


class Coverage(object):
    def __init__(self, include_directed=False):
        self.goals = coverage_goals()
        if not include_directed:
            del self.goals["directed"]
        self.bins = {k: {} for k in self.goals}
        self.prev_wait = [0, 0, 0, 0]

    def hit(self, grp, name, n=1):
        b = self.bins.setdefault(grp, {})
        b[name] = b.get(name, 0) + n

    def host_rx(self, tag, data, rx):
        if tag == "pop" and len(rx) >= 5:
            self.hit("host", "pop_data" if any(rx[3:]) else "pop_empty")

    def summary(self):
        lines = []
        tot_g = tot_h = 0
        for grp, names in self.goals.items():
            b = self.bins.get(grp, {})
            hit = [n for n in names if b.get(n)]
            miss = [n for n in names if not b.get(n)]
            tot_g += len(names)
            tot_h += len(hit)
            lines.append("  %-8s %3d/%-3d %5.1f%%%s" % (grp, len(hit), len(names),
                                                       100.0 * len(hit) / len(names),
                                                       ("  missing: " + " ".join(miss)) if miss else ""))
        lines.insert(0, "functional coverage: %d/%d bins (%.1f%%)" % (tot_h, tot_g, 100.0 * tot_h / tot_g))
        return "\n".join(lines)

    def missing(self):
        return {g: [n for n in ns if not self.bins.get(g, {}).get(n)] for g, ns in self.goals.items()}

    # ---- model instrumentation
    def attach(self, chip):
        cov = self
        chip.trace = self._trace
        core_cls = type(chip.cores[0])
        if getattr(core_cls, "_cov_wrapped", False):
            core_cls._cov = cov
            return
        core_cls._cov_wrapped = True
        core_cls._cov = cov
        o_outb, o_inb, o_movs, o_tick = core_cls._outb, core_cls._inb, core_cls._movs, core_cls.tick

        def _outb(self, phys):
            cv = core_cls._cov
            sc, cd = self.shiftcfg, self.codec
            n = ((cd >> 5) & 7) + 1
            stuffing = (cd & 4) and self.run == n
            empty = self.ocount == 0 and not (sc & 4)
            ok = o_outb(self, phys)
            if not ok:
                cv.hit("stall", "OUTB_autopull")
                return ok
            cv.hit("outb", "lsb" if sc & 1 else "msb")
            if cd & 1: cv.hit("outb", "nrzi")
            if stuffing: cv.hit("outb", "stuff1_ins" if cd & 16 else "stuff0_ins")
            if sc & (1 << 12): cv.hit("outb", "opendrain")
            if (sc & (1 << 13)) and not stuffing:
                cv.hit("outb", "crc_auto")
                cv._crcmode(self)
            if (sc & 4) and not stuffing: cv.hit("outb", "autopull")
            if empty and not stuffing: cv.hit("outb", "empty_osr")
            return ok

        def _inb(self, sample):
            cv = core_cls._cov
            sc, cd = self.shiftcfg, self.codec
            n = ((cd >> 5) & 7) + 1
            dis = (cd & 8) and self.run == n
            e0, ic = self.e, self.icount
            ok = o_inb(self, sample)
            if not ok:
                cv.hit("stall", "INB_autopush")
                return ok
            cv.hit("inb", "lsb" if sc & 2 else "msb")
            if cd & 2: cv.hit("inb", "nrzi")
            if dis:
                cv.hit("inb", "destuff1" if cd & 16 else "destuff0")
                if self.e and not e0: cv.hit("inb", "destuff_err")
            else:
                if sc & (1 << 13):
                    cv.hit("inb", "crc_auto")
                    cv._crcmode(self)
                if (sc & 8) and self.icount == 0: cv.hit("inb", "autopush")
                if ic == 16: cv.hit("inb", "icount_sat")
            return ok

        def _movs(self, w, rr, spr, ctx):
            ok = o_movs(self, w, rr, spr, ctx)
            if not ok and w and spr == 16 and ctx.host_push_core == (self.idx + 1) % 4 \
                    and ctx.tx_lvl[(self.idx + 1) % 4] < 4:
                core_cls._cov.hit("stall", "CHAIN_hostconflict")
            return ok

        def tick(self, ctx):
            cv = core_cls._cov
            if self.en:
                cv.hit("clk", "divN" if self.clkdiv_int > 1 else "div1")
                if self.clkdiv_frac:
                    cv.hit("clk", "frac")
            else:
                cv.hit("clk", "step_tick")
            return o_tick(self, ctx)

        core_cls._outb, core_cls._inb, core_cls._movs, core_cls.tick = _outb, _inb, _movs, tick

    def _crcmode(self, c):
        self.hit("crcmode", "reflect" if c.crc_cfg & 32 else "normal")
        w = c.crc_width
        if w < 16: self.hit("crcmode", "w<16")
        if w > 16: self.hit("crcmode", "w>16")

    def _trace(self, cycle, k, pc, ins, done):
        c = None
        op = ins >> 12
        h = self.hit
        first = not self.prev_wait[k]
        self.prev_wait[k] = 0 if done else 1
        if done:
            h("op", "%X" % op)
        if op == 0:
            sub = (ins >> 8) & 15
            if not done:
                h("stall", {3: "PULL", 4: "PUSH", 7: "EVWAIT", 8: "EVWAITC"}.get(sub, "?"))
            elif sub < 9:
                nm = SYS_NAMES[sub]
                if sub in (3, 4) and not ins & 0x80:
                    nm += "_nb"
                h("sys", nm)
            else:
                h("sys", "rsvd")
        elif op == 3 and done:
            h("alu", ALU_NAMES[(ins >> 2) & 15])
        elif op == 4:
            cc = (ins >> 8) & 15
            from_chip = self._chip.cores[k].pc
            tgt = ins & P.PC_MASK
            taken = from_chip == tgt and tgt != ((pc + 1) & P.PC_MASK)
            nottaken = from_chip == ((pc + 1) & P.PC_MASK) and tgt != from_chip
            nm = CC_NAMES[cc] if cc <= 10 else "rsvd"
            if taken: h("jmp", nm + "_T")
            if nottaken: h("jmp", nm + "_N")
        elif op == 5 and done:
            if ins & 0x100:
                h("djnz", "CALL")
            else:
                h("djnz", "DJNZ_T" if self._chip.cores[k].r[(ins >> 9) & 7] else "DJNZ_N")
        elif op == 6 and done:
            h("pin", PIN_NAMES[(ins >> 9) & 7])
            if ((self._chip.cores[k].pinbase + ((ins >> 4) & 31)) & 31) >= 15:
                h("pin", "pin>=15")
        elif op == 7:
            e, l, t = (ins >> 11) & 1, (ins >> 10) & 1, (ins >> 4) & 1
            nm = "%s%d%s" % ("E" if e else "L", l, "T" if t else "")
            if not done:
                h("stall", "WAIT")
            else:
                cc = self._chip.cores[k].c
                h("wait", nm + ("_timeout" if (t and cc) else ("_first" if first else "_later")))
        elif op == 8:
            h("delay", "DELAY")
        elif op == 9:
            h("delay", "DELAYR_f1" if ins & 0x100 else "DELAYR")
        elif op == 0xA:
            s = (ins >> 8) & 15
            h("crc", ["CRCINIT", "CRCC", "STUFFRST"][s] if s < 3 else "CRCR_rsvd")
        elif op == 0xB:
            w, spr = (ins >> 11) & 1, (ins >> 3) & 31
            nm = SPR_NAMES[spr] if spr <= 16 else "rsvd"
            if done:
                h("movs_w" if w else "movs_r", nm)
            else:
                h("stall", {5: "MOV_TXF", 6: "MOV_RXF", 16: "CHAIN"}.get(spr, "?"))
        elif op == 0xD and done:
            f, n = (ins >> 6) & 7, (ins >> 2) & 15
            h("bit", BIT_NAMES[f])
            if f >= 4 and n == 0:
                h("bit", "shift_n0")


# ---------------------------------------------------------------------------
# Model-only smoke run (no simulator): python test/diff_gen.py [seed] [scenarios] [cycles]
# ---------------------------------------------------------------------------
def model_only(seed, nscen, cycles):
    rnd = random.Random(seed)
    cov = Coverage()
    chip = P.Chip()
    cov._chip = chip
    cov.attach(chip)
    for i in range(nscen):
        scen = Scenario(rnd, i)
        scen.cover(cov)
        log = []
        host = HostSched(rnd, chip, cov, scen, log)
        stim = PinStim(rnd, scen.pin_rate)
        for _ in range(5):
            chip.step(0x80, 0, 0)
        for c, w in scen.progs.items():
            chip.load_imem(c, w)
        for a, v in scen.regs:
            host.enqueue(b_write_reg(a, v), "wreg")
        host.enqueue(b_write_reg(GCTRL, scen.start_mask), "gctrl")
        uo, uio, oe = chip.outputs
        n = 0
        while host.busy():
            cs, sck, mosi = host.pins(uo >> 7)
            ui_low, uio_in = stim.next(uio, oe)
            uo, uio, oe = chip.step(ui_low | (mosi << 5) | (sck << 6) | (cs << 7), uio_in)
            n += 1
        host.mode = "run"
        for _ in range(cycles):
            cs, sck, mosi = host.pins(uo >> 7)
            ui_low, uio_in = stim.next(uio, oe)
            uo, uio, oe = chip.step(ui_low | (mosi << 5) | (sck << 6) | (cs << 7), uio_in)
    return cov


if __name__ == "__main__":
    s = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    ns = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    cy = int(sys.argv[3]) if len(sys.argv) > 3 else 20000
    import time
    t = time.time()
    cv = model_only(s, ns, cy)
    print(cv.summary())
    print("%.1fs" % (time.time() - t))


# ---------------------------------------------------------------------------
# Directed lock-step scenarios (the spec ambiguities, run cycle-exact against the model)
# ---------------------------------------------------------------------------
class Directed(object):
    backdoor_imem = True
    pin_rate = 0.05
    host_rate = 1
    half = 4
    diff_en = False
    owner_nonzero = False

    def __init__(self, index, name, progs, regs, script, start_mask=None):
        self.index = index
        self.name = name
        self.progs = {k: (list(w) + [JMP(0)] * DEPTH)[:DEPTH] for k, w in progs.items()}
        self.cores_used = sorted(self.progs)
        self.regs = regs
        self.script = script
        self.start_mask = sum(1 << k for k in self.cores_used) if start_mask is None else start_mask
        self.seed = None

    def cover(self, cov):
        cov.hit("directed", self.name)

    def describe(self):
        lines = ["directed scenario %d: %s cores %s" % (self.index, self.name, self.cores_used),
                 "  host writes: " + " ".join("%02X=%04X" % (a, v) for a, v in self.regs)]
        for c, w in self.progs.items():
            lines.append(" core %d program:" % c)
            lines.append(disasm_prog(w[:16]))
        return "\n".join(lines)


def directed_scenarios(rnd):
    S = []
    W = b_write_reg

    def gap():
        return rnd.choice([0, 1, 2, 5, 13, 40])

    # 1. stuffing run counter beyond N (CODEC N lowered mid-run) -> counter width/wrap
    sc = []
    for i in range(40):
        sc.append((rnd.randrange(0, 40), W(0x09, rnd.choice([0xE4, 0x24, 0x04, 0xF4, 0x34, 0xEC])), "cfg"))
    S.append(Directed(len(S), "stuff_run_wrap",
                      {0: [DRV(0), LDI(0, 0), ALU("NOT", 0, 0), MOVW("OSR", 0)] + [OUTB(0)] * 12
                       + [INB(0), INB(16), JMP(3)]},
                      [(0x05, 0x0001), (0x09, 0x00E4), (0x00, 0x0002)], sc))
    # 2. IMEM readback of a running core: steal count and divider freeze
    sc = []
    for div, frac in ((1, 0), (3, 77), (2, 128), (1, 200)):
        sc.append((0, W(0x02, div), "cfg"))
        sc.append((0, W(0x03, frac), "cfg"))
        for n in (1, 2, 3, 0):
            sc.append((gap(), b_read_imem(0, rnd.randrange(4), n), "rdimem_run"))
            sc.append((gap(), b_read_reg(0x01), "rdreg"))
    S.append(Directed(len(S), "imem_read_steal",
                      {0: [DRV(0), TGL(0), TGL(8), JMP(1)]}, [(0x00, 0x0002)], sc))
    # 3. IMEM write into a running core: visibility latency
    sc = []
    for i in range(16):
        sc.append((gap(), b_write_imem(0, 2, [rnd.choice([SET(8), CLR(8), TGL(9), NOP()])]), "wimem"))
        if i % 4 == 3:
            sc.append((gap(), W(0x02, rnd.choice([0, 1, 2, 3])), "cfg"))
    S.append(Directed(len(S), "imem_write_live",
                      {0: [SET(8), NOP(), CLR(8), TGL(10), JMP(0)]}, [(0x00, 0x0002)], sc))
    # 4. RESTART / soft reset while every instruction has side effects
    sc = []
    for i in range(60):
        c = rnd.randrange(3)
        if c == 0:
            sc.append((gap(), W(0x00, 0x0003), "restart"))
        elif c == 1:
            sc.append((gap(), W(0x44, 0x100 | rnd.choice([0, 3, 3, 3, 1])), "softrst"))
        else:
            sc.append((gap(), b_push(rnd.randrange(2), [rnd.randrange(65536)]), "push"))
        if i % 5 == 0:
            sc.append((gap(), b_pop(0, 2), "pop"))
            sc.append((0, W(0x44, 0x3), "gctrl"))
    side = [ADDI(0, 1), EVSET(1), ADDI(0, 1), PULL(False), ADDI(0, 1), PUSH(False), ADDI(0, 1),
            MOVW("CHAIN", 0), ADDI(1, 3), EVCLR(1), ADDI(0, 1), ADDI(1, 1), TGL(8), JMP(0)]
    S.append(Directed(len(S), "restart_cycle",
                      {0: side, 1: [MOVR(2, "TXF"), ADDI(3, 1), TGL(9), JMP(0)]},
                      [(0x40, 0x0000), (0x41, 0x0004), (0x00, 0x0002), (0x10, 0x0002)], sc))
    # 5. CRC_LO/HI raw writes vs. width mask
    prog = [MOVW("CRC_HI", 0), MOVW("CRC_LO", 0), MOVR(1, "CRC_HI"), MOVR(2, "CRC_LO"),
            0xA100, 0xA100, ALU("NOT", 6, 0), MOVW("FLAGS", 6), 0xA100, 0xA100, 0xA100,
            MOVR(3, "CRC_HI"), MOVR(4, "CRC_LO"), 0xA000, MOVR(5, "CRC_LO"), HALT()]
    sc = []
    for cfg in (0x07, 0x27, 0x47, 0x67, 0x0F, 0x1F, 0x3F, 0x00, 0x2F, 0x3F, 0x24, 0x31):
        sc += [(0, W(0x08, cfg), "cfg"), (0, W(0x06, rnd.randrange(65536)), "cfg"),
               (0, W(0x07, rnd.randrange(65536)), "cfg"),
               (0, W(0x0A, 0), "wreg"), (0, W(0x0B, rnd.randrange(65536)), "wgpr"),
               (0, W(0x00, 0x0003), "restart"), (60, b_status(), "status")]
        for sel in (1, 2, 3, 4, 5, 10, 11):
            sc += [(0, W(0x0A, sel), "wreg"), (0, b_read_reg(0x0B), "rdreg")]
    S.append(Directed(len(S), "crc_raw_write", {0: prog}, [(0x00, 0x0002)], sc))
    # 6. single-step through delays / waits / restart+step
    sc = []
    for i in range(30):
        v = 0x0004 | (0x0002 if rnd.random() < 0.15 else 0)
        sc.append((gap(), W(0x00, v), "step"))
        if i % 7 == 6:
            sc.append((gap(), b_read_reg(0x01), "rdreg"))
    S.append(Directed(len(S), "single_step",
                      {0: [DELAY(3), TGL(8, 2), LDI(7, 3), WAIT(16, 1, timeout=True, d=1),
                           DELAYR(7), HALT(2), JMP(0)]}, [(0x00, 0x0002)], sc, start_mask=0))
    # 7. GCTRL set+clear of the same core, soft reset + set
    sc = []
    for i in range(20):
        sc.append((gap(), W(0x44, rnd.choice([0x11, 0x33, 0xFF, 0x1F0, 0x10F, 0x1FF, 0x0F,
                                              0x21, 0x00, 0xF0])), "gctrl"))
        sc.append((gap(), b_read_reg(0x44), "rdreg"))
    S.append(Directed(len(S), "gctrl_priority",
                      {k: [TGL(8 + k), ADDI(0, 1), JMP(0)] for k in range(4)},
                      [(0x41, 0x00E4)] + [(k * 16, 2) for k in range(4)], sc))
    # 8. EVWAITC ties between all four cores
    sc = []
    for i in range(30):
        sc.append((gap(), W(0x43, rnd.choice([0x04, 0x04, 0x05, 0xFF, 0x00])), "events"))
    S.append(Directed(len(S), "evwaitc_tie",
                      {k: [EVWAITC(2), ADDI(0, 1), TGL(8 + k), JMP(0)] for k in range(4)},
                      [(0x41, 0x00E4)] + [(k * 16, 2) for k in range(4)], sc))
    # 9. CHAIN into a TX FIFO the host is pushing into
    sc = []
    for i in range(30):
        sc.append((gap(), b_push(1, [rnd.randrange(65536) for _ in range(rnd.randrange(1, 4))]), "push"))
        if i % 6 == 0:
            sc.append((gap(), b_read_reg(0x1C), "rdreg"))
    S.append(Directed(len(S), "chain_vs_host",
                      {0: [MOVW("CHAIN", 0), ADDI(0, 1), JMP(0)],
                       1: [MOVR(1, "TXF"), TGL(9), JMP(0)]},
                      [(0x12, 5), (0x00, 2), (0x10, 2)], sc))
    # 10. OUTB past the end of the OSR (ocount == 0, no autopull) must emit 0s even when stray
    #     OSR bits remain (LSB-first loads are not masked to PULL_THRESH)
    sc = []
    for i in range(16):
        sc.append((0, W(0x05, rnd.choice([0x41, 0x31, 0x01, 0x40, 0xF1, 0x1041])), "cfg"))
        sc.append((0, W(0x0A, 0), "wreg"))
        sc.append((0, W(0x0B, rnd.randrange(65536)), "wgpr"))
        sc.append((0, W(0x00, 0x0003), "restart"))
        sc.append((rnd.randrange(60, 200), b_status(), "status"))
    S.append(Directed(len(S), "osr_drain",
                      {0: [DRV(0), MOVW("OSR", 0)] + [OUTB(0)] * 20 + [HALT()]},
                      [(0x00, 0x0002)], sc, start_mask=0))
    return S


def SHLI_(rd, n):
    return BIT(4, rd, n)
