# SPDX-License-Identifier: Apache-2.0
"""Differential (lock-step) verification: RTL vs. the cycle-accurate golden model.

Every clock the same (ui_in, uio_in, rst_n) is applied to the RTL and to
model/pemu_iss.py:Chip.step(); uo_out, uio_out and uio_oe must agree exactly in every
cycle. Host traffic goes through the SPI pins on both sides; random stimulus is applied
to ui[4:0] and to uio pins the chip is not driving (driven uio pins loop back, like a pad).
Internal state (all architectural registers of every core, FIFO levels, events, ...) is
also compared through hierarchical references every PEMU_CHECK_EVERY cycles, and the
random host traffic regularly dumps every core's state through SPI debug reads (which is
then compared at the MISO pin).

Run (from test/):   make diff                 (see verif/README.md)
Environment:
  PEMU_SEED          master seed (default: random, always printed)
  PEMU_SCEN_SEED     run exactly one scenario with this scenario seed (repro)
  PEMU_SCENARIOS     number of random scenarios (default 8)
  PEMU_CYCLES        run-phase cycles per scenario (default 6000)
  PEMU_CHECK_EVERY   backdoor internal-state compare period in cycles (default 64)
"""

import os
import random
import time

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge

import diff_gen as G
from diff_gen import P

ENV = os.environ


class Mismatch(AssertionError):
    pass


def _int(v):
    try:
        return int(v)
    except ValueError:
        return None


class RtlView(object):
    """Hierarchical (backdoor) access to RTL state for checks and debug dumps."""

    def __init__(self, dut):
        top = dut.user_project
        self.top = top
        self.cores = [top.g_core[k].u_core for k in range(4)]
        self.txf = [top.g_core[k].u_txf for k in range(4)]
        self.rxf = [top.g_core[k].u_rxf for k in range(4)]
        self.imem = [top.g_core[k].u_imem for k in range(4)]
        self.regs = top.u_regs

    def core_state(self, k):
        u = self.cores[k]
        d = {}
        rfv = _int(u.rfv.value)
        for i in range(8):
            d["r%d" % i] = None if rfv is None else (rfv >> (16 * i)) & 0xFFFF
        for name in ("pc", "fz", "fc", "fs", "fe", "lr", "osr", "ocnt", "isr", "icnt", "crc",
                     "run", "last", "ntx", "nrx", "dly", "waiting", "outmask", "pin_out",
                     "pin_oe", "en", "pinbase", "div_cnt", "div_acc", "drops", "prev",
                     "step_pend"):
            d[name] = _int(getattr(u, name).value)
        d["txf_level"] = _int(self.txf[k].cnt.value)
        d["rxf_level"] = _int(self.rxf[k].cnt.value)
        return d

    def write_imem(self, k, words):
        m = self.imem[k]
        for i, w in enumerate(words):
            try:
                m.g_word[i].word.value = w
            except AttributeError:            # PEMU_IMEM_FF build
                m.mem[i].value = w


def model_core_state(c):
    d = {"r%d" % i: c.r[i] for i in range(8)}
    d.update(pc=c.pc, fz=c.z, fc=c.c, fs=c.s, fe=c.e, lr=c.lr, osr=c.osr, ocnt=c.ocount,
             isr=c.isr, icnt=c.icount, crc=c.crc, run=c.run, last=c.last, ntx=c.nrzi_tx,
             nrx=c.nrzi_rx, dly=c.dly, waiting=c.waiting, outmask=c.outmask, pin_out=c.out,
             pin_oe=c.oe, en=c.en, pinbase=c.pinbase, div_cnt=c.div_cnt, div_acc=c.div_acc,
             drops=c.tx_drops, txf_level=len(c.txf), rxf_level=len(c.rxf))
    return d


# fields compared by the backdoor check ("last" only matters while run != 0;
# "prev"/"step_pend" are implementation details with different encodings)
CHECK_FIELDS = ["pc", "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "fz", "fc", "fs", "fe",
                "lr", "osr", "ocnt", "isr", "icnt", "crc", "run", "ntx", "nrx", "dly",
                "waiting", "outmask", "pin_out", "pin_oe", "en", "pinbase", "div_cnt",
                "div_acc", "drops", "txf_level", "rxf_level"]


class LockStep(object):
    def __init__(self, dut, chip, cov):
        self.dut = dut
        self.chip = chip
        self.cov = cov
        self.rtl = RtlView(dut)
        self.cycles = 0
        self.check_every = int(ENV.get("PEMU_CHECK_EVERY", "64"))
        self.scen = None
        self.log = []
        self.hist = []                     # recent (cycle, ui, uio, rst, outputs)
        self.out = (0, 0, 0)

    async def step(self, ui, uio, rst=1):
        dut = self.dut
        dut.ui_in.value = ui
        dut.uio_in.value = uio
        dut.rst_n.value = rst
        exp = self.chip.step(ui, uio, rst)
        await FallingEdge(dut.clk)
        got = (_int(dut.uo_out.value), _int(dut.uio_out.value), _int(dut.uio_oe.value))
        self.cycles += 1
        self.hist.append((self.chip.cycle, ui, uio, rst, exp))
        if len(self.hist) > 40:
            del self.hist[0]
        if got != exp:
            self.fail("pin mismatch", exp=exp, got=got)
        if rst and self.cycles % self.check_every == 0:
            self.check_state()
        self.out = exp
        return exp

    def check_state(self, where="periodic"):
        chip = self.chip
        diffs = []
        for k in range(4):
            r = self.rtl.core_state(k)
            m = model_core_state(chip.cores[k])
            for f in CHECK_FIELDS:
                if r[f] != m[f]:
                    diffs.append("core%d.%s rtl=%s model=%s" % (k, f, _h(r[f]), _h(m[f])))
            if m["run"] and r["last"] != m["last"]:
                diffs.append("core%d.last rtl=%s model=%s" % (k, r["last"], m["last"]))
        ev = _int(self.rtl.regs.events.value)
        if ev != chip.events:
            diffs.append("events rtl=%s model=%s" % (_h(ev), _h(chip.events)))
        ts = _int(self.rtl.regs.timestamp.value)
        if ts != chip.timestamp:
            diffs.append("timestamp rtl=%s model=%s" % (_h(ts), _h(chip.timestamp)))
        if diffs:
            self.fail("internal state mismatch (%s): " % where + "; ".join(diffs))

    def fail(self, what, exp=None, got=None):
        chip = self.chip
        lines = ["", "=" * 78, "MISMATCH: %s at model cycle %d (lock-step cycle %d)"
                 % (what, chip.cycle, self.cycles)]
        if exp is not None:
            lines.append("  expected (model) uo=%s uio_out=%s uio_oe=%s" % tuple(_h(x) for x in exp))
            lines.append("  got      (RTL)   uo=%s uio_out=%s uio_oe=%s" % tuple(_h(x) for x in got))
        lines.append("  seeds: master=%s scenario=%s" % (ENV.get("_PEMU_SEED"), getattr(self.scen, "seed", None)))
        lines.append("  last cycles (cycle ui uio rst -> model outputs):")
        for cy, ui, uio, rst, o in self.hist[-16:]:
            lines.append("    %7d ui=%02X uio=%02X rst=%d -> %s" % (cy, ui, uio, rst, " ".join(_h(x) for x in o)))
        lines.append("  recent host transactions (cycle, tag, bytes):")
        for e in self.log[-12:]:
            lines.append("    %s" % (e,))
        for k in range(4):
            m = model_core_state(chip.cores[k])
            r = self.rtl.core_state(k)
            lines.append("  core %d  model.core_state: %s" % (k, chip.core_state(k)))
            lines.append("          field   model  rtl")
            for f in sorted(set(m) | set(r)):
                mark = "  <==" if f in m and f in r and m[f] != r[f] else ""
                lines.append("          %-9s %-8s %-8s%s" % (f, _h(m.get(f)), _h(r.get(f)), mark))
        if self.scen is not None:
            lines.append(self.scen.describe())
        lines.append("=" * 78)
        msg = "\n".join(lines)
        fn = ENV.get("PEMU_MISMATCH_LOG") or os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "diff_mismatch_%s.log" % ENV.get("_PEMU_SEED"))
        with open(fn, "w") as f:
            f.write(msg + "\n")
        self.dut._log.error(msg)
        raise Mismatch(what)


def _h(v):
    return "X" if v is None else ("%X" % v if isinstance(v, int) else str(v))


async def run_scenario(ls, srnd, scen, cycles):
    chip = ls.chip
    cov = ls.cov
    ls.scen = scen
    ls.log = []
    scen.cover(cov)
    host = G.HostSched(srnd, chip, cov, scen, ls.log)
    stim = G.PinStim(srnd, scen.pin_rate)
    # reset (random length, random pins incl. host pins idle)
    wild = srnd.random() < 0.3              # reset with arbitrary host pins (SCK high, CS low)
    for _ in range(srnd.randrange(2, 8)):
        await ls.step(srnd.randrange(256) if wild else 0x80 | srnd.randrange(32),
                      srnd.randrange(256), 0)
    if wild:                                # let the host lines settle idle before the setup
        for _ in range(4):
            await ls.step(0x80, 0)
    # IMEM: clear all cores by backdoor, then load programs by backdoor or through SPI
    for k in range(4):
        w = scen.progs.get(k, [0] * G.DEPTH) if scen.backdoor_imem else [0] * G.DEPTH
        chip.load_imem(k, w)
        ls.rtl.write_imem(k, w)
    if not scen.backdoor_imem:
        for k, w in scen.progs.items():
            host.enqueue(G.b_write_imem(k, 0, w), "wimem")
    for a, v in scen.regs:
        host.enqueue(G.b_write_reg(a, v), "wreg")
    # pre-fill some TX FIFO words
    for k in scen.cores_used:
        if srnd.random() < 0.5:
            host.enqueue(G.b_push(k, [srnd.randrange(65536) for _ in range(srnd.randrange(1, 5))]), "push")
    host.enqueue(G.b_write_reg(G.GCTRL, scen.start_mask), "gctrl")
    uo, uio, oe = ls.out
    while host.busy():
        cs, sck, mosi = host.pins(uo >> 7)
        ui_low, uio_in = stim.next(uio, oe)
        uo, uio, oe = await ls.step(ui_low | (mosi << 5) | (sck << 6) | (cs << 7), uio_in)
    host.mode = "run"
    if getattr(scen, "script", None) is not None:
        n = 0
        while scen.script or host.busy() or host.gap:
            cs, sck, mosi = host.pins(uo >> 7)
            ui_low, uio_in = stim.next(uio, oe)
            uo, uio, oe = await ls.step(ui_low | (mosi << 5) | (sck << 6) | (cs << 7), uio_in)
            n += 1
        cycles = 300
    for i in range(cycles):
        cs, sck, mosi = host.pins(uo >> 7)
        ui_low, uio_in = stim.next(uio, oe)
        rst = 1
        if srnd.random() < 2e-5 and getattr(scen, "script", None) is None:              # rare asynchronous-to-program chip reset
            rst = 0
            cov.hit("host", "rst_mid")
        uo, uio, oe = await ls.step(ui_low | (mosi << 5) | (sck << 6) | (cs << 7), uio_in, rst)
    # drain the last transaction, then a final full internal compare
    while host.pos < len(host.wf):
        cs, sck, mosi = host.pins(uo >> 7)
        uo, uio, oe = await ls.step((mosi << 5) | (sck << 6) | (cs << 7), uio & oe)
    ls.check_state("end of scenario")
    return host.actions


@cocotb.test()
async def test_diff(dut):
    """Lock-step RTL vs golden model on constrained-random programs and host traffic."""
    seed = int(ENV["PEMU_SEED"]) if ENV.get("PEMU_SEED") else random.SystemRandom().randrange(1 << 31)
    ENV["_PEMU_SEED"] = str(seed)
    nscen = int(ENV.get("PEMU_SCENARIOS", "8"))
    cycles = int(ENV.get("PEMU_CYCLES", "6000"))
    one = ENV.get("PEMU_SCEN_SEED")
    dut._log.info("PEMU differential test: PEMU_SEED=%d scenarios=%d cycles/scenario=%d%s",
                  seed, nscen, cycles, (" PEMU_SCEN_SEED=" + one) if one else "")
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0x80
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await FallingEdge(dut.clk)
    chip = P.Chip()
    cov = G.Coverage()
    cov._chip = chip
    cov.attach(chip)
    ls = LockStep(dut, chip, cov)
    master = random.Random(seed)
    t0 = time.time()
    seeds = [int(one)] if one else [master.randrange(1 << 32) for _ in range(nscen)]
    actions = 0
    for i, ss in enumerate(seeds):
        srnd = random.Random(ss)
        scen = G.Scenario(srnd, i)
        scen.seed = ss
        actions += await run_scenario(ls, srnd, scen, cycles)
        dut._log.info("scenario %d (seed %d, cores %s) ok; %d lock-step cycles so far (%.0f cyc/s)",
                      i, ss, scen.cores_used, ls.cycles, ls.cycles / max(time.time() - t0, 1e-9))
    dut._log.info("PASS: %d scenarios, %d lock-step cycles, %d random host actions, 0 mismatches "
                  "(PEMU_SEED=%d)\n%s", len(seeds), ls.cycles, actions, seed, cov.summary())
    out = ENV.get("PEMU_COV_OUT")
    if out:
        import json
        with open(out, "w") as f:
            json.dump({"seed": seed, "scenarios": len(seeds), "cycles": ls.cycles,
                       "bins": cov.bins}, f)


@cocotb.test()
async def test_diff_directed(dut):
    """Lock-step RTL vs model on directed scenarios targeting the spec ambiguities."""
    seed = int(ENV["PEMU_SEED"]) if ENV.get("PEMU_SEED") else random.SystemRandom().randrange(1 << 31)
    ENV["_PEMU_SEED"] = str(seed)
    dut._log.info("PEMU directed differential test: PEMU_SEED=%d", seed)
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0x80
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await FallingEdge(dut.clk)
    chip = P.Chip()
    cov = G.Coverage()
    cov._chip = chip
    cov.attach(chip)
    ls = LockStep(dut, chip, cov)
    rnd = random.Random(seed)
    for reps in range(int(ENV.get("PEMU_DIRECTED_REPS", "2"))):
        for scen in G.directed_scenarios(rnd):
            srnd = random.Random(rnd.randrange(1 << 32))
            c0 = ls.cycles
            await run_scenario(ls, srnd, scen, 0)
            dut._log.info("directed %-16s ok (%d cycles)", scen.name, ls.cycles - c0)
    dut._log.info("PASS: directed scenarios, %d lock-step cycles, 0 mismatches\n%s", ls.cycles,
                  cov.summary())
    out = ENV.get("PEMU_COV_OUT")
    if out:
        import json
        with open(out.replace(".json", "_directed.json"), "w") as f:
            json.dump({"seed": seed, "scenarios": len(G.DIRECTED_NAMES) * int(ENV.get("PEMU_DIRECTED_REPS", "2")), "cycles": ls.cycles,
                       "bins": cov.bins}, f)
