#!/usr/bin/env python3
"""Mutation check of the differential testbench: inject small, plausible bugs into a copy of
src/, run a short lock-step regression against each mutant, and report which were detected
("killed"). A mutant that survives means the random/directed stimulus is blind to that bug.

    verif/mutate.py [JOBS] [SCENARIOS] [CYCLES]        (defaults 4, 6, 8000)
"""
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "verif", "mutants")

# (name, file, original text, mutated text)
MUTANTS = [
    ("restart_cycle_ticks", "pemu_core.v", "~freeze & ~restart & (en", "~freeze & (en"),
    ("divider_runs_when_stolen", "pemu_core.v", "end else if (en & ~freeze) begin", "end else if (en) begin"),
    ("gctrl_set_wins", "pemu_core.v", "      if (g_set_en)   en <= 1'b1;\n      if (g_clr_en)   en <= 1'b0;",
     "      if (g_clr_en)   en <= 1'b0;\n      if (g_set_en)   en <= 1'b1;"),
    ("isr_lsb_or_insert", "pemu_core.v", "isr_ins[icnt[3:0]] = inb_dec;",
     "isr_ins[icnt[3:0]] = inb_dec | isr[icnt[3:0]];"),
    ("crc_reflect_fb_bit", "pemu_core.v", "crc_fb  = (crccfg[5] ? crc[0] :", "crc_fb  = (crccfg[5] ? crc[1] :"),
    ("stuff_mode1_bit", "pemu_core.v", "stuff_bit = stuff_mode ? ~last : 1'b0;", "stuff_bit = stuff_mode ? last : 1'b0;"),
    ("opendrain_polarity", "pemu_core.v", "oe_n[pi] = ~line; end", "oe_n[pi] = line; end"),
    ("autopush_off_by_one", "pemu_core.v", "(icnt_inc == push_th)", "(icnt == push_th)"),
    ("edge_wait_first_tick", "pemu_core.v", "prev_eff = waiting & prev;", "prev_eff = prev;"),
    ("empty_osr_not_zero", "pemu_core.v", "obit     = (ocnt_e != 5'd0) & (out_lsb", "obit     = (out_lsb"),
    ("fifo_full_at_3", "pemu_fifo.v", "assign full  = cnt[2];", "assign full  = (cnt >= 3'd3);"),
    ("imem_read_even_bytes", "pemu_host_spi.v", "8'h04: imem_re  = ge3 & odd;", "8'h04: imem_re  = ge3 & ~odd;"),
    ("diff_pair_not_inverted", "pemu_pinmux.v", "pad_out[2*k+1] = ~own_out[2*k];", "pad_out[2*k+1] = own_out[2*k];"),
    ("sync_one_flop", "pemu_pinmux.v", "    s2 <= s1;", "    s2 <= raw;"),
    ("evwaitc_highest_wins", "pemu_regs.v", "for (j = 0; j < i; j = j + 1) begin",
     "for (j = i + 1; j < NUM_CORES; j = j + 1) begin"),
]


def run(m, scen, cyc):
    name, fn, old, new = m
    d = os.path.join(OUT, name)
    src = os.path.join(d, "src")
    if os.path.exists(d):
        shutil.rmtree(d)
    shutil.copytree(os.path.join(ROOT, "src"), src)
    p = os.path.join(src, fn)
    text = open(p).read()
    if text.count(old) != 1:
        return name, "SKIP (pattern not found: RTL changed)"
    open(p, "w").write(text.replace(old, new))
    env = dict(os.environ, PEMU_SEED="7", PEMU_SCENARIOS=str(scen), PEMU_CYCLES=str(cyc),
               PEMU_DIRECTED_REPS="1", PEMU_MISMATCH_LOG=os.path.join(d, "mismatch.log"),
               PATH=os.path.join(ROOT, ".venv", "bin") + os.pathsep + os.environ["PATH"])
    log = os.path.join(d, "log.txt")
    with open(log, "w") as f:
        subprocess.call(["make", "COCOTB_TEST_MODULES=test_diff", "COCOTB_PLUSARGS=+nodump",
                         "SRC_DIR=" + src, "SIM_BUILD=" + os.path.join(d, "sim_build"),
                         "COCOTB_RESULTS_FILE=" + os.path.join(d, "results.xml")],
                        cwd=os.path.join(ROOT, "test"), env=env, stdout=f, stderr=subprocess.STDOUT)
    txt = open(log).read()
    if "FAIL=0" in txt and "PASS=2" in txt:
        return name, "SURVIVED"
    if os.path.exists(os.path.join(d, "mismatch.log")):
        first = open(os.path.join(d, "mismatch.log")).read().splitlines()[2]
        return name, "killed: " + first.strip()[:110]
    return name, "killed (build/sim error, see %s)" % log


def main():
    jobs = int(sys.argv[1]) if len(sys.argv) > 1 else 4
    scen = int(sys.argv[2]) if len(sys.argv) > 2 else 6
    cyc = int(sys.argv[3]) if len(sys.argv) > 3 else 8000
    os.makedirs(OUT, exist_ok=True)
    only = os.environ.get("MUT_ONLY")
    muts = [m for m in MUTANTS if not only or m[0] in only.split(",")]
    with ThreadPoolExecutor(jobs) as ex:
        res = list(ex.map(lambda m: run(m, scen, cyc), muts))
    killed = sum(1 for _, r in res if r.startswith("killed"))
    for n, r in res:
        print("  %-26s %s" % (n, r))
    print("mutants killed: %d/%d" % (killed, len(res)))


if __name__ == "__main__":
    main()
