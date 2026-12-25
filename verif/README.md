# PEMU differential (lock-step) verification

The RTL (`src/`) and the cycle-accurate Python golden model (`model/pemu_iss.py`) were written
independently from the same contract (`docs/ARCHITECTURE.md`). This flow runs both in lock-step
and requires them to agree **at the pins, every clock**, on constrained-random programs and host
traffic plus directed scenarios aimed at the corners of the spec.

| file | role |
|------|------|
| `test/test_diff.py` | cocotb harness: lock-step loop, pin and backdoor state comparison, mismatch dump; tests `test_diff` (random) and `test_diff_directed` |
| `test/diff_gen.py` | pure-Python stimulus: program generator, scenarios, cycle-level host SPI scheduler, pin stimulus, functional coverage, directed scenarios. `python test/diff_gen.py [seed] [scen] [cycles]` runs it model-only (fast sanity check of the generator and its coverage) |
| `verif/soak.sh` | parallel long soak runs, each with its own seed / build dir / coverage file |
| `verif/cov_merge.py` | merges coverage JSON files from several runs |
| `verif/mutate.py` | mutation analysis of the testbench (injects small bugs into a copy of `src/`) |

## Method

**Lock-step loop.** Every clock (inputs change at the falling edge) the harness applies the same
`(ui_in, uio_in, rst_n)` to the RTL and to `Chip.step()`, then compares `uo_out`, `uio_out` and
`uio_oe` exactly (X counts as a mismatch). Nothing is backdoored on the way in, apart from optional
IMEM preloading (75 % of scenarios, identical words on both sides; the rest load IMEM through SPI):
* **Host SPI** is bit-banged through `ui[7:5]` on both sides by a per-cycle scheduler (SCK
  half-period 4–9 clocks, random inter-frame gaps). MISO is compared like any other pin, so every
  register / FIFO / IMEM / debug read is checked bit by bit.
* **Pins**: `ui[4:0]` and the uio pins the chip is *not* driving get random stimulus (per-scenario
  toggle rate from 0.2 % to 40 % per cycle); driven uio pins loop back the driven value, like a pad.
* **Internal state**: every `PEMU_CHECK_EVERY` (64) clocks all architectural state of all four cores
  (PC, r0–r7, Z/C/S/E, LR, OSR/ocount, ISR/icount, CRC, stuffing run counter, NRZI levels, delay
  counter, waiting, OUTMASK, pin shadows, EN, PINBASE, divider cnt/acc, TXF_DROPS, FIFO levels),
  plus EVENTS and TIMESTAMP, is compared through hierarchical references. In addition the random
  host traffic contains "dump" actions that read STATUS and DBG_DATA for every DBG_SEL of a core
  through SPI (compared at the MISO pin).
* **Mismatch dump** (`test/diff_mismatch_<seed>.log`, also logged): cycle, expected/got pins, last 16
  cycles of inputs, last host transactions, both seeds, per-core table of model vs RTL state with
  differing fields marked, `Chip.core_state()`, and every program disassembled.

**Constrained-random scenarios** (`diff_gen.Scenario`): 1–4 active cores; random CLKDIV
(integer incl. 0 and 300, fractional), PINBASE, SHIFTCFG (bit orders, autopull/push, thresholds,
open drain, CRC_AUTO), CRC poly/width/reflect/init, CODEC (NRZI, stuffing modes, run length), pin
owners, DIFF_EN, EVENTS, preset GPRs and TX words. Programs (`ProgGen`) fill all 64 words from
blocks: straight-line ALU/immediate/bit/pin/SPR/CRC/event/non-blocking-FIFO instructions,
forward conditional jumps (all 16 condition codes), bounded `DJNZ` loops (r6 is reserved as loop
counter), `CALL`/`RET` subroutines, data-dependent `MOV LR`+`RET` jumps, WAITs with r7 timeouts
(level/edge) and without, DELAY/DELAYR, OUTB/INB bursts, blocking PULL/PUSH/TXF/RXF/CHAIN
(CHAIN only if the destination core runs), EVWAIT/EVWAITC, HALT, reserved encodings and filtered
raw random words. Every jump target is resolved; padding is code, so data-dependent jumps land on
instructions. During the run the host scheduler (which uses the lock-stepped model as an oracle)
mixes pushes (incl. into full FIFOs), pops (incl. empty), status, register reads, debug reads/
writes, IMEM reads of running cores, IMEM rewrites (core stopped first), EVENTS writes, GCTRL
set/clear/soft reset, RESTART (random START_PC), stop, single-step, mid-run config writes, pin
owner/DIFF_EN writes, TXF_DROPS, junk commands, frames truncated mid-byte, full state dumps, and
very rarely a chip reset (`rst_n`) in the middle of a program. Reset itself is sometimes applied
with arbitrary host pin levels (SCK high, CS_N low).

**Directed lock-step scenarios** (`diff_gen.directed_scenarios`) target the ambiguities and
races: `stuff_run_wrap` (CODEC N lowered mid-run), `imem_read_steal` (IMEM readback of a running
core with integer/fractional dividers), `imem_write_live`, `restart_cycle` (RESTART / soft reset
landing on instructions with side effects), `crc_raw_write`, `single_step`, `gctrl_priority`,
`evwaitc_tie` (four cores), `chain_vs_host` (CHAIN vs host push to the same TXF), `osr_drain`.

**Reproducibility.** The master seed is always printed (`PEMU_SEED`); each scenario gets a
derived seed that is printed with it and can be re-run alone with `PEMU_SCEN_SEED` (the
scenario starts from reset and clears IMEM, so it does not depend on earlier scenarios).

## Running

From `test/` (venv on PATH: `PATH=../.venv/bin:$PATH`):

```sh
make diff                                     # random (8 scenarios x 6000 cycles) + directed
make diff PEMU_SEED=1234 PEMU_SCENARIOS=40 PEMU_CYCLES=30000
make diff PEMU_SEED=1234 PEMU_SCEN_SEED=<scenario seed from a failure log>   # repro one scenario
make diff COCOTB_TEST_FILTER=test_diff_directed PEMU_DIRECTED_REPS=4
make diff PEMU_CHECK_EVERY=1                  # backdoor state compare every clock (pinpoints divergence)
```
The default `make` suite is unchanged (the differential test is a separate target). `+nodump`
disables the FST dump for speed (~4–10k lock-step cycles/s per process with Icarus).

Long soak (parallel jobs, coverage merged at the end; logs in `verif/soak_out/`):
```sh
verif/soak.sh 8 40 30000 3000        # JOBS SCENARIOS_PER_JOB CYCLES_PER_SCENARIO FIRST_SEED
```
Mutation analysis (≈3 min with 6–8 jobs; per-mutant logs in `verif/mutants/`):
```sh
.venv/bin/python verif/mutate.py 8 6 8000         # JOBS SCENARIOS CYCLES
MUT_ONLY=crc_reflect_fb_bit .venv/bin/python verif/mutate.py 1
```

## Results

Final soak (`verif/soak.sh 8 40 30000 3000`, seeds 3000–3007, current RTL and model):
**320 random scenarios + 160 directed scenario runs, 17,578,136 lock-step clock cycles,
~10,800 random host actions (each 1–33 SPI frames), 0 mismatches.** The previous soak (seeds
2000–2007) also ran clean for 16,772,821 cycles; by then all fixes below were in.

Merged functional coverage of that soak (bins are hit by the model while it runs in lock-step;
directed scenarios included): **220/220 bins (100 %)**

```
  op        16/16   every opcode 0x0–0xF (incl. reserved 0xE/0xF)
  sys       12/12   NOP HALT RET PULL PUSH (+ non-blocking) EVSET EVCLR EVWAIT EVWAITC, reserved 9–15
  alu       16/16   all 15 ALU fns + reserved fn 15
  jmp       22/22   every condition taken and not taken (+ reserved cc 11–15)
  djnz       3/3    DJNZ taken / falls through, CALL
  pin        9/9    CLR SET TGL HIZ DRV OUTB INB TSTB, pin index >= 15
  bit        9/9    BTST BSET BCLR BINV SHLI SHRI ROLI RORI, shift by 0
  wait      16/16   level/edge x 0/1 x timeout/no: completes on first tick / later / times out
  delay      3/3    DELAY, DELAYR, DELAYR reserved f=1
  crc        4/4    CRCINIT CRCC STUFFRST, reserved sub-op
  movs_r    18/18   read of every SPR 0–16 + reserved
  movs_w    18/18   write of every SPR 0–16 + reserved
  stall     11/11   WAIT EVWAIT EVWAITC PULL PUSH MOV-TXF MOV-RXF CHAIN CHAIN-vs-host OUTB-autopull INB-autopush
  outb       9/9    MSB/LSB, NRZI, stuff insert mode 0/1, open drain, CRC_AUTO, autopull, empty OSR
  inb        9/9    MSB/LSB, NRZI, destuff mode 0/1, destuff error, CRC_AUTO, autopush, icount saturated
  crcmode    4/4    normal, reflected, W<16, W>16
  clk        5/5    div 1, div N, fractional, single-step tick, stolen (IMEM readback) cycle
  host      24/24   every SPI command, junk, truncated frames, GCTRL/soft reset/RESTART/STEP/stop/start,
                    config/pin-mux writes, GPR writes, state dumps, push drop, pop empty / with data
  pins       3/3    DIFF_EN, non-zero pin owners, multi-core
  directed  10/10   every directed scenario
```

Mutation analysis (`verif/mutate.py 8 6 8000`, i.e. only 6 random scenarios of 8000 cycles plus
one pass of the directed scenarios per mutant): **15/15 injected RTL bugs detected** — RESTART cycle
still ticking, divider running in a stolen cycle, GCTRL set-wins, OR-insert into ISR, wrong
reflected-CRC feedback bit, wrong mode-1 stuff bit, inverted open-drain, autopush off by one, edge
WAIT armed on its first tick, OSR stray bits leaking once empty, FIFO full at 3, IMEM-read strobe on
the wrong byte, diff pair not inverted, 1-FF synchroniser, EVWAITC highest-index-wins. Two mutants
(reflected-CRC feedback, OSR stray bits) and the RESTART-cycle mutant first survived; this led to the
`osr_drain` scenario and to strengthening `crc_raw_write` and `restart_cycle` (they now kill them).

### Mismatches found and how they were resolved

Each is recorded in the docs/ARCHITECTURE.md change log, entry v1.3.

| # | symptom | root cause | fixed in |
|---|---------|------------|----------|
| 1 | MISO (`uo[7]`) 1 in the model for 1–2 clocks after CS_N rises, 0 in RTL | RTL gates MISO with the *raw* CS_N pin (`miso & ~ui_in[7]`, as §2 requires); model used the synchronised CS_N | model |
| 2 | ISR differs after `MOV ISR` / SHIFTCFG change + LSB-first INB (found by the soak in 5 of 8 jobs) | model ORed the sampled bit into ISR[icount]; spec says ISR[icount] ← bit | model |
| 3 | extra stuff bit in RTL after CODEC N lowered mid-run (`stuff_run_wrap`) | run counter is a 4-bit wrapping counter in RTL; model saturated at 15 | model (wrap = simpler HW) |
| 4 | (fidelity, no pin mismatch in practice) | model zeroed the input synchroniser in reset; the RTL synchroniser has no reset and keeps sampling | model |
| 5 | GPRs / FIFOs / events changed in a RESTART or soft-reset write cycle in RTL | RTL suppressed only PC/flag/shift-state updates in that cycle; v1.2 says no tick at all | RTL (`tick` gated by `~restart`; landed concurrently with the formal work, confirmed here) |
| 6 | EN differs after a GCTRL write that sets and clears the same core | RTL let set win; v1.2 says clear wins | RTL (concurrently with the formal work, confirmed by `gctrl_priority`) |

The author-flagged ambiguities that turned out to be implemented identically on both sides were
kept and written down (IMEM readback steals n+1 ticks for n words; divider frozen in a stolen
tick; IMEM writes are fetched from the next cycle; `MOV CRC_LO/HI` store raw 16 bits; see v1.3).

### Open points / limits

* Gate-level lock-step was not run (the harness works with `GATES=yes` only if hierarchical names
  survive synthesis; with flattened netlists set `PEMU_CHECK_EVERY` huge and rely on pin compare).
* IMEM is a latch array: lock-step proves the cycle-level behaviour only; the half-cycle
  latch→fetch path has to be covered by STA.
* Programs never write IMEM of a *running* core except in the directed `imem_write_live` scenario,
  and the generated code never writes r6 (DJNZ loop counter) so loops stay bounded; host GPR writes
  also skip r6.
