# Formal verification (SymbiYosys)

## Toolchain install (macOS arm64; Linux: pick the linux-x64 tarball)

YosysHQ oss-cad-suite nightly, unpacked into `~/tools` (2026-12-24 build used here):

```sh
mkdir -p ~/tools/dl && cd ~/tools/dl
curl -LO https://github.com/YosysHQ/oss-cad-suite-build/releases/download/2026-12-24/oss-cad-suite-darwin-arm64-20261224.tgz
cd ~/tools && tar xzf dl/oss-cad-suite-darwin-arm64-20261224.tgz
# provides: yosys, sby, eqy, yices, z3, boolector, bitwuzla, iverilog, verilator, ...
# (if macOS quarantines the binaries: xattr -dr com.apple.quarantine ~/tools/oss-cad-suite)
```

`formal/run.sh` puts `~/tools/oss-cad-suite/bin` (or `$OSS_CAD_SUITE/bin`) on PATH.
Do not `source oss-cad-suite/environment` in your main shell, because it shadows
python/iverilog.

## Usage

```sh
formal/run.sh all                      # every formal/<job>/<job>.sby, ~10 min sequential
formal/run.sh core/core.sby            # all tasks of one job
formal/run.sh core/core.sby timing     # one task
formal/mutate.sh                       # mutation check: injected bugs must be caught
```

Each job writes `<job>_<task>/` next to the .sby file (git-ignored). Counterexample and cover
traces are in `<job>_<task>/engine_0/*.vcd`.

## Method

* **No changes to `src/` for formal.** Each job reads the RTL unmodified, elaborates it, and
  uses the yosys `expose` pass to turn the internal signals the properties need into extra
  ports (`expose -input` cuts a net and makes it a free input, which is how the host-SPI
  decoder strobes and the IMEM read data are replaced by arbitrary values in the top-level
  jobs). The property module then instantiates the exposed module. (OSS yosys has no `bind`
  and no hierarchical references, so this replaces both.) A module that is exposed must be
  instantiated with its default parameters.
* **Spec-derived checkers.** Expected values come from `docs/ARCHITECTURE.md` (including the
  v1.1/v1.2 change log), written independently of the RTL: a reference FIFO, a host-side SPI
  decoder, a control-flow and delay model of the ISA, a pin-window model, a line-bit run
  monitor.
* **Unbounded proofs** use k-induction (`smtbmc yices`) with helper invariants that tie the
  checker state to the RTL state. Where that does not work, the job is bounded (BMC) and its
  depth is stated.
* **2-safety (miter) X-checks.** Two copies with *independent arbitrary power-up state* and
  shared inputs. Data that a consumer must ignore (a FIFO head while the FIFO is empty) is
  driven *independently* in each copy. All outputs must match after reset. This is how
  "never X after reset" is checked.
* **Mutation testing** (`formal/mutate.sh`) injects 13 bugs, including the two original bugs
  below. Each one must make its job fail (all 13 are caught, ~25 s).

## Property sets and results (yices, Apple M-series, oss-cad-suite 2026-12-24)

| job / task | what is checked | result | time |
|---|---|---|---|
| `fifo/fifo.sby prove` | cnt ≤ 4, level/full/empty vs pointers, no overflow (push into full is dropped even with a pop), no underflow, flush, entries never modified; full reference-queue scoreboard; two-tagged-words ordering (A then B pushed back to back come out in order, adjacent, unmodified) | **proven** (k-ind. 6) | <1 s |
| `fifo/fifo.sby cover` | full, push+pop while full, ordered A/B pop, overflow/underflow attempts, flush | 6/6 reached | <1 s |
| `pinmux/pinmux.sby prove` | each pad = owner core's out/oe; diff pairs 0–6 (pin 2k+1 = ~pin 2k, oe from 2k's owner, pair 7 inert); non-owner bits never reach a pad (2-copy flip test); ui pins have no oe path; pin_in = pads/inputs delayed by exactly 2 cycles for every pin; pins 15, 24–31 read 0 | **proven** | <1 s |
| `regs/regs.sby prove` | register decode one-hot, GCTRL strobes, ID/CAPS/GCTRL/TIMESTAMP reads, unmapped reads 0, EVWAITC: lowest requesting core wins per event index (never two winners), event update (host write overrides; set wins over clear), reset values | **proven** | <1 s |
| `core/core.sby timing` | no tick → no state change and no side effect; a delay tick only decrements DLY; every stall is one of the documented reasons (WAIT/EVWAIT/blocking FIFO/autopull/autopush/CHAIN); a stalled tick changes nothing (except WAIT r7/PREV); next PC of every completing instruction (JMP cc 0–10, DJNZ, CALL/LR, RET; targets masked to 64 words); DLY loaded with d4 / imm12 / rd per op; **end-to-end: a non-stalling instruction occupies exactly 1+d ticks**; HALT clears EN and advances PC; RESTART state; STEP gives exactly one tick; fractional divider: ticks exactly INT (or INT+1 with FRAC carry) cycles apart | **proven** (k-ind. 12) | ~13 s |
| `core/core.sby shift` | ocount, icount ≤ 16; txf_pop ⇒ !empty, rxf_push ⇒ !full; an INB that would autopush into a full RXF changes nothing; stuff run counter ≤ N; **TX line (pre-NRZI) never carries a run longer than N** (mode 0: ones, mode 1: identical bits); with NRZI + mode-0 stuffing the line level never stays constant for more than N+1 OUTBs | **proven** (k-ind. 12) | ~1 s |
| `core/core.sby isa` | PIN CLR/SET/TGL/HIZ/DRV on (PINBASE+p) mod 32, pins ≥ 15 ignored; TSTB flags; MOV PINS/PINDIR read windows; MOV PINS/PINDIR writes through OUTMASK with wrap-around; plain OUTB bit order and OSR/ocount update | **proven** | ~10 s |
| `core/core.sby spec` | v1.2/v1.3 rules: no tick in a RESTART/soft-reset cycle (no FIFO pop/push, chain, events or GPR write); GCTRL clear beats set beats soft reset; host CTRL write beats HALT; stuff run counter wraps 15 → 0 (v1.3) | **proven** after fixes 1–2 below (failed before) | ~4 s |
| `core/core.sby cover` | every opcode, SYS sub-op 0–8, PIN op, taken JMP cc, MOVS SPR 0–16; edge WAIT, WAIT timeout, stuff insert, CAN destuff, autopull, autopush stall, chain push, HALT, STEP, delay path, run = 15 | all reached (depth 30) | ~9 s |
| `host_spi/host_spi.sby prove` | a host-side SPI master model predicts every strobe (reg/IMEM write, IMEM read, TX push, RX pop), its address, core and data, **every MISO response byte** of every command, at most one action per cycle, MISO = 0 outside a frame, RX pop only of a non-empty FIFO and only after the word's high byte was sent | **proven** (k-ind. 20) | ~1 s |
| `host_spi/host_spi.sby cover` | every command, multi-word IMEM write, empty-pop response | reached (depth 80) | ~22 s |
| `top_arb/top_arb.sby prove` | full chip, all 4 cores, free host strobes and free instruction words: per TX FIFO a word is written iff exactly one producer (host accepted, or the source core's MOV CHAIN completes) considers it delivered; never both; right data; a stalled CHAIN retries (no loss, no duplication); refused host words are counted in TXF_DROPS (saturating); MISO low while CS_N high | **proven** (cover: 12/12 reached) | ~3 s (+8 s cover) |
| `xprop/xprop.sby core` | core miter, independent garbage on txf_head while empty: whole state and all outputs equal after reset | **proven** (k-ind. 3) | ~1.5–2.5 min |
| `xprop/xprop.sby host` | host SPI miter, independent garbage on rxf_head while empty | **proven** | <1 s |
| `xprop/xprop.sby top` | full-chip miter (real SPI, arbitrary power-up IMEM/FIFO/synchroniser state): pads equal and reset values once rst_n was low ≥ 2 cycles | BMC depth 20 | ~2 min |
| `imem/imem.sby bmc` | latch IMEM (clk2fflogic, AW=3) equals the FF reference for every written word at every core sampling point (low clock phase) | BMC 30 steps = 15 cycles (bitwuzla) | ~4.5 min |

## Bugs found (fixed in `src/pemu_core.v`; see the ARCHITECTURE.md change log, v1.3/v1.4)

1. **RESTART / soft-reset cycle still ticked.** A core that executed PULL / PUSH / MOV CHAIN /
   EVSET / a GPR write in the same clock as a host CTRL.RESTART (or GCTRL soft reset) wrote to
   the FIFO, chain or events, while its own state was reset. Example: TX-FIFO word popped,
   OSR then cleared, so the word was lost. v1.2 (and the ISS) say that cycle is not a tick.
   Fix: `tick = ~freeze & ~restart & (...)`.
2. **GCTRL set beat clear.** With set-EN and clear-EN for the same core in one GCTRL write,
   the RTL enabled the core. v1.2 and the ISS say clear wins. Fix: reorder the EN updates
   (soft reset, then set, then clear).
3. **Run counter overflow: spec conflict, not an RTL bug.** v1.2 said the stuffing run counter
   saturates at 15. The RTL wraps 15 → 0. The `spec` P4 property failed, and a cover trace
   (depth 20: lower N mid-stream without STUFFRST) shows the case is reachable. The v1.3
   differential-test entry settled it at the same time: it wraps, and the model was changed to
   match. P4 now checks the wrap.

Both RTL fixes are small and local. The cocotb suite (26/26) and `verilator --lint-only -Wall`
stay clean.
