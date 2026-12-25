# PEMU — Programmable Protocol Emulator (architecture & ISA contract)

This document is the **single source of truth** shared by RTL, ISS (golden model),
assembler, firmware and verification. Any change to it must be made here first and
recorded in the "Change log" at the bottom. Where the spec is silent, implementers
choose the simplest behaviour, document it in this file, and tell the integrator.

Target: Tiny Tapeout, IHP SG13CMOS5L, 8x4 tiles (~1.0 mm², ~32K cells budget).
Top module: `tt_um_chinmayasharma_pemu`. Clock target: 50 MHz (CLOCK_PERIOD 20 ns);
recommended board clocks 40 MHz (10BASE-T) or 48 MHz (USB-LS).

## 1. Big picture

* `NUM_CORES = 4` independent **bit-engines** ("cores"). Each is a tiny single-issue
  16-bit CPU whose ISA is built around pins, shifting, cycle counting and waiting.
* **Deterministic timing**: every instruction takes exactly `1 + delay` ticks,
  except instructions that explicitly wait (WAIT, EVWAIT, blocking PULL/PUSH,
  FIFO-SPR access, DELAY, stalls on autopull/autopush). No caches, no pipeline
  hazards, taken branches cost 1 tick like everything else.
* A **tick** is one system clock in which the core's fractional clock divider
  fires (div = 1.0 → every cycle).
* Per-core **private instruction memory**: `IMEM_DEPTH = 64` words × 16 bit
  (parameter; PC and jump targets are 8 bits so depth can grow to 256). Written
  only by the host. Asynchronous (combinational) read.
* Hardware **line-coding helpers** in the shift path, which separate this from
  RP2040 PIO / TI PRU: programmable CRC (up to 32 bit), automatic bit-stuffing and
  de-stuffing (USB, CAN, HDLC), NRZI encode/decode (USB), differential pair
  outputs (USB, 10BASE-T), open-drain shift mode (I2C, 1-Wire), right-justified
  shift registers in both bit orders.
* **Inter-core**: 8 global event flags, and a "chain" FIFO path so core *n* can
  push words into core *(n+1) mod 4*'s TX FIFO → protocol bridges without the host.
* **Host interface**: SPI slave (mode 0) on dedicated pins, oversampled in the
  system clock domain (no CDC; host SCK ≤ clk/8). Loads programs, configures,
  starts/stops/single-steps cores, moves data through FIFOs, debug-reads state.

## 2. Pins

TT pins: `ui_in[7:0]` input, `uo_out[7:0]` output, `uio[7:0]` bidirectional.

Host SPI (fixed): `ui[7]` = HOST_CS_N, `ui[6]` = HOST_SCK, `ui[5]` = HOST_MOSI,
`uo[7]` = HOST_MISO. (MISO is driven 0 when CS_N is high.)

Unified **pin space** used by all core instructions (5-bit index, 0–31):

| index | TT pin      | capabilities                         |
|-------|-------------|--------------------------------------|
| 0–7   | uio[0..7]   | in / out / output-enable             |
| 8–14  | uo[0..6]    | out only (reading returns driven value) |
| 15    | —           | reads 0, writes ignored              |
| 16–20 | ui[0..4]    | in only (out/oe ignored)             |
| 21–23 | ui[5..7]    | in only (host SPI pins, readable for sniffing) |
| 24–31 | —           | reads 0                              |

* Every core instruction pin operand `p` is **relative**: physical index =
  `(PINBASE + p) mod 32`. PINBASE is per core (config reg, also writable via SPR).
* **Ownership**: each physical output-capable pin (0–14) has a 2-bit owner core
  (`PIN_OWNER` regs). Only the owner's out/oe values reach the pad. Every core can
  read every pin. Non-owners writing a pin update their private shadow only.
* uo pins 8–14 have no OE; their pad value = owner's out bit. uio pins: pad oe =
  owner's oe bit, pad out = owner's out bit.
* **Differential pairs**: `DIFF_EN` bit *k* (k = 0..7) makes physical pin
  `2k+1` output the inverse of pin `2k` (out and oe both follow pin 2k's owner).
  Pairs 0–3 are uio, 4–6 are uo (pair 7 = pins 14/15 unused).
* Inputs: all readable pins pass through a 2-FF synchronizer (2 cycles latency,
  same for every pin, so relative timing is preserved).
* Reset: all oe = 0, all out = 0.

## 3. Per-core architectural state

| name   | width | notes |
|--------|-------|-------|
| PC     | 8     | reset/restart → START_PC |
| r0–r7  | 16 ea | general registers. `r7` is also the WAIT timeout counter |
| Z, C   | 1 ea  | flags |
| S      | 1     | sticky "stuff event" flag (set when a stuff bit is inserted/removed) |
| E      | 1     | sticky "stuff error" flag (RX: bit after a full run was not the complement) |
| LR     | 8     | link register (CALL/RET, one level; nested calls: save via MOVS) |
| OSR    | 16    | output shift reg + `ocount` (bits remaining, 0..16) |
| ISR    | 16    | input shift reg + `icount` (bits received, 0..16) |
| TXF    | 4×16  | FIFO host/neighbor → core |
| RXF    | 4×16  | FIFO core → host |
| CRC    | 32    | CRC shift register |
| RUN    | 3     | bit-stuff run counter + last-bit |
| NRZI   | 1+1   | last line level (tx), last sampled level (rx) |
| DLY    | 12    | internal delay counter (not architecturally visible) |
| PREV   | 1     | WAIT-edge previous sample |

Shadow pin state per core: `out[31:0]`, `oe[31:0]` (only 0–14 meaningful).

## 4. Configuration registers (host-visible, 16-bit)

Register address = 8 bits. Per core *c*: base `c*16` (0x00, 0x10, 0x20, 0x30).

| off | name | fields |
|-----|------|--------|
| 0 | CTRL | [0] EN (run when 1), [1] RESTART (write-1 pulse: PC←START_PC, clear flags, counts, delay; GPRs keep values), [2] STEP (write-1 pulse: execute one tick while EN=0), [15:8] START_PC |
| 1 | STATUS (RO) | [7:0] PC, [8] Z, [9] C, [10] S, [11] E, [12] halted, [13] stalled/waiting, [15:14] reserved |
| 2 | CLKDIV_INT | integer part (0 treated as 1) |
| 3 | CLKDIV_FRAC | [7:0] fraction /256 |
| 4 | PINBASE | [4:0] |
| 5 | SHIFTCFG | [0] OUT_LSB_FIRST, [1] IN_LSB_FIRST, [2] AUTOPULL, [3] AUTOPUSH, [7:4] PULL_THRESH (0 means 16), [11:8] PUSH_THRESH (0 means 16), [12] OPEN_DRAIN (OUTB drives oe=~bit, out=0), [13] CRC_AUTO (OUTB/INB data bits feed CRC) |
| 6 | CRC_POLY_LO | poly[15:0] (normal, non-reflected representation, implicit x^W term omitted) |
| 7 | CRC_POLY_HI | poly[31:16] |
| 8 | CRC_CFG | [4:0] W-1 (width 1..32), [5] REFLECT (shift LSB-first, poly given reflected), [6] INIT_ONES (CRCINIT loads all 1s, else 0) |
| 9 | CODEC | [0] NRZI_TX, [1] NRZI_RX, [2] STUFF_TX, [3] STUFF_RX, [4] STUFF_MODE (0 = after run of N ones (USB/HDLC), 1 = after run of N identical bits (CAN)), [7:5] N-1 (run length 1..8) |
| A | DBG_SEL | select debug read: 0–7 r0–r7, 8 OSR, 9 ISR, 10 CRC_LO, 11 CRC_HI, 12 LR, 13 icount/ocount ([12:8] ocount,[4:0] icount), 14 TXF level/RXF level ([2:0] tx, [6:4] rx) |
| B | DBG_DATA (RO) | value selected by DBG_SEL. Writing DBG_DATA writes register DBG_SEL (0–7 only) |
| C–F | reserved | read 0 |

Global registers:

| addr | name | fields |
|------|------|--------|
| 0x40 | PIN_OWNER0 | pins 0–7, 2 bits each (pin k at [2k+1:2k]) |
| 0x41 | PIN_OWNER1 | pins 8–14 |
| 0x42 | DIFF_EN | [7:0] |
| 0x43 | EVENTS | [7:0] global event flags (host R/W) |
| 0x44 | GCTRL | [3:0] write-1: set EN for those cores in the **same cycle**; [7:4] write-1: clear EN; [8] write-1: soft reset all cores |
| 0x45 | ID (RO) | 0x5E10 (version 1.0) |
| 0x46 | TIMESTAMP (RO) | free-running 16-bit cycle counter |
| 0x47 | CAPS (RO) | [3:0] NUM_CORES, [11:4] IMEM_DEPTH/4 |

## 5. Host SPI protocol

SPI mode 0, MSB first, 8-bit bytes. CS_N low frames one command. Inputs are
synchronized; host SCK must be ≤ clk/8. MISO changes after the falling SCK edge
as observed in the clk domain.

| cmd | bytes after cmd | meaning |
|-----|-----------------|---------|
| 0x01 | addr, dataH, dataL | write config register |
| 0x02 | addr, (dummy), → dataH, dataL | read config register (MISO bytes 3–4) |
| 0x03 | core, addr, {wH, wL}* | write IMEM starting at addr, auto-increment |
| 0x04 | core, addr, (dummy), → {wH, wL}* | read IMEM |
| 0x05 | core, {wH, wL}* | push words into core TX FIFO; words that do not fit are dropped and counted |
| 0x06 | core, (dummy), → {wH, wL}* | pop RX FIFO; when empty returns 0x0000 and does not pop |
| 0x07 | (dummy) → status byte | [3:0] RX FIFO non-empty per core, [7:4] TX FIFO full per core |
| other | — | ignored until CS_N high |

## 6. Instruction set

16-bit, `op = ins[15:12]`. `rd/rs` = 3-bit register fields. `d4` = delay
field: the instruction occupies `1 + d4` ticks (delay starts after the instruction's
effect; for waiting instructions, after the wait completes). `tgt8` = absolute
target (masked to IMEM depth).

Flags: ADD/ADDI: C = carry out. SUB/CMP/CMPI: C = borrow (1 if rd < rs unsigned).
Logic ops: C unchanged. Shifts/rotates: C = last bit shifted out. Z = (result == 0)
for every flag-setting op. LDI, MOV-from-SPR, DJNZ do not touch flags.

| op | format | mnemonic | semantics |
|----|--------|----------|-----------|
| 0x0 | `0000 ssss xxxx dddd` | SYS | `ssss` sub-op, see below |
| 0x1 | `0001 rrr iiiiiiiii` | `LDI rd, imm9` | rd ← zero-ext imm9 |
| 0x2 | `0010 rrr iiiiiiiii` | `ADDI rd, simm9` | rd ← rd + sext(imm9); Z,C |
| 0x3 | `0011 ddd sss ffff xx` | ALU | fn: 0 MOV, 1 ADD, 2 SUB, 3 AND, 4 OR, 5 XOR, 6 NOT (rd←~rs), 7 SHL (rd←rs<<1), 8 SHR (rd←rs>>1), 9 CMP (flags of rd−rs), 10 TST (Z of rd&rs), 11 SWAPB (rd←{rs[7:0],rs[15:8]}), 12 BREV (rd←bit-reverse(rs)), 13 ADC (rd+rs+C), 14 SBC (rd−rs−C), 15 reserved. MOV sets Z. |
| 0x4 | `0100 cccc tttttttt` | `JMP cc, tgt8` | cc: 0 always, 1 Z, 2 NZ, 3 C, 4 NC, 5 TXF not empty, 6 RXF not full, 7 ocount==0, 8 icount==0, 9 S (and clear S), 10 E (and clear E), 11–15 reserved (never) |
| 0x5 | `0101 rrr 0 tttttttt` | `DJNZ rd, tgt8` | rd ← rd−1; if rd≠0 jump |
| 0x5 | `0101 xxx 1 tttttttt` | `CALL tgt8` | LR ← PC+1; PC ← tgt8 |
| 0x6 | `0110 ooo ppppp dddd` | PIN | o: 0 `CLR p` (out←0), 1 `SET p` (out←1), 2 `TGL p`, 3 `HIZ p` (oe←0), 4 `DRV p` (oe←1), 5 `OUTB p` (shift one OSR bit to pin through stuff/NRZI/open-drain), 6 `INB p` (sample pin through NRZI/destuff into ISR), 7 `TSTB p` (C ← pin, Z ← !pin) |
| 0x7 | `0111 e l ppppp t dddd` | `WAIT` | e=0: wait until pin==l. e=1: wait for an edge **to** l (pin seen ≠l, then ==l; sampling starts at the instruction's first tick). t=1: timeout using r7: each waiting tick r7←r7−1; if r7 hits 0 first, stop with C←1; on success C←0. t=0: C←0 on exit, no timeout. If the condition is already true on the first tick, the wait costs 1 tick. |
| 0x8 | `1000 iiiiiiiiiiii` | `DELAY imm12` | occupies imm12+1 ticks |
| 0x9 | `1001 rrr f xxxxxxxx` | `DELAYR rd` (f=0) | occupies rd+1 ticks (rd unchanged). f=1 reserved |
| 0xA | `1010 ssss xxxx xxxx` | CRC/codec | s: 0 `CRCINIT`, 1 `CRCC` (feed C into CRC), 2 `STUFFRST` (clear run counter, NRZI levels to 1 = J-idle), 3 `CRCR rd` reserved |
| 0xB | `1011 w rrr sssss xxx` | `MOVS` | w=0: `MOV rd, spr`; w=1: `MOV spr, rs` |
| 0xC | `1100 rrr iiiiiiiii` | `CMPI rd, imm9` | flags of rd − zext(imm9) |
| 0xD | `1101 rrr fff iiii xx` | bit/shift-imm | f: 0 `BTST rd,b` (Z←!rd[b]), 1 `BSET`, 2 `BCLR`, 3 `BINV`, 4 `SHLI rd,n`, 5 `SHRI rd,n`, 6 `ROLI`, 7 `RORI` (n = 0..15; n=0 is a no-op that sets Z) |
| 0xE | — | reserved (future: shared data memory LD/ST) | executes as NOP |
| 0xF | — | reserved | executes as NOP |

SYS sub-ops (`ins[11:8]`), `d4 = ins[3:0]` delay unless stated:

| s | mnemonic | semantics |
|---|----------|-----------|
| 0 | `NOP` | — |
| 1 | `HALT` | stop; core clears its EN (host sees halted=1) |
| 2 | `RET` | PC ← LR |
| 3 | `PULL` / `PULL nb` | ins[7]=1 blocking: wait for TXF non-empty, OSR ← pop (aligned, ocount←PULL_THRESH). ins[7]=0 non-blocking: if empty, C←1 and nothing else, else pop and C←0 |
| 4 | `PUSH` / `PUSH nb` | ins[7]=1 blocking: wait for RXF not full, push ISR, ISR←0, icount←0. nb: if full C←1 and ISR kept |
| 5 | `EVSET n` | events[n] ← 1, n = ins[6:4] |
| 6 | `EVCLR n` | events[n] ← 0 |
| 7 | `EVWAIT n, l` | wait until events[n]==l (l=ins[7]) |
| 8 | `EVWAITC n` | wait until events[n]==1, then clear it atomically (lowest core index wins ties) |
| 9–15 | reserved | NOP |

SPR numbers for MOVS:

| # | name | read | write |
|---|------|------|-------|
| 0 | PINS | 16-bit window: bit i = pin (PINBASE+i) mod 32 | out bits of window where OUTMASK bit set |
| 1 | PINDIR | oe window | oe bits of window where OUTMASK bit set |
| 2 | OUTMASK | value | value (reset 0xFFFF) |
| 3 | OSR | raw OSR | load like PULL (aligned, ocount←PULL_THRESH) |
| 4 | ISR | ISR (right-justified) | ISR ← v, icount←0 |
| 5 | TXF | blocking pop | — |
| 6 | RXF | — | blocking push |
| 7 | CRC_LO | crc[15:0] | crc[15:0] |
| 8 | CRC_HI | crc[31:16] | crc[31:16] |
| 9 | TIMESTAMP | global counter | — |
| 10 | EVENTS | [7:0] | [7:0] |
| 11 | PINBASE | [4:0] | [4:0] |
| 12 | FLAGS | [0]Z [1]C [2]S [3]E | same |
| 13 | COREID | core index | — |
| 14 | COUNTS | [12:8] ocount, [4:0] icount | — |
| 15 | LR | LR | LR |
| 16 | CHAIN | — | blocking push into TXF of core (id+1) mod NUM_CORES (host write has priority; stall on conflict or full) |
| 17–31 | reserved | 0 | ignored |

### 6.1 Shift path details

* FIFO words, `MOV OSR`, and ISR results are **right-justified** in both bit orders.
* OUTB, LSB-first: bit = OSR[0], OSR ← OSR >> 1. MSB-first: data was left-aligned
  on load (OSR ← v << (16 − PULL_THRESH)), bit = OSR[15], OSR ← OSR << 1.
* OUTB when ocount == 0: AUTOPULL=1 → pop TXF first (stall while empty, ticks
  spent stalling do not count as delay); AUTOPULL=0 → shifts out 0s, ocount stays 0.
* INB, MSB-first: ISR ← (ISR << 1) | bit. LSB-first: ISR[icount] ← bit. Then
  icount++. If AUTOPUSH and icount == PUSH_THRESH → push (stall while full), clear.
* **TX stuffing** (STUFF_TX): before OUTB emits a data bit, if the run counter is
  at N, the instruction instead emits the stuff bit (complement of the last bit
  for mode 1; 0 for mode 0), resets the run, sets S, and **does not consume**
  an OSR bit. Firmware therefore always emits one line bit per OUTB.
* **RX destuffing** (STUFF_RX): if the run counter is at N when INB samples, the
  bit is discarded (not into ISR/CRC, icount unchanged), S set; if it is not
  the expected stuff bit, E is set.
* **NRZI** (USB convention): TX: data 0 → toggle line, 1 → keep. RX: decoded bit
  = (sample == last sample). NRZI is applied after stuffing on TX and before
  destuffing on RX.
* **CRC_AUTO**: the data bit (pre-stuffing, pre-NRZI) of every OUTB/INB data bit
  is fed into CRC. Feeding bit b: normal: fb = crc[W−1] ^ b; crc ← (crc << 1)
  masked to W, then if fb: crc ^= poly. Reflected: fb = crc[0] ^ b; crc ← crc >> 1;
  if fb: crc ^= poly. Firmware handles final XOR (e.g. USB/Ethernet invert).
* OPEN_DRAIN: OUTB sets out←0 and oe←~bit (bit=1 → released/high-Z).

### 6.2 Assembler conventions

`asm/pemu_asm.py`: labels `name:`, comments `;`, directives `.org`, `.equ`,
`.word`, `.cfg <reg> <value>` (emits host config in the output JSON). Delay
suffix `[n]` like PIO: `SET 3 [2]`. Output: JSON with `imem` (list of ints) and
`cfg` (dict), plus `.hex`.

## 7. Repository layout

```
docs/ARCHITECTURE.md   this file
src/                   synthesizable Verilog-2005 (TT flow); top = src/project.v
model/pemu_iss.py      cycle-accurate Python golden model of the whole chip
asm/pemu_asm.py        assembler
fw/<protocol>/         firmware .s + host driver .py
test/                  cocotb tests (RTL + GL), test/models/ bus-functional models
formal/                SymbiYosys properties
synth/                 yosys area/timing scripts and reports
fpga/                  optional FPGA wrapper
```

## Change log
* v1.0 — initial contract.
* v1.1 (RTL clarifications, src/ v1). Where v1.0 was silent the RTL does the following:
  - **Reset values**: all config regs 0 (CLKDIV_INT=0 means 1), GPRs 0, OUTMASK 0xFFFF,
    PIN_OWNER 0 (core 0 owns every pin), run=0, last=1, NRZI tx/rx levels=1.
  - **Divider**: per core `cnt`(16b), `acc`(8b), both reset by reset/RESTART. In a cycle with
    EN=1: if cnt==0 → tick; {carry,acc} ← acc+FRAC; cnt ← max(INT,1)−1+carry; else cnt−−.
    So the first tick is the first cycle after EN is set. Divider frozen while EN=0.
  - **STEP**: forces exactly one tick in the cycle after the CTRL write (only if EN=0); a tick
    spent on a pending delay just decrements it. RESTART and STEP in one write: restart, then step.
  - **halted** (STATUS[12]) = !EN. **stalled/waiting** (STATUS[13]) = the last executed tick
    did not complete its instruction (WAIT/EVWAIT/blocking FIFO/autopull/autopush/CHAIN stall).
  - **HALT**: PC advances past HALT and its d4 is loaded, then EN←0 (re-enabling continues after it).
  - **RESTART** additionally clears OSR and ISR contents (so right-justified results start clean),
    resets the stuffing run counter / NRZI levels (as STUFFRST), the divider and the WAIT state.
  - **GCTRL[8] soft reset** = for every core: EN←0, RESTART, flush TXF and RXF, clear TXF_DROPS.
    GCTRL reads back [3:0] = EN of each core.
  - **Per-core reg 0xC = TXF_DROPS (RO, write clears)**: 8-bit saturating count of host words
    dropped by command 0x05 because the TX FIFO was full.
  - **DLY is 16 bits** (DELAYR rd can delay up to 65536 ticks).
  - **Only SYS, PIN, WAIT have d4**; DELAY/DELAYR use their own operand; all other ops take 1 tick.
  - **WAIT timeout**: on every tick where the condition is false: r7←r7−1; if the result is 0 the
    instruction completes with C=1 (so r7=N times out after N ticks; r7=0 wraps to 0xFFFF).
    On success r7 is untouched, C←0. Edge WAIT: PREV (pin seen ≠ l) starts at 0 on the first tick.
  - **BSET/BCLR/BINV, SHLI/SHRI/ROLI/RORI** set Z from the result (C unchanged for BSET/BCLR/BINV).
    BTST only sets Z. ALU fn 15 is a NOP (no flags).
  - **JMP S / JMP E** clear S / E whenever executed (taken or not; identical result).
  - **Events**: per cycle events ← (events & ~OR(clears)) | OR(sets); set wins over clear; a host
    write of EVENTS overrides all core updates in that cycle. `MOV EVENTS, rs` = set rs bits,
    clear the others.
  - **OUTB order**: (1) if STUFF_TX and run==N → emit stuff bit (no pull, no OSR shift, run←0 in
    mode 0; run←1 and last←stuff bit in mode 1; S←1). (2) else if ocount==0 and AUTOPULL → pop
    TXF into OSR in the same tick (stall with no side effect if empty). (3) data bit = ocount!=0 ?
    OSR bit : 0; OSR shifts, ocount decrements (saturating at 0); CRC_AUTO feeds the data bit; the
    run counter updates only when STUFF_TX=1. (4) NRZI_TX then open-drain on the line bit.
    The NRZI tx level only updates while NRZI_TX=1 (likewise rx level while NRZI_RX=1).
  - **INB**: NRZI decode first (always updates rx level when NRZI_RX=1), then destuff check,
    then ISR insert. icount saturates at 16; LSB-first insert ignores bits beyond 16.
    If the bit would trigger an autopush and RXF is full, the **whole INB stalls with no side
    effect** (it re-samples the pin on the next tick).
  - Mode-1 (CAN) destuff: after a stuff bit, run←1 and last←the received stuff bit.
  - **CRCINIT** with INIT_ONES loads ones only in the low W bits; CRC results are masked to W.
  - **FIFO**: full/empty are those at the start of the cycle (a push into a full FIFO is dropped
    even if a pop happens in the same cycle).
  - **Host SPI**: 0x07 returns the status byte on every MISO byte after the command (byte 1
    and byte 2 both carry it). 0x06 peeks the head at the end of byte 2+2j and pops it only once
    its high byte has been clocked out (end of byte 3+2j), so stopping after an even number of
    data bytes never loses a word. Unused response bytes are 0x00.
  - **IMEM readback (0x04) of a running core steals that core's IMEM read port for one clock per
    word: the core gets no tick in that clock** (its timing shifts by one cycle per word read).
  - IMEM (latch array) writes become visible one clock after the host write strobe; the core
    should be stopped while its IMEM is written.
  - Pins 8–14 read back the pad value (after ownership/diff), through the same 2-FF synchroniser.
    PINDIR reads return the core's own shadow oe bits.
* v1.2 (ISS notes, model/pemu_iss.py). The golden model follows v1.1; where both v1.0 and v1.1
  are silent it does the following (RTL must match for lock-step differential tests):
  - **Timing frame**: `Chip.step(ui, uio)` = one rising edge; outputs are a function of registers
    only. An input presented at step k is first seen by core/SPI logic at step k+2. A pin written
    by a tick at step k appears in the outputs of step k.
  - **Host SPI cycle**: SCK edges are detected with a third FF after the synchroniser, so a host
    SCK rise presented at step t is *acted on* at step t+2 (register/IMEM write, FIFO push, read
    capture all happen in that cycle). A core enabled by that write first ticks at t+3.
    MISO = shift-reg MSB; the reg is cleared while synchronised CS_N is high, loaded with the next
    response byte on the first detected SCK fall after a byte boundary and shifted on the others.
  - **Read capture points**: 0x02 captures the register when byte 2 (dummy) completes. 0x04
    fetches a word at the end of bytes 3, 5, 7, … (so a frame reading n words fetches — and
    steals a tick for — n+1 words; the stolen core's divider is also frozen that cycle).
    0x07 re-captures the status byte at the end of every byte.
  - **Write cycle of RESTART / GCTRL soft reset**: the affected core(s) get no tick in that cycle.
  - **Host vs core in one cycle**: the host write wins (CTRL.EN vs HALT, PINBASE vs MOV PINBASE,
    DBG_DATA vs a GPR write, EVENTS vs all core event updates). GCTRL: soft reset first, then set
    bits, then clear bits (clear wins over set for the same core).
  - **CHAIN** stalls if the destination TXF is full at the start of the cycle *or* the host pushes
    into that TXF in the same cycle. EVWAITC arbitration is among cores ticking in that cycle.
  - Writing START_PC alone does not move PC (only RESTART / reset / soft reset load it).
    IMEM is not cleared by rst_n. TIMESTAMP is not affected by soft reset; reads give the
    pre-edge value. DBG_SEL 15 reads 0; DBG_DATA writes with DBG_SEL ≥ 8 are ignored.
  - IMEM host writes land at the edge of the write cycle (core sees the new word next cycle).
  - Flags: ADDI C = carry of the unsigned 16-bit add rd + sext(imm9); MOV/NOT/SWAPB/BREV set Z,
    keep C; SBC Z is (result == 0).
  - CRC: `MOV CRC_LO/HI, rs` store raw 16 bits (not masked to W); masking to W happens on
    CRCINIT and on every feed (feed = shift, xor poly if fb, then mask).
  - Shift: LSB-first OSR loads are not masked to PULL_THRESH (stray upper bits never escape
    because the data bit is forced to 0 once ocount==0). The stuff run counter saturates at 15
    and stuffing triggers on run == N.
  - Pins ≥ 15 have no shadow: writes are ignored and PINDIR reads 0 there. MOVS LR stores rs[7:0];
    LR is masked to IMEM depth only when loaded into PC.
  - WAIT with timeout decrements r7 on *every* non-completing tick, including the first tick of
    an edge WAIT.
* v1.3 (differential testing, test/test_diff.py + verif/README.md). RTL and model run in lock-step
  at the pins (uo_out/uio_out/uio_oe compared every clock, internal state compared by backdoor every
  64 clocks and through SPI debug dumps) on constrained-random programs and host traffic. Every
  disagreement found, and the resolution (both sides now implement exactly this):
  - **MISO gating**: uo[7] = MISO shift-reg MSB AND NOT the *raw* (unsynchronised) ui[7] CS_N pin
    (RTL: combinational gate, so MISO is 0 in the same cycle CS_N rises, as §2 says). The model
    used the synchronised CS_N (1–2 cycles late). Model fixed.
  - **INB LSB-first** writes ISR[icount] ← bit (assignment). The model ORed the bit in, so stale
    ISR bits (after `MOV ISR, rs` or a SHIFTCFG change) survived a 0 sample. Model fixed.
  - **Stuffing run counter** is 4 bits and wraps (15+1 → 0); it does not saturate. Only observable
    if CODEC N is lowered mid-run below the current run (the run then passes N and stuffing
    resumes after the wrap). Model (saturating at 15) fixed; simpler hardware kept.
  - **Input synchroniser has no reset**: it keeps sampling the pads while rst_n is low, so the
    cycles right after reset see real pin levels (model used to zero it in reset). Model fixed.
  - **RESTART / soft-reset write cycle is not a tick at all** (v1.2 rule). The RTL used to suppress
    only the PC/flags/shift-state update in that cycle, while GPR writes, FIFO pop/push, CHAIN,
    events, PINBASE and HALT of the instruction ticking in that cycle still took effect. RTL fixed
    in src/pemu_core.v (`tick` gated by `~restart`; landed concurrently with the formal work and
    confirmed here by the directed `restart_cycle` scenario and mutant `restart_cycle_ticks`).
  - **GCTRL set and clear of the same core in one write: clear wins** (v1.2). The RTL had set
    winning; RTL fixed (src/pemu_core.v, concurrently with the formal work), confirmed by the
    directed `gctrl_priority` scenario.
  - Ambiguities flagged by the model author, checked against the RTL and kept as-is (identical
    on both sides, lock-step verified by directed scenarios):
    IMEM readback (0x04) fetches — and steals one core tick for — a word at the end of bytes
    3, 5, 7, …, i.e. **n+1 stolen ticks for n words read** (the last fetch is a prefetch);
    the **divider is frozen** in a stolen cycle (the tick is delayed, not lost);
    **IMEM write visibility**: a word written by the host in cycle t is fetched by the core from
    cycle t+1 on (the latch array is transparent in the low phase of t+1, so at clock edges it is
    indistinguishable from a flip-flop array; STA must cover the half-cycle latch→fetch path);
    writing a running core's IMEM is deterministic (but still discouraged);
    `MOV CRC_LO/HI, rs` store **raw 16 bits** (masking to W only on CRCINIT/feeds).
  - Not architecturally visible, so not compared: `last` (stuffing) while run = 0 (the RTL also
    sets it on STUFFRST/RESTART/mode-0 stuff bits; it is a don't-care until run ≠ 0); the edge-WAIT
    history encoding (RTL: sticky "seen ≠ l"; model: last sample — equivalent behaviour);
    STEP pending while the IMEM port is stolen (unreachable: SPI strobes are ≥ 16 clocks apart).
* v1.4 (formal verification, formal/README.md). SymbiYosys property sets over the unmodified RTL.
  No contract changes. Findings:
  - The RTL fixes for "RESTART / soft-reset cycle is not a tick" (`tick` gated by `~restart`) and
    "GCTRL clear wins over set" (EN update order: soft reset, set, clear) listed under v1.3 came
    from the formal `core/core.sby spec` task. That task failed on the original RTL
    (counterexample: a running core executes PULL/PUSH/EVSET/MOV CHAIN in the clock of a host
    CTRL write with RESTART=1; the FIFO/event/chain side effect happens while the core state is
    reset). It is now proven for every instruction and environment.
  - Stuff run counter wrap (v1.3): reachable (formal cover, depth 20) and proven to wrap.
  - Proven properties now part of the contract, i.e. regressions are bugs: every non-stalling
    instruction occupies exactly 1+d ticks; stalls only for the documented reasons and without
    side effects; the TX line never carries a run longer than N while CODEC is unchanged since
    STUFFRST/RESTART; ocount/icount ≤ 16; at most one TX-FIFO producer per cycle, no lost or
    duplicated CHAIN words; pads reflect only the owner core; no un-reset state reaches any
    output or host-readable value after reset (miter proofs).
* v1.5 (physical design, src/pemu_imem.v + src/config.json). No visible behaviour change; the
  RTL/model lock-step and the formal IMEM equivalence are unchanged.
  - **IMEM latch write phase moved from the low to the high clock phase.** The host strobe and
    address are captured on the *falling* edge of the strobe cycle t (negedge flops, no reset),
    the data on the rising edge t+1 (posedge flop, so it changes half a cycle after the latches
    close), and the selected word's latches are transparent during the high phase of t+1
    (gate = clk & we & decode, an explicit and2 cell so clk stays a direct input). Address/data
    flops load only on their own core's strobe (not mergeable across cores). A word
    written in cycle t is therefore still fetched from cycle t+1 on, exactly as before, but the
    latch→fetch→decode→writeback path now has a full clock period instead of the half period
    noted in v1.3 (it failed setup at the slow corner by ~0.3 ns before P&R). RTL simulation
    models the latch as a posedge write (identical at every edge, avoids a zero-delay race);
    synthesis, formal and the gate-level test use the real latch.
  - Synthesis uses `SYNTH_STRATEGY "AREA 0"` and excludes the `sg13cmos5l_IOPad*` cells
    (LibreLane 3.1's default `DELAY 4` buffered/up-sized the unplaced netlist to 976k µm², 81 % of
    the 8x4 core, and used IO pad cells as buffers).
