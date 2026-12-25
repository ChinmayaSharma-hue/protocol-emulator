# Instruction memory options for PEMU on IHP SG13CMOS5L (8x4 tile)

Status: research + measurements, 2026-12-24. The numbers come from `synth/synth.sh`
(Yosys + ABC mapped to `sg13cmos5l_stdcell`, typ corner, 20 ns) and
`synth/sta.sh` (OpenSTA, slow corner, no wires). Test sources are in
`synth/memtest/`. They are cell areas before placement. P&R adds buffers, CTS
and hold fixing, so expect about 10–25 % more.

## 1. Budget

| item | value |
|------|-------|
| 8x4 die (tt-support-tools `tile_sizes.yaml`) | 1724.16 × 710.64 µm = 1.225 mm² |
| placeable core (`tt_block_8x4_pgvdd.def`: 186 rows × 3580 sites × 0.48 × 3.78 µm) | **1,208,173 µm²** |
| usable cell area at `PL_TARGET_DENSITY_PCT` 60 (template default) / 70 | 725k / 846k µm² |
| reference cells | dfrbpq_1 (DFF, async reset) 48.99 µm², dlhq_1 (latch) 30.84, dlhrq_1 27.22, mux2_1 18.14, mux4_1 38.10, nand2_1 7.26 |

The library has **no flip-flop without reset**. Every DFF is a `dfrbpq`, which costs 49 µm².
`lgcp_1`/`slgcp_1` (the clock-gating cells) are on the PDK's **synth and PnR exclude
lists**, so you cannot use a standard ICG cell.

## 2. Measured: one 64 × 16 memory (sync write, read port)

| implementation | cells | area µm² | µm²/bit | read path (slow corner) | notes |
|----------------|------:|---------:|--------:|------------------------|-------|
| DFF array (`mem_ff.v`) | 2752 | **83,032** | 81.1 | async, raddr→rdata ≈ 4.7 ns | 1024 dfrbpq (50.2k) + 1048 mux2 for the write enable (19.0k) + 64:1 mux4 tree (10.2k) |
| latch array (`mem_latch.v`, DFFRAM style) | 1939 | **41,644** | 40.7 | async, raddr→rdata ≈ 2.1 ns | 1024 dlhq (31.6k) + one-hot AOI read mux (a22oi/nand4, about 8k) + 23 input regs |
| IHP SRAM `RM_IHPSG13_1P_64x16_c2` | 1 macro | **15,240** (236.8 × 64.36 µm) | 14.9 | **synchronous**: clk→Q 2.97 ns typ / 4.99 ns slow | the macro blocks routing on Metal1–4, power needs a custom PDN step (§3) |

Scaled to the architecture (`NUM_CORES`=4 × 64 × 16 = 4 KiB):

| | 4 × 64×16 | % of 8x4 core | % of 60 %-density budget |
|--|---------:|----:|----:|
| DFF | 332k µm² | 27.5 % | 46 % |
| latch | 167k µm² | 13.8 % | 23 % |
| SRAM 64x16 ×4 | 61k µm² (+ halo/channel loss) | 5.0 % | 8.4 % |

For depth scaling (one core, 256 × 16): DFF **334k µm²**, latch **162k µm²**,
SRAM `RM_IHPSG13_1P_256x16_c2_bm_bist` **28.1k µm²** (236.8 × 118.78 µm).
At 256 words per core, four latch IMEMs (648k) would use the whole budget, but four SRAMs (112k)
fit easily.

## 3. IHP SRAM macros in the TT CMOS5L flow: what exists and how to use them

**They exist and the Tiny Tapeout flow supports them (experimental).**

* PDK: `ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram` is a symlink to
  `ihp-sg13g2/libs.ref/sg13g2_sram`. It is present in IHP-Open-PDK
  `e73adb4045731ddec21634146d536380057f6a26`, which is the revision LibreLane 3.1.0
  pins (`librelane/pdk_hashes.yaml`, `ihp-sg13`) and which the ttihp27a GDS action
  installs through ciel. Views: gds, lef, lib (typ 1p20V 25C, slow 1p08V 125C,
  fast 1p32V m55C), verilog, cdl. All macro geometry is on Metal1–Metal4,
  which matches CMOS5L (M1–M4 + TopMetal1).
* Available single-port macros, with LEF size in µm:
  64x16_c2 236.8×64.36 (no BIST) · 64x64 784.48×64.36 · 256x8_c3 236.8×74.1 ·
  256x16 236.8×118.78 · 256x32 416.64×118.78 · 256x48 · 256x64 ·
  512x8_c3 236.8×110.38 · 512x16 236.8×191.34 · 512x32 416.64×191.34 · 512x64 ·
  1024x8 146.88×336.46 · 1024x16 236.8×336.46 · 1024x32 · 1024x64 ·
  2048x32/64 · 4096x8/16 · 8192x32. Dual-port (`2P`): 64x22, 64x32 (702.83×74.87),
  256x8/16/32, 512x8/16/32, 1024x16/32. Most carry `_bm_bist`, which adds bit-mask
  and BIST ports that you tie off.
* Interface: `A_CLK, A_MEN, A_WEN, A_REN, A_ADDR, A_DIN, A_DOUT, A_DLY` (+ `A_BM`,
  `A_BIST_*` on `_bm_bist`). **`A_DLY` must be tied to 1.** Reads are
  **synchronous**: the address is captured on the rising A_CLK and data is valid
  about 3 ns (typ) or 5 ns (slow) later. 1024-deep parts are slower (4.25 / 7.12 ns).
* Reference designs:
  * `TinyTapeout/ttihp-cmos5l-sram-example` (256x16 in a 2x2 tile, uses
    `tt-gds-action@ttihp27a`). It is the canonical recipe and says "not proven in silicon
    yet, treat the SRAM power scheme as experimental".
  * Ken Pettit's `kdp1965/ihp-um-janestreet-prism` (8x4, two 512x32 macros, built for this
    same competition). The example's power step is adapted from it. Its
    `docs/hardening.md` records many routing and density problems with macros that
    are not at the die edge.
  * tt-support-tools PR #187 lets the SRAM.drawing / DigiBnd marker layers through the
    CMOS5L precheck (tested with 1024x8).
* Integration steps, from the example:
  1. Blackbox module (`src/sram_bb.v`, `(* blackbox *)`, `ifndef SIM`), listed in
     `info.yaml` source_files. For simulation, use the IHP behavioural model with `-DFUNCTIONAL -DSIM`.
  2. `src/config.json`: `MACROS` {gds/lef/lib from `pdk_dir::libs.ref/sg13cmos5l_sram/...`,
     `instances` with location + orientation `N`/`FS`}, `PDN_MACRO_CONNECTIONS`
     (`"<inst> VPWR VGND VDD! VSS!"` and `"<inst> VPWR VGND VDDARRAY! VSS!"`, using the
     hierarchical name after flattening, regex-escaped for generate blocks),
     `PDN_CFG` = custom `pdn_cfg.tcl` without the per-macro grid,
     `meta.substituting_steps {"+OpenROAD.GeneratePDN": "Project.ExtendPowerStripes"}`
     (the plugin `librelane_plugin_sram_pdn.py` + `odb_stripes.py` go at the repo root),
     `ERROR_ON_PDN_VIOLATIONS 0`, `RUN_MAGIC_DRC 0`, `ERROR_ON_ILLEGAL_OVERLAPS 0`,
     optional `EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER true`.
  3. The PDN stripes must match the macro's Metal4 supply columns (11.24 µm pitch):
     `FP_PDN_VPITCH 44.96, VWIDTH 2.1, VSPACING 3.52, VOFFSET 6.15`, with the macro at
     x = 3.36 + n·11.24 µm and y on a row boundary (n·3.78). The 64x16_c2 and 256x16 macros
     have **identical** supply-column positions, so the example's numbers apply to
     both without changes. Stacked macros must share the same x.
  4. Each macro is a routing wall on every project layer (M1–M4; TopMetal1 is
     reserved for the chip grid). Put macros on a die edge with the pin side facing
     the logic, so that no net has to cross one.
  5. After hardening, check the `*-project-extendpowerstripes` log, LVS, and
     `irdrop.rpt` ("all shapes connected").

## 4. Recommendation

**Use latch-based IMEM (DFFRAM style) for the 4 × 64 × 16 baseline.** Keep the SRAM path as the
upgrade if we want deeper programs.

Why:
1. **Area is not what limits 64 words.** Latch IMEM is 167k µm² (23 % of the 60 % budget),
   which leaves about 560k µm² for four cores, FIFOs, CRC, host SPI and pinmux. DFF IMEM
   doubles the cost (332k) for no benefit, so do not use DFFs.
2. **It keeps the contract.** ARCHITECTURE.md specifies an async-read IMEM and "every
   instruction 1+delay ticks". The latch array reads in about 2.1 ns (slow) with no pipeline
   change. An SRAM would need the fetch to be addressed by *next_pc*, so that the
   instruction for tick t is read at tick t−1. This is doable but adds next-PC logic → SRAM
   setup to the critical path, and it is awkward with the fractional divider (hold
   the address or gate `A_MEN` on non-tick cycles) and with host writes (arbitrate or
   allow them only while the core is halted).
3. **Risk.** The SRAM power scheme is unproven in silicon, needs a custom LibreLane step,
   turns DRC/PDN checks off, and makes routing walls. That risk is worth taking only if
   the extra depth matters.

Latch implementation rules (the RTL agent owns `src/`; these are the PD constraints):
* One shared write-data register (and address/strobe registers) per memory. Each
  word's latch enable is the decoded strobe combined with the clock in a glitch-free
  way, so the latches are transparent only while the registered data is stable. Because
  `lgcp` is excluded, build the gate from a latch + AND (DFFRAM pattern)
  or use a negative-level `dllrq` scheme. Expect OpenSTA to report "clock gating
  checks" on these enables. That is intended, and they must meet timing in the post-PnR STA.
* Keep the read mux as a one-hot AND-OR (Yosys infers this, as measured). Do not build a
  mux2 cascade.
* `dlhrq_1` (27.22 µm²) is smaller than `dlhq_1` (30.84 µm²). Instantiating `dlhrq` with
  RESET_B tied high would save about 3.7k µm² per 64×16. That is optional, and it needs tie
  cells.
* Make the depth a parameter. With latches at about 41k µm² per 64×16 (and about 2.6k µm²
  per extra 4 words per core), 4 × 96 words is about 250k µm² if area remains at the end.

When to switch to SRAM: if we want ≥ 128 words per core, or a shared trace buffer for the
sniffer/logic-analyzer showcase. Good candidates are 4 × `RM_IHPSG13_1P_64x16_c2`
(4 × 15.2k), 4 × `256x16_c2_bm_bist` (4 × 28.1k, 256-word programs) or one
`1024x16` / `512x32` as a capture buffer. Put them all on the bottom edge
(side by side, each x on the 11.24 µm grid) and copy the ttihp-cmos5l-sram-example plugin.

## 5. First synthesis of the real RTL (2026-12-24, behavioural DFF `pemu_imem`)

`synth/synth.sh -n` (area mode, typ): **669k µm², 40.5k cells**, which is 55 % of the 8x4 core
and 92 % of the 60 %-density budget. The buffered default mode gives 751k µm² and
slow-corner pre-layout slack of +7.5 ns at 20 ns. By module (`-k`): pemu_core about 70k ×4, **pemu_imem 83k ×4 = 332k (about 50 %)**,
pemu_fifo 5.6k ×8, host SPI 7.1k, regs 6.7k, pinmux 3.3k. Swapping in the latch IMEM
cuts the total to about 504k µm² (≈70 % of the 60 % budget). This is the main reason
for the recommendation above.
