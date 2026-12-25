/*
 * PEMU per-core instruction memory: DEPTH x 16, one host write port, one
 * asynchronous read port.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Default implementation: latch array (about half the area of flip-flops).
 *   - cycle N        : host presents we/waddr/wdata (single-cycle strobe, from
 *                      posedge flops in the host SPI block)
 *   - falling edge in cycle N: strobe and address are captured in negedge
 *                      flops (we_n, wa_n); the word decode then settles during
 *                      the low phase.
 *   - edge N+1       : data is captured in a posedge flop (wd_q).
 *   - high phase of cycle N+1: the selected word's latches are transparent
 *     (gate = clk & we_n & (wa_n == i)) and capture wd_q, closing at the
 *     falling edge; wd_q next changes half a cycle later (hold margin).  we_n/wa_n only change while clk is low, so the gates are
 *     glitch-free (same structure as an AND-type clock gate with a negedge
 *     enable flop; STA checks it as a clock-gating check).
 *   A written word is therefore readable from edge N+1 on, exactly like a
 *   flip-flop array, and the latch -> fetch -> core-flop path gets a full
 *   clock period (latch opens at the rising edge, the core samples at the
 *   next one).  The earlier design opened the latches in the low phase of
 *   N+1, which left only half a period for IMEM read -> decode -> writeback.
 *
 * Simulation (no SYNTHESIS define) models the latch as a posedge write of
 * the same word, which is what it is at every clock edge; this avoids the
 * zero-delay race between the latch opening and the core's flops sampling
 * at the same rising edge.  Synthesis and formal (yosys defines SYNTHESIS)
 * use the latch; formal/imem proves it equals the flip-flop reference, and
 * the gate-level test runs the real cells.
 *
 * Define PEMU_IMEM_FF to fall back to a plain flip-flop array.
 * Contents after power-up are undefined in silicon; simulation starts at 0 (NOP).
 */
`default_nettype none

module pemu_imem #(
    parameter AW = 6
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [15:0]   wdata,
    input  wire [AW-1:0] raddr,
    output wire [15:0]   rdata
);
  localparam DEPTH = 1 << AW;

`ifdef PEMU_IMEM_FF
  reg [15:0] mem [0:DEPTH-1];
`ifndef SYNTHESIS
  integer i;
  initial begin
    for (i = 0; i < DEPTH; i = i + 1) mem[i] = 16'h0000;
  end
`endif
  always @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
  end
  assign rdata = mem[raddr];
  wire _unused = &{1'b0, rst_n};

`else
  // Write strobe and address: negedge flops (they gate the clock, so they may only change
  // while clk is low).  Data: posedge flop, so it changes half a cycle after the latches close
  // (wide hold margin for 64 latch D pins per bit).  Address and data only load on this core's
  // own strobe, so synthesis cannot merge them across the four cores (a merged copy fans out
  // over the whole die) and they do not toggle on other cores' writes.
  // No reset on we_n: `we` comes from the host SPI block, which is synchronously reset, so
  // we_n is 0 from the first falling edge after the first reset clock.  (A reset here
  // would add a half-cycle path from the rst_n pad to these negedge flops.)
  reg [AW-1:0] wa_n;
  reg          we_n;
  always @(negedge clk) begin
    we_n <= we;
    if (we) wa_n <= waddr;
  end
  wire _unused = &{1'b0, rst_n};

  wire [DEPTH*16-1:0] flat;
`ifdef SYNTHESIS
  reg [15:0] wd_q;
  always @(posedge clk) begin
    if (we) wd_q <= wdata;
  end
`endif
  genvar gi;
  generate
    for (gi = 0; gi < DEPTH; gi = gi + 1) begin : g_word
      wire sel = we_n & (wa_n == gi);
      reg [15:0] word;
`ifdef SYNTHESIS
      wire gate;
`ifdef SCL_sg13cmos5l_stdcell
      // explicit cell keeps clk a direct input of the last gate (no ABC restructuring)
      sg13cmos5l_and2_1 u_gate (.A(clk), .B(sel), .X(gate));
`else
      assign gate = clk & sel;
`endif
      /* verilator lint_off LATCH */
      always @(*) begin
        if (gate) word = wd_q;     // intentional level-sensitive latch
      end
      /* verilator lint_on LATCH */
`else
      // simulation model of the latch (see header): at the edge that opens the latch, wd_q
      // takes `wdata` (sel implies we in the previous cycle), and that is what the latch holds
      initial word = 16'h0000;
      always @(posedge clk) begin
        if (sel) word <= wdata;
      end
`endif
      assign flat[gi*16 +: 16] = word;
    end
  endgenerate

  assign rdata = flat[{raddr, 4'b0000} +: 16];
`endif

endmodule
