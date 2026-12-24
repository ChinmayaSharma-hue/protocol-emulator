/*
 * PEMU per-core instruction memory: DEPTH x 16, one host write port, one
 * asynchronous read port.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Default implementation: latch array (about half the area of flip-flops).
 *   - cycle N   : host presents we/waddr/wdata (single-cycle strobe)
 *   - edge N+1  : strobe, address and data are captured in flip-flops
 *   - low phase of cycle N+1: the selected word's latches are transparent
 *     (gate = we_q & (wa_q == i) & ~clk) and capture wd_q.
 *   The decode settles during the high phase while ~clk holds every gate low,
 *   so the gates are glitch-free; wd_q is stable for the whole cycle.
 *   A written word is therefore readable from cycle N+1 (second half) on,
 *   one cycle later than with flip-flops.  Host SPI accesses are hundreds of
 *   clocks apart, so this is invisible to software.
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
  reg [15:0]   wd_q;
  reg [AW-1:0] wa_q;
  reg          we_q;
  always @(posedge clk) begin
    if (!rst_n) we_q <= 1'b0;
    else        we_q <= we;
    wd_q <= wdata;
    wa_q <= waddr;
  end

  wire [DEPTH*16-1:0] flat;
  genvar gi;
  generate
    for (gi = 0; gi < DEPTH; gi = gi + 1) begin : g_word
      wire gate = we_q & (wa_q == gi) & ~clk;
      reg [15:0] word;
`ifndef SYNTHESIS
      initial word = 16'h0000;
`endif
      /* verilator lint_off LATCH */
      always @(*) begin
        if (gate) word = wd_q;     // intentional level-sensitive latch
      end
      /* verilator lint_on LATCH */
      assign flat[gi*16 +: 16] = word;
    end
  endgenerate

  assign rdata = flat[{raddr, 4'b0000} +: 16];
`endif

endmodule
