/*
 * PEMU pin multiplexer: pin ownership, differential pairs, input synchroniser.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Physical pin space (docs/ARCHITECTURE.md section 2):
 *   0..7   uio[0..7]   in/out/oe
 *   8..14  uo[0..6]    out only (reads return the driven pad value)
 *   15     -           reads 0
 *   16..23 ui[0..7]    in only
 *   24..31 -           reads 0
 * All readable pins pass through the same 2-FF synchroniser.
 */
`default_nettype none

module pemu_pinmux #(
    parameter NUM_CORES = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,
    input  wire [7:0]              ui_in,
    input  wire [7:0]              uio_in,
    input  wire [NUM_CORES*15-1:0] core_out,
    input  wire [NUM_CORES*15-1:0] core_oe,
    input  wire [29:0]             owner,     // 2 bits per physical pin 0..14
    input  wire [7:0]              diff_en,
    output wire [31:0]             pin_in,    // synchronised
    output wire [6:0]              uo_pins,   // uo[6:0]
    output wire [7:0]              uio_out,
    output wire [7:0]              uio_oe
);
  reg [14:0] own_out, own_oe;
  reg [14:0] pad_out;
  /* verilator lint_off UNUSEDSIGNAL */  // uo pins have no OE
  reg [14:0] pad_oe;
  /* verilator lint_on UNUSEDSIGNAL */
  integer k, cc;

  always @(*) begin
    for (k = 0; k < 15; k = k + 1) begin
      own_out[k] = 1'b0;
      own_oe[k]  = 1'b0;
      for (cc = 0; cc < NUM_CORES; cc = cc + 1) begin
        if (owner[2*k +: 2] == cc[1:0]) begin
          own_out[k] = core_out[cc*15 + k];
          own_oe[k]  = core_oe[cc*15 + k];
        end
      end
    end
    pad_out = own_out;
    pad_oe  = own_oe;
    for (k = 0; k < 7; k = k + 1) begin
      if (diff_en[k]) begin
        pad_out[2*k+1] = ~own_out[2*k];
        pad_oe[2*k+1]  = own_oe[2*k];
      end
    end
  end

  assign uio_out = pad_out[7:0];
  assign uio_oe  = pad_oe[7:0];
  assign uo_pins = pad_out[14:8];

  // 2-FF synchroniser over the 23 meaningful readable pins
  wire [22:0] raw = {ui_in, pad_out[14:8], uio_in};
  reg  [22:0] s1, s2;
  // no reset: the flops settle within two clocks while rst_n is held low
  always @(posedge clk) begin
    s1 <= raw;
    s2 <= s1;
  end

  assign pin_in = {8'h00, s2[22:15], 1'b0, s2[14:0]};

  wire _unused = &{1'b0, diff_en[7], rst_n};
endmodule
