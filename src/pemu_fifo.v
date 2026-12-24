/*
 * PEMU 4-entry x 16-bit FIFO.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Full/empty are those of the current cycle: a push into a full FIFO is
 * ignored even if a pop happens in the same cycle; a pop from an empty FIFO
 * is ignored.  Head data is read combinationally.
 */
`default_nettype none

module pemu_fifo (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        flush,
    input  wire        push,
    input  wire [15:0] wdata,
    input  wire        pop,
    output wire [15:0] rdata,
    output wire [2:0]  level,
    output wire        full,
    output wire        empty
);
  reg [63:0] mem;
  reg [1:0]  rp, wp;
  reg [2:0]  cnt;

  assign full  = cnt[2];
  assign empty = (cnt == 3'd0);
  assign level = cnt;
  assign rdata = mem[{rp, 4'b0000} +: 16];

  wire do_push = push & ~full;
  wire do_pop  = pop & ~empty;

  always @(posedge clk) begin
    if (!rst_n || flush) begin
      rp  <= 2'd0;
      wp  <= 2'd0;
      cnt <= 3'd0;
    end else begin
      if (do_push) wp <= wp + 2'd1;
      if (do_pop)  rp <= rp + 2'd1;
      case ({do_push, do_pop})
        2'b10:   cnt <= cnt + 3'd1;
        2'b01:   cnt <= cnt - 3'd1;
        default: ;
      endcase
    end
  end

  // storage: no reset needed (guarded by cnt)
  always @(posedge clk) begin
    if (do_push) mem[{wp, 4'b0000} +: 16] <= wdata;
  end

endmodule
