/*
 * PEMU global registers, register address decode, event flags, timestamp.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Address map: 0x00..0x3F per-core (core = addr[5:4], offset = addr[3:0]);
 * 0x40.. global.  Per-core registers live in pemu_core; this block only
 * generates their write strobes and selects their read data.
 */
`default_nettype none

module pemu_regs #(
    parameter NUM_CORES  = 4,
    parameter IMEM_DEPTH = 64
) (
    input  wire                    clk,
    input  wire                    rst_n,
    // host register port
    input  wire                    host_we,
    input  wire [7:0]              host_addr,
    input  wire [15:0]             host_wdata,
    output reg  [15:0]             host_rdata,
    // per-core register port
    output wire [NUM_CORES-1:0]    core_we,
    input  wire [NUM_CORES*16-1:0] core_rdata,
    input  wire [NUM_CORES-1:0]    core_en,
    // GCTRL strobes
    output wire [NUM_CORES-1:0]    g_set_en,
    output wire [NUM_CORES-1:0]    g_clr_en,
    output wire                    g_soft_rst,
    // pin configuration
    output reg  [29:0]             owner,
    output reg  [7:0]              diff_en,
    // events
    output reg  [7:0]              events,
    input  wire [NUM_CORES*8-1:0]  ev_set,
    input  wire [NUM_CORES*8-1:0]  ev_clr,
    input  wire [NUM_CORES-1:0]    evc_req,
    input  wire [NUM_CORES*3-1:0]  evc_idx,
    output reg  [NUM_CORES-1:0]    evc_grant,
    // timestamp
    output reg  [15:0]             timestamp
);
  wire        is_core = (host_addr[7:6] == 2'b00);
  wire        we_glb  = host_we & (host_addr[7:3] == 5'b01000);
  wire [2:0]  ga      = host_addr[2:0];

  genvar gc;
  generate
    for (gc = 0; gc < NUM_CORES; gc = gc + 1) begin : g_we
      assign core_we[gc] = host_we & is_core & (host_addr[5:4] == gc);
    end
  endgenerate

  wire gctrl_we = we_glb & (ga == 3'd4);
  assign g_set_en   = gctrl_we ? host_wdata[NUM_CORES-1:0]   : {NUM_CORES{1'b0}};
  assign g_clr_en   = gctrl_we ? host_wdata[4 +: NUM_CORES]  : {NUM_CORES{1'b0}};
  assign g_soft_rst = gctrl_we & host_wdata[8];

  // ---- event arbitration: EVWAITC, lowest core index wins ties
  integer i, j;
  reg [7:0] set_all, clr_all;
  always @(*) begin
    set_all = 8'h00;
    clr_all = 8'h00;
    for (i = 0; i < NUM_CORES; i = i + 1) begin
      set_all = set_all | ev_set[8*i +: 8];
      clr_all = clr_all | ev_clr[8*i +: 8];
      evc_grant[i] = evc_req[i];
      for (j = 0; j < i; j = j + 1) begin
        if (evc_req[j] && (evc_idx[3*j +: 3] == evc_idx[3*i +: 3]))
          evc_grant[i] = 1'b0;
      end
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      owner     <= 30'h0;
      diff_en   <= 8'h00;
      events    <= 8'h00;
      timestamp <= 16'h0000;
    end else begin
      timestamp <= timestamp + 16'd1;
      if (we_glb && ga == 3'd3) events <= host_wdata[7:0];
      else                      events <= (events & ~clr_all) | set_all;
      if (we_glb && ga == 3'd0) owner[15:0]  <= host_wdata;
      if (we_glb && ga == 3'd1) owner[29:16] <= host_wdata[13:0];
      if (we_glb && ga == 3'd2) diff_en      <= host_wdata[7:0];
    end
  end

  // ---- read mux
  localparam integer CAPS_I = (((IMEM_DEPTH / 4) % 256) * 16) + (NUM_CORES % 16);
  wire [15:0] caps = CAPS_I[15:0];
  reg  [15:0] en16;
  integer k;
  always @(*) begin
    en16 = 16'h0000;
    for (k = 0; k < NUM_CORES; k = k + 1) en16[k] = core_en[k];
  end

  always @(*) begin
    host_rdata = 16'h0000;
    if (is_core) begin
      for (k = 0; k < NUM_CORES; k = k + 1)
        if (host_addr[5:4] == k[1:0]) host_rdata = core_rdata[16*k +: 16];
    end else if (host_addr[7:3] == 5'b01000) begin
      case (ga)
        3'd0: host_rdata = owner[15:0];
        3'd1: host_rdata = {2'b00, owner[29:16]};
        3'd2: host_rdata = {8'h00, diff_en};
        3'd3: host_rdata = {8'h00, events};
        3'd4: host_rdata = en16;
        3'd5: host_rdata = 16'h5E10;
        3'd6: host_rdata = timestamp;
        default: host_rdata = caps;
      endcase
    end
  end

endmodule
