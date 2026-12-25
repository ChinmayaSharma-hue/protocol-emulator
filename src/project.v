/*
 * Copyright (c) 2026 Chinmay
 * SPDX-License-Identifier: Apache-2.0
 *
 * PEMU - programmable protocol emulator.  Top level for Tiny Tapeout.
 * See docs/ARCHITECTURE.md for the architecture / ISA contract.
 */

`default_nettype none
/* verilator lint_off DECLFILENAME */  // TT requires src/project.v

module tt_um_chinmayasharma_pemu #(
    parameter NUM_CORES  = 4,
    parameter IMEM_DEPTH = 64
) (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);
  localparam AW = $clog2(IMEM_DEPTH);
  localparam N  = NUM_CORES;

  // ------------------------------------------------------------------ pins
  wire [31:0]    pin_in;
  wire [N*15-1:0] core_out, core_oe;
  wire [29:0]    owner;
  wire [7:0]     diff_en;
  wire [6:0]     uo_pins;

  pemu_pinmux #(.NUM_CORES(N)) u_pinmux (
      .clk     (clk),
      .rst_n   (rst_n),
      .ui_in   (ui_in),
      .uio_in  (uio_in),
      .core_out(core_out),
      .core_oe (core_oe),
      .owner   (owner),
      .diff_en (diff_en),
      .pin_in  (pin_in),
      .uo_pins (uo_pins),
      .uio_out (uio_out),
      .uio_oe  (uio_oe)
  );

  // ------------------------------------------------------------------ host SPI
  wire        miso;
  wire        h_reg_we;
  wire [7:0]  h_reg_addr;
  wire [15:0] h_reg_wdata, h_reg_rdata;
  wire [1:0]  h_core;
  /* verilator lint_off UNUSEDSIGNAL */  // address bits above IMEM depth ignored
  wire [7:0]  h_imem_addr;
  /* verilator lint_on UNUSEDSIGNAL */
  wire        h_imem_we, h_imem_re;
  wire [15:0] h_imem_wdata;
  reg  [15:0] h_imem_rdata;
  wire        h_txf_push, h_rxf_pop;
  wire [15:0] h_txf_wdata;
  reg         h_rxf_empty;
  reg  [15:0] h_rxf_head;
  reg  [7:0]  h_status;

  // host SPI pins come through the shared synchroniser (pins 21..23)
  pemu_host_spi u_host (
      .clk       (clk),
      .rst_n     (rst_n),
      .cs_n      (pin_in[23]),
      .sck       (pin_in[22]),
      .mosi      (pin_in[21]),
      .miso      (miso),
      .reg_we    (h_reg_we),
      .reg_addr  (h_reg_addr),
      .reg_wdata (h_reg_wdata),
      .reg_rdata (h_reg_rdata),
      .core      (h_core),
      .imem_addr (h_imem_addr),
      .imem_we   (h_imem_we),
      .imem_wdata(h_imem_wdata),
      .imem_re   (h_imem_re),
      .imem_rdata(h_imem_rdata),
      .txf_push  (h_txf_push),
      .txf_wdata (h_txf_wdata),
      .rxf_pop   (h_rxf_pop),
      .rxf_empty (h_rxf_empty),
      .rxf_head  (h_rxf_head),
      .status    (h_status)
  );

  assign uo_out = {miso & ~ui_in[7], uo_pins};

  // ------------------------------------------------------------------ global registers
  wire [N-1:0]    core_we, core_en, g_set_en, g_clr_en;
  wire            g_soft_rst;
  wire [N*16-1:0] core_rdata;
  wire [7:0]      events;
  wire [N*8-1:0]  ev_set, ev_clr;
  wire [N-1:0]    evc_req, evc_grant;
  wire [N*3-1:0]  evc_idx;
  wire [15:0]     timestamp;

  pemu_regs #(.NUM_CORES(N), .IMEM_DEPTH(IMEM_DEPTH)) u_regs (
      .clk       (clk),
      .rst_n     (rst_n),
      .host_we   (h_reg_we),
      .host_addr (h_reg_addr),
      .host_wdata(h_reg_wdata),
      .host_rdata(h_reg_rdata),
      .core_we   (core_we),
      .core_rdata(core_rdata),
      .core_en   (core_en),
      .g_set_en  (g_set_en),
      .g_clr_en  (g_clr_en),
      .g_soft_rst(g_soft_rst),
      .owner     (owner),
      .diff_en   (diff_en),
      .events    (events),
      .ev_set    (ev_set),
      .ev_clr    (ev_clr),
      .evc_req   (evc_req),
      .evc_idx   (evc_idx),
      .evc_grant (evc_grant),
      .timestamp (timestamp)
  );

  // ------------------------------------------------------------------ cores
  wire [N*16-1:0] txf_head, txf_wdata, rxf_head, rxf_wdata, chain_data, ins;
  wire [N*3-1:0]  txf_level, rxf_level;
  wire [N-1:0]    txf_full, txf_empty, txf_pop, txf_push;
  wire [N-1:0]    rxf_full, rxf_empty, rxf_pop, rxf_push;
  wire [N-1:0]    chain_req, chain_ack, freeze, txf_drop;
  wire [N*AW-1:0] pc;

  genvar c;
  generate
    for (c = 0; c < N; c = c + 1) begin : g_core
      localparam SRC = (c + N - 1) % N;      // core whose CHAIN feeds this core's TXF
      wire sel      = (h_core == c);
      wire host_tx  = h_txf_push & sel;
      wire [AW-1:0] imem_raddr;

      assign freeze[c]    = h_imem_re & sel;
      assign imem_raddr   = freeze[c] ? h_imem_addr[AW-1:0] : pc[c*AW +: AW];
      assign txf_drop[c]  = host_tx & txf_full[c];
      assign chain_ack[SRC] = ~txf_full[c] & ~host_tx;
      assign txf_push[c]  = host_tx | (chain_req[SRC] & chain_ack[SRC]);
      assign txf_wdata[c*16 +: 16] = host_tx ? h_txf_wdata : chain_data[SRC*16 +: 16];
      assign rxf_pop[c]   = h_rxf_pop & sel;

      pemu_imem #(.AW(AW)) u_imem (
          .clk  (clk),
          .rst_n(rst_n),
          .we   (h_imem_we & sel),
          .waddr(h_imem_addr[AW-1:0]),
          .wdata(h_imem_wdata),
          .raddr(imem_raddr),
          .rdata(ins[c*16 +: 16])
      );

      pemu_fifo u_txf (
          .clk  (clk),
          .rst_n(rst_n),
          .flush(g_soft_rst),
          .push (txf_push[c]),
          .wdata(txf_wdata[c*16 +: 16]),
          .pop  (txf_pop[c]),
          .rdata(txf_head[c*16 +: 16]),
          .level(txf_level[c*3 +: 3]),
          .full (txf_full[c]),
          .empty(txf_empty[c])
      );

      pemu_fifo u_rxf (
          .clk  (clk),
          .rst_n(rst_n),
          .flush(g_soft_rst),
          .push (rxf_push[c]),
          .wdata(rxf_wdata[c*16 +: 16]),
          .pop  (rxf_pop[c]),
          .rdata(rxf_head[c*16 +: 16]),
          .level(rxf_level[c*3 +: 3]),
          .full (rxf_full[c]),
          .empty(rxf_empty[c])
      );

      pemu_core #(.CORE_ID(c), .IMEM_AW(AW)) u_core (
          .clk       (clk),
          .rst_n     (rst_n),
          .host_we   (core_we[c]),
          .host_addr (h_reg_addr[3:0]),
          .host_wdata(h_reg_wdata),
          .host_rdata(core_rdata[c*16 +: 16]),
          .g_set_en  (g_set_en[c]),
          .g_clr_en  (g_clr_en[c]),
          .g_soft_rst(g_soft_rst),
          .en_o      (core_en[c]),
          .imem_addr (pc[c*AW +: AW]),
          .ins       (ins[c*16 +: 16]),
          .freeze    (freeze[c]),
          .txf_empty (txf_empty[c]),
          .txf_head  (txf_head[c*16 +: 16]),
          .txf_level (txf_level[c*3 +: 3]),
          .txf_pop   (txf_pop[c]),
          .txf_drop  (txf_drop[c]),
          .rxf_full  (rxf_full[c]),
          .rxf_level (rxf_level[c*3 +: 3]),
          .rxf_push  (rxf_push[c]),
          .rxf_wdata (rxf_wdata[c*16 +: 16]),
          .chain_req (chain_req[c]),
          .chain_data(chain_data[c*16 +: 16]),
          .chain_ack (chain_ack[c]),
          .pin_in    (pin_in),
          .pin_out   (core_out[c*15 +: 15]),
          .pin_oe    (core_oe[c*15 +: 15]),
          .events    (events),
          .ev_set    (ev_set[c*8 +: 8]),
          .ev_clr    (ev_clr[c*8 +: 8]),
          .evc_req   (evc_req[c]),
          .evc_idx   (evc_idx[c*3 +: 3]),
          .evc_grant (evc_grant[c]),
          .timestamp (timestamp)
      );
    end
  endgenerate

  // ------------------------------------------------------------------ host-side muxes
  integer k;
  always @(*) begin
    h_imem_rdata = 16'h0000;
    h_rxf_head   = 16'h0000;
    h_rxf_empty  = 1'b1;
    h_status     = 8'h00;
    for (k = 0; k < N; k = k + 1) begin
      if (h_core == k[1:0]) begin
        h_imem_rdata = ins[k*16 +: 16];
        h_rxf_head   = rxf_head[k*16 +: 16];
        h_rxf_empty  = rxf_empty[k];
      end
      if (k < 4) begin
        h_status[k]     = ~rxf_empty[k];
        h_status[4 + k] = txf_full[k];
      end
    end
  end

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, 1'b0};

endmodule
