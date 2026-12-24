// Host SPI miter (see xprop.sby): RX FIFO head garbage while empty differs between copies.
// Every flop of pemu_host_spi is reset, so after the reset edge the two copies must agree on
// every output forever.  Full proof: outputs are compared every cycle (k-induction on outputs
// with every internal flop compared).
`default_nettype none
module xprop_host (
    input wire        clk,
    input wire        rst_n,
    input wire        cs_n, sck, mosi,
    input wire [15:0] reg_rdata,
    input wire [15:0] imem_rdata,
    input wire        rxf_empty,
    input wire [15:0] rxf_head_a,
    input wire [15:0] rxf_head_b,
    input wire [7:0]  status
);
    always @(*) if (!rxf_empty) assume (rxf_head_a == rxf_head_b);
    wire [0:0] sck_d_a, sck_d_b;
    wire [2:0] bitcnt_a, bitcnt_b;
    wire [6:0] rx_sr_a, rx_sr_b;
    wire [2:0] bidx_a, bidx_b;
    wire [0:0] par_a, par_b;
    wire [7:0] cmd_a, cmd_b;
    wire [7:0] hi_a, hi_b;
    wire [7:0] lo_a, lo_b;
    wire [7:0] txb_a, txb_b;
    wire [7:0] miso_sr_a, miso_sr_b;
    wire [0:0] rx_valid_a, rx_valid_b;
`define HOST_INST(S) \
    wire miso_``S, reg_we_``S, imem_we_``S, imem_re_``S, txf_push_``S, rxf_pop_``S; \
    wire [7:0] reg_addr_``S, imem_addr_``S; wire [15:0] reg_wdata_``S, imem_wdata_``S, txf_wdata_``S; \
    wire [1:0] core_``S; \
    pemu_host_spi u_``S (.clk(clk), .rst_n(rst_n), .cs_n(cs_n), .sck(sck), .mosi(mosi), \
        .miso(miso_``S), .reg_we(reg_we_``S), .reg_addr(reg_addr_``S), .reg_wdata(reg_wdata_``S), \
        .reg_rdata(reg_rdata), .core(core_``S), .imem_addr(imem_addr_``S), .imem_we(imem_we_``S), \
        .imem_wdata(imem_wdata_``S), .imem_re(imem_re_``S), .imem_rdata(imem_rdata), \
        .txf_push(txf_push_``S), .txf_wdata(txf_wdata_``S), .rxf_pop(rxf_pop_``S), \
        .rxf_empty(rxf_empty), .rxf_head(rxf_head_``S), .status(status), \
        .sck_d(sck_d_``S), .bitcnt(bitcnt_``S), .rx_sr(rx_sr_``S), .bidx(bidx_``S), .par(par_``S), .cmd(cmd_``S), .hi(hi_``S), .lo(lo_``S), .txb(txb_``S), .miso_sr(miso_sr_``S), .rx_valid(rx_valid_``S));
    `HOST_INST(a)
    `HOST_INST(b)
    wire [69:0] o_a = {miso_a, reg_we_a, imem_we_a, imem_re_a, txf_push_a, rxf_pop_a, reg_addr_a,
                       imem_addr_a, reg_wdata_a, imem_wdata_a, core_a};
    wire [69:0] o_b = {miso_b, reg_we_b, imem_we_b, imem_re_b, txf_push_b, rxf_pop_b, reg_addr_b,
                       imem_addr_b, reg_wdata_b, imem_wdata_b, core_b};
    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);
    always @(*) if (past_valid) begin
        assert ({sck_d_a, bitcnt_a, rx_sr_a, bidx_a, par_a, cmd_a, hi_a, lo_a, txb_a, miso_sr_a, rx_valid_a} == {sck_d_b, bitcnt_b, rx_sr_b, bidx_b, par_b, cmd_b, hi_b, lo_b, txb_b, miso_sr_b, rx_valid_b});
        assert (o_a == o_b);
        if (txf_push_a) assert (txf_wdata_a == txf_wdata_b);
    end
endmodule
