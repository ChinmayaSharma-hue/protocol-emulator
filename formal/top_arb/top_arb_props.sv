// Host-vs-CHAIN TX FIFO arbitration (docs/ARCHITECTURE.md s.6 SPR 16 CHAIN, change log v1.2):
// "host write has priority; CHAIN stalls if the destination TXF is full at the start of the
// cycle or the host pushes into that TXF in the same cycle".
// Claim: in every cycle and for every core, a word is written into the TX FIFO iff exactly one
// producer considers it delivered -- the host (accepted, not counted as dropped) or the source
// core (its MOV CHAIN instruction completes). Never both, never neither, data unchanged.
`default_nettype none
module top_arb_props (
    input wire        clk,
    input wire        rst_n,
    input wire        ena,
    input wire [7:0]  ui_in,
    input wire [7:0]  uio_in,
    // cut host-decoder strobes and instruction words
    input wire [63:0] ins,
    input wire        h_txf_push,
    input wire [15:0] h_txf_wdata,
    input wire [1:0]  h_core,
    input wire        h_imem_re,
    input wire [7:0]  h_imem_addr,
    input wire        h_imem_we,
    input wire [15:0] h_imem_wdata,
    input wire        h_reg_we,
    input wire [7:0]  h_reg_addr,
    input wire [15:0] h_reg_wdata,
    input wire        h_rxf_pop
);
    wire [7:0]  uo_out, uio_out, uio_oe;
    wire [3:0]  txf_push, txf_full, txf_drop, chain_req, chain_ack;
    wire [63:0] txf_wdata, chain_data;
    wire [3:0]  done, chain_r, do_push;
    wire [7:0]  drops [0:3];

    tt_um_chinmayasharma_pemu dut (
        .ui_in(ui_in), .uo_out(uo_out), .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(ena), .clk(clk), .rst_n(rst_n),
        .ins(ins), .h_txf_push(h_txf_push), .h_txf_wdata(h_txf_wdata), .h_core(h_core),
        .h_imem_re(h_imem_re), .h_imem_addr(h_imem_addr), .h_imem_we(h_imem_we),
        .h_imem_wdata(h_imem_wdata), .h_reg_we(h_reg_we), .h_reg_addr(h_reg_addr),
        .h_reg_wdata(h_reg_wdata), .h_rxf_pop(h_rxf_pop),
        .txf_push(txf_push), .txf_full(txf_full), .txf_wdata(txf_wdata), .txf_drop(txf_drop),
        .chain_req(chain_req), .chain_ack(chain_ack), .chain_data(chain_data),
        .\g_core[0].u_core.done (done[0]), .\g_core[1].u_core.done (done[1]),
        .\g_core[2].u_core.done (done[2]), .\g_core[3].u_core.done (done[3]),
        .\g_core[0].u_core.chain_r (chain_r[0]), .\g_core[1].u_core.chain_r (chain_r[1]),
        .\g_core[2].u_core.chain_r (chain_r[2]), .\g_core[3].u_core.chain_r (chain_r[3]),
        .\g_core[0].u_core.drops (drops[0]), .\g_core[1].u_core.drops (drops[1]),
        .\g_core[2].u_core.drops (drops[2]), .\g_core[3].u_core.drops (drops[3]),
        .\g_core[0].u_txf.do_push (do_push[0]), .\g_core[1].u_txf.do_push (do_push[1]),
        .\g_core[2].u_txf.do_push (do_push[2]), .\g_core[3].u_txf.do_push (do_push[3])
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);

    // soft reset (GCTRL[8]) flushes every FIFO: words in flight that cycle are discarded by design
    wire soft_rst = h_reg_we && h_reg_addr == 8'h44 && h_reg_wdata[8];

    genvar c;
    generate for (c = 0; c < 4; c = c + 1) begin : g_arb
        localparam SRC = (c + 3) % 4;
        wire host_tx   = h_txf_push && h_core == c;
        wire host_acc  = host_tx && !txf_full[c];                  // host word accepted
        wire chain_acc = done[SRC] && chain_r[SRC];                // source core moved on
        always @(*) if (rst_n) begin
            // never both producers in one cycle (single write port), never a silent push
            assert (!(host_acc && chain_acc));
            assert (do_push[c] == (host_acc || chain_acc));
            // the word written is the producer's word
            if (host_acc)  assert (txf_wdata[16*c +: 16] == h_txf_wdata);
            if (chain_acc) assert (txf_wdata[16*c +: 16] == chain_data[16*SRC +: 16]);
            // the core only completes MOV CHAIN when its word is taken (no loss) and is held
            // (stalled) otherwise, so it retries the same word (no duplication)
            assert ((chain_req[SRC] && chain_ack[SRC]) == chain_acc);
            if (chain_req[SRC] && (host_tx || txf_full[c])) assert (!done[SRC]);
            // a refused host word is counted as dropped, an accepted one is not
            assert (txf_drop[c] == (host_tx && txf_full[c]));
        end
        // TXF_DROPS: saturating count of refused host words
        always @(posedge clk) if (past_valid && $past(rst_n) && rst_n && !$past(soft_rst)
                                  && !$past(h_reg_we && h_reg_addr == (8'h0C + 8'h10 * c))) begin
            if ($past(txf_drop[c])) assert (drops[c] == (($past(drops[c]) == 8'hFF) ? 8'hFF : $past(drops[c]) + 8'd1));
            else                    assert (drops[c] == $past(drops[c]));
        end
        // reachability: both producers contend for the same FIFO in one cycle
        always @(*) if (rst_n) begin
            cover (host_tx && chain_req[SRC] && !txf_full[c]);
            cover (chain_acc);
            cover (host_tx && txf_full[c]);
        end
    end endgenerate

    // host MISO is driven low whenever CS_N (ui[7]) is high (combinational gate on the pad)
    always @(*) if (ui_in[7]) assert (!uo_out[7]);
endmodule
