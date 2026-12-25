// Core miter: see xprop.sby.  Generated layout; state list = every flop of pemu_core.
`default_nettype none
module xprop_core (
    input wire        clk,
    input wire        rst_n,
    input wire        host_we,
    input wire [3:0]  host_addr,
    input wire [15:0] host_wdata,
    input wire        g_set_en, g_clr_en, g_soft_rst,
    input wire [15:0] ins,
    input wire        freeze,
    input wire        txf_empty,
    input wire [15:0] txf_head_a,
    input wire [15:0] txf_head_b,
    input wire [2:0]  txf_level,
    input wire        txf_drop,
    input wire        rxf_full,
    input wire [2:0]  rxf_level,
    input wire        chain_ack,
    input wire [31:0] pin_in,
    input wire [7:0]  events,
    input wire        evc_grant,
    input wire [15:0] timestamp
);
    // the FIFO head is garbage while the FIFO is empty: give each copy its own garbage
    always @(*) if (!txf_empty) assume (txf_head_a == txf_head_b);

    wire [0:0] en_a;
    wire [7:0] start_pc_a;
    wire [15:0] div_int_a;
    wire [7:0] div_frac_a;
    wire [4:0] pinbase_a;
    wire [13:0] shcfg_a;
    wire [31:0] poly_a;
    wire [6:0] crccfg_a;
    wire [7:0] codec_a;
    wire [3:0] dbg_sel_a;
    wire [7:0] drops_a;
    wire [5:0] pc_a;
    wire [127:0] rfv_a;
    wire [0:0] fz_a;
    wire [0:0] fc_a;
    wire [0:0] fs_a;
    wire [0:0] fe_a;
    wire [7:0] lr_a;
    wire [15:0] osr_a;
    wire [4:0] ocnt_a;
    wire [15:0] isr_a;
    wire [4:0] icnt_a;
    wire [31:0] crc_a;
    wire [3:0] run_a;
    wire [0:0] last_a;
    wire [0:0] ntx_a;
    wire [0:0] nrx_a;
    wire [15:0] dly_a;
    wire [0:0] waiting_a;
    wire [0:0] prev_a;
    wire [15:0] outmask_a;
    wire [15:0] div_cnt_a;
    wire [7:0] div_acc_a;
    wire [0:0] step_pend_a;
    wire [0:0] en_b;
    wire [7:0] start_pc_b;
    wire [15:0] div_int_b;
    wire [7:0] div_frac_b;
    wire [4:0] pinbase_b;
    wire [13:0] shcfg_b;
    wire [31:0] poly_b;
    wire [6:0] crccfg_b;
    wire [7:0] codec_b;
    wire [3:0] dbg_sel_b;
    wire [7:0] drops_b;
    wire [5:0] pc_b;
    wire [127:0] rfv_b;
    wire [0:0] fz_b;
    wire [0:0] fc_b;
    wire [0:0] fs_b;
    wire [0:0] fe_b;
    wire [7:0] lr_b;
    wire [15:0] osr_b;
    wire [4:0] ocnt_b;
    wire [15:0] isr_b;
    wire [4:0] icnt_b;
    wire [31:0] crc_b;
    wire [3:0] run_b;
    wire [0:0] last_b;
    wire [0:0] ntx_b;
    wire [0:0] nrx_b;
    wire [15:0] dly_b;
    wire [0:0] waiting_b;
    wire [0:0] prev_b;
    wire [15:0] outmask_b;
    wire [15:0] div_cnt_b;
    wire [7:0] div_acc_b;
    wire [0:0] step_pend_b;
    wire [15:0] host_rdata_a, rxf_wdata_a, chain_data_a;
    wire en_o_a, txf_pop_a, rxf_push_a, chain_req_a, evc_req_a;
    wire [5:0] imem_addr_a; wire [14:0] pin_out_a, pin_oe_a;
    wire [7:0] ev_set_a, ev_clr_a; wire [2:0] evc_idx_a;
    pemu_core u_a (
        .clk(clk), .rst_n(rst_n), .host_we(host_we), .host_addr(host_addr),
        .host_wdata(host_wdata), .host_rdata(host_rdata_a), .g_set_en(g_set_en),
        .g_clr_en(g_clr_en), .g_soft_rst(g_soft_rst), .en_o(en_o_a),
        .imem_addr(imem_addr_a), .ins(ins), .freeze(freeze), .txf_empty(txf_empty),
        .txf_head(txf_head_a), .txf_level(txf_level), .txf_pop(txf_pop_a),
        .txf_drop(txf_drop), .rxf_full(rxf_full), .rxf_level(rxf_level),
        .rxf_push(rxf_push_a), .rxf_wdata(rxf_wdata_a), .chain_req(chain_req_a),
        .chain_data(chain_data_a), .chain_ack(chain_ack), .pin_in(pin_in),
        .pin_out(pin_out_a), .pin_oe(pin_oe_a), .events(events), .ev_set(ev_set_a),
        .ev_clr(ev_clr_a), .evc_req(evc_req_a), .evc_idx(evc_idx_a),
        .evc_grant(evc_grant), .timestamp(timestamp),
        .en(en_a), .start_pc(start_pc_a), .div_int(div_int_a), .div_frac(div_frac_a), .pinbase(pinbase_a), .shcfg(shcfg_a), .poly(poly_a), .crccfg(crccfg_a), .codec(codec_a), .dbg_sel(dbg_sel_a), .drops(drops_a), .pc(pc_a), .rfv(rfv_a), .fz(fz_a), .fc(fc_a), .fs(fs_a), .fe(fe_a), .lr(lr_a), .osr(osr_a), .ocnt(ocnt_a), .isr(isr_a), .icnt(icnt_a), .crc(crc_a), .run(run_a), .last(last_a), .ntx(ntx_a), .nrx(nrx_a), .dly(dly_a), .waiting(waiting_a), .prev(prev_a), .outmask(outmask_a), .div_cnt(div_cnt_a), .div_acc(div_acc_a), .step_pend(step_pend_a) );
    wire [15:0] host_rdata_b, rxf_wdata_b, chain_data_b;
    wire en_o_b, txf_pop_b, rxf_push_b, chain_req_b, evc_req_b;
    wire [5:0] imem_addr_b; wire [14:0] pin_out_b, pin_oe_b;
    wire [7:0] ev_set_b, ev_clr_b; wire [2:0] evc_idx_b;
    pemu_core u_b (
        .clk(clk), .rst_n(rst_n), .host_we(host_we), .host_addr(host_addr),
        .host_wdata(host_wdata), .host_rdata(host_rdata_b), .g_set_en(g_set_en),
        .g_clr_en(g_clr_en), .g_soft_rst(g_soft_rst), .en_o(en_o_b),
        .imem_addr(imem_addr_b), .ins(ins), .freeze(freeze), .txf_empty(txf_empty),
        .txf_head(txf_head_b), .txf_level(txf_level), .txf_pop(txf_pop_b),
        .txf_drop(txf_drop), .rxf_full(rxf_full), .rxf_level(rxf_level),
        .rxf_push(rxf_push_b), .rxf_wdata(rxf_wdata_b), .chain_req(chain_req_b),
        .chain_data(chain_data_b), .chain_ack(chain_ack), .pin_in(pin_in),
        .pin_out(pin_out_b), .pin_oe(pin_oe_b), .events(events), .ev_set(ev_set_b),
        .ev_clr(ev_clr_b), .evc_req(evc_req_b), .evc_idx(evc_idx_b),
        .evc_grant(evc_grant), .timestamp(timestamp),
        .en(en_b), .start_pc(start_pc_b), .div_int(div_int_b), .div_frac(div_frac_b), .pinbase(pinbase_b), .shcfg(shcfg_b), .poly(poly_b), .crccfg(crccfg_b), .codec(codec_b), .dbg_sel(dbg_sel_b), .drops(drops_b), .pc(pc_b), .rfv(rfv_b), .fz(fz_b), .fc(fc_b), .fs(fs_b), .fe(fe_b), .lr(lr_b), .osr(osr_b), .ocnt(ocnt_b), .isr(isr_b), .icnt(icnt_b), .crc(crc_b), .run(run_b), .last(last_b), .ntx(ntx_b), .nrx(nrx_b), .dly(dly_b), .waiting(waiting_b), .prev(prev_b), .outmask(outmask_b), .div_cnt(div_cnt_b), .div_acc(div_acc_b), .step_pend(step_pend_b) );


    wire [396:0] st_a = {en_a, start_pc_a, div_int_a, div_frac_a, pinbase_a, shcfg_a, poly_a, crccfg_a, codec_a, dbg_sel_a, drops_a, pc_a, rfv_a, fz_a, fc_a, fs_a, fe_a, lr_a, osr_a, ocnt_a, isr_a, icnt_a, crc_a, run_a, last_a, ntx_a, nrx_a, dly_a, waiting_a, prev_a, outmask_a, div_cnt_a, div_acc_a, step_pend_a};
    wire [396:0] st_b = {en_b, start_pc_b, div_int_b, div_frac_b, pinbase_b, shcfg_b, poly_b, crccfg_b, codec_b, dbg_sel_b, drops_b, pc_b, rfv_b, fz_b, fc_b, fs_b, fe_b, lr_b, osr_b, ocnt_b, isr_b, icnt_b, crc_b, run_b, last_b, ntx_b, nrx_b, dly_b, waiting_b, prev_b, outmask_b, div_cnt_b, div_acc_b, step_pend_b};

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);

    always @(*) if (past_valid) begin
        assert (st_a == st_b);                       // inductive: the whole state converges at reset
        assert (pin_out_a == pin_out_b && pin_oe_a == pin_oe_b);
        assert (host_rdata_a == host_rdata_b && en_o_a == en_o_b && imem_addr_a == imem_addr_b);
        assert (txf_pop_a == txf_pop_b && rxf_push_a == rxf_push_b && chain_req_a == chain_req_b);
        assert (ev_set_a == ev_set_b && ev_clr_a == ev_clr_b && evc_req_a == evc_req_b);
        if (rxf_push_a)  assert (rxf_wdata_a == rxf_wdata_b);
        if (chain_req_a) assert (chain_data_a == chain_data_b);
    end
endmodule
