`default_nettype none
module regs_props (
    input wire        clk,
    input wire        rst_n,
    input wire        host_we,
    input wire [7:0]  host_addr,
    input wire [15:0] host_wdata,
    input wire [63:0] core_rdata,
    input wire [3:0]  core_en,
    input wire [31:0] ev_set,
    input wire [31:0] ev_clr,
    input wire [3:0]  evc_req,
    input wire [11:0] evc_idx
);
    wire [15:0] host_rdata, timestamp;
    wire [3:0]  core_we, g_set_en, g_clr_en, evc_grant;
    wire        g_soft_rst;
    wire [29:0] owner;
    wire [7:0]  diff_en, events;
    pemu_regs #(.NUM_CORES(4), .IMEM_DEPTH(64)) dut (
        .clk(clk), .rst_n(rst_n), .host_we(host_we), .host_addr(host_addr),
        .host_wdata(host_wdata), .host_rdata(host_rdata), .core_we(core_we),
        .core_rdata(core_rdata), .core_en(core_en), .g_set_en(g_set_en), .g_clr_en(g_clr_en),
        .g_soft_rst(g_soft_rst), .owner(owner), .diff_en(diff_en), .events(events),
        .ev_set(ev_set), .ev_clr(ev_clr), .evc_req(evc_req), .evc_idx(evc_idx),
        .evc_grant(evc_grant), .timestamp(timestamp));

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);

    // ---- decode
    genvar c;
    generate for (c = 0; c < 4; c = c + 1) begin : g_c
        always @(*) begin
            assert (core_we[c] == (host_we && host_addr[7:4] == c));
            if (host_addr[7:4] == c) assert (host_rdata == core_rdata[16*c +: 16]);
            // GCTRL strobes only from a GCTRL write
            assert (g_set_en[c] == (host_we && host_addr == 8'h44 && host_wdata[c]));
            assert (g_clr_en[c] == (host_we && host_addr == 8'h44 && host_wdata[4 + c]));
        end
    end endgenerate
    always @(*) begin
        assert (g_soft_rst == (host_we && host_addr == 8'h44 && host_wdata[8]));
        // a register write reaches exactly one block (one core, or the globals)
        assert ($countones(core_we) <= 1);
        if (host_addr == 8'h45) assert (host_rdata == 16'h5E10);
        if (host_addr == 8'h47) assert (host_rdata == 16'h0104);   // 64/4 = 16 words, 4 cores
        if (host_addr == 8'h44) assert (host_rdata == {12'h000, core_en});
        if (host_addr == 8'h46) assert (host_rdata == timestamp);
        if (host_addr >= 8'h48) assert (host_rdata == 16'h0000);    // unmapped reads 0
    end

    // ---- EVWAITC arbitration: per event index, exactly the lowest requesting core wins
    generate for (c = 0; c < 4; c = c + 1) begin : g_arb
        wire lower_same =
            (c > 0 && evc_req[0] && evc_idx[2:0] == evc_idx[3*c +: 3]) ||
            (c > 1 && evc_req[1] && evc_idx[5:3] == evc_idx[3*c +: 3]) ||
            (c > 2 && evc_req[2] && evc_idx[8:6] == evc_idx[3*c +: 3]);
        always @(*) assert (evc_grant[c] == (evc_req[c] && !lower_same));
    end endgenerate
    integer i, j;
    always @(*) for (i = 0; i < 4; i = i + 1) for (j = 0; j < 4; j = j + 1)
        if (i != j && evc_grant[i] && evc_grant[j]) assert (evc_idx[3*i +: 3] != evc_idx[3*j +: 3]);

    // ---- event flag update: host write overrides; else set wins over clear
    wire [7:0] set_all = ev_set[7:0] | ev_set[15:8] | ev_set[23:16] | ev_set[31:24];
    wire [7:0] clr_all = ev_clr[7:0] | ev_clr[15:8] | ev_clr[23:16] | ev_clr[31:24];
    always @(posedge clk) if (past_valid) begin
        if (!$past(rst_n)) begin
            assert (events == 8'h00 && owner == 30'd0 && diff_en == 8'h00 && timestamp == 16'd0);
        end else begin
            if ($past(host_we && host_addr == 8'h43)) assert (events == $past(host_wdata[7:0]));
            else assert (events == (($past(events) & ~$past(clr_all)) | $past(set_all)));
            assert (timestamp == $past(timestamp) + 16'd1);
            if ($past(host_we && host_addr == 8'h40)) assert (owner[15:0] == $past(host_wdata));
            else assert (owner[15:0] == $past(owner[15:0]));
            if ($past(host_we && host_addr == 8'h41)) assert (owner[29:16] == $past(host_wdata[13:0]));
            else assert (owner[29:16] == $past(owner[29:16]));
            if ($past(host_we && host_addr == 8'h42)) assert (diff_en == $past(host_wdata[7:0]));
            else assert (diff_en == $past(diff_en));
        end
    end
    always @(*) begin
        cover (evc_req == 4'b1111 && evc_idx == 12'd0 && evc_grant == 4'b0001);
        cover (evc_req[3] && evc_grant[3] && evc_req[0]);
    end
endmodule
