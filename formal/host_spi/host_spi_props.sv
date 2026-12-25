// Formal properties for src/pemu_host_spi.v.
// A host-side reference decoder (below) reassembles each MOSI byte at the (synchronised) SCK
// rising edge and samples MISO at the same edge, as a mode-0 SPI master does.  From the
// command table in docs/ARCHITECTURE.md s.5 (+ v1.1/v1.2 capture points) it predicts every
// strobe, address, data word and MISO response byte, and the DUT must match exactly.
`default_nettype none
module host_spi_props (
    input wire        clk,
    input wire        rst_n,
    input wire        cs_n,
    input wire        sck,
    input wire        mosi,
    input wire [15:0] reg_rdata,
    input wire [15:0] imem_rdata,
    input wire        rxf_empty,
    input wire [15:0] rxf_head,
    input wire [7:0]  status
);
    wire        miso, reg_we, imem_we, imem_re, txf_push, rxf_pop;
    wire [7:0]  reg_addr, imem_addr;
    wire [15:0] reg_wdata, imem_wdata, txf_wdata;
    wire [1:0]  core;
    // exposed internals (for inductive helper invariants only)
    wire        sck_d, par, rx_valid;
    wire [2:0]  bitcnt, bidx;
    wire [6:0]  rx_sr;
    wire [7:0]  cmd, hi, lo, txb, miso_sr;

    pemu_host_spi dut (
        .clk(clk), .rst_n(rst_n), .cs_n(cs_n), .sck(sck), .mosi(mosi), .miso(miso),
        .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_rdata(reg_rdata),
        .core(core), .imem_addr(imem_addr), .imem_we(imem_we), .imem_wdata(imem_wdata),
        .imem_re(imem_re), .imem_rdata(imem_rdata), .txf_push(txf_push), .txf_wdata(txf_wdata),
        .rxf_pop(rxf_pop), .rxf_empty(rxf_empty), .rxf_head(rxf_head), .status(status),
        .sck_d(sck_d), .bitcnt(bitcnt), .rx_sr(rx_sr), .bidx(bidx), .par(par), .cmd(cmd),
        .hi(hi), .lo(lo), .txb(txb), .miso_sr(miso_sr), .rx_valid(rx_valid));

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);

    // environment: only the host pops the RX FIFO, so a non-empty FIFO stays non-empty with a
    // stable head until the host pops it
    always @(posedge clk) if (past_valid && $past(rst_n && !rxf_empty && !rxf_pop)) begin
        assume (!rxf_empty);
        assume (rxf_head == $past(rxf_head));
    end

    // ------------------------------------------------------------------ reference decoder
    reg       h_sck_d;
    always @(posedge clk) h_sck_d <= rst_n ? sck : 1'b0;
    wire      h_rise = rst_n && !cs_n && sck && !h_sck_d;

    reg [2:0] h_bits;          // bits of the current byte received so far
    reg [6:0] h_sh, h_mo;      // MOSI / MISO bits of the current byte
    reg [2:0] h_idx;           // byte index in frame, saturating at 7
    reg       h_odd;           // byte index parity
    reg [7:0] h_cmd, h_b1, h_prev, h_iaddr, h_exp;
    reg [15:0] h_rd, h_iw, h_pw;
    reg       h_pv;

    wire       h_done = h_rise && h_bits == 3'd7;
    wire [7:0] h_byte = {h_sh, mosi};
    wire [7:0] h_mbyte = {h_mo, miso};        // MISO byte the master just received
    wire [7:0] cmd_now = (h_idx == 3'd0) ? h_byte : h_cmd;
    wire       ge3 = h_idx >= 3'd3, ge2 = h_idx >= 3'd2;

    // expected response byte for the *next* byte, decided when this byte completes
    reg [7:0] e_next;
    always @(*) begin
        e_next = 8'h00;
        case (cmd_now)
            8'h02: begin
                if (h_idx == 3'd2) e_next = reg_rdata[15:8];
                if (h_idx == 3'd3) e_next = h_rd[7:0];
            end
            8'h04: begin
                if (ge3 &&  h_odd) e_next = imem_rdata[15:8];
                if (ge3 && !h_odd) e_next = h_iw[7:0];
            end
            8'h06: begin
                if (ge2 && !h_odd) e_next = rxf_empty ? 8'h00 : rxf_head[15:8];
                if (ge3 &&  h_odd) e_next = h_pv ? h_pw[7:0] : 8'h00;
            end
            8'h07: e_next = status;
            default: ;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n || cs_n) begin
            h_bits <= 3'd0; h_sh <= 7'd0; h_mo <= 7'd0; h_idx <= 3'd0; h_odd <= 1'b0;
            h_cmd <= 8'h00; h_exp <= 8'h00; h_pv <= 1'b0;
        end else if (h_rise) begin
            h_bits <= h_bits + 3'd1;
            h_sh   <= h_byte[6:0];
            h_mo   <= h_mbyte[6:0];
            if (h_done) begin
                h_prev <= h_byte;
                h_exp  <= e_next;
                h_odd  <= !h_odd;
                if (h_idx != 3'd7) h_idx <= h_idx + 3'd1;
                if (h_idx == 3'd0) h_cmd <= h_byte;
                if (h_idx == 3'd1) h_b1  <= h_byte;
                if (cmd_now == 8'h02 && h_idx == 3'd2) h_rd <= reg_rdata;
                if (cmd_now == 8'h04 && ge3 && h_odd) h_iw <= imem_rdata;
                if (cmd_now == 8'h06 && ge2 && !h_odd) begin h_pv <= !rxf_empty; h_pw <= rxf_head; end
                // IMEM address: loaded by byte 2, +1 after every word written / fetched
                if ((cmd_now == 8'h03 || cmd_now == 8'h04) && h_idx == 3'd2) h_iaddr <= h_byte;
                if (cmd_now == 8'h03 && ge3 && !h_odd && h_idx != 3'd3) h_iaddr <= h_iaddr + 8'd1;
                if (cmd_now == 8'h04 && ge3 && h_odd) h_iaddr <= h_iaddr + 8'd1;
            end
        end
    end

    // ------------------------------------------------------------------ strobes
    wire in_frame = rst_n && !cs_n;
    wire want_we   = h_done && h_cmd == 8'h01 && h_idx == 3'd3;
    wire want_iwe  = h_done && h_cmd == 8'h03 && ge3 && !h_odd && h_idx != 3'd3;
    wire want_ire  = h_done && h_cmd == 8'h04 && ge3 && h_odd;
    wire want_push = h_done && h_cmd == 8'h05 && ge3 && h_odd;
    wire want_pop  = h_done && h_cmd == 8'h06 && ge3 && h_odd && h_pv;
    always @(*) if (past_valid && rst_n) begin
        assert (reg_we   == want_we);
        assert (imem_we  == want_iwe);
        assert (imem_re  == want_ire);
        assert (txf_push == want_push);
        assert (rxf_pop  == want_pop);
        // one host action per cycle at most
        assert ({1'b0, reg_we} + imem_we + imem_re + txf_push + rxf_pop <= 2'd1);
        if (reg_we)   assert (reg_addr == h_b1 && reg_wdata == {h_prev, h_byte});
        if (imem_we)  assert (core == h_b1[1:0] && imem_addr == h_iaddr && imem_wdata == {h_prev, h_byte});
        if (imem_re)  assert (core == h_b1[1:0] && imem_addr == h_iaddr);
        if (txf_push) assert (core == h_b1[1:0] && txf_wdata == {h_prev, h_byte});
        if (rxf_pop) begin
            assert (core == h_b1[1:0]);
            assert (!rxf_empty);                          // never pops an empty FIFO
            assert (h_mbyte == h_pw[15:8]);                // high byte of this word just went out
            assert (rxf_head == h_pw);                     // and it is the word being popped
        end
        // 0x02: register address is stable from byte 1 on
        if (h_cmd == 8'h02 && ge2) assert (reg_addr == h_b1);
        // MISO: every response byte is exactly the predicted byte (0x00 when unused)
        if (h_done) assert (h_mbyte == h_exp);
    end
    // MISO is idle (0) outside a frame
    always @(posedge clk) if (past_valid && $past(rst_n) && rst_n && $past(cs_n)) assert (!miso);

    // ------------------------------------------------------------------ inductive helpers
    always @(*) if (past_valid && in_frame) begin
        assert (bitcnt == h_bits);
        assert (rx_sr == h_sh);
        assert (bidx == h_idx);
        assert (par == h_odd);
        if (h_idx != 3'd7) assert (h_odd == h_idx[0]);
        assert (sck_d == h_sck_d);
        if (h_idx != 3'd0) assert (cmd == h_cmd);
        assert (txb == h_exp);
        // MISO bits already sampled by the master in this byte are the top bits of h_exp
        if (h_bits != 3'd0)
            assert ((h_mo & ~(7'h7F << h_bits)) == ((h_exp >> (4'd8 - h_bits)) & ~(8'hFF << h_bits)));
        // MISO shift register = predicted byte, shifted by the bits already sampled
        if (!sck_d) assert (miso_sr == (h_exp << h_bits));
        else if (h_bits != 3'd0) assert (miso_sr == (h_exp << (h_bits - 3'd1)));
        if (h_cmd == 8'h01 && h_idx == 3'd3) assert (hi == h_prev && reg_addr == h_b1);
        if (h_cmd == 8'h01 && h_idx == 3'd2) assert (reg_addr == h_b1);
        if (h_cmd == 8'h03 && ge3 && !h_odd) assert (hi == h_prev);
        if (h_cmd == 8'h05 && ge3 &&  h_odd) assert (hi == h_prev);
        if ((h_cmd == 8'h03 || h_cmd == 8'h04 || h_cmd == 8'h05 || h_cmd == 8'h06) && ge2)
            assert (core == h_b1[1:0]);
        if ((h_cmd == 8'h03 || h_cmd == 8'h04) && h_idx >= 3'd3) assert (imem_addr == h_iaddr);
        if (h_cmd == 8'h02 && h_idx >= 3'd3) assert (lo == h_rd[7:0]);
        if (h_cmd == 8'h04 && ge3 && !h_odd) assert (lo == h_iw[7:0]);
        if (h_cmd == 8'h06 && ge3) begin
            assert (rx_valid == h_pv);
            if (h_odd) assert (lo == (h_pv ? h_pw[7:0] : 8'h00));
            if (h_pv && h_odd) assert (!rxf_empty && rxf_head == h_pw);
            if (h_odd) assert (h_exp == (h_pv ? h_pw[15:8] : 8'h00));
        end
        if (!(h_cmd == 8'h06 && ge3) || h_idx == 3'd0) assert (!rx_valid && !h_pv);
    end
    always @(posedge clk) if (past_valid && $past(!rst_n || cs_n)) assert (miso_sr == 8'h00);

    // ------------------------------------------------------------------ covers (each command)
    always @(*) if (past_valid && rst_n) begin
        cover (reg_we && reg_addr == 8'h44);
        cover (h_done && h_cmd == 8'h02 && h_idx == 3'd4 && h_mbyte != 8'h00);   // read reg low byte
        cover (imem_we && imem_addr == 8'h06);                                // 2nd word written
        cover (imem_re && h_idx == 3'd3 && imem_addr == 8'h21);                 // first word fetched
        cover (txf_push && core == 2'd3);
        cover (rxf_pop);
        cover (h_done && h_cmd == 8'h06 && h_idx == 3'd3 && !h_pv);           // empty pop -> 0
        cover (h_done && h_cmd == 8'h07 && h_idx == 3'd1 && h_mbyte == 8'hA5);
    end
endmodule
