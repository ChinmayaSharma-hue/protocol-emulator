// Formal properties for src/pemu_core.v.
// Internal state is made visible with yosys `expose` (core.sby); src/ is not modified.
// One file, four property sets selected by define: TASK_TIMING, TASK_SHIFT, TASK_SPEC,
// TASK_COVER.  All "expected" values are re-derived from docs/ARCHITECTURE.md.
`default_nettype none
module core_props (
    input wire        clk,
    input wire        rst_n,
    input wire        host_we,
    input wire [3:0]  host_addr,
    input wire [15:0] host_wdata,
    input wire        g_set_en,
    input wire        g_clr_en,
    input wire        g_soft_rst,
    input wire [15:0] ins,
    input wire        freeze,
    input wire        txf_empty,
    input wire [15:0] txf_head,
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
    // ------------------------------------------------------------------ DUT
    wire [15:0]  host_rdata, rxf_wdata, chain_data;
    wire         en_o, txf_pop, rxf_push, chain_req, evc_req;
    wire [5:0]   imem_addr;
    wire [14:0]  pin_out, pin_oe;
    wire [7:0]   ev_set, ev_clr;
    wire [2:0]   evc_idx;
    // exposed internals
    wire [5:0]   pc;
    wire [127:0] rfv;
    wire         fz, fc, fs, fe, last, ntx, nrx, waiting, prev, step_pend, en;
    wire [7:0]   lr, start_pc, div_acc, div_frac, codec;
    wire [15:0]  osr, isr, dly, outmask, div_cnt, div_int;
    wire [4:0]   ocnt, icnt, pinbase;
    wire [31:0]  crc;
    wire [3:0]   run;
    wire [13:0]  shcfg;
    wire         tick, exec, done, stall, restart, lbit, line, hw_dbg, hw_pinbase, inb_dec;

    pemu_core dut (   // default params CORE_ID=0, IMEM_AW=6 (must match the exposed module)
        .clk(clk), .rst_n(rst_n),
        .host_we(host_we), .host_addr(host_addr), .host_wdata(host_wdata), .host_rdata(host_rdata),
        .g_set_en(g_set_en), .g_clr_en(g_clr_en), .g_soft_rst(g_soft_rst), .en_o(en_o),
        .imem_addr(imem_addr), .ins(ins), .freeze(freeze),
        .txf_empty(txf_empty), .txf_head(txf_head), .txf_level(txf_level), .txf_pop(txf_pop),
        .txf_drop(txf_drop),
        .rxf_full(rxf_full), .rxf_level(rxf_level), .rxf_push(rxf_push), .rxf_wdata(rxf_wdata),
        .chain_req(chain_req), .chain_data(chain_data), .chain_ack(chain_ack),
        .pin_in(pin_in), .pin_out(pin_out), .pin_oe(pin_oe),
        .events(events), .ev_set(ev_set), .ev_clr(ev_clr),
        .evc_req(evc_req), .evc_idx(evc_idx), .evc_grant(evc_grant), .timestamp(timestamp),
        // exposed
        .pc(pc), .rfv(rfv), .fz(fz), .fc(fc), .fs(fs), .fe(fe), .lr(lr), .osr(osr), .ocnt(ocnt),
        .isr(isr), .icnt(icnt), .crc(crc), .run(run), .last(last), .ntx(ntx), .nrx(nrx),
        .dly(dly), .waiting(waiting), .prev(prev), .outmask(outmask), .div_cnt(div_cnt),
        .div_acc(div_acc), .step_pend(step_pend), .en(en), .start_pc(start_pc),
        .div_int(div_int), .div_frac(div_frac), .pinbase(pinbase), .shcfg(shcfg),
        .codec(codec), .tick(tick), .exec(exec), .done(done), .stall(stall),
        .restart(restart), .lbit(lbit), .line(line), .hw_dbg(hw_dbg), .hw_pinbase(hw_pinbase), .inb_dec(inb_dec)
    );

    // ------------------------------------------------------------------ environment
    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);
    // the register block issues at most one write per cycle: a per-core register write and a
    // GCTRL write (set/clear/soft reset) are mutually exclusive
    always @(*) assume (!(host_we && (g_set_en || g_clr_en || g_soft_rst)));
    // EVWAITC grant is only given to a requesting core (pemu_regs)
    always @(*) assume (!evc_grant || evc_req);

    // ------------------------------------------------------------------ spec decode helpers
    wire [3:0]  op   = ins[15:12];
    wire [3:0]  sub  = ins[11:8];
    wire [2:0]  pop3 = ins[11:9];
    function automatic [15:0] gpr(input [2:0] r);
        gpr = rfv[16*r +: 16];
    endfunction
    wire is_sys   = (op == 4'h0);
    wire is_pin   = (op == 4'h6);
    wire is_wait  = (op == 4'h7);
    wire is_outb  = is_pin && pop3 == 3'd5;
    wire is_inb   = is_pin && pop3 == 3'd6;
    wire is_halt  = is_sys && sub == 4'd1;
    wire [3:0] n_run   = {1'b0, codec[7:5]} + 4'd1;
    wire       c_stufftx = codec[2], c_stuffrx = codec[3], c_mode = codec[4];
    wire       c_autopull = shcfg[2], c_autopush = shcfg[3];
    wire [4:0] c_push_th  = (shcfg[11:8] == 4'd0) ? 5'd16 : {1'b0, shcfg[11:8]};

    // expected delay (ticks after the executing tick) of the instruction in `ins`
    wire [15:0] exp_dly =
        (is_sys || is_pin || is_wait) ? {12'b0, ins[3:0]} :
        (op == 4'h8)                  ? {4'b0, ins[11:0]} :
        (op == 4'h9 && !ins[8])       ? gpr(ins[11:9]) : 16'd0;

    // documented reasons for an executing tick not to complete (ARCHITECTURE.md s.1 / 6)
    wire [4:0] pidx = pinbase + (is_wait ? ins[9:5] : ins[8:4]);
    wire       pinv = pin_in[pidx];
    wire       stuff_now = c_stufftx && run == n_run;
    wire       destuff_now = c_stuffrx && run == n_run;
    wire may_stall =
        is_wait ||
        (is_sys && sub == 4'd3 && ins[7] && txf_empty) ||
        (is_sys && sub == 4'd4 && ins[7] && rxf_full) ||
        (is_sys && sub == 4'd7 && events[ins[6:4]] != ins[7]) ||
        (is_sys && sub == 4'd8 && !(events[ins[6:4]] && evc_grant)) ||
        (is_outb && c_autopull && ocnt == 5'd0 && !stuff_now && txf_empty) ||
        (is_inb && c_autopush && !destuff_now && rxf_full) ||
        (op == 4'hB && !ins[11] && ins[7:3] == 5'd5 && txf_empty) ||
        (op == 4'hB &&  ins[11] && ins[7:3] == 5'd6 && rxf_full) ||
        (op == 4'hB &&  ins[11] && ins[7:3] == 5'd16 && !chain_ack);

    // expected next PC of a completing instruction (masked to IMEM depth = 64)
    reg       jt;
    reg [5:0] exp_pc;
    always @(*) begin
        case (sub)
            4'd0:  jt = 1'b1;
            4'd1:  jt = fz;
            4'd2:  jt = !fz;
            4'd3:  jt = fc;
            4'd4:  jt = !fc;
            4'd5:  jt = !txf_empty;
            4'd6:  jt = !rxf_full;
            4'd7:  jt = (ocnt == 5'd0);
            4'd8:  jt = (icnt == 5'd0);
            4'd9:  jt = fs;
            4'd10: jt = fe;
            default: jt = 1'b0;
        endcase
        exp_pc = pc + 6'd1;
        if (op == 4'h4 && jt)                    exp_pc = ins[5:0];
        if (op == 4'h5 && ins[8])                exp_pc = ins[5:0];                     // CALL
        if (op == 4'h5 && !ins[8] && gpr(ins[11:9]) != 16'd1) exp_pc = ins[5:0];         // DJNZ
        if (is_sys && sub == 4'd2)               exp_pc = lr[5:0];                      // RET
    end

    // host activity that legitimately changes core state outside a tick
    wire host_ctrl = host_we && host_addr == 4'h0;
    wire quiet     = rst_n && !restart;

`ifdef TASK_TIMING
    // ================================================================== T1: no tick, no change
    always @(posedge clk) if (past_valid && $past(quiet) && !$past(tick)) begin
        assert (pc == $past(pc));
        assert (dly == $past(dly));
        assert ({fz, fc, fs, fe} == $past({fz, fc, fs, fe}));
        assert (lr == $past(lr) && outmask == $past(outmask));
        assert (osr == $past(osr) && ocnt == $past(ocnt) && isr == $past(isr) && icnt == $past(icnt));
        assert (crc == $past(crc) && run == $past(run) && last == $past(last));
        assert (ntx == $past(ntx) && nrx == $past(nrx));
        assert (waiting == $past(waiting) && prev == $past(prev));
        assert (pin_out == $past(pin_out) && pin_oe == $past(pin_oe));
        if (!$past(hw_dbg))     assert (rfv == $past(rfv));
        if (!$past(hw_pinbase)) assert (pinbase == $past(pinbase));
    end
    // no side effect leaves the core without a tick
    always @(*) if (!tick) begin
        assert (!txf_pop && !rxf_push && !chain_req && !evc_req);
        assert (ev_set == 8'h00 && ev_clr == 8'h00);
    end
    // a tick on a pending delay only decrements it
    always @(*) assert (exec == (tick && dly == 16'd0));
    always @(posedge clk) if (past_valid && $past(quiet && tick && dly != 16'd0)) begin
        assert (dly == $past(dly) - 16'd1);
        assert (pc == $past(pc));
    end

    // ================================================================== T2: stalls only when documented
    always @(*) if (exec && stall) assert (may_stall);
    // a stalled tick changes nothing but the WAIT bookkeeping (r7 timeout, PREV)
    always @(posedge clk) if (past_valid && $past(quiet && exec && stall)) begin
        assert (pc == $past(pc) && dly == 16'd0);
        assert (osr == $past(osr) && ocnt == $past(ocnt) && isr == $past(isr) && icnt == $past(icnt));
        assert (pin_out == $past(pin_out) && pin_oe == $past(pin_oe));
        assert (waiting);
    end
    always @(*) if (exec && stall) assert (!txf_pop && !rxf_push && ev_set == 8'h00 && ev_clr == 8'h00);

    // ================================================================== T3: control flow + delay load
    always @(posedge clk) if (past_valid && $past(quiet && done)) begin
        assert (pc == $past(exp_pc));                           // targets masked to 64 words
        assert (dly == $past(exp_dly));                          // 1 + d ticks
        assert (!waiting);
        if ($past(op == 4'h5 && ins[8])) assert (lr == {2'b00, $past(pc) + 6'd1});    // CALL
        if ($past(op == 4'h4 && sub == 4'd9)) assert (!fs);      // JMP S clears S
        if ($past(op == 4'h4 && sub == 4'd10)) assert (!fe);     // JMP E clears E
    end

    // ================================================================== T4: end-to-end tick count
    // For every instruction that does not stall, the number of ticks from its executing tick
    // to the next instruction's executing tick is exactly 1 + d.
    reg        m_valid, m_stalled;
    reg [16:0] m_ticks;   // ticks since the last completing tick
    reg [15:0] m_d;       // expected delay of the last completed instruction
    always @(posedge clk) begin
        if (!rst_n || restart) begin
            m_valid <= 1'b0;
        end else if (tick) begin
            if (done) begin
                m_valid   <= 1'b1;
                m_ticks   <= 17'd0;
                m_d       <= exp_dly;
                m_stalled <= 1'b0;
            end else begin
                m_ticks <= m_ticks + 17'd1;
                if (exec) m_stalled <= 1'b1;
            end
        end
    end
    // inductive helpers: the delay counter tracks the monitor
    always @(*) if (past_valid && rst_n && m_valid && !m_stalled) begin
        assert (m_ticks <= {1'b0, m_d});
        assert ({1'b0, dly} == {1'b0, m_d} - m_ticks);
    end
    always @(*) if (past_valid && rst_n && m_valid && m_stalled) assert (dly == 16'd0);
    // the claim: the next instruction executes exactly after m_d delay ticks
    always @(*) if (past_valid && quiet && m_valid && !m_stalled && exec)
        assert (m_ticks == {1'b0, m_d});

    // ================================================================== T5: HALT, RESTART, STEP
    always @(posedge clk) if (past_valid && $past(quiet && done && is_halt && !host_ctrl && !g_set_en))
        assert (!en && pc == $past(pc) + 6'd1);
    always @(posedge clk) if (past_valid && $past(rst_n && restart)) begin
        assert (pc == ($past(host_ctrl) ? $past(host_wdata[13:8]) : $past(start_pc[5:0])));
        assert (dly == 16'd0 && ocnt == 5'd0 && icnt == 5'd0 && osr == 16'd0 && isr == 16'd0);
        assert (!fz && !fc && !fs && !fe && !waiting && run == 4'd0);
        assert (div_cnt == 16'd0 && div_acc == 8'd0);
    end
    // STEP: a CTRL write with STEP=1, EN=0 gives exactly one tick, in the next unfrozen cycle
    always @(*) if (!en && !step_pend) assert (!tick);
    always @(posedge clk) if (past_valid && $past(rst_n && host_ctrl && host_wdata[2] && !host_wdata[0]))
        assert (step_pend);
    always @(posedge clk) if (past_valid && $past(rst_n && tick && !en && !host_ctrl)) assert (!step_pend);

    // ================================================================== T6: fractional divider
    // While EN=1 (and the host leaves the divider alone) ticks are exactly INT or INT+1 cycles
    // apart (INT treated as 1 when 0), and exactly INT apart when FRAC == 0.
    wire [15:0] d_int = (div_int == 16'd0) ? 16'd1 : div_int;
    wire        div_cfg_we = host_we && (host_addr == 4'h2 || host_addr == 4'h3);
    reg         p_valid;
    reg [16:0]  p_cyc;
    reg         p_carry;  // fractional carry taken at the last tick    // enabled, unfrozen cycles since the last enabled tick
    always @(posedge clk) begin
        if (!rst_n || restart || div_cfg_we || !en) p_valid <= 1'b0;
        else if (!freeze) begin
            if (tick) begin p_valid <= 1'b1; p_cyc <= 17'd1; p_carry <= ({1'b0, div_acc} + {1'b0, div_frac}) > 9'd255; end
            else p_cyc <= p_cyc + 17'd1;
        end
    end
    always @(*) if (past_valid && rst_n && en && !freeze && !restart) assert (tick == (div_cnt == 16'd0));
    always @(*) if (past_valid && rst_n && p_valid && en) begin
        if (tick) begin
            assert (p_cyc == {1'b0, d_int} || p_cyc == {1'b0, d_int} + 17'd1);
            if (div_frac == 8'd0) assert (p_cyc == {1'b0, d_int});
        end
    end
    // inductive helper: cycles elapsed + cycles remaining = period of the current interval
    always @(*) if (past_valid && rst_n && p_valid && en) begin
        assert ({1'b0, div_cnt} + p_cyc == {1'b0, d_int} + {16'b0, p_carry});
        if (div_frac == 8'd0) assert (!p_carry);
    end
`endif

`ifdef TASK_SHIFT
    // ================================================================== S1: counters in range
    always @(*) if (past_valid) begin
        assert (ocnt <= 5'd16);
        assert (icnt <= 5'd16);
    end
    // FIFO handshakes never violate full/empty
    always @(*) begin
        if (rxf_push) assert (!rxf_full);
        if (txf_pop)  assert (!txf_empty);
        if (chain_req && done) assert (chain_ack);
    end
    // autopush never pushes (and INB never loses a bit) when RXF is full
    always @(posedge clk) if (past_valid && $past(quiet && exec && is_inb && c_autopush && rxf_full
                                                  && !destuff_now && icnt + 5'd1 == c_push_th))
        assert (icnt == $past(icnt) && isr == $past(isr));

    // ================================================================== S2: run counter in range
    // While the codec config is unchanged since the last STUFFRST / restart / reset, the run
    // counter never exceeds N (so `run == N` is always the stuffing trigger).
    reg cfg_ok;
    wire is_stuffrst = (op == 4'hA) && sub == 4'd2;
    always @(posedge clk) begin
        if (!rst_n || restart)                     cfg_ok <= 1'b1;
        else if (host_we && host_addr == 4'h9)     cfg_ok <= 1'b0;
        else if (done && is_stuffrst)              cfg_ok <= 1'b1;
    end
    always @(*) if (past_valid && rst_n && cfg_ok) assert (run <= n_run);
    always @(*) if (past_valid && rst_n && cfg_ok && !c_mode && run != 4'd0) assert (last);

    // ================================================================== S3: TX line never has a run > N
    // Monitor on the emitted (pre-NRZI) line bits of OUTB: mode 0 counts consecutive 1s,
    // mode 1 counts consecutive identical bits.  Checked while cfg_ok (codec not rewritten since
    // the last STUFFRST/restart/reset).  The counts restart at STUFFRST/restart, and at an INB
    // with STUFF_RX (the run counter is shared by both directions by design; the hardware run
    // then only over-estimates the TX run, so it stuffs early, never late).
    reg       m_last;
    reg [3:0] m_cnt;
    wire      m_rst = !rst_n || restart || (host_we && host_addr == 4'h9) ||
                      (done && (is_stuffrst || (is_inb && c_stuffrx)));
    wire [3:0] m_next = c_mode ? ((m_cnt != 4'd0 && lbit == m_last) ? m_cnt + 4'd1 : 4'd1)
                               : (lbit ? m_cnt + 4'd1 : 4'd0);
    always @(posedge clk) begin
        if (m_rst) begin
            m_cnt <= 4'd0; m_last <= 1'b1;
        end else if (done && is_outb && c_stufftx) begin
            m_cnt  <= m_next;
            m_last <= lbit;
        end
    end
    always @(*) if (past_valid && !m_rst && cfg_ok && done && is_outb && c_stufftx)
        assert (m_next <= n_run);
    // inductive helpers: the hardware run counter bounds the monitor from above
    always @(*) if (past_valid && rst_n && cfg_ok && c_stufftx) begin
        assert (m_cnt <= run);
        if (c_mode && m_cnt != 4'd0) assert (m_last == last);
    end
    always @(*) if (past_valid && rst_n && cfg_ok) assert (m_cnt <= n_run);

    // NRZI (USB): with mode-0 stuffing after N ones, the NRZI line level never stays constant
    // for more than N+1 consecutive OUTBs (guaranteed transition density for clock recovery).
    reg [3:0] l_cnt;
    reg       l_lvl;
    wire      l_rst = m_rst || !(c_stufftx && codec[0] && !c_mode);
    wire [3:0] l_next = (l_cnt != 4'd0 && line == l_lvl) ? l_cnt + 4'd1 : 4'd1;
    always @(posedge clk) begin
        if (l_rst) begin l_cnt <= 4'd0; l_lvl <= 1'b1; end
        else if (done && is_outb) begin l_cnt <= l_next; l_lvl <= line; end
    end
    always @(*) if (past_valid && !l_rst && cfg_ok && done && is_outb) assert (l_next <= n_run + 4'd1);
    // helpers: level counter <= (ones run) + 1
    always @(*) if (past_valid && rst_n && !l_rst && l_cnt != 4'd0 && cfg_ok) begin
        assert (l_lvl == ntx);
        assert (l_cnt <= m_cnt + 4'd1);
    end
`endif

`ifdef TASK_SPEC
    // ================================================================== P1: v1.2 "the write cycle of
    // RESTART / GCTRL soft reset: the affected core gets no tick in that cycle"
    always @(*) if (rst_n && restart) begin
        assert (!txf_pop);                 // a popped word would be lost (OSR is cleared)
        assert (!rxf_push);
        assert (!chain_req);
        assert (ev_set == 8'h00 && ev_clr == 8'h00 && !evc_req);
    end
    always @(posedge clk) if (past_valid && $past(rst_n && restart && !hw_dbg)) assert (rfv == $past(rfv));
    // ================================================================== P2: v1.2 "GCTRL: soft reset first,
    // then set bits, then clear bits (clear wins over set for the same core)"
    always @(posedge clk) if (past_valid && $past(rst_n)) begin
        if ($past(g_clr_en))                         assert (!en);
        else if ($past(g_set_en))                    assert (en);
        else if ($past(g_soft_rst))                  assert (!en);
    end
    // ================================================================== P3: host write wins over HALT
    always @(posedge clk) if (past_valid && $past(rst_n && host_ctrl)) assert (en == $past(host_wdata[0]));
    // ================================================================== P4: v1.3 "the stuffing run
    // counter is 4 bits and wraps (15+1 -> 0); it does not saturate" (v1.2 said saturate; reachable
    // once the host lowers N mid-stream without a STUFFRST, so that run > N; see cover task)
    wire [3:0] run_sat = run + 4'd1;
    wire       cont = c_mode ? (lbit == last) : lbit;           // data bit continues the run
    always @(posedge clk) if (past_valid && $past(quiet && done && is_outb && c_stufftx && !stuff_now && cont))
        assert (run == $past(run_sat));
    always @(posedge clk) if (past_valid && $past(quiet && done && is_inb && c_stuffrx && !destuff_now)
                                     && $past(c_mode ? (inb_dec == last) : inb_dec))
        assert (run == $past(run_sat));
`endif


`ifdef TASK_ISA
    // ================================================================== pin-relative ISA semantics
    // ARCHITECTURE.md s.2: pin operand p is relative, physical = (PINBASE + p) mod 32; only
    // physical pins 0..14 have shadow out/oe; MOVS PINS/PINDIR are 16-bit windows starting at
    // PINBASE (wrapping mod 32); writes only touch bits enabled in OUTMASK.
    wire [4:0] p_rel  = ins[8:4];
    wire [4:0] p_phys = pinbase + p_rel;           // 5-bit add = mod 32
    wire       c_lsb  = shcfg[0], c_od = shcfg[12];
    reg [14:0] e_out, e_oe;
    reg [15:0] e_win, e_dir;
    reg [4:0]  wi, pq;
    wire [15:0] g_rs = gpr(ins[10:8]);
    integer q;
    always @(*) begin
        e_out = pin_out; e_oe = pin_oe;
        for (q = 0; q < 16; q = q + 1) begin
            pq = pinbase + q[4:0];
            e_win[q] = pin_in[pq];
            e_dir[q] = (pq < 5'd15) ? pin_oe[pq[3:0]] : 1'b0;
        end
        if (is_pin && p_phys < 5'd15) case (pop3)
            3'd0: e_out[p_phys] = 1'b0;
            3'd1: e_out[p_phys] = 1'b1;
            3'd2: e_out[p_phys] = !pin_out[p_phys];
            3'd3: e_oe[p_phys]  = 1'b0;
            3'd4: e_oe[p_phys]  = 1'b1;
            default: ;
        endcase
        if (op == 4'hB && ins[11] && (ins[7:3] == 5'd0 || ins[7:3] == 5'd1))
            for (q = 0; q < 15; q = q + 1) begin
                wi = q[4:0] - pinbase;                   // window bit that maps to pin q
                if (!wi[4] && outmask[wi[3:0]]) begin
                    if (ins[7:3] == 5'd0) e_out[q] = g_rs[wi[3:0]];
                    else                  e_oe[q]  = g_rs[wi[3:0]];
                end
            end
    end
    wire plain_outb = is_outb && !c_stufftx && !codec[0] && !c_od && !(c_autopull && ocnt == 5'd0);
    wire e_obit = (ocnt != 5'd0) && (c_lsb ? osr[0] : osr[15]);

    always @(posedge clk) if (past_valid && $past(quiet && done)) begin
        if ($past(is_pin && pop3 <= 3'd4) || $past(op == 4'hB && ins[11] && ins[7:3] <= 5'd1))
            assert (pin_out == $past(e_out) && pin_oe == $past(e_oe));
        if ($past(is_pin && pop3 == 3'd7)) assert (fc == $past(pin_in[p_phys]) && fz == !fc);
        if ($past(op == 4'hB && !ins[11] && ins[7:3] == 5'd0 && !hw_dbg)) assert (rfv[16*$past(ins[10:8]) +: 16] == $past(e_win));
        if ($past(op == 4'hB && !ins[11] && ins[7:3] == 5'd1 && !hw_dbg)) assert (rfv[16*$past(ins[10:8]) +: 16] == $past(e_dir));
        if ($past(plain_outb)) begin
            if ($past(p_phys < 5'd15)) assert (pin_out[$past(p_phys)] == $past(e_obit));
            assert (ocnt == ($past(ocnt) == 5'd0 ? 5'd0 : $past(ocnt) - 5'd1));
            assert (osr == ($past(c_lsb) ? $past(osr) >> 1 : $past(osr) << 1));
        end
        // a pin op on a physical pin >= 15 changes no shadow bit
        if ($past(is_pin && pop3 <= 3'd4 && p_phys >= 5'd15)) assert (pin_out == $past(pin_out) && pin_oe == $past(pin_oe));
    end
`endif

`ifdef TASK_COVER
    // ================================================================== reachability
    // a 3-tick delay followed by another instruction (delay path)
    reg [2:0] dl_seen;
    always @(posedge clk) if (!rst_n) dl_seen <= 0; else if (tick && dly != 0) dl_seen <= dl_seen + 1;
    wire m_d_done = exec && dl_seen == 3'd3;
    reg [15:0] c_ins;
    always @(posedge clk) c_ins <= ins;
    wire cdone = past_valid && rst_n && done;
    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : g_op
            always @(*) cover (cdone && op == g);
        end
        for (g = 0; g < 9; g = g + 1) begin : g_sys
            always @(*) cover (cdone && is_sys && sub == g);
        end
        for (g = 0; g < 8; g = g + 1) begin : g_pinop
            always @(*) cover (cdone && is_pin && pop3 == g);
        end
        for (g = 0; g < 11; g = g + 1) begin : g_jmp
            always @(*) cover (cdone && op == 4'h4 && sub == g && jt);
        end
        for (g = 0; g < 17; g = g + 1) begin : g_spr
            always @(*) cover (cdone && op == 4'hB && ins[7:3] == g);
        end
    endgenerate
    always @(*) begin
        cover (cdone && is_wait && ins[11] && waiting);                 // edge wait completes
        cover (cdone && is_outb && stuff_now);                         // stuff bit inserted
        cover (cdone && is_inb && destuff_now && c_mode);              // CAN destuff
        cover (cdone && is_outb && c_autopull && ocnt == 5'd0 && !stuff_now); // autopull
        cover (past_valid && rst_n && exec && stall && is_inb);        // autopush stall
        cover (cdone && op == 4'hB && ins[11] && ins[7:3] == 5'd16);   // chain push
        cover (cdone && is_halt);
        cover (past_valid && rst_n && tick && !en);                     // single step
        cover (past_valid && rst_n && m_d_done);
    end
    always @(posedge clk) if (past_valid) cover ($past(cdone && is_wait && ins[4]) && fc);  // WAIT timeout
    // run counter at 15 followed by a run-continuing data bit (v1.3: wraps to 0)
    always @(posedge clk) if (past_valid) cover ($past(cdone && is_outb && codec[2] && run == 4'hF
                                                     && !(codec[2] && run == {1'b0, codec[7:5]} + 4'd1)
                                                     && (codec[4] ? lbit == last : lbit)));
`endif
endmodule
