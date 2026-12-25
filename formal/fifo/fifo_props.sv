// Formal properties for src/pemu_fifo.v (4 x 16 FIFO).
// Internal state (mem, rp, wp, cnt) is made visible with yosys `expose` (see fifo.sby).
`default_nettype none
module fifo_props (
    input wire        clk,
    input wire        rst_n,
    input wire        flush,
    input wire        push,
    input wire [15:0] wdata,
    input wire        pop
);
    wire [15:0] rdata;
    wire [2:0]  level;
    wire        full, empty;
    wire [63:0] mem;
    wire [1:0]  rp, wp;
    wire [2:0]  cnt;
    wire        do_push, do_pop;

    pemu_fifo dut (
        .clk(clk), .rst_n(rst_n), .flush(flush), .push(push), .wdata(wdata), .pop(pop),
        .rdata(rdata), .level(level), .full(full), .empty(empty),
        .mem(mem), .rp(rp), .wp(wp), .cnt(cnt), .do_push(do_push), .do_pop(do_pop)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (!rst_n);

    wire clr = !rst_n || flush;

    // ---------------------------------------------------------------- structural invariants
    always @(*) if (past_valid) begin
        assert (cnt <= 3'd4);                         // no overflow
        assert (level == cnt);
        assert (full  == (cnt == 3'd4));
        assert (empty == (cnt == 3'd0));
        assert ((wp - rp) == cnt[1:0]);               // pointers agree with level
        assert (!(full && empty));
        assert (do_push == (push && !full));
        assert (do_pop  == (pop  && !empty));
    end

    // ---------------------------------------------------------------- transitions
    always @(posedge clk) if (past_valid) begin
        if ($past(clr)) begin
            assert (level == 3'd0 && empty && rp == 2'd0 && wp == 2'd0);   // reset / flush
        end else begin
            // level changes by exactly (accepted push) - (accepted pop)
            assert (level == $past(level) + {2'b0, $past(push && !full)} - {2'b0, $past(pop && !empty)});
            // overflow: push into full FIFO is dropped even with a simultaneous pop
            if ($past(full) && $past(push)) assert (wp == $past(wp));
            // underflow: pop from empty FIFO does nothing
            if ($past(empty) && $past(pop)) assert (rp == $past(rp) && level == $past(level) + {2'b0, $past(push)});
            // entries already in the FIFO are never modified
            if ($past(cnt) != 3'd0 && !$past(do_pop)) assert (rdata == $past(rdata));
        end
    end

    // ---------------------------------------------------------------- full scoreboard
    // reference queue: ref_q[0] is the head. A word in the FIFO must equal the reference.
    reg [15:0] ref_q [0:3];
    reg [2:0]  ref_n;
    integer i;
    always @(posedge clk) begin
        if (clr) begin
            ref_n <= 3'd0;
        end else begin
            if (pop && ref_n != 0) begin
                for (i = 0; i < 3; i = i + 1) ref_q[i] <= ref_q[i+1];
                if (push && ref_n != 4) ref_q[ref_n[1:0] - 2'd1] <= wdata;
            end else if (push && ref_n != 4) begin
                ref_q[ref_n[1:0]] <= wdata;
            end
            ref_n <= ref_n + {2'b0, push && ref_n != 4} - {2'b0, pop && ref_n != 0};
        end
    end
    genvar gj;
    generate for (gj = 0; gj < 4; gj = gj + 1) begin : g_sb
        wire [1:0] slot = rp + gj;
        always @(*) if (past_valid && gj < cnt) assert (mem[{slot, 4'b0000} +: 16] == ref_q[gj]);
    end endgenerate
    always @(*) if (past_valid) begin
        assert (ref_n == cnt);
        if (!empty) assert (rdata == ref_q[0]);
    end

    // ---------------------------------------------------------------- two tagged words
    // Classic ordering proof: two arbitrary data values A then B are pushed back-to-back
    // (consecutive accepted pushes, chosen nondeterministically). They must come out in the
    // same order, unmodified, A immediately followed by B.
    (* anyconst *) reg [15:0] fa, fb;
    (* anyseq *)   reg        f_pick;
    reg [2:0] st;       // 0 idle, 1 A in, 2 A+B in, 3 A out B in, 4 done
    reg [1:0] a_addr, b_addr;
    always @(posedge clk) begin
        if (clr) st <= 3'd0;
        else case (st)
            3'd0: if (do_push && f_pick && wdata == fa) begin st <= 3'd1; a_addr <= wp; end
            3'd1: begin
                if (do_pop && rp == a_addr) st <= 3'd4;           // A left before B came: drop
                else if (do_push) begin
                    if (wdata == fb) begin st <= 3'd2; b_addr <= wp; end
                    else st <= 3'd4;                               // next push was not B: drop
                end
            end
            3'd2: if (do_pop && rp == a_addr) st <= 3'd3;
            3'd3: if (do_pop && rp == b_addr) st <= 3'd4;
            default: ;
        endcase
    end
    // position of a tagged word relative to the head
    wire [1:0] a_pos = a_addr - rp;
    wire [1:0] b_pos = b_addr - rp;
    always @(*) if (past_valid) begin
        if (st == 3'd1) assert (a_addr == wp - 2'd1);  // A is the newest word until B arrives
        if (st == 3'd1 || st == 3'd2) begin
            assert ({1'b0, a_pos} < cnt);
            assert (mem[{a_addr, 4'b0000} +: 16] == fa);
        end
        if (st == 3'd2) begin
            assert (b_addr == a_addr + 2'd1);
            assert (b_pos == a_pos + 2'd1);
            assert ({1'b0, a_pos} + 3'd1 < cnt);          // B sits behind A, no wrap
        end
        if (st == 3'd2 || st == 3'd3) begin
            assert ({1'b0, b_pos} < cnt);
            assert (mem[{b_addr, 4'b0000} +: 16] == fb);
        end
        if (st == 3'd3) assert (b_pos == 2'd0);        // B is next after A, nothing in between
        // the head data is exactly the tagged word when it is at the head
        if ((st == 3'd1 || st == 3'd2) && a_pos == 2'd0) assert (rdata == fa);
        if (st == 3'd3) assert (rdata == fb);
    end
    // a pop in state 2 must pop A (never B first)
    always @(*) if (past_valid && st == 3'd2 && do_pop) assert (rp != b_addr);

    // ---------------------------------------------------------------- covers
    always @(posedge clk) if (past_valid && rst_n) begin
        cover (full);
        cover ($past(full && push && pop) && level == 3'd3);      // push+pop when full: pop only
        cover (st == 3'd4 && $past(st) == 3'd3);                   // A then B popped in order
        cover ($past(full && push && !pop) && full);               // overflow attempt dropped
        cover ($past(empty && pop) && empty);                      // underflow attempt ignored
        cover ($past(flush) && $past(cnt) == 3'd3);
    end
endmodule
