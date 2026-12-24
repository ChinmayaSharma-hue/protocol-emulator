// Formal properties for src/pemu_pinmux.v (docs/ARCHITECTURE.md section 2).
// The expected pad values are re-derived from the spec text, not from the RTL structure.
`default_nettype none
module pinmux_props (
    input wire        clk,
    input wire        rst_n,
    input wire [7:0]  ui_in,
    input wire [7:0]  uio_in,
    input wire [59:0] core_out,
    input wire [59:0] core_oe,
    input wire [29:0] owner,
    input wire [7:0]  diff_en
);
    wire [31:0] pin_in;
    wire [6:0]  uo_pins;
    wire [7:0]  uio_out, uio_oe;
    pemu_pinmux #(.NUM_CORES(4)) dut (
        .clk(clk), .rst_n(rst_n), .ui_in(ui_in), .uio_in(uio_in),
        .core_out(core_out), .core_oe(core_oe), .owner(owner), .diff_en(diff_en),
        .pin_in(pin_in), .uo_pins(uo_pins), .uio_out(uio_out), .uio_oe(uio_oe));

    reg [1:0] nvalid = 2'd0;
    always @(posedge clk) if (nvalid != 2'd3) nvalid <= nvalid + 2'd1;

    // ---- spec model of the pads
    function automatic own_out(input integer k);   // out bit of pin k's owner
        own_out = core_out[owner[2*k +: 2] * 15 + k];
    endfunction
    function automatic own_oe(input integer k);
        own_oe = core_oe[owner[2*k +: 2] * 15 + k];
    endfunction

    wire [14:0] pad_now = {uo_pins, uio_out};
    genvar k;
    generate for (k = 0; k < 15; k = k + 1) begin : g_pin
        // pin k is the "minus" leg of an enabled differential pair?
        wire is_neg = (k % 2 == 1) && (k / 2 < 7) && diff_en[k / 2];
        wire exp_out = is_neg ? ~own_out(k - 1) : own_out(k);
        always @(*) assert (pad_now[k] == exp_out);
        if (k < 8) begin : g_oe
            wire exp_oe = is_neg ? own_oe(k - 1) : own_oe(k);
            always @(*) assert (uio_oe[k] == exp_oe);
        end
        // ownership: a non-owner's out/oe never reaches the pad. Checked as a 2-safety
        // property against an arbitrary flip of one non-owner bit (see g_flip below).
    end endgenerate

    // ---- non-interference: flipping any bit of a core that owns neither pin k nor (for a
    //      diff "minus" leg) pin k-1 cannot change pad k.  Second, combinational instance.
    (* anyconst *) reg [5:0] f_bit;     // which of the 60 out/oe bits to flip
    (* anyconst *) reg       f_oe;
    wire [59:0] flip = (f_bit < 6'd60) ? (60'd1 << f_bit) : 60'd0;
    wire [6:0]  uo2;
    wire [7:0]  uio_out2, uio_oe2;
    wire [31:0] pin_in2;
    pemu_pinmux #(.NUM_CORES(4)) dut2 (
        .clk(clk), .rst_n(rst_n), .ui_in(ui_in), .uio_in(uio_in),
        .core_out(f_oe ? core_out : core_out ^ flip),
        .core_oe (f_oe ? core_oe ^ flip : core_oe),
        .owner(owner), .diff_en(diff_en),
        .pin_in(pin_in2), .uo_pins(uo2), .uio_out(uio_out2), .uio_oe(uio_oe2));
    wire [1:0] f_core = f_bit / 15;
    wire [3:0] f_pin  = f_bit % 15;
    generate for (k = 0; k < 15; k = k + 1) begin : g_ni
        wire src_neg = (k % 2 == 1) && (k / 2 < 7) && diff_en[k / 2];
        wire [3:0] src_pin = src_neg ? k - 1 : k;     // the pin whose owner drives pad k
        wire src_owned = (owner[2*src_pin +: 2] == f_core) && (f_pin == src_pin);
        wire [14:0] p1 = {uo_pins, uio_out};
        wire [14:0] p2 = {uo2, uio_out2};
        always @(*) if (f_bit < 6'd60 && !src_owned) begin
            assert (p1[k] == p2[k]);
            if (k < 8) assert (uio_oe[k] == uio_oe2[k]);
        end
    end endgenerate

    // ---- input side: every readable pin has the same 2-cycle latency
    reg [22:0] raw1, raw2;
    always @(posedge clk) begin
        raw1 <= {ui_in, uo_pins, uio_in};
        raw2 <= raw1;
    end
    always @(*) begin
        assert (pin_in[15] == 1'b0);
        assert (pin_in[31:24] == 8'h00);
        if (nvalid >= 2'd2) begin
            assert (pin_in[7:0]   == raw2[7:0]);     // uio inputs
            assert (pin_in[14:8]  == raw2[14:8]);    // uo pins read back their pad value
            assert (pin_in[23:16] == raw2[22:15]);   // ui inputs (incl. host SPI pins 21..23)
        end
    end

    // ---- covers
    always @(*) begin
        cover (diff_en[0] && uio_out[1] != uio_out[0] && uio_oe[1] && owner[1:0] == 2'd3);
        cover (diff_en[6] && uo_pins[5] == ~uo_pins[4]);
        cover (owner[29:28] == 2'd2 && uo_pins[6]);
    end
endmodule
