// Formal properties for port_pins (included inside module port_pins under
// PORT_PINS_FORMAL). Proves Invariants 1-5 from aggregator-pinmap.md sec 2.2.

// -----------------------------------------------------------------------------
// Structural owner and active-driver indicator vectors (6-bit one-hot0 per pad)
// -----------------------------------------------------------------------------
wire [5:0] f_uo_owner  [0:7];
wire [5:0] f_uio_owner [0:7];
wire [5:0] f_uio_drive [0:7];

genvar fg, fp, fk, fj;
generate
    // Native pairs (0,1), (2,3), (4,5)
    for (fg = 0; fg < 3; fg = fg + 1) begin : f_pair_own
        localparam integer FA = 2 * fg;
        localparam integer FB = 2 * fg + 1;
        localparam [5:0] MASK_A = (6'b000001 << FA);
        localparam [5:0] MASK_B = (6'b000001 << FB);

        // uo[A]: G1 -> B, independent/G2 -> A
        assign f_uo_owner[FA]  = pair_g1[fg]   ? MASK_B : MASK_A;
        // uo[B]: G2 -> A, independent/G1 -> B
        assign f_uo_owner[FB]  = pair_g2[fg]   ? MASK_A : MASK_B;
        // uio[A]: gang -> none (RXD1 input-only), independent -> A
        assign f_uio_owner[FA] = pair_gang[fg] ? 6'b000000 : MASK_A;
        // uio[B]: G2 -> A, independent/G1 -> B
        assign f_uio_owner[FB] = pair_g2[fg]   ? MASK_A : MASK_B;
    end

    // Extension outputs: e=1 (uo[6]), e=2 (uio[6]), e=3 (uio[7])
    for (fp = 0; fp < 6; fp = fp + 1) begin : f_ext_own
        localparam [2:0] FP3 = fp;
        assign f_uo_owner[6][fp]  = e1_active && (e1_own == FP3);
        assign f_uio_owner[6][fp] = e2_active && (e2_own == FP3);
        assign f_uio_owner[7][fp] = e3_active && (e3_own == FP3);
    end

    // Host TX pad uo[7] is never owned or driven by ports 0..5
    assign f_uo_owner[7] = 6'b000000;

    // Active bidirectional driver indicator per uio[0..7]
    for (fj = 0; fj < 8; fj = fj + 1) begin : f_drv
        assign f_uio_drive[fj] = uio_oe_next[fj] ? f_uio_owner[fj] : 6'b000000;
    end

    // -------------------------------------------------------------------------
    // Invariant 1: Single Output Owner for uo[0..6], and uo[7] never driven
    // -------------------------------------------------------------------------
    for (fk = 0; fk < 7; fk = fk + 1) begin : f_inv1
        always @* if (rst_n)
            assert((f_uo_owner[fk] & (f_uo_owner[fk] - 6'd1)) == 6'd0);
    end
    always @* if (rst_n)
        assert(f_uo_owner[7] == 6'b000000);

    // -------------------------------------------------------------------------
    // Invariant 2: Single Bidirectional Owner & Driver for uio[0..7]
    // -------------------------------------------------------------------------
    for (fj = 0; fj < 8; fj = fj + 1) begin : f_inv2
        always @* if (rst_n) begin
            assert((f_uio_owner[fj] & (f_uio_owner[fj] - 6'd1)) == 6'd0);
            assert((f_uio_drive[fj] & (f_uio_drive[fj] - 6'd1)) == 6'd0);
            assert(uio_oe_next[fj] == (|f_uio_drive[fj]));
        end
    end

    // -------------------------------------------------------------------------
    // Invariant 3: Mode G2 Partner Silence
    // -------------------------------------------------------------------------
    for (fg = 0; fg < 3; fg = fg + 1) begin : f_inv3
        localparam integer FB = 2 * fg + 1;
        always @* if (rst_n) begin
            assert(gm[fg] != 2'b11);
            if (gm[fg] == 2'b10) begin
                assert(eo[FB] == 3'b000);
                assert(eng_sense[3*FB +: 3] == 3'b000);
            end
        end
        for (fk = 0; fk < 7; fk = fk + 1) begin : f_inv3_uo
            always @* if (rst_n && gm[fg] == 2'b10)
                assert(!f_uo_owner[fk][FB]);
        end
        for (fj = 0; fj < 8; fj = fj + 1) begin : f_inv3_uio
            always @* if (rst_n && gm[fg] == 2'b10)
                assert(!f_uio_owner[fj][FB] && !f_uio_drive[fj][FB]);
        end
    end

    // -------------------------------------------------------------------------
    // Invariant 4: Hardware Open-Drain Safety (combinational AND registered)
    // -------------------------------------------------------------------------
    for (fk = 0; fk < 6; fk = fk + 1) begin : f_inv4_nat
        always @* if (rst_n && p_cfg[fk][2] && (gm[fk >> 1] == 2'b00)) begin
            assert(!(uio_oe_next[fk] && uio_out_next[fk]));
            assert(!(uio_oe[fk] && uio_out[fk]));
        end
    end
    always @* if (rst_n && e_cfg[2][6]) begin
        assert(!(uio_oe_next[6] && uio_out_next[6]));
        assert(!(uio_oe[6] && uio_out[6]));
    end
    always @* if (rst_n && e_cfg[3][6]) begin
        assert(!(uio_oe_next[7] && uio_out_next[7]));
        assert(!(uio_oe[7] && uio_out[7]));
    end
endgenerate

// -----------------------------------------------------------------------------
// Sequential invariants (Reset values + Invariant 5: Glitch-Free Config Stability)
// -----------------------------------------------------------------------------
reg f_history = 1'b0;
always @(posedge clk) begin
    f_history <= 1'b1;

    if (f_history && !$past(rst_n)) begin
        assert(p_cfg[0] == 8'h00 && p_cfg[1] == 8'h00 && p_cfg[2] == 8'h00);
        assert(p_cfg[3] == 8'h00 && p_cfg[4] == 8'h00 && p_cfg[5] == 8'h00);
        assert(e_cfg[0] == 8'h07 && e_cfg[1] == 8'h07 && e_cfg[2] == 8'h07 && e_cfg[3] == 8'h07);
        assert(uo_out == 7'd0 && uio_out == 8'd0 && uio_oe == 8'd0);
        assert(cfg_reject == 1'b0);
    end

    if (f_history && $past(rst_n)) begin
        // Sticky cfg_reject semantics
        if ($past(cfg_we && write_blocked))
            assert(cfg_reject);
        if ($past(cfg_reject) && !($past(cfg_we) && ($past(cfg_addr) == 4'd10) && $past(cfg_wdata[0])))
            assert(cfg_reject);
    end
end

generate
    // Invariant 5a: Output pin owner selectors never change while old or new owner is busy
    for (fk = 0; fk < 7; fk = fk + 1) begin : f_inv5_uo
        for (fp = 0; fp < 6; fp = fp + 1) begin : f_inv5_uo_p
            always @(posedge clk) if (f_history && $past(rst_n)) begin
                if (f_uo_owner[fk][fp] != $past(f_uo_owner[fk][fp]))
                    assert(!$past(eng_busy[fp]));
            end
        end
    end

    for (fj = 0; fj < 8; fj = fj + 1) begin : f_inv5_uio
        for (fp = 0; fp < 6; fp = fp + 1) begin : f_inv5_uio_p
            always @(posedge clk) if (f_history && $past(rst_n)) begin
                if (f_uio_owner[fj][fp] != $past(f_uio_owner[fj][fp]))
                    assert(!$past(eng_busy[fp]));
            end
        end
    end

    // Invariant 5b: Extension configs (including input ui[6]) never change
    // while either old or new owner is busy
    for (fg = 0; fg < 4; fg = fg + 1) begin : f_inv5_ext
        always @(posedge clk) if (f_history && $past(rst_n)) begin
            if (e_cfg[fg] != $past(e_cfg[fg])) begin
                assert(!owner_is_busy($past(e_cfg[fg][2:0]), $past(eng_busy)));
                assert(!owner_is_busy(e_cfg[fg][2:0], $past(eng_busy)));
            end
        end
    end

    // Invariant 5c: Port configs never change while affected engine(s) busy
    for (fk = 0; fk < 6; fk = fk + 1) begin : f_inv5_port
        always @(posedge clk) if (f_history && $past(rst_n)) begin
            if (p_cfg[fk] != $past(p_cfg[fk]))
                assert(!$past(eng_busy[fk]));
        end
    end

    for (fg = 0; fg < 3; fg = fg + 1) begin : f_inv5_gang
        localparam integer FA = 2 * fg;
        localparam integer FB = 2 * fg + 1;
        always @(posedge clk) if (f_history && $past(rst_n)) begin
            if (gm[fg] != $past(gm[fg]))
                assert(!$past(eng_busy[FA]) && !$past(eng_busy[FB]));
            if ((p_cfg[FB] != $past(p_cfg[FB])) && $past(pair_gang[fg]))
                assert(!$past(eng_busy[FA]));
            if ((p_cfg[FA] != $past(p_cfg[FA])) && $past(pair_gang[fg]))
                assert(!$past(eng_busy[FB]));
        end
    end
endgenerate
