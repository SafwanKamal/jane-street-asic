// Inductive safety, exact chunk-length, data-provenance, work-conservation,
// starvation-freedom, and coalescing-bound properties for dispatch v4.
// Included inside module dispatch under `ifdef DISPATCH_FORMAL.

integer fi, fj, fo, fo2;
reg [P-1:0]   f_port_pop_any;
reg [P-1:0]   f_port_will_lock;
reg [2:0]     f_p1, f_p2, f_f1, f_f2;
reg [3:0]     f_grant_cnt;
reg [8:0]     f_g_qc, f_g_avail;
reg [7:0]     f_ap_head;
reg           f_ap_qv, f_ap_en;
reg [2:0]     f_ap_flow;

// Ghost per-output chunk-length and delivered-byte counters for exact-length proof.
reg [6*P-1:0] f_len;
reg [6*P-1:0] f_delivered;

// Registered previous-cycle context for synchronous environment contracts.
reg           f_prev_rst;
reg [P-1:0]   f_prev_lock;
reg [P-1:0]   f_prev_en;
reg [3*P-1:0] f_prev_flow;
reg [P-1:0]   f_prev_qv_hold;
reg [8*P-1:0] f_prev_qhead;
reg [9:0]     f_prev_max_age;

// Ghost counters for Obligations 2 (work conservation), 3 (starvation), 4 (coalescing).
reg [3*P-1:0]  f_wc_wait;
reg [10*P-1:0] f_queued_clks;
reg [P-1:0]    f_out_has_cand;
reg [2:0]      f_out_dist [0:P-1];

`ifdef ALLOC_MODE1_FORMAL
// Universal symbolic (output, port) pair for Obligation 3 starvation proof (alloc_mode = 1).
reg [2:0] f_so;
reg [2:0] f_sp;
reg [4:0] f_lost_grants;
reg       f_sp_elig_for_so;
reg [2:0] f_in_rr_so, f_rr_dist;
reg [4:0] f_phi;
`endif

reg [2:0] f_pf_tmp;
reg       f_elig_tmp;

always @* begin
    // Config contract: at most one enabled input port per flow.
    for (fi = 0; fi < P; fi = fi + 1) begin
        for (fj = fi + 1; fj < P; fj = fj + 1) begin
            if (in_enable[fi] && in_enable[fj])
                assume(in_flow[3*fi +: 3] != in_flow[3*fj +: 3]);
        end
    end

    // Hardware contracts: ROLE stays stable while locked; port_store head holds while unpopped;
    // host policy max_age stays constant once configured.
    if (rst_n && f_prev_rst) begin
        assume(max_age == f_prev_max_age);
        for (fi = 0; fi < P; fi = fi + 1) begin
            if (f_prev_lock[fi]) begin
                assume(in_enable[fi] == f_prev_en[fi]);
                assume(in_flow[3*fi +: 3] == f_prev_flow[3*fi +: 3]);
            end
            if (f_prev_qv_hold[fi]) begin
                assume(q_valid[fi]);
                assume(q_head[8*fi +: 8] == f_prev_qhead[8*fi +: 8]);
            end
        end
    end

`ifdef ALLOC_MODE1_FORMAL
    assume(alloc_mode == 1'b1);
    assume(!alloc_auto && !policy_change);
    assume(f_so < P);
    assume(f_sp < P);
`endif

    f_port_pop_any   = {P{1'b0}};
    f_port_will_lock = port_locked | (grant_valid ? grant_p_oh : {P{1'b0}});
    f_grant_cnt      = 4'd0;

    for (fo = 0; fo < P; fo = fo + 1) begin
        f_grant_cnt = f_grant_cnt + {3'd0, grant_oh[fo]};
        f_p1 = act_port[3*fo +: 3];
        for (fi = 0; fi < P; fi = fi + 1) begin
            if (o_fire[fo] && (f_p1 == fi[2:0]))
                f_port_pop_any[fi] = 1'b1;
        end
    end

    f_g_qc = 9'd0;
    for (fi = 0; fi < P; fi = fi + 1) begin
        if (grant_port == fi[2:0])
            f_g_qc = q_count[9*fi +: 9];
    end
    f_g_avail = f_g_qc - {8'd0, g_fin};

    // Obligation 2 helper: per-output eligible candidate check & cyclic distance from out_rr.
    f_out_has_cand = {P{1'b0}};
    for (fo = 0; fo < P; fo = fo + 1) begin
        f_out_dist[fo] = (fo[2:0] >= out_rr) ? (fo[2:0] - out_rr) : (fo[2:0] + 3'd6 - out_rr);
        if (o_need[fo]) begin
            for (fi = 0; fi < P; fi = fi + 1) begin
                f_pf_tmp = in_flow[3*fi +: 3];
                f_elig_tmp = eligible[F*fo + f_pf_tmp] && !flow_locked[f_pf_tmp] &&
                             (!alloc_mode || ripe_base[fi]) &&
                             ((alloc_mode && !alloc_auto) || w_nz[f_pf_tmp]);
                if (in_enable[fi] && p_has_byte[fi] && !port_locked[fi] && f_elig_tmp)
                    f_out_has_cand[fo] = 1'b1;
            end
        end
    end

`ifdef ALLOC_MODE1_FORMAL
    f_pf_tmp = in_flow[3*f_sp +: 3];
    f_sp_elig_for_so = in_enable[f_sp] && p_has_byte[f_sp] && !port_locked[f_sp] &&
                       eligible[F*f_so + f_pf_tmp] && !flow_locked[f_pf_tmp];
    f_in_rr_so = {in_rr_hi[2*f_so +: 2], served[f_so]};
    f_rr_dist  = (f_sp >= f_in_rr_so) ? (f_sp - f_in_rr_so) : (f_sp + 3'd6 - f_in_rr_so);
    if (wait_sat[f_sp])
        f_phi = {2'd0, f_rr_dist};
    else
        f_phi = (5'd15 - {1'b0, wait_r[4*f_sp +: 4]}) + 5'd5;
`endif

    if (rst_n) begin
        // 0. Single grant per clock and start_valid/start_out/start_seq/start_len contract.
        assert(out_rr < P);
        assert(f_grant_cnt <= 4'd1);
        assert(start_valid == (f_grant_cnt == 4'd1));
        if (start_valid) begin
            if (alloc_auto) assert(w_nz[grant_flow]);
            assert(start_out < P);
            assert(grant_oh[start_out]);
            assert(grant_port < P);
            assert(grant_flow < F);
            assert(start_seq == seq_r[12*grant_flow +: 12]);
            assert(start_len >= 6'd1 && start_len <= 6'd32);
            assert(f_g_qc >= {8'd0, g_fin} + 9'd1);
            assert({3'd0, start_len} <= f_g_avail);
            assert(start_len <= chunk_lim);
            if (!alloc_mode) begin
                assert({2'd0, start_len} <= eff_def);
                assert(({3'd0, start_len} == f_g_avail) ||
                       (start_len == chunk_lim) ||
                       ({2'd0, start_len} == eff_def));
            end else begin
                assert(cand_ripe[grant_port]);
                assert(ripe_base[grant_port]);
                assert(({3'd0, start_len} == f_g_avail) ||
                       (start_len == chunk_lim));
            end
        end

        // 1. Lock exclusivity, exact chunk-length invariant, and direct data provenance.
        for (fo = 0; fo < P; fo = fo + 1) begin
            assert(!o_last[fo] || o_valid[fo]);
            assert(!o_first[fo] || o_valid[fo]);
            assert(!grant_oh[fo] || o_need[fo]);

            f_p1 = act_port[3*fo +: 3];
            f_f1 = act_flow[3*fo +: 3];
            f_ap_qv   = 1'b0;
            f_ap_head = 8'd0;
            f_ap_en   = 1'b0;
            f_ap_flow = 3'd0;
            for (fi = 0; fi < P; fi = fi + 1) begin
                if (f_p1 == fi[2:0]) begin
                    f_ap_qv   = q_valid[fi];
                    f_ap_head = q_head[8*fi +: 8];
                    f_ap_en   = in_enable[fi];
                    f_ap_flow = in_flow[3*fi +: 3];
                end
            end

            if (act_valid[fo]) begin
                assert(f_p1 < P);
                assert(f_f1 < F);
                assert(f_ap_en);
                assert(f_ap_flow == f_f1);

                // Bounded counter invariant: chunk delivers exactly start_len bytes then o_last.
                assert(f_len[6*fo +: 6] >= 6'd1 && f_len[6*fo +: 6] <= 6'd32);
                assert(f_delivered[6*fo +: 6] < f_len[6*fo +: 6]);
                assert({1'b0, act_rem[5*fo +: 5]} + f_delivered[6*fo +: 6] + 6'd1 == f_len[6*fo +: 6]);
                assert(act_first[fo] == (f_delivered[6*fo +: 6] == 6'd0));

                assert(o_valid[fo] == f_ap_qv);
                if (o_valid[fo]) begin
                    assert(o_data[8*fo +: 8] == f_ap_head);
                    assert(o_first[fo] == (f_delivered[6*fo +: 6] == 6'd0));
                    assert(o_last[fo] == (f_delivered[6*fo +: 6] + 6'd1 == f_len[6*fo +: 6]));
                end
            end else begin
                assert(!o_valid[fo]);
                assert(!act_first[fo]);
                assert(f_len[6*fo +: 6] == 6'd0);
                assert(f_delivered[6*fo +: 6] == 6'd0);
            end

            for (fo2 = fo + 1; fo2 < P; fo2 = fo2 + 1) begin
                if (act_valid[fo] && act_valid[fo2]) begin
                    assert(act_flow[3*fo +: 3] != act_flow[3*fo2 +: 3]);
                    assert(act_port[3*fo +: 3] != act_port[3*fo2 +: 3]);
                end
            end
        end

        // 2. Exclusive pops: no input port or flow is popped by two outputs in one cycle.
        for (fo = 0; fo < P; fo = fo + 1) begin
            f_p1 = act_port[3*fo +: 3];
            f_f1 = act_flow[3*fo +: 3];
            if (o_fire[fo]) begin
                assert(act_valid[fo]);
                assert(q_valid[f_p1]);
                assert(q_pop[f_p1]);
                assert(in_enable[f_p1]);
                assert(in_flow[3*f_p1 +: 3] == f_f1);
            end
            for (fo2 = fo + 1; fo2 < P; fo2 = fo2 + 1) begin
                f_p2 = act_port[3*fo2 +: 3];
                f_f2 = act_flow[3*fo2 +: 3];
                if (o_fire[fo] && o_fire[fo2]) begin
                    assert(f_p1 != f_p2);
                    assert(f_f1 != f_f2);
                end
            end
        end

        assert(q_pop == f_port_pop_any);
        for (fi = 0; fi < P; fi = fi + 1) begin
            if (q_pop[fi])
                assert(q_valid[fi] && in_enable[fi]);
        end

        // Obligation 2 (Work conservation): if an output needs a chunk and some eligible
        // candidate (ripe in alloc_mode=1) exists for it, a grant occurs within P clocks.
        for (fo = 0; fo < P; fo = fo + 1) begin
            assert({1'b0, f_wc_wait[3*fo +: 3]} + {1'b0, f_out_dist[fo]} <= 4'd5);
            if (f_out_has_cand[fo] && (f_wc_wait[3*fo +: 3] == 3'd5))
                assert(grant_valid);
        end

        // Obligation 4 (Coalescing bound): a queued byte's port becomes ripe within max_age clocks.
        for (fi = 0; fi < P; fi = fi + 1) begin
            assert(age_rem[10*fi +: 10] <= max_age);
            if (!age_ripe[fi])
                assert({1'b0, f_queued_clks[10*fi +: 10]} + {1'b0, age_rem[10*fi +: 10]} <= {1'b0, max_age});
            if (f_queued_clks[10*fi +: 10] >= max_age) begin
                assert(age_ripe[fi]);
                assert(ripe_base[fi]);
            end
        end

`ifdef ALLOC_MODE1_FORMAL
        // Obligation 3 (Starvation freedom): a candidate that stays eligible for an output
        // that keeps requesting is granted within wait_max + P (= 15 + 6 = 21) grants.
        for (fo = 0; fo < P; fo = fo + 1)
            assert({in_rr_hi[2*fo +: 2], served[fo]} < P);
        assert({1'b0, f_lost_grants} + {1'b0, f_phi} <= 6'd20);
        if (f_sp_elig_for_so && grant_oh[f_so] && (f_lost_grants == 5'd20))
            assert(grant_p_oh[f_sp]);
`endif
    end
end

// Ghost counter and previous-cycle contract updates.
integer fg;
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        f_len          <= {6*P{1'b0}};
        f_delivered    <= {6*P{1'b0}};
        f_prev_rst     <= 1'b0;
        f_prev_lock    <= {P{1'b0}};
        f_prev_en      <= {P{1'b0}};
        f_prev_flow    <= {3*P{1'b0}};
        f_prev_qv_hold <= {P{1'b0}};
        f_prev_qhead   <= {8*P{1'b0}};
        f_prev_max_age <= 10'd0;
        f_wc_wait      <= {3*P{1'b0}};
        f_queued_clks  <= {10*P{1'b0}};
`ifdef ALLOC_MODE1_FORMAL
        f_lost_grants  <= 5'd0;
`endif
    end else begin
        f_prev_rst     <= 1'b1;
        f_prev_lock    <= f_port_will_lock;
        f_prev_en      <= in_enable;
        f_prev_flow    <= in_flow;
        f_prev_qv_hold <= q_valid & ~q_pop;
        f_prev_qhead   <= q_head;
        f_prev_max_age <= max_age;
        for (fg = 0; fg < P; fg = fg + 1) begin
            if (grant_oh[fg]) begin
                f_len[6*fg +: 6]       <= start_len;
                f_delivered[6*fg +: 6] <= 6'd0;
            end else if (o_done[fg]) begin
                f_len[6*fg +: 6]       <= 6'd0;
                f_delivered[6*fg +: 6] <= 6'd0;
            end else if (o_fire[fg]) begin
                f_delivered[6*fg +: 6] <= f_delivered[6*fg +: 6] + 6'd1;
            end

            if (grant_valid || !f_out_has_cand[fg])
                f_wc_wait[3*fg +: 3] <= 3'd0;
            else
                f_wc_wait[3*fg +: 3] <= f_wc_wait[3*fg +: 3] + 3'd1;

            if (!p_has_byte[fg] || (grant_valid && grant_p_oh[fg]))
                f_queued_clks[10*fg +: 10] <= 10'd0;
            else if (f_queued_clks[10*fg +: 10] != 10'h3FF)
                f_queued_clks[10*fg +: 10] <= f_queued_clks[10*fg +: 10] + 10'd1;
        end

`ifdef ALLOC_MODE1_FORMAL
        if (!f_sp_elig_for_so || (grant_valid && grant_p_oh[f_sp]))
            f_lost_grants <= 5'd0;
        else if (grant_oh[f_so])
            f_lost_grants <= f_lost_grants + 5'd1;
`endif
    end
end

`ifdef ALLOC_MODE1_FORMAL
// Hold symbolic (f_so, f_sp) constant across all cycles.
always @(posedge clk) begin
    f_so <= f_so;
    f_sp <= f_sp;
end
`endif

// 3. Temporal lock persistence, refill pause, stall stability, and seq/sent_bytes accounting.
reg f_seen = 0;
integer ft, ff;
always @(posedge clk) begin
    f_seen <= 1'b1;
    if (f_seen && rst_n && $past(rst_n)) begin
        if ($past(policy_change)) begin
            assert(def_u == 0 && served == 0 && win_cnt == 0 && in_rr_hi == 0);
        end
        for (ft = 0; ft < P; ft = ft + 1) begin
            if ($past(grant_oh[ft])) begin
                assert(act_valid[ft]);
                assert(act_first[ft]);
                assert(act_port[3*ft +: 3] == $past(grant_port));
                assert(act_flow[3*ft +: 3] == $past(grant_flow));
                assert(f_len[6*ft +: 6] == $past(start_len));
                assert(f_delivered[6*ft +: 6] == 6'd0);
            end else if ($past(act_valid[ft] && !o_done[ft])) begin
                // Chunk stays locked across continuation, refill pauses (q_valid=0), and stalls.
                assert(act_valid[ft]);
                assert(act_port[3*ft +: 3] == $past(act_port[3*ft +: 3]));
                assert(act_flow[3*ft +: 3] == $past(act_flow[3*ft +: 3]));
                assert(f_len[6*ft +: 6] == $past(f_len[6*ft +: 6]));
                if ($past(o_fire[ft])) begin
                    assert(!act_first[ft]);
                    assert(f_delivered[6*ft +: 6] == $past(f_delivered[6*ft +: 6]) + 6'd1);
                end else begin
                    assert(act_first[ft] == $past(act_first[ft]));
                    assert(act_rem[5*ft +: 5] == $past(act_rem[5*ft +: 5]));
                    assert(f_delivered[6*ft +: 6] == $past(f_delivered[6*ft +: 6]));
                    if ($past(o_valid[ft] && !o_ready[ft])) begin
                        // Stalled output preserves valid, data, flow, first, and last.
                        assert(o_valid[ft]);
                        assert(o_data[8*ft +: 8] == $past(o_data[8*ft +: 8]));
                        assert(o_flow[3*ft +: 3] == $past(o_flow[3*ft +: 3]));
                        assert(o_first[ft] == $past(o_first[ft]));
                        assert(o_last[ft] == $past(o_last[ft]));
                    end
                end
            end else begin
                assert(!act_valid[ft]);
                assert(!o_valid[ft]);
            end

            if ($past(o_fire[ft])) begin
                assert(sent_bytes[16*$past(o_flow[3*ft +: 3]) +: 16] ==
                       $past(sent_bytes[16*o_flow[3*ft +: 3] +: 16]) + 16'd1);
            end
        end

        // Shared start_valid pulse increments seq for the granted flow only.
        for (ff = 0; ff < F; ff = ff + 1) begin
            if ($past(start_valid) && ($past(grant_flow) == ff[2:0]))
                assert(seq[12*ff +: 12] == $past(start_seq) + 12'd1);
            else
                assert(seq[12*ff +: 12] == $past(seq[12*ff +: 12]));
        end
    end
end
