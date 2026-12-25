`default_nettype none

// Area-optimized DRR + urgency/coalescing chunk scheduler and read crossbar
// between P input queues and P output ports (dispatch v4).
// - alloc_mode = 0: cycle-for-cycle identical to v3 unsigned DRR scheduler.
// - alloc_mode = 1: coalescing ripeness (min_chunk, max_age, wait_sat; no idle fallback) +
//   urgency = rate * 2^prio / (free + 1) selection with saturating wait
//   starvation bound and per-output round-robin tie-breaking.
// - Single chunk grant per clock via rotating output pointer over ready/idle outputs.
// - Fixed chunk length locked at grant and reported on start_len alongside
//   start_valid/start_out/start_seq.
// - Direct combinational read crossbar from q_head (no per-output buf_data FFs),
//   sustaining 1 B/clk per output across back-to-back chunks.
// - Area optimizations:
//   * rate[7:0] reuses def_u[47:0] (48 FFs shared); in_rr LSB reuses served[5:0].
//   * Rate EWMA (weight 1/8 per 256-clock window) reuses g_def via
//     phase-scrambled single-port sampling (32/256 = 1/8 exact weight, zero aliasing).
//   * 10-bit age counts down from max_age to 0 via ripple-carry (age_ripe = !|age_rem).
//   * Urgency rate*2^prio/(free+1) normalizes rate and free+1 to 2-bit-mantissa
//     floating-point and maps exact cross-multiplication (m_ra*m_fb*2^ea vs
//     m_rb*m_fa*2^eb) to a 7-bit total-order key (no dividers, no parallel multipliers).
// - Timing: every arbiter is a pairwise "beats" matrix. Key comparisons, rotating
//   precedence and per-port chunk length/deficit arithmetic depend only on state and
//   configuration, so the o_ready -> grant -> header path is a few AND/OR levels.
module dispatch #(parameter P = 6, parameter F = 8) (
    input  wire            clk, rst_n,
    // Input queue prefetch interfaces (matches port_store head_valid/head/pop + byte count)
    input  wire [P-1:0]    q_valid,
    input  wire [8*P-1:0]  q_head,
    input  wire [9*P-1:0]  q_count,
    output reg  [P-1:0]    q_pop,
    // Input port configuration (at most one enabled input per flow)
    input  wire [3*P-1:0]  in_flow,
    input  wire [P-1:0]    in_enable,
    // Output chunk streams
    input  wire [P-1:0]    o_ready,
    output wire [P-1:0]    o_valid,
    output wire [8*P-1:0]  o_data,
    output wire [P-1:0]    o_first,
    output wire [P-1:0]    o_last,
    output wire [3*P-1:0]  o_flow,
    // Shared chunk-start pulse (valid on the clock a chunk is granted)
    output wire            start_valid,
    output wire [2:0]      start_out,
    output reg  [11:0]     start_seq,
    output reg  [5:0]      start_len,
    // Scheduler configuration
    input  wire [F*P-1:0]  eligible,
    input  wire [8*F-1:0]  weight,
    input  wire [5:0]      chunk_max,
    // Allocation unit (v4) inputs
    input  wire            alloc_mode,     // effective mode on this clock
    input  wire            alloc_auto,     // AUTO preserves weight-zero pauses
    input  wire            policy_change,  // effective mode changes on this edge
    input  wire [5:0]      min_chunk,
    input  wire [9:0]      max_age,
    input  wire [2*F-1:0]  prio,
    input  wire [P-1:0]    q_push,
    input  wire [9*P-1:0]  q_free,
    // Per-flow telemetry
    output wire [16*F-1:0] sent_bytes,
    output wire [12*F-1:0] seq
);
    // Minimal per-output active chunk state (no buf_data registers).
    reg [P-1:0]    act_valid;
    reg [P-1:0]    act_first;
    reg [3*P-1:0]  act_port;
    reg [3*P-1:0]  act_flow;
    reg [5*P-1:0]  act_rem;
    reg [2:0]      out_rr;

    // Mode-shared per-port state:
    // - alloc_mode=0: def_u is 8-bit unsigned DRR deficit, served is DRR round bitmap.
    // - alloc_mode=1: def_u is 8-bit rate EWMA, served is per-output in_rr LSB.
    reg [8*P-1:0]  def_u;
    reg [P-1:0]    served;

    // Allocation unit (v4) per-port state:
    // - win_cnt: 8-bit 256-clock window counter for phase-scrambled 1/8 EWMA update/decay.
    // - age_rem: 10-bit countdown from max_age to 0 per input port (0 => age >= max_age).
    // - wait_r: 4-bit saturating grant-wait counter per input port.
    // - in_rr_hi: upper 2 bits of per-output round-robin input pointer (LSB in served).
    reg [7:0]      win_cnt;
    reg [10*P-1:0] age_rem;
    reg [4*P-1:0]  wait_r;
    reg [2*P-1:0]  in_rr_hi;

    // Per-flow telemetry counters (12-bit seq, 16-bit wrapping sent_bytes).
    reg [12*F-1:0] seq_r;
    reg [16*F-1:0] sent_r;

    // Clamp chunk_max and min_chunk to 1..32 bytes.
    wire [5:0] chunk_lim = (chunk_max == 6'd0) ? 6'd1 :
                           (chunk_max[5])      ? 6'd32 : chunk_max;
    wire [5:0] min_lim   = (min_chunk == 6'd0) ? 6'd1 :
                           (min_chunk[5])      ? 6'd32 : min_chunk;

    // Phase-scrambled single-port rate EWMA selector (hits each port 32/256 = 1/8 clocks).
    // On win_cnt[7:3] == 0 (first 8 clocks of 256-clock window), selected port decays by 1/8
    // and adds q_push; on other blocks, selected port increments by +1 on q_push (saturating).
    wire [2:0]   rate_p    = win_cnt[2:0] + win_cnt[5:3] + {1'b0, win_cnt[7:6]};
    wire         rate_dec  = (win_cnt[7:3] == 5'd0);
    wire [P-1:0] rate_p_oh = { rate_p == 3'd5, rate_p == 3'd4, rate_p == 3'd3,
                               rate_p == 3'd2, rate_p == 3'd1, rate_p == 3'd0 };
    wire         rate_push = |(rate_p_oh & q_push);
    wire         rate_we   = alloc_mode && (|rate_p_oh) && (rate_dec || rate_push);

    // Combinational crossbar, output status, single-grant arbitration, DRR, and urgency.
    reg [P*P-1:0] ap_oh;
    reg [P-1:0]   o_valid_c, o_last_c, o_fire, o_done, o_need;
    reg [8*P-1:0] o_data_c;
    reg [F-1:0]   w_nz, w_elig, flow_locked, f_sent_inc, sel_elig, g_flow_oh;
    reg [P-1:0]   port_locked, port_finishing, cand_p, def_pos, p_has_byte, p_qc_hi;
    reg [P-1:0]   age_ripe, cnt_ripe, wait_sat, ripe_base, cand_ripe;
    reg           sel_valid, grant_valid, round_wrap, new_alloc, g_fin, g_none;
    reg [2:0]     sel_out, grant_port, grant_flow;
    reg [P-1:0]   sel_oh, grant_oh, drr_p_oh, urg_p_oh, grant_p_oh, def_sel_oh, def_we_oh;
    reg [7:0]     g_def, g_weight, eff_def, rate_sub, rate_next;
    reg [4:0]     decay_step;
    reg [4:0]     grant_rem;
    reg [7*P-1:0] sc_all;
    reg [P-1:0]   ge_rr;
    // Per-port values resolved before the grant: flow one-hot, flow weight,
    // urgency/wait rank key, and the chunk length and DRR deficit it would get.
    reg [F*P-1:0]  p_flow_oh;
    reg [8*P-1:0]  p_weight, p_dnext;
    reg [11*P-1:0] p_key;
    reg [6*P-1:0]  p_len;

    assign o_valid     = o_valid_c;
    assign o_data      = o_data_c;
    assign o_first     = o_valid_c & act_first;
    assign o_last      = o_last_c;
    assign o_flow      = act_flow;
    assign start_valid = grant_valid;
    assign start_out   = sel_out;
    assign seq         = seq_r;
    assign sent_bytes  = sent_r;

    wire [2:0]  next_in_rr = (grant_port == P - 1) ? 3'd0 : (grant_port + 3'd1);

    integer i, j, f, o;
    reg [2:0]   ap, af, pf, er_i;
    reg         qv, we_ok, mr_i, mf_i, u_beat, u_tie, rr_prec, d_beat;
    reg [7:0]   qh, r_i, ed_i;
    reg [8:0]   f_i, dd_i;
    reg [1:0]   pr_i;
    reg [3:0]   inv_ef_i;
    reg [4:0]   ep_i;
    reg [5:0]   cap_i;
    reg [6:0]   avail_i;
    reg [P-1:0] o_mask_ge, rr_ge, m_def, m_unserv;
    reg [F-1:0] af_oh;

    always @* begin
        // 1. Direct read crossbar, output chunk status, pops, lock masks, telemetry.
        ap_oh          = {P*P{1'b0}};
        o_valid_c      = {P{1'b0}};
        o_data_c       = {8*P{1'b0}};
        o_last_c       = {P{1'b0}};
        o_fire         = {P{1'b0}};
        o_done         = {P{1'b0}};
        o_need         = {P{1'b0}};
        q_pop          = {P{1'b0}};
        port_locked    = {P{1'b0}};
        port_finishing = {P{1'b0}};
        flow_locked    = {F{1'b0}};
        f_sent_inc     = {F{1'b0}};

        for (o = 0; o < P; o = o + 1) begin
            ap = act_port[3*o +: 3];
            af = act_flow[3*o +: 3];
            case (ap)
                3'd0: begin qv = q_valid[0]; qh = q_head[7:0];   ap_oh[o*P + 0] = 1'b1; end
                3'd1: begin qv = q_valid[1]; qh = q_head[15:8];  ap_oh[o*P + 1] = 1'b1; end
                3'd2: begin qv = q_valid[2]; qh = q_head[23:16]; ap_oh[o*P + 2] = 1'b1; end
                3'd3: begin qv = q_valid[3]; qh = q_head[31:24]; ap_oh[o*P + 3] = 1'b1; end
                3'd4: begin qv = q_valid[4]; qh = q_head[39:32]; ap_oh[o*P + 4] = 1'b1; end
                default: begin qv = q_valid[5]; qh = q_head[47:40]; ap_oh[o*P + 5] = 1'b1; end
            endcase

            o_valid_c[o]       = act_valid[o] && qv;
            o_data_c[8*o +: 8] = qh;
            o_last_c[o]        = o_valid_c[o] && (act_rem[5*o +: 5] == 5'd0);
            o_fire[o]          = o_valid_c[o] && o_ready[o];
            o_done[o]          = o_fire[o] && o_last_c[o];
            o_need[o]          = o_ready[o] && (!act_valid[o] || o_last_c[o]);

            af_oh = {F{1'b0}};
            case (af)
                3'd0: af_oh[0] = 1'b1;
                3'd1: af_oh[1] = 1'b1;
                3'd2: af_oh[2] = 1'b1;
                3'd3: af_oh[3] = 1'b1;
                3'd4: af_oh[4] = 1'b1;
                3'd5: af_oh[5] = 1'b1;
                3'd6: af_oh[6] = 1'b1;
                default: af_oh[7] = 1'b1;
            endcase

            if (act_valid[o] && !o_done[o]) begin
                port_locked = port_locked | ap_oh[o*P +: P];
                flow_locked = flow_locked | af_oh;
            end
            if (o_done[o])
                port_finishing = port_finishing | ap_oh[o*P +: P];
            if (o_fire[o]) begin
                q_pop      = q_pop | ap_oh[o*P +: P];
                f_sent_inc = f_sent_inc | af_oh;
            end
        end

        // 2. Single-grant output selection by rotating pointer over ready & free outputs.
        // Output o is picked when no other needy output precedes it in rotated order
        // (at/after out_rr first, then ascending index). Precedence depends on out_rr only.
        case (out_rr)
            3'd0: o_mask_ge = 6'b111111;
            3'd1: o_mask_ge = 6'b111110;
            3'd2: o_mask_ge = 6'b111100;
            3'd3: o_mask_ge = 6'b111000;
            3'd4: o_mask_ge = 6'b110000;
            default: o_mask_ge = 6'b100000;
        endcase
        for (o = 0; o < P; o = o + 1) begin
            sel_oh[o] = o_need[o];
            for (j = 0; j < P; j = j + 1) begin
                if (j != o) begin
                    rr_prec   = (o_mask_ge[o] && !o_mask_ge[j]) ||
                                ((o_mask_ge[o] == o_mask_ge[j]) && (o < j));
                    sel_oh[o] = sel_oh[o] && (rr_prec || !o_need[j]);
                end
            end
        end
        sel_valid = |o_need;
        sel_out   = { sel_oh[4] | sel_oh[5],
                      sel_oh[2] | sel_oh[3],
                      sel_oh[1] | sel_oh[3] | sel_oh[5] };
        sel_elig  = ({F{sel_oh[0]}} & eligible[7:0])   |
                    ({F{sel_oh[1]}} & eligible[15:8])  |
                    ({F{sel_oh[2]}} & eligible[23:16]) |
                    ({F{sel_oh[3]}} & eligible[31:24]) |
                    ({F{sel_oh[4]}} & eligible[39:32]) |
                    ({F{sel_oh[5]}} & eligible[47:40]);

        // Selected output's input round-robin mask (all ones when nothing is selected).
        ge_rr = {P{!sel_valid}};
        for (o = 0; o < P; o = o + 1) begin
            case ({in_rr_hi[2*o +: 2], served[o]})
                3'd0: rr_ge = 6'b111111;
                3'd1: rr_ge = 6'b111110;
                3'd2: rr_ge = 6'b111100;
                3'd3: rr_ge = 6'b111000;
                3'd4: rr_ge = 6'b110000;
                default: rr_ge = 6'b100000;
            endcase
            ge_rr = ge_rr | ({P{sel_oh[o]}} & rr_ge);
        end

        // 3. Candidate input ports (effective q_count >= 1), ripeness, DRR, and urgency.
        for (f = 0; f < F; f = f + 1)
            w_nz[f] = |weight[8*f +: 8];
        for (i = 0; i < P; i = i + 1) begin
            def_pos[i]    = |def_u[8*i +: 8];
            p_qc_hi[i]    = |q_count[9*i + 6 +: 3];
            p_has_byte[i] = port_finishing[i] ? (|q_count[9*i + 1 +: 8])
                                              : (|q_count[9*i +: 9]);
            age_ripe[i]   = (age_rem[10*i +: 10] == 10'd0);
            cnt_ripe[i]   = p_qc_hi[i] || ({q_count[9*i +: 6], !port_finishing[i]} >= {min_lim, 1'b1});
            wait_sat[i]   = &wait_r[4*i +: 4];
            ripe_base[i]  = cnt_ripe[i] || age_ripe[i] || wait_sat[i];
        end

        w_elig = ((alloc_mode && !alloc_auto) ? {F{1'b1}} : w_nz) & sel_elig & ~flow_locked;
        cand_p = {P{1'b0}};
        sc_all = {7*P{1'b0}};
        for (i = 0; i < P; i = i + 1) begin
            pf = in_flow[3*i +: 3];
            case (pf)
                3'd0: begin we_ok = w_elig[0]; pr_i = prio[1:0];   p_weight[8*i +: 8] = weight[7:0];   end
                3'd1: begin we_ok = w_elig[1]; pr_i = prio[3:2];   p_weight[8*i +: 8] = weight[15:8];  end
                3'd2: begin we_ok = w_elig[2]; pr_i = prio[5:4];   p_weight[8*i +: 8] = weight[23:16]; end
                3'd3: begin we_ok = w_elig[3]; pr_i = prio[7:6];   p_weight[8*i +: 8] = weight[31:24]; end
                3'd4: begin we_ok = w_elig[4]; pr_i = prio[9:8];   p_weight[8*i +: 8] = weight[39:32]; end
                3'd5: begin we_ok = w_elig[5]; pr_i = prio[11:10]; p_weight[8*i +: 8] = weight[47:40]; end
                3'd6: begin we_ok = w_elig[6]; pr_i = prio[13:12]; p_weight[8*i +: 8] = weight[55:48]; end
                default: begin we_ok = w_elig[7]; pr_i = prio[15:14]; p_weight[8*i +: 8] = weight[63:56]; end
            endcase
            p_flow_oh[F*i +: F] = {F{1'b0}};
            p_flow_oh[F*i + pf] = 1'b1;
            cand_p[i] = in_enable[i] && p_has_byte[i] && !port_locked[i] && we_ok;

            // Normalize rate (8-bit) and (q_free + 1) (9-bit) to 2-bit-mantissa floating point
            // m*2^e (m in {2,3}). Exact cross-multiplication (m_ra*m_fb*2^ea vs m_rb*m_fa*2^eb)
            // maps identically onto the 7-bit total-order key {ep_i[4:0], mr&~mf, ~mr&mf}.
            r_i = def_u[8*i +: 8];
            f_i = q_free[9*i +: 9];
            if      (r_i[7]) begin er_i = 3'd7; mr_i = r_i[6]; end
            else if (r_i[6]) begin er_i = 3'd6; mr_i = r_i[5]; end
            else if (r_i[5]) begin er_i = 3'd5; mr_i = r_i[4]; end
            else if (r_i[4]) begin er_i = 3'd4; mr_i = r_i[3]; end
            else if (r_i[3]) begin er_i = 3'd3; mr_i = r_i[2]; end
            else if (r_i[2]) begin er_i = 3'd2; mr_i = r_i[1]; end
            else if (r_i[1]) begin er_i = 3'd1; mr_i = r_i[0]; end
            else             begin er_i = 3'd0; mr_i = 1'b0;   end

            if      (f_i[8]) begin inv_ef_i = 4'd0; mf_i = f_i[7]; end
            else if (f_i[7]) begin inv_ef_i = 4'd1; mf_i = f_i[6]; end
            else if (f_i[6]) begin inv_ef_i = 4'd2; mf_i = f_i[5]; end
            else if (f_i[5]) begin inv_ef_i = 4'd3; mf_i = f_i[4]; end
            else if (f_i[4]) begin inv_ef_i = 4'd4; mf_i = f_i[3]; end
            else if (f_i[3]) begin inv_ef_i = 4'd5; mf_i = f_i[2]; end
            else if (f_i[2]) begin inv_ef_i = 4'd6; mf_i = f_i[1]; end
            else if (f_i[1]) begin
                if (f_i[0])  begin inv_ef_i = 4'd7; mf_i = 1'b0;   end // f=3 => f+1=4
                else         begin inv_ef_i = 4'd8; mf_i = 1'b1;   end // f=2 => f+1=3
            end
            else if (f_i[0]) begin inv_ef_i = 4'd8; mf_i = 1'b0;   end // f=1 => f+1=2
            else             begin inv_ef_i = 4'd9; mf_i = 1'b0;   end // f=0 => f+1=1

            ep_i = {2'b0, er_i} + {3'b0, pr_i} + {1'b0, inv_ef_i} + {4'd0, !(~mr_i & mf_i)};
            sc_all[7*i +: 7]  = (|r_i) ? {ep_i, mr_i & ~mf_i, ~mr_i & mf_i} : 7'd0;
            p_key[11*i +: 11] = {sc_all[7*i +: 7], wait_r[4*i +: 4]};

            // Chunk length L = min(available count, chunk_lim[, eff_def]) and the DRR
            // deficit this port would leave, computed before the grant is known. A DRR
            // winner has a positive deficit exactly when any candidate does (|m_def),
            // so def_pos selects its effective deficit without the grant.
            avail_i = {p_qc_hi[i], q_count[9*i +: 6]} - {6'd0, port_finishing[i]};
            cap_i   = (avail_i < {1'b0, chunk_lim}) ? avail_i[5:0] : chunk_lim;
            ed_i    = def_pos[i] ? r_i : p_weight[8*i +: 8];
            dd_i    = {1'b0, ed_i} - {3'b000, cap_i};
            p_len[6*i +: 6]   = (alloc_mode || !dd_i[8]) ? cap_i : ed_i[5:0];
            p_dnext[8*i +: 8] = dd_i[8] ? 8'd0 : dd_i[7:0];
        end

        // Ripeness filter: in alloc_mode=1 only ripe candidates may be granted (no idle fallback).
        cand_ripe = cand_p & ripe_base;
        m_def     = cand_p & def_pos;
        m_unserv  = cand_p & ~served;

        // Pairwise arbiters. Port i wins when it beats every other candidate:
        // - urgency: saturated wait first (ties among saturated ports), else the
        //   maximum {urgency_key[6:0], wait_r[3:0]}; ties go to the per-output round
        //   robin (at/after the selected output's pointer first, then lowest index).
        // - DRR: positive deficit first by lowest index, else unserved, else lowest index.
        // Key comparisons are independent of the selected output and candidate masks.
        for (i = 0; i < P; i = i + 1) begin
            urg_p_oh[i] = cand_ripe[i];
            drr_p_oh[i] = cand_p[i];
            for (j = 0; j < P; j = j + 1) begin
                if (j != i) begin
                    u_beat  = !wait_sat[j] && (wait_sat[i] || (p_key[11*i +: 11] > p_key[11*j +: 11]));
                    u_tie   = wait_sat[i] ? wait_sat[j]
                                          : (!wait_sat[j] && !(p_key[11*i +: 11] > p_key[11*j +: 11]) &&
                                                             !(p_key[11*j +: 11] > p_key[11*i +: 11]));
                    rr_prec = (ge_rr[i] && !ge_rr[j]) || ((ge_rr[i] == ge_rr[j]) && (i < j));
                    urg_p_oh[i] = urg_p_oh[i] && (!cand_ripe[j] || u_beat || (u_tie && rr_prec));

                    d_beat  = def_pos[i] ? (!def_pos[j] || (i < j))
                                         : (!def_pos[j] && ((!served[i] && served[j]) ||
                                                            ((served[i] == served[j]) && (i < j))));
                    drr_p_oh[i] = drr_p_oh[i] && (!cand_p[j] || d_beat);
                end
            end
        end

        grant_valid = sel_valid && (alloc_mode ? (|cand_ripe) : (|cand_p));
        grant_oh    = grant_valid ? sel_oh : {P{1'b0}};
        new_alloc   = !alloc_mode && grant_valid && !(|m_def);
        round_wrap  = new_alloc && !(|m_unserv);
        grant_p_oh  = alloc_mode ? urg_p_oh : drr_p_oh;
        // No winner: header muxes fall back to port/flow 0 as an encoded grant would.
        g_none      = alloc_mode ? !(|cand_ripe) : !(|cand_p);

        grant_port = { grant_p_oh[4] | grant_p_oh[5],
                       grant_p_oh[2] | grant_p_oh[3],
                       grant_p_oh[1] | grant_p_oh[3] | grant_p_oh[5] };
        grant_flow = ({3{grant_p_oh[0]}} & in_flow[2:0])   |
                     ({3{grant_p_oh[1]}} & in_flow[5:3])   |
                     ({3{grant_p_oh[2]}} & in_flow[8:6])   |
                     ({3{grant_p_oh[3]}} & in_flow[11:9])  |
                     ({3{grant_p_oh[4]}} & in_flow[14:12]) |
                     ({3{grant_p_oh[5]}} & in_flow[17:15]);
        def_sel_oh = alloc_mode ? rate_p_oh : grant_p_oh;
        g_def      = ({8{def_sel_oh[0]}} & def_u[7:0])   |
                     ({8{def_sel_oh[1]}} & def_u[15:8])  |
                     ({8{def_sel_oh[2]}} & def_u[23:16]) |
                     ({8{def_sel_oh[3]}} & def_u[31:24]) |
                     ({8{def_sel_oh[4]}} & def_u[39:32]) |
                     ({8{def_sel_oh[5]}} & def_u[47:40]);
        g_fin      = |(grant_p_oh & port_finishing);

        // One-hot AND-OR header muxes straight from the grant (no encode/decode).
        g_flow_oh  = {{F-1{1'b0}}, g_none};
        start_len  = 6'd0;
        for (i = 0; i < P; i = i + 1) begin
            g_flow_oh = g_flow_oh | ({F{grant_p_oh[i]}} & p_flow_oh[F*i +: F]);
            start_len = start_len | ({6{grant_p_oh[i]}} & p_len[6*i +: 6]);
        end
        grant_rem = start_len[4:0] - 5'd1;
        g_weight  = 8'd0;
        start_seq = 12'd0;
        for (f = 0; f < F; f = f + 1) begin
            g_weight  = g_weight  | ({8{g_flow_oh[f]}}  & weight[8*f +: 8]);
            start_seq = start_seq | ({12{g_flow_oh[f]}} & seq_r[12*f +: 12]);
        end
        eff_def = (|m_def) ? g_def : g_weight;

        // Rate EWMA update/decay of the phase-selected port (mode 1).
        decay_step = (|g_def[7:3]) ? g_def[7:3] : {4'd0, |g_def[2:0]};
        rate_sub   = g_def - {3'b000, decay_step};
        if (rate_dec)
            rate_next = rate_sub + {7'd0, rate_push};
        else
            rate_next = (&g_def) ? 8'hFF : (g_def + 8'd1);

        if (alloc_mode)
            def_we_oh = rate_we ? rate_p_oh : {P{1'b0}};
        else
            def_we_oh = grant_valid ? grant_p_oh : {P{1'b0}};
    end

    // Minimal ripple-carry incrementers/decrementers for sent_bytes, age_rem, and wait_r.
    wire [16*F-1:0] sent_nxt;
    wire [10*P-1:0] age_dec;
    wire [4*P-1:0]  wait_inc;
    genvar gf, gp, gb;
    generate
        for (gf = 0; gf < F; gf = gf + 1) begin : g_sent
            wire [16:0] c;
            assign c[0] = f_sent_inc[gf];
            for (gb = 0; gb < 16; gb = gb + 1) begin : g_bit
                assign sent_nxt[16*gf + gb] = sent_r[16*gf + gb] ^ c[gb];
                assign c[gb + 1] = sent_r[16*gf + gb] & c[gb];
            end
        end
        for (gp = 0; gp < P; gp = gp + 1) begin : g_alloc_cnt
            wire [9:0] acur = age_rem[10*gp +: 10];
            wire [10:0] bw;
            assign bw[0] = |acur;
            for (gb = 0; gb < 10; gb = gb + 1) begin : g_ab
                assign age_dec[10*gp + gb] = acur[gb] ^ bw[gb];
                assign bw[gb + 1] = ~acur[gb] & bw[gb];
            end

            wire [3:0] wcur = wait_r[4*gp +: 4];
            wire [4:0] wc;
            assign wc[0] = grant_valid && cand_p[gp] && !wait_sat[gp];
            for (gb = 0; gb < 4; gb = gb + 1) begin : g_wb
                assign wait_inc[4*gp + gb] = wcur[gb] ^ wc[gb];
                assign wc[gb + 1] = wcur[gb] & wc[gb];
            end
        end
    endgenerate

    // Sequential state updates (async active-low reset maps directly to dfrbpq).
    integer so, sf, sp;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            act_valid <= {P{1'b0}};
            act_first <= {P{1'b0}};
            act_port  <= {3*P{1'b0}};
            act_flow  <= {3*P{1'b0}};
            act_rem   <= {5*P{1'b0}};
            out_rr    <= 3'd0;
            def_u     <= {8*P{1'b0}};
            served    <= {P{1'b0}};
            win_cnt   <= 8'd0;
            age_rem   <= {10*P{1'b0}};
            wait_r    <= {4*P{1'b0}};
            in_rr_hi  <= {2*P{1'b0}};
            seq_r     <= {12*F{1'b0}};
            sent_r    <= {16*F{1'b0}};
        end else begin
            sent_r <= sent_nxt;
            if (sel_valid)
                out_rr <= (sel_out == P - 1) ? 3'd0 : (sel_out + 3'd1);

            for (so = 0; so < P; so = so + 1) begin
                act_valid[so] <= (act_valid[so] && !o_done[so]) || grant_oh[so];
                act_first[so] <= (act_first[so] && !o_fire[so]) || grant_oh[so];
                if (o_need[so]) begin
                    act_port[3*so +: 3] <= grant_port;
                    act_flow[3*so +: 3] <= grant_flow;
                end
                if (o_fire[so] && !o_last_c[so])
                    act_rem[5*so +: 5] <= act_rem[5*so +: 5] - 5'd1;
                else if (o_need[so])
                    act_rem[5*so +: 5] <= grant_rem;
            end

            // The old policy still owns this edge's grant. Flush only the
            // overloaded deficit/rate and round/RR state for the next grant.
            // Never restart queue ages, wait counts, locks or telemetry.
            // A DRR write only hits the granted port, so it takes that port's
            // precomputed deficit directly instead of a value muxed by the grant.
            for (sp = 0; sp < P; sp = sp + 1) begin
                if (policy_change)
                    def_u[8*sp +: 8] <= 8'd0;
                else if (def_we_oh[sp])
                    def_u[8*sp +: 8] <= alloc_mode ? rate_next : p_dnext[8*sp +: 8];
            end

            if (policy_change) begin
                served   <= {P{1'b0}};
                win_cnt  <= 8'd0;
                in_rr_hi <= {2*P{1'b0}};
            end else if (alloc_mode) begin
                win_cnt <= win_cnt + 8'd1;
                for (so = 0; so < P; so = so + 1) begin
                    if (grant_oh[so]) begin
                        in_rr_hi[2*so +: 2] <= next_in_rr[2:1];
                        served[so]          <= next_in_rr[0];
                    end
                end
            end else begin
                if (round_wrap)
                    served <= grant_p_oh;
                else if (new_alloc)
                    served <= served | grant_p_oh;
            end

            for (sp = 0; sp < P; sp = sp + 1) begin
                if (!p_has_byte[sp] || (grant_valid && grant_p_oh[sp])) begin
                    age_rem[10*sp +: 10] <= max_age;
                    wait_r[4*sp +: 4]    <= 4'd0;
                end else begin
                    age_rem[10*sp +: 10] <= age_dec[10*sp +: 10];
                    wait_r[4*sp +: 4]    <= wait_inc[4*sp +: 4];
                end
            end

            // Only the granted flow advances, from its own counter (== start_seq + 1).
            for (sf = 0; sf < F; sf = sf + 1) begin
                if (grant_valid && g_flow_oh[sf])
                    seq_r[12*sf +: 12] <= seq_r[12*sf +: 12] + 12'd1;
            end
        end
    end

`ifdef DISPATCH_FORMAL
    `include "formal/dispatch_properties.vh"
`endif
endmodule

// ALLOC[1] enables hardware selection. ALLOC[0] forces the manual policy
// or reads back the current one in AUTO. A single global mode is necessary
// because dispatch shares deficit/rate state across all outputs.
module alloc_policy #(parameter P = 6, parameter F = 8) (
    input wire clk, rst_n, cfg_we,
    input wire [1:0] cfg,
    input wire [P-1:0] in_enable,
    input wire [3*P-1:0] in_flow,
    input wire [9*P-1:0] q_count,
    input wire [8*F-1:0] weight,
    input wire [F*P-1:0] eligible,
    output reg auto_en, urgent,
    output wire change
);
    // Only eligible, unpaused committed traffic can cause pressure. Do not
    // require output ready: backpressure is exactly when queues can grow.
    reg [F-1:0] routed;
    integer o;
    always @* begin
        routed = 0;
        for (o = 0; o < P; o = o + 1)
            routed = routed | eligible[F*o +: F];
    end
    wire [F-1:0] live;
    wire [P-1:0] high, hold;
    genvar f, p;
    generate
        for (f = 0; f < F; f = f + 1) begin : g_live
            assign live[f] = routed[f] && (|weight[8*f +: 8]);
        end
        for (p = 0; p < P; p = p + 1) begin : g_pressure
            wire active = in_enable[p] && live[in_flow[3*p +: 3]];
            assign high[p] = active && (|q_count[9*p + 3 +: 6]); // >= 8
            assign hold[p] = active && (|q_count[9*p + 2 +: 7]); // >= 4
        end
    endgenerate
    wire next_auto = cfg_we ? cfg[1] : auto_en;
    wire next_urgent = next_auto ? ((|high) || (urgent && (|hold))) :
                                  (cfg_we ? cfg[0] : urgent);
    assign change = next_urgent != urgent;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            auto_en <= 0;
            urgent <= 0;
        end else begin
            auto_en <= next_auto;
            urgent <= next_urgent;
        end
    end
`ifdef POLICY_FORMAL
    `include "formal/alloc_policy_properties.vh"
`endif
endmodule
