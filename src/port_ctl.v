`default_nettype none

// One port's controller between the host registers, its engine, its queue
// and the dispatcher. See docs/aggregator-regs.md.
module port_ctl (
    input  wire        clk, rst_n,
    // Host register writes, already decoded for this port.
    input  wire        role_we, prog_we, ctl_we, fail_clr,
    input  wire        rx_framed, swap_data,
    input  wire [7:0]  wdata,
    input  wire [23:0] tick_hi,
    output reg  [7:0]  role,
    output reg         rejected, overrun, saw_bad,
    output reg  [3:0]  drops,
    output wire [7:0]  bank_status,
    output wire [7:0]  fail_info,
    output reg  [23:0] fail_tick_hi,
    output reg  [3:0]  rx_crc_err, rx_gap, rx_dup, rx_flow_err,
    // Engine command interface.
    output reg  [1:0]  command,
    output reg  [7:0]  data,
    output wire        stream_clear,
    input  wire        busy, valid, timed_out, mismatch, complete_rx,
    input  wire [7:0]  result,
    input  wire [4:0]  exec_pc,
    // FABRIC_BANKS dual-bank staging and swap interface.
    output reg         bank_clear, bank_stream_clear,
    output wire        bank_write,
    output wire [15:0] bank_wdata,
    output wire        bank_swap,
    input  wire        active_bank, bank_ready, bank_full, bank_ack,
    // FABRIC_STREAM_RX LOOP handshake.
    output wire        more,
    input  wire        emit,
    // FABRIC_ETH handshakes (tied off when the engine lacks them).
    output wire [7:0]  tx_data,
    output wire        tx_valid, tx_eof, rx_ready,
    input  wire        tx_pop, rx_push, rx_bad_pulse,
    input  wire [7:0]  rx_data,
    // Queue push side (input roles).
    output wire        push,
    output wire [7:0]  push_data,
    input  wire        push_ready,
    input  wire        room2, queue_empty,
    output wire        mark, commit, rollback,
    // Dispatcher output side (output roles).
    input  wire        o_valid, o_last,
    input  wire [7:0]  o_data,
    input  wire        start_here,
    input  wire [2:0]  start_flow,
    // Shared metadata is valid one clock after start_here.
    input  wire [11:0] header_seq,
    input  wire [4:0]  header_len_m1,
    output wire        o_ready
);
    localparam IDLE = 2'd0, CLEAR = 2'd1, APPEND = 2'd2, RUN = 2'd3;
    // Output sequence. A raw output does not use phase. A framed chunk runs
    // H0 H1 H2 PAY C0 C1 and returns to WAIT for the next grant.
    // Framed input shares phase/h0_len/h1/h2_hi/crc/pend: WAIT expects hdr0,
    // then H1 H2 PAY C0 C1 and back to WAIT.
    localparam WAIT = 3'd0, H0 = 3'd1, H1 = 3'd2, H2 = 3'd3, PAY = 3'd4,
               C0 = 3'd5, C1 = 3'd6;
    wire [1:0] kind = role[1:0];
    wire is_in = kind == 2'd1, is_out = kind[1], framed = kind == 2'd3;
    wire run = role[7], eth = role[6];
    wire framed_in = is_in && rx_framed;
    wire byte_out = is_out && !eth, eth_out = is_out && eth;

    // Dual-bank staging and atomic swap state.
    reg stage_sel, stage_partial, stage_fault, stage_pend;
    reg [7:0] stage_low, stage_high;
    reg swap_pending, swap_done, stop_pending;
    reg was_busy;
    // STOP_RX takes ownership of the next byte boundary. Keep ROLE visible
    // to dispatch until the final raw byte or complete frame has drained.
    wire ctl_stop = ctl_we && wdata == 8'h08 && !swap_data;
    wire stop_req = ctl_stop && run && is_in && !eth && !swap_pending;
    wire stopping = stop_req || stop_pending;
    wire retired = stop_pending && !busy && !was_busy && command != RUN;
    wire stop_done = retired && queue_empty;

    wire ctl_act_clr = ctl_we && (wdata == 8'h01 || wdata == 8'h02);
    wire ctl_stg_clr = ctl_we && (wdata == 8'h11 || wdata == 8'h12);
    wire ctl_swap    = ctl_we && swap_data;
    wire ctl_unknown = ctl_we && !(ctl_act_clr || ctl_stg_clr || ctl_swap || stop_req);
    wire stage_complete = (bank_ready || stage_pend) && !stage_partial && !stage_fault;
    wire swap_req = ctl_swap && stage_complete && !swap_pending && !stop_pending;

    wire act_clr_fire  = ctl_act_clr && !busy && !swap_pending && !stop_pending;
    wire stg_clr_fire  = ctl_stg_clr && !swap_pending && !stop_pending;
    wire role_wr_fire  = role_we && !busy && !swap_pending && !stopping;
    wire stg_prog_fire = prog_we && stage_sel && !swap_pending && !stop_pending && !stage_fault &&
                         !act_clr_fire && !stg_clr_fire;

    // Active-bank CLEAR does not use `data` in wire_engine; reuse data[1] for stream_clear.
    assign stream_clear      = (command == CLEAR) && data[1];
    // Retain the registered inactive-bank CLEAR pulse to the engine.
    always @(posedge clk) begin
        bank_clear <= rst_n && stg_clr_fire;
        bank_stream_clear <= rst_n && stg_clr_fire && wdata[1];
    end
    assign bank_write        = stage_pend;
    assign bank_wdata        = {stage_high, stage_low};
    // Swap only when the engine is idle, no RUN is in flight, and no staged word is pending.
    assign bank_swap = swap_pending && !busy && command != RUN && !stage_pend;
    assign bank_status = {stop_pending, rejected, stage_fault, stage_complete,
                          stage_sel, swap_done, swap_pending, active_bank};

    // Host writes to active resources land only while the engine is idle and no swap is pending.
    wire reject_role = role_we && (busy || swap_pending || stopping);
    wire reject_prog = prog_we && (stage_sel
        ? (swap_pending || (stage_partial && stage_pend && !bank_ack))
        : (busy || swap_pending));
    wire reject_ctl = (ctl_act_clr && (busy || swap_pending)) ||
                      (ctl_stg_clr && swap_pending) ||
                      (ctl_swap && !(stage_complete && !swap_pending)) ||
                      ctl_unknown;
    // Preserve the synchronous reset on control and host-visible state.
    always @(posedge clk) begin
        if (!rst_n) begin
            role <= 0;
            rejected <= 0;
        end else begin
            if (reject_role || reject_prog || reject_ctl || (stop_pending && (prog_we || (ctl_we && !ctl_stop))))
                rejected <= 1;
            if (stop_done)
                role <= 0;
            else if (role_wr_fire)
                role <= wdata;
        end
    end

    // ---- Shared framing state (used by framed output OR framed input) ---
    // Framed output reads start_flow directly during H0 (stable for the chunk),
    // while framed input checks header flow against role[4:2] at WAIT into 1-bit rx_flow_ok_q.
    reg [2:0] phase;
    reg [4:0] h0_len;
    reg       rx_flow_ok_q;
    reg [7:0] h1;
    reg [3:0] h2_hi;
    reg [15:0] crc;
    // Framed output: pending grant whose header waits for previous CRC.
    // Framed input: remembers whether C0 (low CRC byte) matched crc[7:0].
    reg pend;
    reg [11:0] exp_seq;
    reg rx_ovf;

    // ---- Input roles ----------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n || stop_done) stop_pending <= 0;
        else if (stop_req) stop_pending <= 1;
    end
    always @(posedge clk) begin
        if (!rst_n) was_busy <= 1'b0;
        else        was_busy <= busy;
    end
    wire done_valid = was_busy && !busy && valid;
    wire take_loop = is_in && emit;
    wire take_eth = is_in && eth && rx_push;
    wire take_end = is_in && !eth && done_valid;
    wire rx_strobe = take_loop || take_eth || take_end;
    wire [7:0] rx_byte = take_eth ? rx_data : result;

    // Framed input checks at C1: CRC first, then flow match, then 12-bit seq.
    // Modular (rx_seq - exp_seq)[11] needs only the 11-bit borrow plus MSB XOR.
    wire [11:0] rx_seq = {h2_hi, h1};
    wire rx_crc_ok  = pend && (rx_byte == crc[15:8]);
    wire rx_flow_ok = rx_flow_ok_q;
    wire rx_is_dup  = rx_seq[11] ^ exp_seq[11] ^ (rx_seq[10:0] < exp_seq[10:0]);
    wire rx_is_gap  = !rx_is_dup && (rx_seq != exp_seq);
    wire rx_accept  = rx_crc_ok && rx_flow_ok && !rx_is_dup && !rx_ovf;
    // Only an accepted ROLE write or active-bank CLEAR resets framed input;
    // inactive-bank staging and bank swap leave an in-flight chunk intact.
    // The was_busy guard lets a terminal C1 commit before partial-frame rollback.
    wire rx_reset   = role_wr_fire || act_clr_fire || retired;
    wire rx_c1_fire = framed_in && !rx_reset && rx_strobe && (phase == C1);

    assign push = framed_in ? (!rx_reset && rx_strobe && phase == PAY) : rx_strobe;
    assign push_data = rx_byte;
    assign mark = framed_in && !rx_reset && rx_strobe && (phase == H2);
    assign commit = rx_c1_fire && rx_accept;
    assign rollback = (rx_c1_fire && !rx_accept) || !framed_in || rx_reset;
    // A byte engine cannot backpressure the external sender. Keep sampling
    // through saturation: reject complete pushes at the store instead of
    // relaunching mid-symbol. Framed RX still sees the CRC and rolls back
    // the entire chunk on any rejected payload byte. ETH retains its own
    // ready handshake. A pending swap still retires the byte via done_valid.
    wire receive_enabled = is_in && (!eth || room2);
    assign more = receive_enabled && !swap_pending && !stopping;
    assign rx_ready = is_in && room2;

    // ---- First-failure latch: {valid, reason, pc} + TICKS[31:8] --------
    reg fail_valid;
    reg [1:0] fail_reason;
    reg [4:0] fail_pc;
    wire fail_timeout  = was_busy && !busy && timed_out;
    wire fail_mismatch = was_busy && !busy && mismatch;
    wire fail_overrun  = push && !push_ready;
    wire fail_crc      = rx_bad_pulse || (rx_c1_fire && !rx_crc_ok);
    wire fail_any      = fail_timeout || fail_mismatch || fail_overrun || fail_crc;
    wire [1:0] fail_code = fail_timeout  ? 2'd0 :
                           fail_mismatch ? 2'd1 :
                           fail_overrun  ? 2'd2 : 2'd3;
    assign fail_info = {fail_valid, fail_reason, fail_pc};
    always @(posedge clk) begin
        if (!rst_n) begin
            fail_valid  <= 0;
            fail_reason <= 0;
            fail_pc     <= 0;
            fail_tick_hi   <= 0;
        end else if ((fail_clr || !fail_valid) && fail_any) begin
            fail_valid  <= 1;
            fail_reason <= fail_code;
            fail_pc     <= exec_pc;
            fail_tick_hi   <= tick_hi;
        end else if (fail_clr) begin
            fail_valid  <= 0;
            fail_reason <= 0;
            fail_pc     <= 0;
            fail_tick_hi   <= 0;
        end
    end

    // ---- Output roles -----------------------------------------------------
    function [15:0] crc16;
        input [15:0] c;
        input [7:0] b;
        integer i;
        begin
            crc16 = c;
            for (i = 7; i >= 0; i = i - 1)
                crc16 = {crc16[14:0], 1'b0} ^ ((crc16[15] ^ b[i]) ? 16'h1021 : 16'h0);
        end
    endfunction
    // The engine takes one byte per run. It is free once idle, not already
    // launching on this clock, and not holding for a pending bank swap.
    wire engine_free = run && !busy && command != RUN && !swap_pending && !swap_req;
    wire start_rx = receive_enabled && engine_free && complete_rx && !stopping;
    // Dispatch reads o_ready as "free for a new chunk" and as "take this
    // byte". Framed outputs are free only in WAIT, and take bytes in PAY.
    wire raw_ready = byte_out && !framed && engine_free;
    wire framed_ready = byte_out && framed && engine_free &&
                        ((phase == WAIT && !pend) || phase == PAY);
    wire eth_ready = eth_out && (tx_pop || (engine_free && !o_valid));
    assign o_ready = raw_ready || framed_ready || eth_ready;
    assign tx_data = o_data;
    assign tx_valid = eth_out && o_valid;
    assign tx_eof = o_last;

    wire send_payload = (raw_ready || (framed_ready && phase == PAY)) && o_valid;
    wire send_header = byte_out && framed && engine_free &&
                       (phase == H0 || phase == H1 || phase == H2);
    wire send_crc = byte_out && framed && engine_free && (phase == C0 || phase == C1);
    // An Ethernet output starts its frame program when its first byte is ready.
    wire eth_start = eth_out && engine_free && o_valid;
    wire [7:0] header_byte = phase == H0 ? {start_flow, h0_len} :
                             phase == H1 ? h1 : {h2_hi, 4'b0};
    wire [7:0] out_byte = send_header ? header_byte : o_data;
    // Capture exactly once per grant, even when the previous CRC stalls
    // for many clocks. pend itself is shared with the framed input parser.
    reg capture_header;
    always @(posedge clk)
        capture_header <= rst_n && start_here && framed && byte_out;

    // Single shared CRC-16 step for both framed output and framed input.
    wire [15:0] crc_in = (framed_in && phase == WAIT) ? 16'hffff : crc;
    wire [7:0]  crc_byte = framed_in ? rx_byte : out_byte;
    wire [15:0] crc_next = crc16(crc_in, crc_byte);

    // ---- Saturating 4-bit counters (ripple carry, no separate enable mux) ---
    wire inc_drops = fail_overrun && !(&drops);
    wire inc_crc   = rx_c1_fire && !rx_crc_ok && !(&rx_crc_err);
    wire inc_flow  = rx_c1_fire && rx_crc_ok && !rx_flow_ok && !(&rx_flow_err);
    wire inc_dup   = rx_c1_fire && rx_crc_ok && rx_flow_ok && rx_is_dup && !(&rx_dup);
    wire inc_gap   = rx_c1_fire && rx_crc_ok && rx_flow_ok && !rx_is_dup && !rx_ovf &&
                     rx_is_gap && !(&rx_gap);
    wire [3:0] drops_nxt, crc_err_nxt, flow_err_nxt, dup_nxt, gap_nxt;
    wire [4:0] cd, cc, cf, cu, cg;
    assign cd[0] = inc_drops;
    assign cc[0] = inc_crc;
    assign cf[0] = inc_flow;
    assign cu[0] = inc_dup;
    assign cg[0] = inc_gap;
    genvar gi;
    generate for (gi = 0; gi < 4; gi = gi + 1) begin : g_cnt
        assign drops_nxt[gi]    = drops[gi]       ^ cd[gi]; assign cd[gi+1] = drops[gi]       & cd[gi];
        assign crc_err_nxt[gi]  = rx_crc_err[gi]  ^ cc[gi]; assign cc[gi+1] = rx_crc_err[gi]  & cc[gi];
        assign flow_err_nxt[gi] = rx_flow_err[gi] ^ cf[gi]; assign cf[gi+1] = rx_flow_err[gi] & cf[gi];
        assign dup_nxt[gi]      = rx_dup[gi]      ^ cu[gi]; assign cu[gi+1] = rx_dup[gi]      & cu[gi];
        assign gap_nxt[gi]      = rx_gap[gi]      ^ cg[gi]; assign cg[gi+1] = rx_gap[gi]      & cg[gi];
    end endgenerate
    always @(posedge clk) begin
        if (!rst_n) begin
            drops       <= 0;
            rx_crc_err  <= 0;
            rx_flow_err <= 0;
            rx_dup      <= 0;
            rx_gap      <= 0;
        end else begin
            drops       <= drops_nxt;
            rx_crc_err  <= crc_err_nxt;
            rx_flow_err <= flow_err_nxt;
            rx_dup      <= dup_nxt;
            rx_gap      <= gap_nxt;
        end
    end

    // ---- Resettable control and status state ----------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            command       <= IDLE;
            phase         <= WAIT;
            pend          <= 0;
            overrun       <= 0;
            saw_bad       <= 0;
            stage_sel     <= 0;
            stage_partial <= 0;
            stage_fault   <= 0;
            stage_pend    <= 0;
            swap_pending  <= 0;
            swap_done     <= 0;
        end else begin
            command <= IDLE;
            if (stage_pend && bank_ack)
                stage_pend <= 0;
            if (bank_swap) begin
                swap_pending <= 0;
                swap_done <= 1;
            end else if (ctl_swap && !stop_pending) begin
                if (stage_complete && !swap_pending) begin
                    swap_pending <= 1;
                    swap_done <= 0;
                end else begin
                    swap_done <= 0;
                end
            end
            if (act_clr_fire) begin
                stage_sel <= 0;
            end else if (stg_clr_fire) begin
                stage_sel <= 1;
                stage_partial <= 0;
                stage_fault <= 0;
                stage_pend <= 0;
            end else if (stg_prog_fire) begin
                if (bank_full) begin
                    stage_fault <= 1;
                    stage_partial <= 0;
                end else if (!stage_partial) begin
                    stage_partial <= 1;
                end else if (!stage_pend || bank_ack) begin
                    stage_pend <= 1;
                    stage_partial <= 0;
                end
            end
            if (act_clr_fire) begin
                command <= CLEAR;
            end else if (prog_we && !stage_sel && !busy && !swap_pending && !stop_pending) begin
                command <= APPEND;
            end else if (start_rx) begin
                command <= RUN;
            end else if (send_header) begin
                command <= RUN;
                phase <= phase + 1'b1;
            end else if (send_payload) begin
                command <= RUN;
                if (framed && o_last)
                    phase <= C0;
            end else if (send_crc) begin
                command <= RUN;
                phase <= phase == C1 ? WAIT : C1;
            end else if (eth_start)
                command <= RUN;
            // Reserve immediately. The new header arrives before H0 can fire.
            if (start_here && framed && byte_out) begin
                pend <= 1;
            end else if (framed && byte_out && pend && phase == WAIT) begin
                phase <= H0;
                pend <= 0;
            end
            // Framed input parser: back-to-back chunks, header + CRC stripped,
            // payload pushed speculatively and committed or rolled back at C1.
            if (framed_in) begin
                if (rx_reset) begin
                    phase <= WAIT;
                end else if (rx_strobe) begin
                    case (phase)
                        WAIT: phase <= H1;
                        H1:   phase <= H2;
                        H2:   phase <= PAY;
                        PAY:  if (h0_len == 5'd0) phase <= C0;
                        C0: begin
                            pend <= (rx_byte == crc[7:0]);
                            phase <= C1;
                        end
                        default: phase <= WAIT;
                    endcase
                end
            end else if (!framed) begin
                phase <= WAIT;
            end
            if (fail_overrun)
                overrun <= 1;
            if (rx_bad_pulse)
                saw_bad <= 1;
        end
    end

    // ---- Non-reset hidden datapath state (always written before read) ---
    // stage_low/stage_high are only consumed when stage_pend is high (after both bytes write).
    // exp_seq clears whenever !framed_in (guaranteed after reset since role == 0).
    // rx_ovf clears at H2 before PAY/C1; h0_len/rx_flow_ok_q/h1/h2_hi/crc/data write before read.
    always @(posedge clk) begin
        if (stg_prog_fire && !bank_full) begin
            if (!stage_partial)
                stage_low <= wdata;
            else if (!stage_pend || bank_ack)
                stage_high <= wdata;
        end
        if (act_clr_fire || (prog_we && !stage_sel && !busy && !swap_pending && !stop_pending)) begin
            data <= wdata;
        end else if (start_rx) begin
            // RX images never drive pins or read payload; skip clearing data.
        end else if (send_header || send_payload) begin
            data <= out_byte;
            if (send_header || framed)
                crc <= crc_next;
        end else if (send_crc) begin
            data <= phase == C0 ? crc[7:0] : crc[15:8];
        end
        if (capture_header) begin
            h0_len <= header_len_m1;
            h1 <= header_seq[7:0];
            h2_hi <= header_seq[11:8];
        end
        if (!start_here && framed && byte_out && pend && phase == WAIT)
            crc <= 16'hffff;
        if (framed_in) begin
            if (!rx_reset && rx_strobe) begin
                case (phase)
                    WAIT: begin
                        h0_len <= rx_byte[4:0];
                        rx_flow_ok_q <= (rx_byte[7:5] == role[4:2]);
                        crc <= crc_next;
                    end
                    H1: begin
                        h1 <= rx_byte;
                        crc <= crc_next;
                    end
                    H2: begin
                        h2_hi <= rx_byte[7:4];
                        crc <= crc_next;
                        rx_ovf <= 0;
                    end
                    PAY: begin
                        crc <= crc_next;
                        if (!push_ready)
                            rx_ovf <= 1;
                        if (h0_len != 5'd0)
                            h0_len <= h0_len - 5'd1;
                    end
                    C0: ;
                    C1: begin
                        if (rx_accept)
                            exp_seq <= rx_seq + 12'd1;
                    end
                    default: ;
                endcase
            end
            if (role_wr_fire && wdata[4:2] != role[4:2])
                exp_seq <= 12'd0;
        end else begin
            exp_seq <= 12'd0;
        end
    end
endmodule
