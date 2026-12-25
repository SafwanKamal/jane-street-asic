// Standalone verification of src/agg_steps.v executing live/steps.py::reply()
// without agg_transaction. Models the open-drain single-wire D0 challenge/reply
// channel directly (50 MHz clock, 2-flop D0 synchronizer, registered open-drain
// pull-low pad, and per-clock elapsed counter cleared by tick_clear).
//
// Scope note: this is an open-drain pulse-coded challenge/reply primitive
// (not a complete 1-Wire protocol stack: no reset, presence, ROM or CRC).
`default_nettype none
`timescale 1ns / 1ps

module agg_reply_tb;
    localparam integer CLK_HALF_NS      = 10;      // 50 MHz (20 ns period)
    localparam integer LAUNCH_WAIT_CYC  = 50;      // 1.0 us before slot 0
    localparam integer SLOT_CYC         = 500;     // 10.0 us per slot
    localparam integer ONE_LOW_CYC      = 50;      // 1.0 us low for '1' / read strobe
    localparam integer ZERO_LOW_CYC     = 350;     // 7.0 us low for '0'
    localparam integer READ_SAMPLE_CYC  = 100;     // 2.0 us master sample point
    localparam integer EXP_CLAMP_LAT    = 4;       // 2 sync + wait(0) + SEND->pad_low
    localparam integer EXP_CLAMP_WIDTH  = 353;     // delay(352) + drive(0)
    localparam integer EXP_RELEASE_CYC  = 357;     // EXP_CLAMP_LAT + EXP_CLAMP_WIDTH
    localparam integer EXP_EMIT_TICK    = 163;     // 2 sync + wait(0) + delay(160)
    localparam integer EXP_ODD_DONE_TK  = 165;     // emit + loop(0) -> EVEN fail
    localparam integer EXP_EVEN_DONE_TK = 358;     // release + loop(7) -> END
    localparam integer TIMEOUT_CYC      = 1048576; // elapsed[20] == 1 (~20.97 ms)
    localparam integer SHORT_CHECK_CYC  = 1100;    // past elapsed[9] (512) & elapsed[10] (1024)

    reg clk = 1'b0;
    always #(CLK_HALF_NS) clk = ~clk;

    reg        rst_n         = 1'b0;
    reg        enable        = 1'b0;
    reg        start         = 1'b0;
    reg        peer_d0       = 1'b1;
    reg        clear_mon     = 1'b0;
    reg        clear_rx      = 1'b0;
    reg        force_rx_full = 1'b0;
    reg        load_elapsed  = 1'b0;
    reg [20:0] preload_val   = 21'd0;
    reg        slot_arm      = 1'b0;
    reg        in_write_slot = 1'b0;
    reg        in_read_slot  = 1'b0;
    reg        in_launch_w   = 1'b0;
    integer    cur_slot      = -1;
    integer    full_timeout  = 0;

    // Primitive script from live/steps.py::reply():
    //   54 50 34 60 80 05 06 54 50 07 3a 10 87 00  (padded to 16B with 01 01)
    reg [7:0] mem [0:15];
    initial begin
        mem[0]  = 8'h54; // wait(D0, 1)
        mem[1]  = 8'h50; // wait(D0, 0)
        mem[2]  = 8'h34; // delay(160)   -- 3.20 us
        mem[3]  = 8'h60; // sample(D0)
        mem[4]  = 8'h80; // loop(0)      -- 8 write bits, auto-emit on bit 7
        mem[5]  = 8'h05; // EVEN         -- trap error 5 on odd parity
        mem[6]  = 8'h06; // INVERT       -- bitwise invert accumulator
        mem[7]  = 8'h54; // wait(D0, 1)
        mem[8]  = 8'h50; // wait(D0, 0)
        mem[9]  = 8'h07; // SEND         -- drive acc[7] on D0 (oe=01), shift left
        mem[10] = 8'h3a; // delay(352)   -- 7.04 us
        mem[11] = 8'h10; // drive(0)     -- release D0 (oe=00)
        mem[12] = 8'h87; // loop(7)      -- 8 read bits
        mem[13] = 8'h00; // END
        mem[14] = 8'h01; // FAIL padding (live/steps.py::program)
        mem[15] = 8'h01; // FAIL padding (live/steps.py::program)
    end

    wire [3:0] address;
    wire [7:0] byte_in = mem[address];
    wire       tick_clear, link_enable, link_start;
    wire       busy, done;
    wire [2:0] error;
    wire       drive, select_write, select_low;
    wire [1:0] data, oe;
    wire       emit;
    wire [7:0] result;

    // Registered open-drain pad, wired-AND single-wire bus, 2-flop D0 sync,
    // and per-clock elapsed counter cleared on tick_clear.
    reg        pad_low  = 1'b0;
    reg        d0_meta  = 1'b1;
    reg        d0_sync  = 1'b1;
    reg [20:0] elapsed  = 21'd0;
    reg [4:0]  received = 5'd0;

    wire       d0_line  = peer_d0 && !pad_low;
    wire [2:0] pins     = {1'b0, 1'b1, d0_sync};

    agg_steps dut (
        .clk(clk),
        .rst_n(rst_n),
        .enable(enable),
        .start(start),
        .byte_in(byte_in),
        .half_period(8'd10),
        .open_drain(1'b1),
        .pins(pins),
        .elapsed(elapsed),
        .received(received),
        .tx_span(6'd0),
        .rx_span(6'd0),
        .link_index(4'd0),
        .link_done(1'b0),
        .link_error(3'd0),
        .address(address),
        .tick_clear(tick_clear),
        .link_enable(link_enable),
        .link_start(link_start),
        .busy(busy),
        .done(done),
        .error(error),
        .drive(drive),
        .select_write(select_write),
        .select_low(select_low),
        .data(data),
        .oe(oe),
        .emit(emit),
        .result(result)
    );

    // Per-run and per-slot cycle-accurate monitors (all sampled on posedge clk).
    reg [7:0]  emit_byte    = 8'd0;
    reg [2:0]  done_error   = 3'd0;
    reg [20:0] done_elapsed = 21'd0;
    integer    emit_count   = 0;
    integer    done_count   = 0;
    integer    emit_slot    = -1;
    integer    emit_tick    = -1;
    integer    done_slot    = -1;
    integer    done_tick    = -1;
    integer    slot_tick    = 0;
    integer    total_cycles = 0;

    integer    slot_low_cnt   = 0;
    integer    slot_first_low = -1;
    integer    slot_last_low  = -1;
    integer    slot_rises     = 0;
    integer    slot_falls     = 0;
    integer    slot_drive_cnt = 0;
    reg        slot_prev_pad  = 1'b0;
    reg        slot_sample    = 1'b1;

    integer    t_now;

    always @(posedge clk) begin
        total_cycles <= total_cycles + 1;
        d0_meta <= d0_line;
        d0_sync <= d0_meta;

        // Every-clock protocol and X-propagation invariants while out of reset.
        if (rst_n) begin
            if (busy === 1'bx || done === 1'bx || emit === 1'bx ||
                drive === 1'bx || pad_low === 1'bx || tick_clear === 1'bx) begin
                $display("FAIL unknown_x_ctl cycle=%0d slot=%0d", total_cycles, cur_slot);
                $finish;
            end
            if (busy && (^address === 1'bx || ^error === 1'bx ||
                         (drive && (^oe === 1'bx || ^data === 1'bx)) ||
                         (emit && (^result === 1'bx)))) begin
                $display("FAIL unknown_x_busy cycle=%0d slot=%0d addr=%b err=%b",
                         total_cycles, cur_slot, address, error);
                $finish;
            end
            if (link_enable !== 1'b0 || link_start !== 1'b0) begin
                $display("FAIL link_active cycle=%0d link_enable=%b link_start=%b",
                         total_cycles, link_enable, link_start);
                $finish;
            end
            if (select_write !== 1'b0) begin
                $display("FAIL select_write cycle=%0d", total_cycles);
                $finish;
            end
            if (drive && oe[1]) begin
                $display("FAIL clk_driven cycle=%0d oe=%b data=%b", total_cycles, oe, data);
                $finish;
            end
            if (!busy && pad_low) begin
                $display("FAIL pad_stuck_low_when_idle cycle=%0d", total_cycles);
                $finish;
            end
            if (in_launch_w && (!busy || pad_low || done || emit)) begin
                $display("FAIL launch_wait_state cycle=%0d busy=%b pad=%b done=%b emit=%b",
                         total_cycles, busy, pad_low, done, emit);
                $finish;
            end
            if (in_write_slot && pad_low) begin
                $display("FAIL pad_pulled_during_write cycle=%0d slot=%0d tick=%0d",
                         total_cycles, cur_slot, slot_arm ? 0 : slot_tick);
                $finish;
            end
        end

        // Hardware peripheral models: elapsed timer, registered OD pad, RX counter.
        if (!rst_n) begin
            elapsed  <= 21'd0;
            pad_low  <= 1'b0;
            received <= 5'd0;
        end else begin
            if (tick_clear)
                elapsed <= 21'd0;
            else if (load_elapsed)
                elapsed <= preload_val;
            else
                elapsed <= elapsed + 21'd1;

            if (!enable || done)
                pad_low <= 1'b0;
            else if (drive)
                pad_low <= oe[0] && !data[0];

            if (clear_rx)
                received <= 5'd0;
            else if (force_rx_full)
                received <= 5'd16;
            else if (enable && emit)
                received <= received + 5'd1;
        end

        // Slot-relative tick and per-read-slot waveform measurement.
        t_now = slot_arm ? 0 : slot_tick;
        slot_tick <= t_now + 1;

        if (slot_arm) begin
            slot_low_cnt   <= pad_low ? 1 : 0;
            slot_first_low <= pad_low ? 0 : -1;
            slot_last_low  <= pad_low ? 0 : -1;
            slot_rises     <= pad_low ? 1 : 0;
            slot_falls     <= 0;
            slot_drive_cnt <= drive ? 1 : 0;
            slot_prev_pad  <= pad_low;
            slot_sample    <= 1'b1;
        end else if (in_read_slot) begin
            if (drive) slot_drive_cnt <= slot_drive_cnt + 1;
            if (pad_low && !slot_prev_pad) slot_rises <= slot_rises + 1;
            if (!pad_low && slot_prev_pad) slot_falls <= slot_falls + 1;
            slot_prev_pad <= pad_low;
            if (pad_low) begin
                if (slot_first_low < 0) slot_first_low <= t_now;
                slot_last_low <= t_now;
                slot_low_cnt  <= slot_low_cnt + 1;
            end
            if (t_now == READ_SAMPLE_CYC)
                slot_sample <= d0_line;
        end

        // Transaction event capture.
        if (!rst_n || clear_mon) begin
            emit_count   <= 0;
            done_count   <= 0;
            emit_byte    <= 8'd0;
            done_error   <= 3'd0;
            done_elapsed <= 21'd0;
            emit_slot    <= -1;
            emit_tick    <= -1;
            done_slot    <= -1;
            done_tick    <= -1;
        end else if (enable) begin
            if (emit) begin
                emit_count <= emit_count + 1;
                emit_byte  <= result;
                emit_slot  <= cur_slot;
                emit_tick  <= t_now;
            end
            if (done) begin
                done_count   <= done_count + 1;
                done_error   <= error;
                done_elapsed <= elapsed;
                done_slot    <= cur_slot;
                done_tick    <= t_now;
            end
        end
    end

    // Aggregate statistics across the 256-byte sweep.
    integer even_bytes       = 0;
    integer odd_bytes        = 0;
    integer clamped_pulses   = 0;
    integer unclamped_reads  = 0;
    integer silent_odd_reads = 0;
    integer min_clamp_lat    = 999999;
    integer max_clamp_lat    = -1;
    integer min_pulse_w      = 999999;
    integer max_pulse_w      = -1;
    integer min_rel_tick     = 999999;
    integer max_rel_tick     = -1;
    integer neg_passed       = 0;

    function [7:0] reverse8(input [7:0] x);
        reverse8 = {x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7]};
    endfunction

    task fail_msg(input [8*48-1:0] msg);
        begin
            $display("FAIL %0s cycle=%0d slot=%0d busy=%b done=%b err=%0d pad_low=%b",
                     msg, total_cycles, cur_slot, busy, done, error, pad_low);
            $finish;
        end
    endtask

    task hard_reset;
        begin
            @(negedge clk);
            rst_n         = 1'b0;
            enable        = 1'b0;
            start         = 1'b0;
            peer_d0       = 1'b1;
            clear_mon     = 1'b0;
            clear_rx      = 1'b0;
            force_rx_full = 1'b0;
            load_elapsed  = 1'b0;
            preload_val   = 21'd0;
            slot_arm      = 1'b0;
            in_write_slot = 1'b0;
            in_read_slot  = 1'b0;
            in_launch_w   = 1'b0;
            cur_slot      = -1;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst_n  = 1'b1;
            enable = 1'b1;
            repeat (4) @(posedge clk);
        end
    endtask

    // Launch reply() and wait ~1 us before slot 0 (or wait_cycles == 0).
    // Leaves right after a posedge clk.
    task launch_reply(
        input         init_d0,
        input         rx_full,
        input integer wait_cycles
    );
        begin
            @(negedge clk);
            enable        = 1'b1;
            start         = 1'b0;
            peer_d0       = init_d0;
            clear_mon     = 1'b1;
            clear_rx      = !rx_full;
            force_rx_full = rx_full;
            load_elapsed  = 1'b0;
            slot_arm      = 1'b0;
            in_write_slot = 1'b0;
            in_read_slot  = 1'b0;
            in_launch_w   = 1'b0;
            cur_slot      = -1;
            @(posedge clk);
            @(negedge clk);
            clear_mon     = 1'b0;
            clear_rx      = 1'b0;
            force_rx_full = 1'b0;
            // Let 2-flop sync settle on init_d0 before asserting start.
            repeat (3) @(posedge clk);
            @(negedge clk);
            if (busy || done || pad_low) fail_msg("not_idle_before_launch");
            start = 1'b1;
            @(posedge clk);
            @(negedge clk);
            start = 1'b0;
            if (wait_cycles > 0) begin
                in_launch_w = 1'b1;
                repeat (wait_cycles) @(posedge clk);
                #1;
                in_launch_w = 1'b0;
            end
        end
    endtask

    // Drive one 10 us write slot with exact 500-cycle cadence.
    // Leaves right after E_499 (posedge clk).
    task drive_write_slot(
        input integer slot_idx,
        input integer low_cyc,
        input integer start_at_tick
    );
        integer t;
        begin
            @(negedge clk);
            cur_slot      = slot_idx;
            in_write_slot = 1'b1;
            in_read_slot  = 1'b0;
            slot_arm      = 1'b1;
            peer_d0       = 1'b0;
            start         = (start_at_tick == 0) ? 1'b1 : 1'b0;
            @(posedge clk); // t = 0
            @(negedge clk);
            slot_arm      = 1'b0;
            start         = 1'b0;

            if (start_at_tick > 0) begin
                for (t = 1; t < SLOT_CYC; t = t + 1) begin
                    if (t > 1) @(negedge clk);
                    peer_d0 = (t < low_cyc) ? 1'b0 : 1'b1;
                    start   = (t == start_at_tick) ? 1'b1 : 1'b0;
                    @(posedge clk);
                end
            end else begin
                if (low_cyc > 1) repeat (low_cyc - 1) @(posedge clk);
                @(negedge clk);
                peer_d0 = 1'b1;
                repeat (SLOT_CYC - low_cyc) @(posedge clk);
            end
        end
    endtask

    // Drive one 10 us read slot (master low 1 us, sample at 2 us) with exact
    // 500-cycle cadence, and check clamp latency, width, contiguity, drive
    // count, and clean release. Leaves right after E_499 (posedge clk) + #1.
    task check_read_slot(
        input  integer slot_idx,
        input          expect_active,
        input          expect_clamp,
        input          record_stats,
        output reg     sampled_bit
    );
        begin
            @(negedge clk);
            cur_slot      = slot_idx;
            in_write_slot = 1'b0;
            in_read_slot  = 1'b1;
            slot_arm      = 1'b1;
            peer_d0       = 1'b0;
            start         = 1'b0;
            @(posedge clk); // t = 0
            @(negedge clk);
            slot_arm      = 1'b0;
            repeat (ONE_LOW_CYC - 1) @(posedge clk); // t = 1..49
            @(negedge clk);
            peer_d0       = 1'b1;
            repeat (SLOT_CYC - ONE_LOW_CYC) @(posedge clk); // t = 50..499
            #1;
            sampled_bit   = slot_sample;

            if (expect_clamp) begin
                if (slot_first_low != EXP_CLAMP_LAT) begin
                    $display("FAIL clamp_latency slot=%0d got=%0d want=%0d",
                             slot_idx, slot_first_low, EXP_CLAMP_LAT);
                    $finish;
                end
                if (slot_low_cnt != EXP_CLAMP_WIDTH) begin
                    $display("FAIL clamp_width slot=%0d got=%0d want=%0d",
                             slot_idx, slot_low_cnt, EXP_CLAMP_WIDTH);
                    $finish;
                end
                if (slot_last_low != EXP_RELEASE_CYC - 1 ||
                    slot_rises != 1 || slot_falls != 1) begin
                    $display("FAIL clamp_shape slot=%0d first=%0d last=%0d rises=%0d falls=%0d",
                             slot_idx, slot_first_low, slot_last_low, slot_rises, slot_falls);
                    $finish;
                end
                if (slot_drive_cnt != 2) begin
                    $display("FAIL clamp_drive_count slot=%0d got=%0d want=2",
                             slot_idx, slot_drive_cnt);
                    $finish;
                end
                if (sampled_bit !== 1'b0) begin
                    $display("FAIL clamp_sample slot=%0d got=%b want=0", slot_idx, sampled_bit);
                    $finish;
                end
                if (record_stats) begin
                    clamped_pulses = clamped_pulses + 1;
                    if (slot_first_low < min_clamp_lat) min_clamp_lat = slot_first_low;
                    if (slot_first_low > max_clamp_lat) max_clamp_lat = slot_first_low;
                    if (slot_low_cnt   < min_pulse_w)   min_pulse_w   = slot_low_cnt;
                    if (slot_low_cnt   > max_pulse_w)   max_pulse_w   = slot_low_cnt;
                    if (slot_last_low + 1 < min_rel_tick) min_rel_tick = slot_last_low + 1;
                    if (slot_last_low + 1 > max_rel_tick) max_rel_tick = slot_last_low + 1;
                end
            end else begin
                if (slot_low_cnt != 0 || slot_rises != 0 || slot_falls != 0) begin
                    $display("FAIL unexpected_clamp slot=%0d low_cnt=%0d first=%0d",
                             slot_idx, slot_low_cnt, slot_first_low);
                    $finish;
                end
                if (slot_drive_cnt != (expect_active ? 2 : 0)) begin
                    $display("FAIL release_drive_count slot=%0d got=%0d want=%0d",
                             slot_idx, slot_drive_cnt, expect_active ? 2 : 0);
                    $finish;
                end
                if (sampled_bit !== 1'b1) begin
                    $display("FAIL release_sample slot=%0d got=%b want=1", slot_idx, sampled_bit);
                    $finish;
                end
                if (record_stats) begin
                    if (expect_active)
                        unclamped_reads = unclamped_reads + 1;
                    else
                        silent_odd_reads = silent_odd_reads + 1;
                end
            end
        end
    endtask

    // Full 16-slot challenge/reply transaction for one peer byte.
    task run_challenge_byte(
        input [7:0]   val,
        input         record_stats,
        input integer spurious_start_slot,
        input integer spurious_start_tick
    );
        integer   s;
        reg [7:0] rev_val;
        reg [7:0] resp;
        reg       odd_par;
        reg       sbit;
        begin
            rev_val = reverse8(val);
            odd_par = ^val;
            resp    = 8'd0;

            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);

            // 8 write slots, LSB first.
            for (s = 0; s < 8; s = s + 1) begin
                drive_write_slot(
                    s,
                    val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC,
                    (s == spurious_start_slot) ? spurious_start_tick : -1
                );
                #1;
                if (s < 7) begin
                    if (emit_count != 0 || done_count != 0 || !busy) begin
                        $display("FAIL early_event val=0x%02x slot=%0d emit=%0d done=%0d busy=%b",
                                 val, s, emit_count, done_count, busy);
                        $finish;
                    end
                end
            end

            // Check write-phase completion (auto-emit & parity check).
            if (emit_count != 1 || emit_byte !== rev_val ||
                emit_slot != 7 || emit_tick != EXP_EMIT_TICK) begin
                $display("FAIL emit val=0x%02x cnt=%0d byte=0x%02x want=0x%02x slot=%0d tick=%0d",
                         val, emit_count, emit_byte, rev_val, emit_slot, emit_tick);
                $finish;
            end
            if (odd_par) begin
                if (done_count != 1 || done_error !== 3'd5 ||
                    done_slot != 7 || done_tick != EXP_ODD_DONE_TK || busy) begin
                    $display("FAIL odd_trap val=0x%02x done=%0d err=%0d slot=%0d tick=%0d busy=%b",
                             val, done_count, done_error, done_slot, done_tick, busy);
                    $finish;
                end
            end else begin
                if (done_count != 0 || !busy) begin
                    $display("FAIL even_early_done val=0x%02x done=%0d err=%0d busy=%b",
                             val, done_count, done_error, busy);
                    $finish;
                end
            end

            // 8 read slots, LSB first.
            for (s = 0; s < 8; s = s + 1) begin
                check_read_slot(8 + s, !odd_par, !odd_par && val[s], record_stats, sbit);
                resp[s] = sbit;
                if (!odd_par && s < 7 && (done_count != 0 || !busy)) begin
                    $display("FAIL read_early_done val=0x%02x rslot=%0d done=%0d err=%0d",
                             val, s, done_count, done_error);
                    $finish;
                end
            end
            in_read_slot = 1'b0;

            // End-of-transaction verification.
            if (emit_count != 1 || emit_byte !== rev_val || received !== 5'd1) begin
                $display("FAIL final_emit val=0x%02x cnt=%0d byte=0x%02x rx=%0d",
                         val, emit_count, emit_byte, received);
                $finish;
            end
            if (odd_par) begin
                if (resp !== 8'hff || done_count != 1 || done_error !== 3'd5 || busy || pad_low) begin
                    $display("FAIL odd_final val=0x%02x resp=0x%02x done=%0d err=%0d busy=%b pad=%b",
                             val, resp, done_count, done_error, busy, pad_low);
                    $finish;
                end
                if (record_stats) odd_bytes = odd_bytes + 1;
            end else begin
                if (resp !== ~val || done_count != 1 || done_error !== 3'd0 ||
                    done_slot != 15 || done_tick != EXP_EVEN_DONE_TK || busy || pad_low) begin
                    $display("FAIL even_final val=0x%02x resp=0x%02x want=0x%02x done=%0d err=%0d slot=%0d tick=%0d busy=%b pad=%b",
                             val, resp, ~val, done_count, done_error, done_slot, done_tick, busy, pad_low);
                    $finish;
                end
                if (record_stats) even_bytes = even_bytes + 1;
            end
        end
    endtask

    // ---- Negative tests ----------------------------------------------------

    // Helper for long wait() timeout verification. Counts SHORT_CHECK_CYC clocks
    // naturally (past elapsed[9] and elapsed[10]) to prove no short-timeout false
    // trigger, then either counts all 2^20 clocks (+full_timeout=1) or advances
    // the external elapsed input to 21'h0ffff0 and steps naturally across the
    // 21'h0fffff -> 21'h100000 boundary.
    task wait_for_long_timeout(input [8*32-1:0] tag);
        integer cyc;
        begin
            repeat (SHORT_CHECK_CYC) @(posedge clk);
            #1;
            if (done_count != 0 || !busy || tick_clear || elapsed < SHORT_CHECK_CYC) begin
                $display("FAIL %0s_short_check done=%0d busy=%b clr=%b elapsed=%0d",
                         tag, done_count, busy, tick_clear, elapsed);
                $finish;
            end

            if (full_timeout != 0) begin
                cyc = SHORT_CHECK_CYC;
                while (done_count == 0 && cyc < TIMEOUT_CYC + 64) begin
                    @(posedge clk);
                    cyc = cyc + 1;
                end
            end else begin
                @(negedge clk);
                preload_val  = 21'h0ffff0;
                load_elapsed = 1'b1;
                @(posedge clk);
                @(negedge clk);
                load_elapsed = 1'b0;
                // Count 15 clocks: elapsed reaches 21'h0fffff; done must stay 0.
                repeat (15) @(posedge clk);
                #1;
                if (done_count != 0 || !busy || elapsed !== 21'h0fffff) begin
                    $display("FAIL %0s_before_boundary done=%0d busy=%b elapsed=0x%06x",
                             tag, done_count, busy, elapsed);
                    $finish;
                end
                // Next 2 posedges: elapsed -> 21'h100000 (done=1), then IDLE & capture.
                repeat (2) @(posedge clk);
            end
        end
    endtask

    // Neg 1: Drop enable mid-clamp -> immediate open-drain release, no done, clean recovery.
    task neg_disable_mid_clamp;
        integer   s;
        reg [7:0] val;
        begin
            val = 8'h53; // even parity, bit 0 == 1 -> read slot 0 clamps
            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);
            for (s = 0; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);

            @(negedge clk);
            cur_slot      = 8;
            in_write_slot = 1'b0;
            in_read_slot  = 1'b1;
            slot_arm      = 1'b1;
            peer_d0       = 1'b0;
            @(posedge clk);
            @(negedge clk);
            slot_arm      = 1'b0;
            repeat (ONE_LOW_CYC - 1) @(posedge clk);
            @(negedge clk);
            peer_d0       = 1'b1;
            repeat (50) @(posedge clk); // t == 100, inside active clamp (drive == 0, pad_low == 1)
            @(negedge clk);
            if (!pad_low || !busy || drive || d0_line)
                fail_msg("neg1_expected_active_clamp");

            enable = 1'b0;
            @(posedge clk);
            @(negedge clk);
            if (pad_low || busy || done || !d0_line || done_count != 0)
                fail_msg("neg1_disable_did_not_release");

            in_read_slot = 1'b0;
            enable       = 1'b1;
            @(posedge clk);
            run_challenge_byte(8'ha5, 1'b0, -1, -1);
            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 2: Assert rst_n=0 mid-clamp -> immediate open-drain release, elapsed zeroed, recovery.
    task neg_reset_mid_clamp;
        integer   s;
        reg [7:0] val;
        reg       sbit;
        begin
            val = 8'hc6; // even parity, bit 0 == 0, bit 1 == 1 -> read slot 1 clamps
            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);
            for (s = 0; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);

            check_read_slot(8, 1'b1, 1'b0, 1'b0, sbit);

            @(negedge clk);
            cur_slot      = 9;
            in_write_slot = 1'b0;
            in_read_slot  = 1'b1;
            slot_arm      = 1'b1;
            peer_d0       = 1'b0;
            @(posedge clk);
            @(negedge clk);
            slot_arm      = 1'b0;
            repeat (ONE_LOW_CYC - 1) @(posedge clk);
            @(negedge clk);
            peer_d0       = 1'b1;
            repeat (70) @(posedge clk); // t == 120, inside active clamp
            @(negedge clk);
            if (!pad_low || !busy || drive || d0_line)
                fail_msg("neg2_expected_active_clamp");

            rst_n = 1'b0;
            @(posedge clk);
            @(negedge clk);
            if (pad_low || busy || done || elapsed !== 21'd0 || !d0_line)
                fail_msg("neg2_reset_did_not_release");

            in_read_slot = 1'b0;
            rst_n        = 1'b1;
            repeat (3) @(posedge clk);
            run_challenge_byte(8'h3c, 1'b0, -1, -1);
            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 3: Bus stuck low at launch -> wait(D0, 1) times out at elapsed == 2^20 with error 5.
    task neg_stuck_low_timeout;
        begin
            launch_reply(1'b0, 1'b0, 0);
            cur_slot      = 0;
            in_write_slot = 1'b1; // pad_low must stay 0 throughout
            wait_for_long_timeout("neg3_stuck_low");
            @(negedge clk);
            in_write_slot = 1'b0;
            if (done_count != 1 || done_error !== 3'd5 || emit_count != 0 ||
                busy || pad_low || done_elapsed !== 21'h100000) begin
                $display("FAIL neg3_stuck_low done=%0d err=%0d emit=%0d busy=%b elapsed=0x%06x",
                         done_count, done_error, emit_count, busy, done_elapsed);
                $finish;
            end
            peer_d0 = 1'b1;
            repeat (3) @(posedge clk);
            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 4: Valid even-parity write followed by missing read slot -> wait(D0, 0) times out (err 5).
    task neg_missing_read_slot_timeout;
        integer   s;
        reg [7:0] val;
        begin
            val = 8'h53; // even parity, b7 == 0
            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);
            for (s = 0; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);
            #1;
            if (emit_count != 1 || emit_byte !== reverse8(val) || done_count != 0 || !busy)
                fail_msg("neg4_pre_stall_state");

            @(negedge clk);
            cur_slot      = 8;
            in_write_slot = 1'b1; // pad_low must never assert while stalled
            peer_d0       = 1'b1;
            wait_for_long_timeout("neg4_stall");
            @(negedge clk);
            in_write_slot = 1'b0;
            if (done_count != 1 || done_error !== 3'd5 || emit_count != 1 ||
                busy || pad_low || done_elapsed !== 21'h100000) begin
                $display("FAIL neg4_stall_timeout done=%0d err=%0d emit=%0d busy=%b elapsed=0x%06x",
                         done_count, done_error, emit_count, busy, done_elapsed);
                $finish;
            end
            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 5: Pulse-width distortion and exact sample threshold (161 vs 162 clocks).
    task neg_write_pulse_distortion;
        integer   s;
        reg [7:0] val, resp;
        reg       sbit;
        begin
            // 5a: Stretch bit 0 of even byte 0x53 from 1 us (50) to 4 us (200) -> 0x52 (odd) -> trap err 5.
            val  = 8'h53;
            resp = 8'd0;
            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);
            drive_write_slot(0, 200, -1);
            for (s = 1; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);
            #1;
            if (emit_count != 1 || emit_byte !== reverse8(8'h52) ||
                done_count != 1 || done_error !== 3'd5 || busy)
                fail_msg("neg5a_stretched_bit_trap");
            for (s = 0; s < 8; s = s + 1) begin
                check_read_slot(8 + s, 1'b0, 1'b0, 1'b0, sbit);
                resp[s] = sbit;
            end
            in_read_slot = 1'b0;
            if (resp !== 8'hff) fail_msg("neg5a_silent_read");

            // 5b: Exact sample boundary on odd byte 0x52 (b0=0):
            //   162 cycles (3.24 us) -> sampled as '0' -> 0x52 (odd) -> trap err 5.
            //   161 cycles (3.22 us) -> sampled as '1' -> 0x53 (even) -> replies ~0x53 (0xac).
            val = 8'h52;
            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);
            drive_write_slot(0, 162, -1);
            for (s = 1; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);
            #1;
            if (emit_count != 1 || emit_byte !== reverse8(8'h52) ||
                done_count != 1 || done_error !== 3'd5 || busy)
                fail_msg("neg5b_boundary_162_zero");

            launch_reply(1'b1, 1'b0, LAUNCH_WAIT_CYC);
            drive_write_slot(0, 161, -1);
            for (s = 1; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);
            resp = 8'd0;
            for (s = 0; s < 8; s = s + 1) begin
                check_read_slot(8 + s, 1'b1, ((8'h53 >> s) & 8'h01) != 8'd0, 1'b0, sbit);
                resp[s] = sbit;
            end
            in_read_slot = 1'b0;
            if (emit_count != 1 || emit_byte !== reverse8(8'h53) ||
                resp !== 8'hac || done_count != 1 || done_error !== 3'd0 || busy)
                fail_msg("neg5b_boundary_161_one");

            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 6: RX buffer already full (received == 16) -> auto-emit on slot 7 traps bounds error 6.
    task neg_full_rx_bounds_trap;
        integer   s;
        reg [7:0] val, resp;
        reg       sbit;
        begin
            val  = 8'h53; // even parity
            resp = 8'd0;
            launch_reply(1'b1, 1'b1, LAUNCH_WAIT_CYC);
            for (s = 0; s < 8; s = s + 1)
                drive_write_slot(s, val[s] ? ONE_LOW_CYC : ZERO_LOW_CYC, -1);
            #1;
            if (done_count != 1 || done_error !== 3'd6 || emit_count != 0 ||
                busy || pad_low || done_slot != 7 || done_tick != EXP_EMIT_TICK) begin
                $display("FAIL neg6_full_rx done=%0d err=%0d emit=%0d busy=%b slot=%0d tick=%0d",
                         done_count, done_error, emit_count, busy, done_slot, done_tick);
                $finish;
            end
            for (s = 0; s < 8; s = s + 1) begin
                check_read_slot(8 + s, 1'b0, 1'b0, 1'b0, sbit);
                resp[s] = sbit;
            end
            in_read_slot = 1'b0;
            if (resp !== 8'hff) fail_msg("neg6_silent_read");
            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 7: Spurious start pulse while busy is ignored and does not corrupt execution.
    task neg_spurious_start_while_busy;
        begin
            run_challenge_byte(8'h69, 1'b0, 3, 200);
            neg_passed = neg_passed + 1;
        end
    endtask

    // Neg 8: Start asserted while enable == 0 is ignored and leaves DUT idle and pad released.
    task neg_start_while_disabled;
        begin
            @(negedge clk);
            enable        = 1'b0;
            start         = 1'b1;
            peer_d0       = 1'b1;
            clear_mon     = 1'b1;
            in_write_slot = 1'b0;
            in_read_slot  = 1'b0;
            @(posedge clk);
            @(negedge clk);
            clear_mon = 1'b0;
            repeat (4) @(posedge clk);
            @(negedge clk);
            start = 1'b0;
            if (busy || done || pad_low || emit_count != 0 || done_count != 0)
                fail_msg("neg8_started_while_disabled");
            enable = 1'b1;
            @(posedge clk);
            neg_passed = neg_passed + 1;
        end
    endtask

    integer b;
    initial begin
        if ($value$plusargs("full_timeout=%d", full_timeout)) ;
        hard_reset;

        // Exhaustive sweep of all 256 possible peer challenge bytes (0x00..0xFF).
        for (b = 0; b < 256; b = b + 1)
            run_challenge_byte(b[7:0], 1'b1, -1, -1);

        if (even_bytes != 128 || odd_bytes != 128 ||
            clamped_pulses != 512 || unclamped_reads != 512 || silent_odd_reads != 1024) begin
            $display("FAIL counts even=%0d odd=%0d clamped=%0d unclamped=%0d silent_odd=%0d",
                     even_bytes, odd_bytes, clamped_pulses, unclamped_reads, silent_odd_reads);
            $finish;
        end

        // Negative tests (all running the exact unmodified reply() program).
        neg_disable_mid_clamp;
        neg_reset_mid_clamp;
        neg_stuck_low_timeout;
        neg_missing_read_slot_timeout;
        neg_write_pulse_distortion;
        neg_full_rx_bounds_trap;
        neg_spurious_start_while_busy;
        neg_start_while_disabled;

        $display("PASS bytes=256 even=%0d odd=%0d clamped=%0d unclamped=%0d silent_odd=%0d clamp_lat=%0d..%0d width=%0d..%0d release=%0d..%0d neg=%0d full_timeout=%0d cycles=%0d",
                 even_bytes, odd_bytes, clamped_pulses, unclamped_reads, silent_odd_reads,
                 min_clamp_lat, max_clamp_lat, min_pulse_w, max_pulse_w,
                 min_rel_tick, max_rel_tick, neg_passed, full_timeout != 0, total_cycles);
        $finish;
    end
endmodule
`default_nettype wire
