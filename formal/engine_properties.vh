`ifdef FABRIC_ETH
// Decode the written portion of the physical store independently of the
// APPEND path, accounting for BSHIFT2 TX (0x7800..0x7BFF) and RX (0x7C00..0x7FFF).
wire [31:0] f_inputs, f_drives, f_samples, f_waits, f_aux, f_forbidden;
wire [32:0] f_listening, f_qualified;
assign f_listening[0] = 0;
assign f_qualified[0] = 0;
genvar i;
generate for (i = 0; i < 32; i = i + 1) begin: check_word
    wire [15:0] word = memory[i];
    wire is_b2_tx = word[15:10] == 6'b011110;
    wire is_b2_rx = word[15:10] == 6'b011111;
    wire is_input = (word & 16'ha000) == 16'h2000 && !is_b2_tx;
    assign f_inputs[i] = i < length && is_input;
    assign f_drives[i] = i < length && !is_input;
    assign f_samples[i] = f_inputs[i] && (word[12:11] == 1 || is_b2_rx);
    assign f_waits[i] = f_inputs[i] && word[12:11] == 0;
    assign f_aux[i] = f_drives[i] && word[12];
    assign f_listening[i+1] = f_listening[i] || f_inputs[i];
    assign f_qualified[i+1] = f_qualified[i] || f_waits[i];
    assign f_forbidden[i] = (f_inputs[i] && word[10]) ||
                            (f_samples[i] && !f_qualified[i]) ||
                            (f_drives[i] && f_listening[i]);
end endgenerate

always @* if (rst_n) begin
    assert(has_drive == |f_drives);
    assert(has_input == |f_inputs);
    assert(has_sample == |f_samples);
    assert(has_wait == |f_waits);
    assert(has_aux == |f_aux);
    assert(bad_exchange == |f_forbidden);
    if (busy) begin
        if (pc < length)
            assert(instruction == memory[pc[4:0]]);
        if (rx_image)
            assert(oe == 0);
        if (tx_image)
            assert(!sampled);
        if (!uses_aux)
            assert(oe[2:1] == 0);
        if (exchange_image && f_listening[pc]) begin
            assert(oe == 0);
            if (pc < length)
                assert(receive);
        end
    end
end
`else
`include "formal/image_properties.vh"
`endif

// One unit per clock. Scale only the maximum cost of unissued words.
// Successful WAIT still advances immediately. The manual interpreter uses
// its own watchdog and cannot enter an automatic route.
wire [5:0] words_left = length - pc;
wire [18:0] budget = slow ? {words_left,13'b0} : {3'b0,words_left,10'b0};
wire [18:0] legacy_rank = budget + {6'b0,remaining} + 19'd1 - {6'b0,waited};
wire [18:0] rank = reactive ? 19'd65536 - {3'b0,elapsed} : legacy_rank;
always @* if (rst_n) begin
    assert(length <= 32);
    if (length != 0)
        assert(first_source == memory[0][15:14]);
    assert(!slow || (!reactive && !tx_image && !exchange_image));
`ifdef FABRIC_STREAM_RX
    assert(!streaming || (!slow && !reactive));
    assert(!is_loop || streaming);
`endif
    assert(slow || remaining <= 1023);
    assert(!partial || length < 32);
    assert(oe == 0 || oe == 1 || oe == 7);
    assert(!valid || !(timed_out || mismatch || fault));
    assert(!timed_out || !mismatch);
    if (busy) begin
        assert(complete && pc <= length);
        assert(!valid && !timed_out && !mismatch);
        assert(remaining == 0 || pc != 0);
        if (reactive) begin
            assert(!rx_image && !tx_image && !exchange_image && !uses_aux);
            assert(oe[2:1] == 0 && pins[2:1] == 0 && remaining == 0);
            assert(elapsed <= 65534);
            assert(waited == 0 || (issue && pin_step && waited <= limit));
        end else if (waited != 0) begin
`ifdef FABRIC_ETH
            assert(issue && ((receive && op == WAIT_LEVEL && waited <= duration) ||
                             (is_bshift2 && (
                                 (is_rx_wait_sfd && waited <= 13'd1023) ||
                                 (is_tx_pre_sfd  && waited <= 13'd31) ||
                                 (is_tx_fcs      && waited <= 13'd15) ||
                                 (b_fixed        && waited <= {5'b0, b_count - 6'd1, 2'b11}) ||
                                 (!b_dir && b_str && waited <= 13'd4) ||
                                 (b_dir  && b_str && waited <= 13'd3)
                             ))));
`else
            assert(issue && receive && op == WAIT_LEVEL);
            assert(waited <= duration);
`endif
        end
        assert(rank > 0 && (reactive || rank <= (slow ? 262145 : 32769)));
    end else begin
        assert(oe == 0 && remaining == 0);
        // An immediate failed receive can coincide with exchange release.
        if (pins != 0)
            assert(pins == 1 && !reactive && (timed_out || mismatch));
    end
end

(* anyconst *) wire [4:0] address;
wire [15:0] watched = memory[address];
wire f_append = !busy && !fault && command == APPEND && length < 32;
wire f_write = f_append && partial;
wire f_execute = !reactive && issue && !stalled && !bad_level;
wire f_sample = instruction[10] ? sense[1] : sense[0];
reg f_seen = 0;
always @(posedge clk) begin
    f_seen <= 1;
    if (f_seen && rst_n && $past(rst_n)) begin
        if ($past(f_append && !partial))
            assert(partial && low_byte == $past(data) && length == $past(length));
        if ($past(f_write))
            assert(!partial && length == $past(length) + 6'd1);
        if ($past(f_write && length[4:0] == address))
            assert(watched == $past({data, low_byte}));
        else
            assert(watched == $past(watched));
        if ($past(busy)) begin
            assert(length == $past(length));
            // LOOP (and streaming BSHIFT2) restart rank only on a byte handshake.
`ifdef FABRIC_ETH
            if (busy && !$past(loop_go) && !$past(tx_pop) && !$past(rx_push))
                assert(rank < $past(rank));
`else
            if (busy && !$past(loop_go))
                assert(rank < $past(rank));
`endif
        end
        if ($past(!busy && launch)) begin
            assert(busy && pc == 0 && oe == 0);
            if ($past(handoff && exchange_image))
                assert(pins[0] == bit_out);
            else
                assert(pins == 0);
            assert(rank == (reactive ? 19'd65536 : budget + 19'd1));
        end
        if ($past(history[31] && (busy || !history_clear)))
            assert(history == $past(history));
        if ($past(reactive && issue && abort_step)) begin
            assert(!busy && (timed_out || mismatch) && !valid && !oe && !pins);
            if (!$past(history[31]))
                assert(history == $past({residue,sense,1'b1,reason,pc[4:0],tick,result}));
        end
        if ($past(!busy && launch))
            assert(!staged);
        if ($past(reactive && issue && stage_write && !abort_step))
            assert(staged && staged_index == $past(payload[4:0]) &&
                   staged_value == $past(result));
        if ($past(reactive && issue && lookup && !abort_step)) begin
            assert(payload == $past(entry_data));
            assert($past(entry_valid) && result == $past(result));
            assert($past(entry_index) == (result[4:0] ^
                   ($past(subop) == 10 ? $past(literal[4:0]) : 5'b0)));
        end
        if ($past(handoff && exchange_image && issue && receive && oe[0]))
            assert(oe == 0 && pins[0] == $past(pins[0]));
        if ($past(commit))
            assert(!busy && !timed_out && !mismatch);
        if ($past(reactive && issue && waiting))
            assert(residue == $past(residue));
        if ($past(reactive && issue && !abort_step && pin_step && !waiting &&
                  polynomial != 0 && transfer != 0))
            assert(residue == $past(crc_next));
        if ($past(reactive && issue && crc_control && subop == 4 &&
                  residue != literal))
            assert(!busy && !valid && !oe);
        if ($past(reactive && issue && !abort_step)) begin
            assert(busy && reactive && elapsed == $past(elapsed)+1'b1);
            if ($past(waiting))
                assert(pc == $past(pc) && instruction == $past(instruction));
            else
                assert(pc == $past(destination));
            if ($past(pin_step && (source == 3 || source == 4)))
                assert(!pins && oe[0] == !$past(shift_bit));
        end
        if ($past(!reactive && issue && stalled && waited == duration))
            assert(!busy && timed_out && !valid);
        if ($past(!reactive && issue && bad_level))
            assert(!busy && mismatch && !valid);
        if ($past(!reactive && issue && stalled && waited < duration))
            assert(busy && instruction == $past(instruction) && pc == $past(pc));
        if ($past(busy && remaining != 0)) begin
            assert(remaining == $past(remaining) - 1'b1);
            assert(pins == $past(pins) && oe == $past(oe));
        end
        if ($past(busy && pc == length && remaining == 0))
            assert(!busy && valid == $past(sampled));
`ifdef FABRIC_STREAM_RX
        if ($past(f_execute && is_loop)) begin
            assert(oe == 0 && remaining == 0 && waited == 0);
            if ($past(loop_go)) begin
                assert(busy && !sampled && pc == $past(instruction[AW:0]));
                assert(pc < length && result == $past(result));
            end else
                assert(!busy && valid == $past(sampled));
        end
        if ($past(emit))
            assert($past(more && sampled && !reactive && busy));
`endif
`ifdef FABRIC_ETH
        if ($past(tx_pop))
            assert($past(!reactive && busy && is_bshift2 && !b_dir && b_str && tx_valid));
        if ($past(rx_push))
            assert($past(!reactive && busy && is_bshift2 && b_dir && b_str && rx_ready));
        if ($past(rx_eof))
            assert($past(!reactive && busy && is_rx_chk_crc));
        if ($past(rx_bad))
            assert($past(rx_eof));
        if ($past(f_execute && is_bshift2)) begin
            assert(remaining == 0);
            if ($past(bshift_advance))
                assert(busy && pc == $past(pc) + 1'b1 && waited == 0);
            else if ($past(is_rx_wait_sfd && waited == 13'd1023))
                assert(!busy && timed_out && !valid && oe == 0 && pins == 0);
            else
                assert(busy && pc == $past(pc) && instruction == $past(instruction));
        end
        if ($past(f_execute && !is_loop && !is_bshift2)) begin
`else
        if ($past(f_execute && !is_loop)) begin
`endif
            assert(busy && pc == $past(pc) + 1'b1);
            if ($past(receive)) begin
                assert(oe == 0);
                if ($past(op == SAMPLE)) begin
                    assert(sampled);
                    if ($past(instruction[14]))
                        assert(result == $past({result[6:0], f_sample}));
                    else
                        assert(result == $past({f_sample, result[7:1]}));
                end
            end else begin
                assert(oe == ($past(instruction[12]) ? 7 : 1));
                assert(pins[2:1] == $past(instruction[11:10]));
                case ($past(instruction[15:14]))
                    0: assert(pins[0] == 0);
                    1: assert(pins[0] == 1);
                    2: assert(pins[0] == $past(payload[0]));
                    3: assert(pins[0] == $past(payload[7]));
                endcase
            end
        end
    end
end
