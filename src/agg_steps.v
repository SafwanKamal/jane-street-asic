`default_nettype none
// One byte per instruction; code and literals live in the existing 16-byte
// TX window. One shared read port, no separate instruction RAM. Long waits
// use the link engine's timebase. No protocol name is decoded here.
//
// AGG17 candidate. mixed=1 adds opcode 0xEn: latch the I2C descriptor in
// TX[n..n+2] for the next CALL only. All other CALLs stay in the slot's own
// (SPI) mode. With mixed=0 every state, output and cycle count is unchanged.
module agg_steps (
    input wire clk, rst_n, enable, start,
    input wire [7:0] byte_in, half_period,
    input wire open_drain, mixed,
    input wire [2:0] pins,
    input wire [20:0] elapsed,
    input wire [4:0] received,
    input wire [5:0] tx_span, rx_span,
    input wire [3:0] link_index,
    input wire link_done,
    input wire [2:0] link_error,
    output wire [3:0] address,
    output wire tick_clear, link_enable, link_start,
    output wire busy, done,
    output wire [2:0] error,
    output wire drive, select_write, select_low,
    output wire [1:0] data, oe,
    output wire emit,
    output wire [7:0] result,
    // Mixed mode only. Strobes stay zero in every other mode.
    output wire park, discharge, release_pads,
    output reg lent,             // the I2C electrical mode is in force
    output reg [7:0] lent_id,    // {fast, address}
    output reg [4:0] lent_wlen, lent_rlen
);
    localparam IDLE=4'd0, EXEC=4'd1, LOAD=4'd2, PRIME=4'd3,
               ISSUE=4'd4, TRANSFER=4'd5, RISE=4'd6, HIGH=4'd7;
    // Mixed mode. GATE: prove the bus idles high before any push-pull drive.
    // PARK: deselect, then pull both lines low to discharge them. ENTER and
    // LEAVE: released in I2C mode until idle. GUARD: released, I2C detached.
    localparam SELECT=4'd8, GATE=4'd9, PARK=4'd10, ENTER=4'd11,
               LEAVE=4'd12, GUARD=4'd13;
    reg [3:0] state;
    reg selected;
    reg [1:0] field;
    reg [7:0] quiet;  // consecutive clocks with both lines high
    reg [3:0] pc, base;
    reg [7:0] acc, budget;
    reg [6:0] left;
    reg [2:0] samples;
    wire [3:0] op = byte_in[7:4], arg = byte_in[3:0];
    wire executing = state == EXEC;
    wire serial = executing && op == 10;
    wire bit_end = state == HIGH && elapsed[7:0] == half_period;
    wire rise_ok = state == RISE && (!open_drain || pins[1]);
    assign link_enable = state == PRIME || state == ISSUE || state == TRANSFER;
    assign link_start = state == ISSUE;
    assign address = link_enable ? base + link_index : state == LOAD || state == SELECT ? base : pc;
    assign busy = state != IDLE;
    wire settling = state == GATE || state == ENTER || state == LEAVE;
    wire settled = settling && &quiet && &pins[1:0];       // 256 clocks, 5.12 us
    wire no_idle = settling && elapsed[16] && !settled;    // 1.3 ms
    wire guarded = (state == PARK || state == GUARD) && &elapsed[5:0];
    wire waiting = settling || state == PARK || state == GUARD;
    assign park = state == PARK;
    assign discharge = park && elapsed[5];
    assign release_pads = settling || state == GUARD;
    wire bad_field = state == SELECT && field != 0 && byte_in > 16;
    wire [5:0] call_tx = selected ? {1'b0,lent_wlen} : tx_span;
    wire [5:0] call_rx = selected ? {1'b0,lent_rlen} : rx_span;
    // Input 3 is the accumulator LSB. The GPIO sources are synchronized.
    wire [3:0] sources = {acc[0],pins};
    wire sampled = sources[arg[1:0]];
    wire matched = sampled == arg[2];
    wire timeout = arg[3] ? elapsed[9] : elapsed[20];
    // Delay counts include the instruction itself. Compare the upper field
    // and the all-ones lower field rather than synthesizing a multiplier.
    wire ready = op == 2 ? elapsed[3:0] == arg :
                 op == 3 ? elapsed[8:5] == arg && (&elapsed[4:0]) :
                 op == 4 ? elapsed[14:11] == arg && (&elapsed[10:0]) :
                 op == 5 ? matched : op == 10 ? 1'b0 : 1'b1;
    wire again = op == 8 && left != 0;
    wire skip = op == 7 && !matched;
    wire at_end = !again && (pc == 15 || (skip && pc == 14));
    wire full = received == 16;
    wire shifting = op == 6 || op == 10;
    wire store = (shifting && samples == 7) || byte_in == 2;
    wire invalid = (op == 10 && half_period < 5) || op == 15 || (op == 14 && (!mixed || arg > 13)) ||
                   (op == 0 && arg > 7) ||
                   (op == 9 && ({2'b0,arg} + call_tx > 16 || {1'b0,received} + call_rx > 16));
    wire call_failed = state == TRANSFER && link_done && link_error != 0;
    wire end_op = byte_in == 0;
    wire fail = byte_in == 1 || (op == 5 && timeout && !matched) ||
                (byte_in == 5 && ^acc) || (state == RISE && elapsed[20] && !rise_ok);
    wire bounds = invalid || (store && full) || (!end_op && (at_end || budget == 0));
    assign done = enable && (call_failed || (executing && (end_op || fail || bounds)) ||
                             (state == RISE && fail) || no_idle || bad_field);
    assign error = call_failed ? link_error : no_idle ? 3'd5 : bad_field || bounds ? 3'd6 :
                   fail ? 3'd5 : 3'd0;
    wire retire = (executing && ready && !done) || bit_end;
    wire lift = serial && elapsed[7:0] == half_period;
    assign tick_clear = (!executing && state != RISE && state != HIGH && !waiting) ||
                        settled || guarded ||
                        retire || done || lift || rise_ok;
    assign drive = (retire && (op == 1 || op == 11 || byte_in == 7)) ||
                   (serial && !done) || bit_end;
    assign data = op == 10 ? {lift,arg[3] || acc[7]} :
                  byte_in == 7 ? {1'b0,acc[7]} : op == 11 ? {arg[0],acc[7]} : arg[1:0];
    assign oe = byte_in == 7 ? 2'b01 : op == 11 || op == 10 ? 2'b11 : arg[3:2];
    assign select_write = retire && (byte_in == 3 || byte_in == 4);
    assign select_low = byte_in == 3;
    assign emit = retire && store;
    assign result = shifting ? {acc[6:0],sampled} : acc;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= IDLE; pc <= 0; base <= 0; acc <= 0; budget <= 0; samples <= 0; left <= 0;
            selected <= 0; lent <= 0; lent_id <= 0; lent_wlen <= 0; lent_rlen <= 0; field <= 0;
        end else if (!enable || done) begin
            state <= IDLE;
            selected <= 0;
            lent <= 0;
        end else case (state)
            IDLE: if (start) begin
                state <= mixed ? GATE : EXEC;
                pc <= 0;
                budget <= 8'hff;
                acc <= 0;
                samples <= 0;
                left <= 7;
            end
            EXEC, HIGH: if (lift) state <= RISE;
            else if (retire) begin
                state <= EXEC;
                pc <= again ? arg : pc + (skip ? 4'd2 : 4'd1);
                budget <= budget - 1'b1;
                if (byte_in == 6) acc <= ~acc;
                if (byte_in == 7) acc <= {acc[6:0],1'b0};
                if (shifting) begin
                    acc <= {acc[6:0],sampled};
                    samples <= samples + 1'b1;
                end
                if (op == 8) left <= again ? left - 1'b1 : 7'd7;
                if (op == 12) left <= {arg,3'b111};
                if (op == 9 || op == 13) begin
                    base <= arg;
                    state <= op == 13 ? LOAD : selected ? PARK : PRIME;
                end
                if (op == 14) begin
                    base <= arg;
                    field <= 0;
                    state <= SELECT;
                end
            end
            RISE: if (rise_ok) state <= HIGH;
            LOAD: begin
                acc <= byte_in;
                samples <= 0;
                state <= EXEC;
            end
            PRIME: state <= ISSUE;
            ISSUE: state <= TRANSFER;
            TRANSFER: if (link_done) state <= lent ? LEAVE : EXEC;
            SELECT: begin
                base <= base + 1'b1;
                field <= field + 1'b1;
                if (field == 0) lent_id <= byte_in;
                if (field == 1) lent_wlen <= byte_in[4:0];
                if (field == 2) begin
                    lent_rlen <= byte_in[4:0];
                    selected <= 1;
                    state <= EXEC;
                end
            end
            GATE: if (settled) state <= EXEC;
            PARK: if (guarded) begin
                selected <= 0;
                lent <= 1;
                state <= ENTER;
            end
            ENTER: if (settled) state <= PRIME;
            LEAVE: if (settled) begin
                lent <= 0;
                state <= GUARD;
            end
            GUARD: if (guarded) state <= EXEC;
            default: state <= IDLE;
        endcase
        quiet <= rst_n && settling && &pins[1:0] ? quiet + 1'b1 : 8'd0;
    end
endmodule
`default_nettype wire
