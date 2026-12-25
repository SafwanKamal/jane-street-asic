`default_nettype none
// One byte per instruction; code and literals live in the existing 16-byte
// TX window. One shared read port, no separate instruction RAM. Long waits
// use the link engine's timebase. No protocol name is decoded here.
module agg_steps (
    input wire clk, rst_n, enable, start,
    input wire [7:0] byte_in, half_period,
    input wire open_drain,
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
    output wire [7:0] result
);
    localparam IDLE=3'd0, EXEC=3'd1, LOAD=3'd2, PRIME=3'd3,
               ISSUE=3'd4, TRANSFER=3'd5, RISE=3'd6, HIGH=3'd7;
    reg [2:0] state;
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
    assign address = link_enable ? base + link_index : state == LOAD ? base : pc;
    assign busy = state != IDLE;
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
    wire invalid = (op == 10 && half_period < 5) || op >= 14 || (op == 0 && arg > 7) ||
                   (op == 9 && ({2'b0,arg} + tx_span > 16 || {1'b0,received} + rx_span > 16));
    wire call_failed = state == TRANSFER && link_done && link_error != 0;
    wire end_op = byte_in == 0;
    wire fail = byte_in == 1 || (op == 5 && timeout && !matched) ||
                (byte_in == 5 && ^acc) || (state == RISE && elapsed[20] && !rise_ok);
    wire bounds = invalid || (store && full) || (!end_op && (at_end || budget == 0));
    assign done = enable && (call_failed || (executing && (end_op || fail || bounds)) ||
                             (state == RISE && fail));
    assign error = call_failed ? link_error : bounds ? 3'd6 : fail ? 3'd5 : 3'd0;
    wire retire = (executing && ready && !done) || bit_end;
    wire lift = serial && elapsed[7:0] == half_period;
    assign tick_clear = (!executing && state != RISE && state != HIGH) ||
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
        if (!rst_n || !enable || done) begin
            state <= IDLE;
        end else case (state)
            IDLE: if (start) begin
                state <= EXEC;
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
                    state <= op == 9 ? PRIME : LOAD;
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
            TRANSFER: if (link_done) state <= EXEC;
            default: state <= IDLE;
        endcase
    end
endmodule
`default_nettype wire
