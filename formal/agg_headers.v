`default_nettype none
// A framed byte output and the DDR output share one arbitrary metadata bus.
// An unselected grant may target any other lane. No fairness assumption on
// credits or engine stalls, including a grant on the old PAY -> C0 edge.
module agg_headers(input wire clk, rst_n, busy, credit,
                   input wire [1:0] request, payload, last,
                   input wire [11:0] seq, input wire [5:0] len);
    wire [11:0] header_seq;
    wire [4:0] header_len_m1;
    tt_um_safwankamal_agg delay_bus(.clk(clk), .start_seq(seq), .start_len(len),
        .header_seq(header_seq), .header_len_m1(header_len_m1));

    wire [1:0] ready, capture, pend;
    wire [2:0] phase [0:1];
    wire [4:0] b0;
    wire [7:0] b1, w0, w1, w2, role;
    wire [3:0] b2;
    port_ctl byte_lane(.clk(clk), .rst_n(rst_n), .busy(busy), .queue_empty(1'b1),
        .role(role), .role_we(1'b1), .wdata(8'h83), .ctl_we(1'b0), .prog_we(1'b0),
        .rx_framed(1'b0), .swap_data(1'b0), .start_here(request[0]), .header_seq(header_seq),
        .header_len_m1(header_len_m1), .o_valid(payload[0]), .o_last(last[0]),
        .o_ready(ready[0]), .pend(pend[0]), .capture_header(capture[0]),
        .phase(phase[0]), .h0_len(b0), .h1(b1), .h2_hi(b2));
    wide_out wide_lane(.clk(clk), .rst_n(rst_n), .enable(1'b1), .credit_in(credit),
        .start_here(request[1]), .header_seq(header_seq), .header_len_m1(header_len_m1),
        .o_valid(payload[1]), .o_last(last[1]), .o_ready(ready[1]),
        .pend(pend[1]), .capture_header(capture[1]), .phase(phase[1]),
        .h0(w0), .h1(w1), .h2(w2));

    wire [16:0] actual [0:1];
    assign actual[0] = {b2, b1, b0};
    assign actual[1] = {w2[7:4], w1, w0[4:0]};
    always @* assume(request != 2'b11);
    always @(posedge clk) if (rst_n) begin
        assert(role == 0 || role == 8'h83);
        if (!role[7]) assert(phase[0] == 0 && !pend[0]);
    end
    genvar i;
    generate for (i = 0; i < 2; i = i + 1) begin : lane
        reg [16:0] expected;
        reg delayed;
        wire in_header = phase[i] >= 1 && phase[i] <= 3;
        always @(posedge clk) begin
            if (request[i]) begin
                assume(ready[i]);
                if (phase[i] == 4) assume(payload[i] && last[i]);
                expected <= {seq, len[4:0] - 5'd1};
            end
            delayed <= rst_n && request[i];
            if (rst_n) begin
                assert(capture[i] == delayed);
                if (pend[i]) assert(phase[i] == 0 || phase[i] == 5 || phase[i] == 6);
                if (capture[i]) begin
                    assert(pend[i] && !in_header);
                    assert({header_seq, header_len_m1} == expected);
                end
                if (in_header || (pend[i] && !capture[i]))
                    assert(actual[i] == expected);
            end
        end
    end endgenerate
endmodule
`default_nettype wire
