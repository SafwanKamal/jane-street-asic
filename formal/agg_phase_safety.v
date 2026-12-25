`default_nettype none
// The additional observation ports are exposed by agg_phase_safety.ys only.
// All phase descriptors and pins are symbolic. Even the role and the count
// may change; the step arithmetic is checked independently of bus legality.
module agg_phase_safety(
    input wire clk, rst_n, enable, start, i2c, cpol, cpha, lsb, fast,
    input wire [31:0] phases,
    input wire [7:0] rate, tx_data,
    input wire [4:0] wlen,
    input wire sck_i, sda_i, di, poll_gap
);
    wire [3:0] tx_at;
    wire [4:0] rx_at;
    wire [20:0] elapsed;
    wire listed, tx_step, rx_step, wide, cs, oe, scl_low, sda_low;
    wire busy, done;
    agg_link dut(.clk(clk), .rst_n(rst_n), .enable(enable), .start(start),
        .profile(1'b1), .target(1'b0), .i2c(i2c), .cpol(cpol), .cpha(cpha),
        .lsb(lsb), .fast(fast), .phases(phases), .rate(rate), .wlen(wlen),
        .rlen(5'd0), .bits_m1(4'd0), .tx_data(tx_data), .sck_i(sck_i),
        .sda_i(sda_i), .di(di), .cs_i(1'b1), .poll_gap(poll_gap),
        .tick_mode(1'b0), .tick_clear(1'b0), .elapsed(elapsed),
        .cs_o(cs), .dout_oe(oe), .scl_low(scl_low), .sda_low(sda_low),
        .busy(busy), .done(done), .tx_at(tx_at), .rx_at(rx_at), .wide(wide),
        .listed(listed), .tx_step(tx_step), .rx_step(rx_step));

    reg past_valid = 0;
    always @(posedge clk) begin
        past_valid <= 1;
        if (i2c) assert(!oe && cs);
        else assert(!scl_low && !sda_low);
        if (cs) assert(!oe);
        if (past_valid) begin
            if (!$past(rst_n && enable))
                assert(!busy && !done && !oe && cs && !scl_low && !sda_low);
            // A low-byte carry on a prolonged wait must not touch either
            // cursor. TX steps by word width and RX steps once per byte.
            if ($past(rst_n && enable && listed && rx_at <= 16 && tx_at <= 12)) begin
                assert(rx_at == $past(rx_at) + $past(rx_step));
                assert(tx_at == $past(tx_at) + ($past(tx_step) ? ($past(wide) ? 2 : 1) : 0));
            end
        end
    end
endmodule
`default_nettype wire
