// Open-drain bus around agg_i2c with the integration's real pin latency:
// one output register, two input flops, variable rise time and spikes.
`default_nettype none
`timescale 1ns / 1ps
module agg_i2c_tb;
    reg clk = 0;
    always #10 clk = ~clk;

    reg rst_n = 0, enable = 0, start = 0, target = 0, fast = 0;
    reg [6:0] address = 0;
    reg [4:0] wlen = 0, rlen = 0;
    reg peer_scl_low = 0, peer_sda_low = 0, scl_spike = 0, sda_spike = 0;
    reg stuck_high = 0;
    integer rise_ns = 20;

    wire [3:0] tx_index, rx_index;
    wire [7:0] rx_data;
    wire rx_valid, scl_low, sda_low, busy, done;
    wire [2:0] error;

    reg [7:0] tx_mem [0:15];
    reg [7:0] rx_mem [0:15];
    wire [7:0] tx_data = tx_mem[tx_index];
    integer rx_count = 0, done_count = 0;
    reg [2:0] last_error = 0;

    reg scl_pad_low = 0, sda_pad_low = 0;
    wire scl_and = stuck_high || !(scl_pad_low || peer_scl_low);
    wire sda_and = !(sda_pad_low || peer_sda_low);
    // A line falls at once and rises rise_ns after its last driver lets go.
    integer scl_id = 0, scl_up = 0, sda_id = 0, sda_up = 0;
    always @(negedge scl_and) scl_id = scl_id + 1;
    always @(negedge sda_and) sda_id = sda_id + 1;
    always @(posedge scl_and) scl_up <= #(rise_ns) scl_id;
    always @(posedge sda_and) sda_up <= #(rise_ns) sda_id;
    wire scl = scl_and && scl_up == scl_id;
    wire sda = sda_and && sda_up == sda_id;
    wire [1:0] lines = {scl, sda};
    reg [1:0] scl_s = 3, sda_s = 3;

    always @(posedge clk) begin
        scl_pad_low <= scl_low;
        sda_pad_low <= sda_low;
        scl_s <= {scl_s[0], scl ^ scl_spike};
        sda_s <= {sda_s[0], sda ^ sda_spike};
        if (rx_valid) begin
            rx_mem[rx_index] <= rx_data;
            if (target) tx_mem[rx_index] <= rx_data;
            rx_count <= rx_count + 1;
        end
        if (done) begin
            done_count <= done_count + 1;
            last_error <= error;
        end
    end

    agg_i2c dut (
        .clk(clk), .rst_n(rst_n), .enable(enable), .start(start), .target(target),
        .fast(fast), .address(address), .wlen(wlen), .rlen(rlen), .tx_data(tx_data),
        .tx_index(tx_index), .rx_data(rx_data), .rx_index(rx_index), .rx_valid(rx_valid),
        .scl_i(scl_s[1]), .sda_i(sda_s[1]), .scl_low(scl_low), .sda_low(sda_low),
        .busy(busy), .done(done), .error(error));
endmodule
`default_nettype wire
