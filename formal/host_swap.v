`default_nettype none
// The registered decode must match the head of the host FIFO every clock,
// including alignment shifts, consecutive writes, aborts and bus stalls.
module host_swap(input wire clk, rst_n, rx, bus_ready, input wire [7:0] bus_rdata);
    wire [7:0] bus_wdata;
    wire bus_swap_data;
    host_port host(.clk(clk), .rst_n(rst_n), .rx(rx), .bus_ready(bus_ready),
                   .bus_rdata(bus_rdata), .bus_wdata(bus_wdata), .bus_swap_data(bus_swap_data));
    reg initialized = 0;
    always @(posedge clk) begin
        initialized <= 1;
        if (initialized) assert(bus_swap_data == (bus_wdata == 8'h04));
    end
endmodule
`default_nettype wire
