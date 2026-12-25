`default_nettype none
`timescale 1ns / 1ps

// Fast-baud, short-watchdog wrapper for cocotb tests of host_port.
module host_port_tb (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,
    output wire       tx,
    output wire       bus_valid,
    output wire       bus_write,
    output wire [7:0] bus_addr,
    output wire [7:0] bus_wdata,
    input  wire [7:0] bus_rdata,
    input  wire       bus_ready,
    output wire [7:0] rx_errors
);
    host_port #(
        .DIV       (8),
        .WDOG_BITS (9)
    ) dut (
        .clk       (clk),
        .rst_n     (rst_n),
        .rx        (rx),
        .tx        (tx),
        .bus_valid (bus_valid),
        .bus_write (bus_write),
        .bus_addr  (bus_addr),
        .bus_wdata (bus_wdata),
        .bus_rdata (bus_rdata),
        .bus_ready (bus_ready),
        .rx_errors (rx_errors)
    );
endmodule
