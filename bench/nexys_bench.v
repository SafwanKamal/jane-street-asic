`default_nettype none
// Same clock, protected native sensor pads and FTDI path as nexys_sensors.
// Ports 0..5 terminate only in on-FPGA traffic generators and monitors.
module nexys_bench #(parameter DIV=50) (
    input wire CLK100MHZ, CPU_RESETN, UART_TXD_IN, ACL_MISO,
    output wire UART_RXD_OUT, ACL_CSN, ACL_SCLK, ACL_MOSI,
    inout wire TMP_SCL, TMP_SDA,
    output wire [2:0] LED
);
    wire clk, div2, locked, fb, fb_clk;
    MMCME2_BASE #(.CLKIN1_PERIOD(10.0), .CLKFBOUT_MULT_F(10.0),
                  .DIVCLK_DIVIDE(1), .CLKOUT0_DIVIDE_F(20.0)) mmcm(
        .CLKIN1(CLK100MHZ), .PWRDWN(1'b0), .RST(1'b0), .CLKFBOUT(fb),
        .CLKFBIN(fb_clk), .CLKOUT0(div2), .LOCKED(locked));
    BUFG feedback(.I(fb),.O(fb_clk));
    BUFG sys(.I(div2),.O(clk));
    (* ASYNC_REG = "TRUE" *) reg [2:0] release_pipe = 0;
    always @(posedge clk) release_pipe <= {release_pipe[1:0],locked && CPU_RESETN};
    wire rst_n = &release_pipe;
    wire [7:0] uo, io_data, io_enable;
    wire [1:0] select;
    wire spi = rst_n && select[1];
    wire tw = rst_n && select[0];
    wire [5:0] stimulus;
    wire active;
    bench_fixture #(.DIV(DIV)) fixture(.clk(clk), .rst_n(rst_n), .rx(UART_TXD_IN),
        .dut_tx(uo[7]), .data(uo[5:0]), .sck(io_data[5:0]), .oe(io_enable[5:0]),
        .tx(UART_RXD_OUT), .active(active), .stimulus(stimulus));
    tt_um_safwankamal_agg #(.DIV(DIV)) chip(
        .sensor_select(select), .clk(clk), .ena(1'b1), .rst_n(rst_n),
        .ui_in({UART_TXD_IN,ACL_MISO,stimulus}), .uo_out(uo),
        .uio_in({TMP_SCL,TMP_SDA,6'h3f}), .uio_out(io_data), .uio_oe(io_enable));
    assign ACL_CSN = !spi || uo[6];
    assign ACL_SCLK = spi && io_enable[7] && io_data[7];
    assign ACL_MOSI = spi && io_enable[6] && io_data[6];
    assign TMP_SCL = tw && io_enable[7] && !io_data[7] ? 1'b0 : 1'bz;
    assign TMP_SDA = tw && io_enable[6] && !io_data[6] ? 1'b0 : 1'bz;
    assign LED = {active,tw || spi,rst_n};
endmodule
`default_nettype wire
