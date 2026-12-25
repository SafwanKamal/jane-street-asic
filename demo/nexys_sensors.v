`default_nettype none
// Fixture for Nexys 4 DDR. Only board-level clocking and pin isolation here;
// all bus waveforms, addressing, ACKs and timing come from the aggregator.
module nexys_sensors(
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
    tt_um_safwankamal_agg #(.DIV(50)) chip(
        .sensor_select(select), .clk(clk), .ena(1'b1), .rst_n(rst_n),
        .ui_in({UART_TXD_IN,ACL_MISO,6'h3f}), .uo_out(uo),
        .uio_in({TMP_SCL,TMP_SDA,6'h3f}), .uio_out(io_data), .uio_oe(io_enable));
    assign UART_RXD_OUT = uo[7];
    assign ACL_CSN = !spi || uo[6];
    assign ACL_SCLK = spi && io_enable[7] && io_data[7];
    assign ACL_MOSI = spi && io_enable[6] && io_data[6];
    assign TMP_SCL = tw && io_enable[7] && !io_data[7] ? 1'b0 : 1'bz;
    assign TMP_SDA = tw && io_enable[6] && !io_data[6] ? 1'b0 : 1'bz;
    assign LED = {tw,spi,rst_n};
endmodule
`default_nettype wire
