`default_nettype none
// Icarus-only functional stand-in for the exact Nexys clock configuration.
// No multiplication, analog behavior, jitter, or real lock acquisition model.
module MMCME2_BASE #(
    parameter real CLKFBOUT_MULT_F = 0.0, CLKIN1_PERIOD = 0.0, CLKOUT0_DIVIDE_F = 0.0,
    parameter integer DIVCLK_DIVIDE = 0
) (
    input wire CLKIN1, CLKFBIN, PWRDWN, RST,
    output wire CLKFBOUT, LOCKED,
    output reg CLKOUT0 = 0
);
    initial if (CLKFBOUT_MULT_F != 10.0 || CLKIN1_PERIOD != 10.0 ||
                CLKOUT0_DIVIDE_F != 20.0 || DIVCLK_DIVIDE != 1)
        $fatal(1, "Unexpected MMCM settings for divider model");
    assign CLKFBOUT = CLKIN1;
    reg [3:0] startup = 0;
    assign LOCKED = &startup;
    always @(posedge CLKIN1) begin
        if (PWRDWN || RST) begin
            CLKOUT0 <= 0;
            startup <= 0;
        end else begin
            CLKOUT0 <= !CLKOUT0;
            if (!LOCKED) startup <= startup + 1'b1;
        end
    end
endmodule
