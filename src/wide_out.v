`default_nettype none

// Wide output port: one framed byte per clock on four pins, both edges.
// Ports 4 and 5 give their uo and uio pins (four data lines). uo[6] marks a
// valid byte for the whole clock and ui[4] returns one credit per byte the
// receiver can take. Chunks are framed as on byte outputs: header (3 bytes),
// payload, CRC-16 low byte first. Both ends share the chip clock, as in gb2.
module wide_out (
    input  wire        clk, rst_n, enable,
    // Dispatch lane for output 4.
    input  wire        o_valid, o_last,
    input  wire [7:0]  o_data,
    input  wire        start_here,
    input  wire [2:0]  start_flow,
    // Shared metadata is valid one clock after start_here.
    input  wire [11:0] header_seq,
    input  wire [4:0]  header_len_m1,
    output wire        o_ready,
    // Pins.
    input  wire        credit_in,
    output wire [3:0]  dout,
    output reg         valid_out
);
    localparam WAIT = 3'd0, H0 = 3'd1, H1 = 3'd2, H2 = 3'd3, PAY = 3'd4,
               C0 = 3'd5, C1 = 3'd6;
    reg [2:0] phase;
    reg pend, capture_header;
    reg [7:0] h0, h1, h2;
    reg [15:0] crc;
    reg [3:0] credits;
    reg credit_q;
    function [15:0] crc16;
        input [15:0] c;
        input [7:0] b;
        integer i;
        begin
            crc16 = c;
            for (i = 7; i >= 0; i = i - 1)
                crc16 = {crc16[14:0], 1'b0} ^ ((crc16[15] ^ b[i]) ? 16'h1021 : 16'h0);
        end
    endfunction

    wire can = enable && credits != 0;
    // Dispatch reads o_ready as "free for a new chunk" and "take this byte".
    assign o_ready = enable && ((phase == WAIT && !pend) || (phase == PAY && can));
    wire send_head = can && (phase == H0 || phase == H1 || phase == H2);
    wire send_pay = can && phase == PAY && o_valid;
    wire send_crc = can && (phase == C0 || phase == C1);
    wire send = send_head || send_pay || send_crc;
    wire [7:0] head_byte = phase == H0 ? h0 : phase == H1 ? h1 : h2;
    wire [7:0] byte_out = send_head ? head_byte : send_pay ? o_data :
                          phase == C0 ? crc[7:0] : crc[15:8];

    always @(posedge clk) begin
        if (!rst_n || !enable) begin
            phase <= WAIT;
            pend <= 0;
            capture_header <= 0;
            credits <= 0;
            credit_q <= 0;
        end else begin
            credit_q <= credit_in;
            // A credit arriving with a send leaves the count unchanged.
            if (credit_q && !send && credits != 4'hf)
                credits <= credits + 1'b1;
            else if (!credit_q && send)
                credits <= credits - 1'b1;
            if (send_head) begin
                crc <= crc16(crc, head_byte);
                phase <= phase + 1'b1;
            end else if (send_pay) begin
                crc <= crc16(crc, o_data);
                if (o_last)
                    phase <= C0;
            end else if (send_crc)
                phase <= phase == C1 ? WAIT : C1;
            // A new grant can coincide with the old last payload. Sample the
            // metadata once, not throughout a credit-stalled CRC trailer.
            capture_header <= start_here;
            if (capture_header) begin
                h0[4:0] <= header_len_m1;
                h1 <= header_seq[7:0];
                h2 <= {header_seq[11:8], 4'b0};
            end
            if (start_here) begin
                pend <= 1;
            end else if (pend && phase == WAIT) begin
                h0[7:5] <= start_flow;
                crc <= 16'hffff;
                phase <= H0;
                pend <= 0;
            end
        end
    end

    // DDR as in gb2: only one XOR operand changes per edge, so the pins
    // never glitch through an intermediate value. Low nibble after the
    // rising edge, high nibble after the falling edge.
    reg [3:0] rise_q, fall_q, high;
    always @(posedge clk) begin
        if (!rst_n) begin
            rise_q <= 0;
            high <= 0;
            valid_out <= 0;
        end else begin
            rise_q <= (send ? byte_out[3:0] : 4'b0) ^ fall_q;
            high <= send ? byte_out[7:4] : 4'b0;
            valid_out <= send;
        end
    end
    // No reset here: rst_n would be a half-cycle path across the die. With
    // rise_q and high reset to 0, the first falling edge loads 0 anyway.
    always @(negedge clk)
        fall_q <= high ^ rise_q;
    assign dout = rise_q ^ fall_q;
endmodule
