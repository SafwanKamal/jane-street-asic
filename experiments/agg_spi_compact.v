`default_nettype none
// Shared two-edge shifter. Column is the bit number within the current word.
// In either role the TX bank sees the next column as soon as RX samples;
// outgoing data is held in its own register until the opposite edge.
module agg_spi(
    input wire clk,rst_n,enable,start,target,cpol,cpha,lsb,
    input wire [7:0] half_period, input wire [4:0] count, input wire [3:0] bits_m1,
    input wire [7:0] tx_data, output wire [3:0] tx_index,
    output reg [7:0] rx_data, output reg [3:0] rx_index, output reg rx_valid,
    input wire sck_i,cs_i,di, output reg sck_o,cs_o,dout, output wire dout_oe,
    output reg busy,done,output reg [2:0] error
);
    reg [7:0] timer;
    reg last_clk,last_cs,finished,last_half,emit_high;
    reg [3:0] word_n, column;
    reg [15:0] sample;
    wire [3:0] pos = lsb ? column : bits_m1 - column;
    wire [3:0] base = bits_m1[3] ? {word_n[2:0],1'b0} : word_n;
    assign tx_index = base | {3'b0,pos[3]};
    assign dout_oe = enable && (!target || (!cs_i && busy));
    wire edge_tick = target ? last_clk != sck_i : timer == 1;
    wire lead = target ? sck_i != cpol : sck_o == cpol;
    wire sample_edge = lead != cpha;
    wire last_word = {1'b0,word_n} + 1'b1 == count;
    wire valid = count != 0 && count <= (bits_m1[3] ? 8 : 16) && (target || half_period >= 6);
    wire [15:0] value = sample | ({15'b0,di} << pos);
    always @(posedge clk) begin
        done <= 0;
        rx_valid <= 0;
        emit_high <= 0;
        last_clk <= sck_i;
        last_cs <= cs_i;
        if (!rst_n || !enable) begin
            busy <= 0; finished <= 0; last_half <= 0;
            cs_o <= 1; sck_o <= cpol; dout <= 0;
            word_n <= 0; column <= 0; sample <= 0; timer <= 0; error <= 0;
            rx_data <= 0; rx_index <= 0;
        end else begin
            if (emit_high) begin
                rx_valid <= 1;
                rx_index <= rx_index + 1'b1;
                rx_data <= sample[15:8];
                sample <= 0;
            end
            if (!busy) begin
                sck_o <= cpol;
                cs_o <= 1;
                if (target ? last_cs && !cs_i : start) begin
                    error <= valid ? 0 : 1;
                    busy <= valid;
                    done <= !valid;
                    cs_o <= target || !valid;
                    timer <= half_period;
                    finished <= 0;
                    last_half <= 0;
                    sample <= 0;
                    dout <= tx_data[pos[2:0]];
                end
            end else if (target ? cs_i : (last_half && edge_tick)) begin
                busy <= 0;
                done <= 1;
                cs_o <= 1;
                sck_o <= cpol;
                column <= 0;
                word_n <= 0;
                if (target && !finished) error <= 2;
            end else begin
                if (!target) timer <= edge_tick ? half_period : timer - 1'b1;
                if (edge_tick) begin
                    if (!target) sck_o <= !sck_o;
                    if (!lead && (finished || (cpha && column == bits_m1 && last_word))) last_half <= 1;
                    if (sample_edge) begin
                        if (finished) error <= 3;
                        else if (column == bits_m1) begin
                            rx_index <= base;
                            rx_data <= value[7:0];
                            rx_valid <= 1;
                            emit_high <= bits_m1[3];
                            sample <= bits_m1[3] ? value : 0;
                            column <= 0;
                            word_n <= word_n + 1'b1;
                            finished <= last_word;
                        end else begin
                            sample <= value;
                            column <= column + 1'b1;
                        end
                    end else if (!finished) dout <= tx_data[pos[2:0]];
                end
            end
        end
    end
endmodule
`default_nettype wire
