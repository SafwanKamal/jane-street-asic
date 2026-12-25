// Compact 50 MHz SPI controller and peripheral core with external byte memory.
// Both roles share one 1..16-bit full-duplex engine across all four SPI modes
// and both bit orders. Behaviour, timing and integration rules: docs/agg-spi.md
`default_nettype none

module agg_spi (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       enable,      // 0 aborts without done and releases outputs
    input  wire       start,       // controller start pulse, taken while idle
    input  wire       target,      // 0: controller, 1: peripheral
    input  wire       cpol,
    input  wire       cpha,
    input  wire       lsb,         // 0: MSB first, 1: LSB first
    input  wire [7:0] half_period, // controller clocks per SCK half-cycle (min 5)
    input  wire [4:0] count,       // 1..16 words (<=8 bits) or 1..8 words (9..16 bits)
    input  wire [3:0] bits_m1,     // 0..15 -> 1..16 bits per word
    input  wire [7:0] tx_data,     // combinational from tx_index
    output wire [3:0] tx_index,
    output reg  [7:0] rx_data,
    output reg  [3:0] rx_index,
    output reg        rx_valid,
    input  wire       sck_i,       // already synchronized (2 flops)
    input  wire       cs_i,        // already synchronized (2 flops), active low
    input  wire       di,          // already synchronized (2 flops)
    output reg        sck_o,       // registered 1 extra cycle in top
    output reg        cs_o,        // active low
    output reg        dout,
    output reg        dout_oe,
    output reg        busy,
    output reg        done,
    output reg  [2:0] error
);
    localparam [2:0] IDLE    = 3'd0,
                     C_LEAD  = 3'd1, // controller: wait to leading SCK edge
                     C_TRAIL = 3'd2, // controller: wait to trailing SCK edge
                     C_CS_HD = 3'd3, // controller: CS low hold after last edge
                     C_CS_HI = 3'd4, // controller: CS high deselect before done
                     T_RUN   = 3'd5, // target: selected with valid count
                     T_FIN   = 3'd6, // target: flush wide high byte before done
                     T_BAD   = 3'd7; // target: selected with invalid count

    localparam [2:0] E_OK    = 3'd0,
                     E_COUNT = 3'd1, // count == 0 or exceeds 16 bytes
                     E_SHORT = 3'd2, // target deselected before count words
                     E_LONG  = 3'd3, // target saw extra clock after count words
                     E_RATE  = 3'd4; // controller half_period < MIN_HALF

    // 1 output register + 2 input sync flops = 3 clocks round-trip, plus
    // 2 clocks to commit a 2-byte wide RX word before the next drive edge.
    localparam [7:0] MIN_HALF = 8'd5;

    // Track synchronized external pins continuously so enable=1 never joins
    // mid-frame or fabricates an edge.
    reg sck_q, cs_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            sck_q <= 1'b0;
            cs_q  <= 1'b1;
        end else begin
            sck_q <= sck_i;
            cs_q  <= cs_i;
        end
    end

    reg [2:0]  state;
    reg [7:0]  timer;
    reg [1:0]  sample_cnt;
    reg [4:0]  word_idx;
    reg [3:0]  b;          // active bit index within word (0..bits_m1)
    reg [15:0] rx_buf;
    reg [7:0]  rx_hi;
    reg        emit_hi;
    reg        overlen;

    wire       wide          = bits_m1[3];
    wire       invalid_count = (count == 5'd0) || (wide ? (count > 5'd8) : (count > 5'd16));
    wire       invalid_rate  = half_period < MIN_HALF;
    wire [3:0] b_init        = lsb ? 4'd0 : bits_m1;
    wire [3:0] cur_b         = (state == IDLE) ? b_init : b;
    wire [3:0] tx_word       = (state == IDLE) ? 4'd0 : word_idx[3:0];
    wire       last_bit      = lsb ? (b == bits_m1) : (b == 4'd0);
    wire [3:0] next_b        = lsb ? (b + 4'd1) : (b - 4'd1);

    // Wide words pack little-endian: byte 2*w is [7:0], byte 2*w+1 is [W-1:8].
    assign tx_index = wide ? {tx_word[2:0], cur_b[3]} : tx_word;
    wire   tx_bit   = tx_data[cur_b[2:0]];

    wire cs_fall       = cs_q && !cs_i;
    wire sck_act       = sck_i != cpol;
    wire sck_q_act     = sck_q != cpol;
    wire sck_lead      = !sck_q_act && sck_act;
    wire sck_trail     = sck_q_act && !sck_act;
    wire t_sample_edge = cpha ? sck_trail : sck_lead;
    wire t_drive_edge  = cpha ? sck_lead  : sck_trail;

    wire ctrl_sample = sample_cnt == 2'd1;
    wire targ_sample = (state == T_RUN) && !cs_i && t_sample_edge && (word_idx != count);
    wire sample_now  = ctrl_sample || targ_sample;

    wire [15:0] rx_next = rx_buf | ({15'd0, di} << b);
    wire [2:0]  t_err   = overlen ? E_LONG : (word_idx != count ? E_SHORT : E_OK);

    always @(posedge clk) begin
        if (!rst_n || !enable) begin
            state      <= IDLE;
            timer      <= 8'd0;
            sample_cnt <= 2'd0;
            word_idx   <= 5'd0;
            b          <= 4'd0;
            rx_buf     <= 16'd0;
            rx_hi      <= 8'd0;
            emit_hi    <= 1'b0;
            overlen    <= 1'b0;
            rx_data    <= 8'd0;
            rx_index   <= 4'd0;
            rx_valid   <= 1'b0;
            sck_o      <= rst_n ? cpol : 1'b0;
            cs_o       <= 1'b1;
            dout       <= 1'b0;
            dout_oe    <= 1'b0;
            busy       <= 1'b0;
            done       <= 1'b0;
            error      <= E_OK;
        end else begin
            done     <= 1'b0;
            rx_valid <= 1'b0;

            if (sample_cnt != 2'd0)
                sample_cnt <= sample_cnt - 2'd1;

            // Emit the high byte of a wide word one clock after its low byte,
            // keeping rx_index strictly ascending (0, 1, ..., 2*count-1).
            if (emit_hi) begin
                rx_valid <= 1'b1;
                rx_index <= {rx_index[3:1], 1'b1};
                rx_data  <= rx_hi;
                emit_hi  <= 1'b0;
            end

            if (sample_now) begin
                if (last_bit) begin
                    rx_valid <= 1'b1;
                    rx_index <= wide ? {word_idx[2:0], 1'b0} : word_idx[3:0];
                    rx_data  <= rx_next[7:0];
                    if (wide) begin
                        emit_hi <= 1'b1;
                        rx_hi   <= rx_next[15:8];
                    end
                    rx_buf   <= 16'd0;
                    word_idx <= word_idx + 5'd1;
                    b        <= b_init;
                end else begin
                    rx_buf <= rx_next;
                    b      <= next_b;
                end
            end

            case (state)
                IDLE: begin
                    sck_o   <= cpol;
                    cs_o    <= 1'b1;
                    dout_oe <= !target;
                    dout    <= 1'b0;
                    if (!target) begin
                        if (start) begin
                            if (invalid_count || invalid_rate) begin
                                done  <= 1'b1;
                                error <= invalid_count ? E_COUNT : E_RATE;
                            end else begin
                                state    <= C_LEAD;
                                busy     <= 1'b1;
                                error    <= E_OK;
                                cs_o     <= 1'b0;
                                dout     <= cpha ? 1'b0 : tx_bit;
                                word_idx <= 5'd0;
                                b        <= b_init;
                                rx_buf   <= 16'd0;
                                timer    <= half_period - 8'd1;
                            end
                        end
                    end else if (cs_fall) begin
                        busy     <= 1'b1;
                        error    <= E_OK;
                        word_idx <= 5'd0;
                        b        <= b_init;
                        rx_buf   <= 16'd0;
                        overlen  <= 1'b0;
                        if (invalid_count) begin
                            state   <= T_BAD;
                            dout_oe <= 1'b0;
                        end else begin
                            state   <= T_RUN;
                            dout_oe <= 1'b1;
                            dout    <= cpha ? 1'b0 : tx_bit;
                        end
                    end
                end

                C_LEAD: begin
                    if (timer != 8'd0) begin
                        timer <= timer - 8'd1;
                    end else begin
                        sck_o <= !cpol;
                        timer <= half_period - 8'd1;
                        state <= C_TRAIL;
                        if (cpha)
                            dout <= tx_bit;
                        else
                            sample_cnt <= 2'd3;
                    end
                end

                C_TRAIL: begin
                    if (timer != 8'd0) begin
                        timer <= timer - 8'd1;
                    end else begin
                        sck_o <= cpol;
                        timer <= half_period - 8'd1;
                        if (cpha) begin
                            sample_cnt <= 2'd3;
                            if (last_bit && ((word_idx + 5'd1) == count))
                                state <= C_CS_HD;
                            else
                                state <= C_LEAD;
                        end else begin
                            if (word_idx == count) begin
                                dout  <= 1'b0;
                                state <= C_CS_HD;
                            end else begin
                                dout  <= tx_bit;
                                state <= C_LEAD;
                            end
                        end
                    end
                end

                C_CS_HD: begin
                    if (timer != 8'd0) begin
                        timer <= timer - 8'd1;
                    end else begin
                        cs_o  <= 1'b1;
                        dout  <= 1'b0;
                        timer <= half_period - 8'd1;
                        state <= C_CS_HI;
                    end
                end

                C_CS_HI: begin
                    if (timer != 8'd0) begin
                        timer <= timer - 8'd1;
                    end else begin
                        state <= IDLE;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        error <= E_OK;
                    end
                end

                T_RUN: begin
                    if (cs_i) begin
                        dout_oe <= 1'b0;
                        dout    <= 1'b0;
                        if (emit_hi) begin
                            state <= T_FIN;
                        end else begin
                            state <= IDLE;
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            error <= t_err;
                        end
                    end else begin
                        if (t_drive_edge)
                            dout <= (word_idx != count) ? tx_bit : 1'b0;
                        if (sck_lead && (word_idx == count))
                            overlen <= 1'b1;
                    end
                end

                T_FIN: begin
                    state <= IDLE;
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    error <= t_err;
                end

                T_BAD: begin
                    if (cs_i) begin
                        state <= IDLE;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        error <= E_COUNT;
                    end
                end

                default: begin
                    state   <= IDLE;
                    cs_o    <= 1'b1;
                    dout_oe <= 1'b0;
                    busy    <= 1'b0;
                end
            endcase
        end
    end
endmodule

`default_nettype wire
