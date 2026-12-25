// One serial link engine for SPI and I2C, controller and target, at 50 MHz.
// It replaces agg_spi and agg_i2c. The mode only selects what clocks the
// datapath: an SCK edge or timer tick for SPI, a filtered SCL edge for I2C.
// Sharing map, timing and integration rules: docs/agg-link.md
`default_nettype none

module agg_link (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,     // 0 aborts without done and releases outputs
    input  wire        start,      // controller only, taken while idle
    input  wire        target,
    input  wire        i2c,        // change only while enable=0
    input  wire        cpol,
    input  wire        cpha,
    input  wire        lsb,
    input  wire        fast,       // I2C: 0 is 100 kHz, 1 is 400 kHz
    input  wire [7:0]  rate,       // SPI half period (min 5), I2C address [6:0]
    input  wire [4:0]  wlen,       // SPI words, I2C write bytes
    input  wire [4:0]  rlen,       // I2C read bytes
    input  wire [3:0]  bits_m1,    // SPI word width minus one
    input  wire [7:0]  tx_data,    // combinational from tx_index
    output wire [3:0]  tx_index,
    output wire [7:0]  rx_data,    // rx_data and rx_index: only with rx_valid
    output wire [3:0]  rx_index,
    output reg         rx_valid,
    input  wire        sck_i,      // SCK or SCL, already synchronized
    input  wire        cs_i,
    input  wire        di,
    input  wire        sda_i,
    output wire        sck_o,
    output wire        cs_o,
    output wire        dout,
    output wire        dout_oe,
    output wire        scl_low,
    output wire        sda_low,
    output reg         busy,
    output reg         done,
    output reg  [2:0]  error,
    input  wire        poll_gap,   // between controller polls, no change to idle outputs
    input  wire        tick_mode,  // with enable=0: elapsed counts every clock
    input  wire        tick_clear, // with tick_mode: elapsed returns to zero
    output wire [20:0] elapsed
);
    // DATA moves bits in both modes. Bit 2 marks I2C states ended by the timer.
    localparam [2:0] IDLE  = 3'd0,
                     DATA  = 3'd3,
                     START = 3'd2,  // I2C: START seen or driven, wait for SCL low
                     FREE  = 3'd4,  // I2C: line high time before START
                     STOP  = 3'd5,
                     CHECK = 3'd7,  // I2C: SDA must be high after STOP
                     FLUSH = 3'd1,  // SPI target: high byte leaves before done
                     BAD   = 3'd2,  // SPI target: selected with invalid count
                     GAP   = 3'd4;  // SPI controller: CS high before done
    localparam [2:0] E_COUNT = 3'd1, E_SHORT = 3'd2, E_LONG = 3'd3, E_RATE = 3'd4;
    localparam [2:0] E_ADDR = 3'd1, E_DATA = 3'd2, E_TIME = 3'd3, E_BUS = 3'd4;

    // ---- I2C input filter: 4 equal samples on SCL, 8 on SDA ---------------
    // It runs while disabled, so enabling never fabricates an edge.
    reg       scl, sda, scl_q, sda_q;
    reg [1:0] scl_n;
    reg [2:0] sda_n;
    always @(posedge clk) begin
        if (!rst_n) begin
            {scl, sda, scl_q, sda_q} <= 4'b1111;
            scl_n <= 2'd0;
            sda_n <= 3'd0;
        end else begin
            scl_n <= (sck_i == scl) ? 2'd0 : scl_n + 2'd1;
            sda_n <= (sda_i == sda) ? 3'd0 : sda_n + 3'd1;
            if (&scl_n && sck_i != scl) scl <= sck_i;
            if (&sda_n && sda_i != sda) sda <= sda_i;
            scl_q <= scl;
            sda_q <= sda;
        end
    end
    wire rise     = i2c && scl && !scl_q;
    wire fall     = i2c && !scl && scl_q;
    wire scl_lo   = i2c && !scl && !scl_q;
    wire scl_hi   = scl && scl_q;
    wire start_on = i2c && target && scl_hi && sda_q && !sda;
    wire stop_on  = i2c && target && scl_hi && !sda_q && sda;

    // ---- Shared state -----------------------------------------------------
    reg [2:0]  state;
    reg [20:0] cnt;    // SPI: 1..rate per half period; I2C: since SCL edge
    reg [4:0]  n;      // word or byte cursor, I2C target register pointer
    reg [3:0]  col;    // bit within the word, 8 is the I2C acknowledge
    reg [15:0] store;  // received bits by position, [15] is the acknowledge
    reg        hi;     // rx_data is the high byte of a wide word
    reg        clk_r;  // SPI: SCK is active; I2C: SCL pulled low
    reg        dat_r;  // SPI: data out; I2C: SDA pulled low
    // One flop, two meanings. The I2C ones are only read after START.
    reg        own;    // I2C: data bits are ours; SPI target: extra clock
                       // seen; SPI controller: output enable
    reg        first;  // I2C: address byte; SPI: no SCK edge yet
    reg        rd;     // I2C: read phase, target: address matches so far;
                       // SPI: previous sck_i
    reg        flag;   // I2C: START sent, target: next byte is the pointer;
                       // SPI: previous cs_i

    wire idle = state == IDLE;
    wire data = state == DATA;
    wire spi_data = data && !i2c;
    wire i2c_data = data && i2c;

    // ---- Bit position, byte cursor and transmit bit -----------------------
    wire       wide   = bits_m1[3] && !i2c;
    wire [3:0] top    = i2c ? 4'd7 : bits_m1;
    wire [3:0] pos    = (lsb && !i2c) ? col : top - col;
    wire       last   = col == top;
    wire       at_end = n == ((i2c && rd) ? rlen : wlen);
    wire [3:0] n_prev = n[3:0] - 4'd1;
    wire [7:0] tx_byte = (i2c && first) ? {rate[6:0], rd} : tx_data;
    wire       tx_bit = tx_byte[pos[2:0]];

    assign tx_index = wide ? {n[2:0], pos[3]} : n[3:0];
    assign rx_index = wide ? {n_prev[2:0], hi} : n_prev;
    assign rx_data  = hi ? store[15:8] : store[7:0];
    assign elapsed  = cnt;

    // ---- Shared timer compare ---------------------------------------------
    wire [7:0] period = !i2c ? rate : !fast ? 8'd242 : scl ? 8'd48 : 8'd60;
    wire tick      = cnt[7:0] == period;
    wire at_low    = tick && scl_lo;
    wire at_high   = tick && scl_hi;
    wire at_hold   = scl_lo && cnt[7:0] == 8'd8;
    wire timed_out = i2c && cnt[20] && cnt[18] &&       // 26.2 ms
                     (target ? !scl_q && (busy || !idle) : !idle);

    // ---- SPI clocking: the same edge rule for own and foreign SCK ---------
    wire bad_count = wlen == 5'd0 || wlen > (wide ? 5'd8 : 5'd16);
    wire bad_rate  = rate < 8'd5;
    wire go        = idle && !i2c && (target ? flag && !cs_i : start);
    wire go_ok     = go && !bad_count && (target || !bad_rate);
    wire active    = target ? rd != cpol : clk_r;
    wire edge_on   = spi_data && (target ? sck_i != rd && !cs_i : tick);
    wire phase     = active ^ cpha;
    wire launch    = edge_on && phase;
    // Own SCK is sampled three clocks after its edge: one output register and
    // two input flops. The half period of at least 5 always leaves room.
    wire spi_sample = spi_data && !at_end &&
                      (target ? edge_on && !phase : phase && !first && cnt[7:0] == 8'd3);
    wire more_rx   = rx_valid && wide && !hi;

    // ---- Shared events ----------------------------------------------------
    wire sample    = spi_sample || (i2c_data && rise);
    wire bit_end   = spi_sample || (i2c_data && fall);
    wire word_end  = bit_end && last;
    wire ack_end   = i2c_data && fall && col[3];
    wire i2c_skip  = i2c && (first || (target && flag)); // address or pointer
    wire counted   = word_end && !i2c_skip;
    wire differs   = i2c_data && rise && !col[3] && tx_bit != sda;
    wire lost      = differs && own;
    wire mid_byte  = i2c_data && col != 4'd0;
    wire nack      = store[15];

    // ---- One completion port ----------------------------------------------
    reg       finish;
    reg [2:0] code;
    always @* begin
        finish = 1'b0;
        code   = 3'd0;
        if (!i2c) begin
            case (state)
                IDLE: begin
                    finish = go && !target && !go_ok;
                    code   = bad_count ? E_COUNT : E_RATE;
                end
                BAD: begin
                    finish = cs_i;
                    code   = E_COUNT;
                end
                GAP: finish = tick;
                default: begin
                    finish = state == FLUSH || (target && cs_i && !more_rx);
                    code   = own ? E_LONG : at_end ? 3'd0 : E_SHORT;
                end
            endcase
        end else begin
            if (state == CHECK && at_high && (sda ? flag : col[3])) begin
                finish = 1'b1;
                code   = sda ? error : E_BUS;
            end
            if (lost) begin
                finish = 1'b1;
                code   = E_BUS;
            end
            if (word_end && target && first && !rd)
                finish = 1'b1;
            if (stop_on || (start_on && mid_byte)) begin
                finish = 1'b1;
                code   = mid_byte ? E_BUS : 3'd0;
            end
            if (timed_out) begin
                finish = 1'b1;
                code   = (!target && scl) ? E_BUS : E_TIME;
            end
        end
    end

    // The cursor moves after a byte. A target byte cut short still counts.
    wire cut    = i2c_data && own && !col[3] && (lost || start_on || stop_on || timed_out);
    wire freed  = i2c && state == FREE && at_high;
    wire cnt_clr = i2c ? scl != scl_q || (idle && !target) || (state[2] && at_high)
                       : idle || tick;

    assign scl_low = i2c && clk_r;
    assign sda_low = i2c && dat_r;
    assign sck_o   = (clk_r && !i2c) ^ cpol;
    assign dout    = dat_r && !i2c;
    assign cs_o    = !(spi_data && !target);
    assign dout_oe = !i2c && (target ? data : own);

    // SPI half periods count from one. An idle controller holds zero, so a
    // script resuming after a transfer starts its next delay from zero.
    always @(posedge clk) begin
        if (!rst_n)
            cnt <= 21'd0;
        else if (!poll_gap && (enable ? cnt_clr : (!tick_mode || tick_clear)))
            cnt <= {20'd0, enable && !i2c && (start || !idle)};
        else
            cnt <= cnt + 21'd1;
    end

    always @(posedge clk) begin
        if (!rst_n || !enable) begin
            state    <= IDLE;
            n        <= 5'd0;
            col      <= 4'd0;
            store    <= 16'd0;
            hi       <= 1'b0;
            rx_valid <= 1'b0;
            clk_r    <= 1'b0;
            dat_r    <= 1'b0;
            own      <= 1'b0;
            first    <= 1'b0;
            rd       <= 1'b0;
            flag     <= !rst_n || cs_i;    // CS history never stops
            busy     <= 1'b0;
            done     <= 1'b0;
            error    <= 3'd0;
        end else begin
            // Bits, words and bytes are the same in both modes.
            rx_valid <= (counted && !(i2c && own)) || more_rx;
            hi       <= more_rx;
            if (sample) store[pos] <= i2c ? sda : di;
            if (!i2c && idle) store <= 16'd0;
            if (bit_end) col <= (i2c ? col[3] : last) ? 4'd0 : col + 4'd1;
            if (counted || cut) n <= n + 5'd1;
            else if (word_end && !first) n <= {1'b0, store[3:0]};

            if (!i2c) begin
                rd    <= sck_i;
                flag  <= cs_i;
                own   <= !target || (!idle && (own || (edge_on && !active && at_end)));
                first <= idle || (first && !edge_on);
                if (idle) dat_r <= go_ok && !cpha && tx_bit;
                else if (target && cs_i) dat_r <= 1'b0;
                else if (launch) dat_r <= !at_end && tx_bit;
                if (go) begin
                    error <= 3'd0;
                    if (go_ok || target) busy <= 1'b1;
                    if (go_ok) state <= DATA;
                    else if (target) state <= BAD;
                end
                if (edge_on && !target) begin
                    clk_r <= !clk_r && !at_end;
                    if (!clk_r && at_end) state <= GAP;
                end
                if (spi_data && target && cs_i) state <= FLUSH;
            end else begin
                // Own SCL. Stretching holds the count at the low phase.
                if (!idle && !target) begin
                    if (fall) clk_r <= 1'b1;
                    if (at_low) clk_r <= 1'b0;
                    if (at_high && (state[2] ? state != STOP && !sda : 1'b1)) clk_r <= 1'b1;
                end
                if (at_hold && data)
                    dat_r <= col[3] ? !own && (target || !at_end) : own && !tx_bit;
                if (at_hold && state == STOP) dat_r <= 1'b1;

                if (idle && start && !target) begin
                    state <= FREE;
                    rd    <= wlen == 5'd0 && rlen != 5'd0;
                    flag  <= 1'b0;
                    busy  <= 1'b1;
                    error <= 3'd0;
                end
                if (freed) begin
                    if (sda) begin
                        state <= START;
                        dat_r <= 1'b1;
                        own   <= 1'b1;
                        first <= 1'b1;
                        flag  <= 1'b1;
                        n     <= 5'd0;
                    end else begin
                        // Before the first START this is recovery, later a fault.
                        state <= STOP;
                        if (flag) error <= E_BUS;
                    end
                end
                if (state == START && fall) state <= DATA;

                // The target checks its address with the arbitration compare.
                if (differs && target && first && !last) rd <= 1'b0;
                if (word_end && target) begin
                    if (first) busy <= 1'b1;
                    else flag <= 1'b0;
                end
                if (ack_end) begin
                    first <= 1'b0;
                    if (target) begin
                        if (first) begin
                            own  <= store[0];
                            flag <= !store[0];
                        end
                        if ((first ? store[0] : own) && nack) state <= IDLE;
                    end else if (own && nack) begin
                        state <= STOP;
                        error <= first ? E_ADDR : E_DATA;
                    end else if (rd) begin
                        own <= 1'b0;
                        if (!first && at_end) state <= STOP;
                    end else if (at_end) begin
                        rd    <= 1'b1;
                        state <= (rlen != 5'd0) ? FREE : STOP;
                    end
                end
                if (state == STOP && at_high) begin
                    dat_r <= 1'b0;
                    state <= CHECK;
                end
                if (state == CHECK && at_high) begin    // up to nine clocks free SDA
                    col   <= sda ? 4'd0 : col + 4'd1;
                    state <= sda ? FREE : STOP;
                end
            end

            done <= 1'b0;
            if (finish) begin
                state <= IDLE;
                clk_r <= 1'b0;
                dat_r <= 1'b0;
                busy  <= 1'b0;
                done  <= busy || !i2c;
                error <= code;
                col   <= 4'd0;
                if (!i2c) n <= 5'd0;
            end
            if (start_on || stop_on) begin
                dat_r <= 1'b0;
                col   <= 4'd0;
            end
            if (start_on) begin
                state <= START;
                own   <= 1'b0;
                first <= 1'b1;
                rd    <= 1'b1;
            end
        end
    end
endmodule

`default_nettype wire
