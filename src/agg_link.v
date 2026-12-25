// One event-action link engine: SPI and I2C, controller and target, plus lists
// of variable-width phases under one select or START/ACK/STOP framing. 50 MHz.
//
// Role-specific logic only decides WHEN something happens: the events sample,
// launch, word_end, ack_end, advance and finish. One set of actions then moves
// the clock, data, ownership, cursors and store for every role. A phase list
// and a plain SPI transfer are the same thing: the latter is a list of one
// descriptor. See docs/agg14.md for the phase words and their limits.
`default_nettype none

module agg_link (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,     // 0 aborts without done and releases outputs
    input  wire        start,      // controller only, taken while idle
    input  wire        target,
    input  wire        i2c,        // change only while enable=0
    input  wire        profile,    // run phases; controller only
    input  wire [31:0] phases,     // four {last, repeat, direction[1:0], width-1}
    input  wire        cpol,
    input  wire        cpha,
    input  wire        lsb,
    input  wire        fast,       // I2C: 0 is 100 kHz, 1 is 400 kHz
    input  wire [7:0]  rate,       // SPI half period (min 5), I2C address [6:0]
    input  wire [4:0]  wlen,       // SPI words, phase repeats, I2C write bytes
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
    // DATA moves bits in all modes. Bit 2 marks I2C states ended by the timer.
    localparam [2:0] IDLE  = 3'd0,
                     DATA  = 3'd3,
                     START = 3'd2,  // I2C: START seen or driven, wait for SCL low
                     FREE  = 3'd4,  // I2C: line high time before START
                     STOP  = 3'd5,
                     CHECK = 3'd7,  // I2C: SDA must be high after STOP
                     NEXT  = 3'd1,  // decode next control word during SCL low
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
                       // phase list: [12:8] RX and [16:13] TX byte cursors
    reg [4:0]  n;      // word or byte cursor, I2C target register pointer
    reg [3:0]  col;    // bit within the word, 8 is the I2C acknowledge
    reg [15:0] store;  // received bits by position, [15] is the acknowledge
    reg        hi;     // rx_data is the high byte of a wide word
    reg        clk_r;  // SPI: SCK is active; I2C: SCL pulled low
    reg        dat_r;  // SPI: data out; I2C: SDA pulled low
    // One flop, several meanings. The I2C ones are only read after START.
    reg        own;    // controller: data line is ours; I2C target: same;
                       // SPI target: extra clock seen
    reg        first;  // I2C: address byte; SPI: no SCK edge yet
    reg        rd;     // I2C: read phase, target: address matches so far;
                       // SPI target: previous sck_i; phase list: slot[1]
    reg        flag;   // I2C: START sent, target: next byte is the pointer;
                       // SPI target: previous cs_i; phase list: slot[0]

    wire idle = state == IDLE;
    wire data = state == DATA;
    wire spi_data = data && !i2c;
    wire i2c_data = data && i2c;

    // ---- Word descriptor: {last, repeat, direction, width-1} --------------
    // A plain SPI transfer is one repeated duplex phase.
    wire       listed = profile && !idle;
    wire       framed = profile && i2c;
    wire       native_tw = !profile && i2c;
    wire [1:0] slot   = {rd, flag} & {2{!idle}};
    wire [7:0] desc   = profile ? phases[{slot, 3'b000} +: 8] : {4'b1100, bits_m1};
    wire       final_phase = desc[7] || &slot;
    wire       drives = !desc[5];              // consume TX, own the data line
    wire       takes  = desc[5] || (!framed && !desc[4]);
    // In framed programs, 00 starts a write with a START, 01 continues
    // writing, 10 reads through a final NACK, 11 continues with ACK.
    wire       prefix = desc[5:4] == 2'd0;
    wire       transmitting = framed ? drives : own;
    wire       ack_slot = framed ? first : col[3];
    wire       in_frame = framed ? own : flag;

    // ---- Bit position, cursors and transmit bit ---------------------------
    wire       wide   = desc[3] && !native_tw;
    wire [3:0] top    = native_tw ? 4'd7 : desc[3:0];
    wire [3:0] pos    = (framed && first) ? 4'd15 : (lsb && !native_tw) ? col : top - col;
    wire       last   = col == top && !(framed && first);
    wire       at_end = n == ((native_tw && rd) ? rlen : desc[6] ? wlen : 5'd1);
    wire [4:0] rx_at  = cnt[12:8];
    wire [3:0] tx_at  = cnt[16:13];
    wire [3:0] tx_base = listed ? tx_at : wide ? {n[2:0], 1'b0} : n[3:0];
    wire [3:0] rx_prev = (listed ? rx_at[3:0] : n[3:0]) - 4'd1;
    wire [7:0] tx_byte = (native_tw && first) ? {rate[6:0], rd} : tx_data;
    wire       tx_bit = tx_byte[pos[2:0]];

    assign tx_index = tx_base + {3'd0, wide && pos[3]};
    assign rx_index = (wide && !listed) ? {rx_prev[2:0], hi} : rx_prev;
    assign rx_data  = hi ? store[15:8] : store[7:0];
    assign elapsed  = cnt;

    // ---- Shared timer compare ---------------------------------------------
    wire [7:0] period = !i2c ? rate : !fast ? 8'd242 : scl ? 8'd48 : 8'd60;
    wire tick      = cnt[7:0] == period;
    wire at_low    = tick && scl_lo;
    wire at_high   = tick && scl_hi;
    wire at_hold   = scl_lo && cnt[7:0] == 8'd8;
    // Framed profiles reserve nine timer bits for the two byte cursors.
    // 12-bit phase watchdog: 4095 clocks; native timeout remains 26.2 ms.
    wire timed_out = i2c && (framed ? (&cnt[20:17] && &cnt[7:0]) : cnt[20] && cnt[18]) &&
                     (target ? !scl_q && (busy || !idle) : !idle);

    // ---- Clock events: the same edge rule for own and foreign SCK ---------
    wire bad_count = wlen == 5'd0 || wlen > (profile ? 5'd12 : wide ? 5'd8 : 5'd16);
    wire bad_rate  = rate < 8'd5;
    wire go        = idle && !i2c && (target ? flag && !cs_i : start);
    wire go_ok     = go && !bad_count && (target || !bad_rate);
    wire active    = target ? rd != cpol : clk_r;
    wire edge_on   = spi_data && (target ? sck_i != rd && !cs_i : tick);
    wire turn      = edge_on && !target;                // own SCK moves
    wire phase     = active ^ cpha;
    // Own SCK is sampled three clocks after its edge: one output register and
    // two input flops. The half period of at least 5 always leaves room.
    wire spi_sample = spi_data && !at_end &&
                      (target ? edge_on && !phase : phase && !first && cnt[7:0] == 8'd3);
    wire more_rx   = rx_valid && wide && !hi;

    // ---- Common events ----------------------------------------------------
    wire sample    = spi_sample || (i2c_data && rise);
    wire bit_end   = spi_sample || (i2c_data && fall);
    wire word_end  = bit_end && last;
    wire launch    = edge_on && phase;
    wire shift_out = launch || (at_hold && (data || state == STOP));
    wire ack_end   = i2c_data && fall && ack_slot;
    // Push-pull changes phase before the next launch; framed words
    // stay in their current phase until their acknowledgement is sampled.
    wire advance   = (spi_data || (framed && ack_end)) && at_end && !final_phase;
    // A word that does not fit the 12 TX or 16 RX bytes is never clocked.
    wire full      = profile && col == 4'd0 &&
                     ((drives && tx_at[3] && (tx_at[2] || (wide && &tx_at[1:0]))) ||
                      (takes  && (rx_at[4] || (wide && &rx_at[3:0]))));
    wire halt      = at_end || full;

    wire i2c_skip  = native_tw && (first || (target && flag)); // address or pointer
    wire counted   = word_end && !i2c_skip;
    wire differs   = i2c_data && rise && !ack_slot && tx_bit != sda;
    wire lost      = differs && transmitting;
    wire mid_byte  = i2c_data && col != 4'd0;
    wire nack      = store[15];
    wire freed     = i2c && state == FREE && at_high;
    wire seize     = freed && sda;                       // drive START
    wire stopped   = i2c && state == STOP && at_high;
    wire checked   = i2c && state == CHECK && at_high;
    wire addressed = ack_end && target && first;
    wire refused   = ack_end && !target && transmitting && nack;
    wire turned    = !profile && ack_end && !target && !(own && nack) && rd; // peer sends next
    wire written   = !profile && ack_end && !target && !(own && nack) && !rd && at_end;
    wire overrun   = framed && full && i2c_data && !first;
    wire call      = i2c && idle && start && !target;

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
                GAP: begin
                    finish = tick;
                    code   = (profile && !at_end) ? E_COUNT : 3'd0;
                end
                default: begin
                    finish = state == FLUSH || (target && cs_i && !more_rx);
                    code   = own ? E_LONG : at_end ? 3'd0 : E_SHORT;
                end
            endcase
        end else begin
            if (checked && (sda ? in_frame : col[3])) begin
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

    // ---- Line actions -----------------------------------------------------
    // What a launch puts on the data line: a bit, an acknowledge or a STOP.
    wire spi_bit = tx_bit && drives && (idle || !at_end);
    wire respond = !transmitting && (target || !at_end || (framed && desc[4] && !final_phase));
    wire i2c_bit = state == STOP || (ack_slot ? respond : transmitting && !tx_bit);
    wire dat_on  = seize || (go_ok && !cpha && spi_bit); // no edge launches these
    wire dat_off = finish || start_on || stop_on || stopped ||
                   (!i2c && (idle ? !dat_on : target && cs_i));
    // Own SCL. Stretching holds the count at the low phase.
    wire scl_own = i2c && !idle && !target;
    wire scl_dn  = scl_own && (fall || (at_high && !(state[2] && (state == STOP || sda))));

    // The cursor moves after a byte. A target byte cut short still counts.
    wire cut     = i2c_data && transmitting && !ack_slot && (lost || start_on || stop_on || timed_out);

    assign scl_low = i2c && clk_r;
    assign sda_low = i2c && dat_r;
    assign sck_o   = (clk_r && !i2c) ^ cpol;
    assign dout    = dat_r && !i2c;
    assign cs_o    = !(spi_data && !target);
    // Release programmable D0 whenever deselected, including between polls.
    assign dout_oe = !i2c && (target ? data : own && (!profile || data));

    // ---- Timer, and byte cursors in the bits SPI timing never reaches -----
    // SPI half periods count from one. An idle controller holds zero, so a
    // script resuming after a transfer starts its next delay from zero.
    wire cnt_clr = i2c ? scl != scl_q || (idle && !target) || (state[2] && at_high)
                       : idle || tick;
    wire restart = !poll_gap && (enable ? cnt_clr : (!tick_mode || tick_clear));
    wire tx_step = word_end && drives;
    wire rx_step = (word_end && takes) || more_rx;
    // Fields must align exactly: a stretched low clock may carry from
    // bit 7 into the watchdog, never into either byte cursor.
    wire [3:0] elapsed_step = {3'b0, &cnt[7:0]};
    wire [3:0] send_step = {2'b0, tx_step && wide, tx_step && !wide};
    wire [4:0] take_step = {4'b0, rx_step};
    wire [12:0] step = listed ? {elapsed_step, send_step, take_step} : {12'd0, &cnt[7:0]};
    always @(posedge clk) begin
        if (!rst_n)
            cnt <= 21'd0;
        else begin
            cnt[7:0]  <= restart ? {7'd0, enable && !i2c && (start || !idle)}
                                 : cnt[7:0] + 8'd1;
            cnt[20:8] <= (cnt[20:8] + step) & {{4{!restart}}, {9{!restart || (listed && enable)}}};
        end
    end

    // ---- Actions ----------------------------------------------------------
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
            // Lines
            dat_r <= !dat_off && (dat_on || (shift_out ? (i2c ? i2c_bit : spi_bit) : dat_r));
            clk_r <= !finish && (turn ? !clk_r && !halt : scl_dn || (clk_r && !(scl_own && at_low)));

            // Bits, words and bytes
            rx_valid <= (counted && (native_tw ? !own : takes)) || more_rx;
            hi       <= more_rx;
            if (sample) store[pos] <= i2c ? sda : (desc[5:4] == 2'd2) ? sda_i : di;
            // Phases differ in width: drop the old word before the next one.
            if ((!i2c && idle) || (profile && shift_out && col == 4'd0 && !(framed && first))) store <= 16'd0;
            if (finish || start_on || stop_on || (checked && sda)) col <= 4'd0;
            else if (bit_end) col <= (native_tw ? col[3] : last || ack_end) ? 4'd0 : col + 4'd1;
            else if (checked) col <= col + 4'd1;         // up to nine clocks free SDA
            if (seize || advance || (finish && !i2c)) n <= 5'd0;
            else if (counted || cut) n <= n + 5'd1;
            else if (word_end && !first) n <= {1'b0, store[3:0]};

            // Ownership and context
            if (!i2c) begin
                if (target) own <= !idle && (own || (edge_on && !active && at_end));
                else if (idle || launch || !profile) own <= drives;
                first <= idle || (first && !edge_on);
                {rd, flag} <= profile ? slot + {1'b0, advance} : {sck_i, cs_i};
            end else if (profile) begin
                {rd, flag} <= slot + {1'b0, advance};
                if (idle) own <= 1'b0;
                else if (seize) own <= 1'b1;
                if (idle || seize || ack_end) first <= 1'b0;
                else if (word_end) first <= 1'b1;
            end else begin
                if (start_on || turned) own <= 1'b0;
                else if (seize) own <= 1'b1;
                else if (addressed) own <= store[0];

                if (start_on || seize) first <= 1'b1;
                else if (ack_end) first <= 1'b0;

                // The target checks its address with the arbitration compare.
                if (start_on || written) rd <= 1'b1;
                else if (call) rd <= wlen == 5'd0 && rlen != 5'd0;
                else if (differs && target && first && !last) rd <= 1'b0;

                if (seize) flag <= 1'b1;
                else if (addressed) flag <= !store[0];
                else if (call || (word_end && target && !first)) flag <= 1'b0;
            end

            // Sequence
            if (start_on) state <= START;
            else if (finish) state <= IDLE;
            else if (!i2c) begin
                if (go) state <= go_ok ? DATA : BAD;
                else if (turn && !clk_r && halt) state <= GAP;
                else if (spi_data && target && cs_i) state <= FLUSH;
            end else begin
                if (call) state <= FREE;
                if (freed) state <= sda ? START : STOP;  // SDA low: recover the bus
                if (state == START && fall) state <= DATA;
                if (ack_end && target && (first ? store[0] : own) && nack) state <= IDLE;
                if (refused || (turned && !first && at_end)) state <= STOP;
                if (written) state <= (rlen != 5'd0) ? FREE : STOP;
                if (profile && ack_end && at_end && !refused) state <= final_phase ? STOP : NEXT;
                if (profile && state == NEXT) state <= prefix ? FREE : DATA;
                if (overrun) state <= STOP;
                if (stopped) state <= CHECK;
                if (checked) state <= sda ? FREE : STOP;
            end

            // Result
            done <= finish && (busy || !i2c);
            if (finish) busy <= 1'b0;
            else if (go || call || (word_end && i2c && target && first)) busy <= 1'b1;
            if (finish) error <= code;
            else if (go || call) error <= 3'd0;
            else if (refused) error <= (framed ? prefix : first) ? E_ADDR : E_DATA;
            else if (overrun) error <= E_COUNT;
            else if (freed && !sda && in_frame) error <= E_BUS;
        end
    end
endmodule

`default_nettype wire
