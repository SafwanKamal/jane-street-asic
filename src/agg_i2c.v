// Compact I2C controller and 16-byte register-file target for a 50 MHz clock.
// Both roles share one byte engine that runs on the observed, filtered bus.
// Behaviour, timing and integration rules: docs/agg-i2c.md
`default_nettype none

module agg_i2c (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       enable,      // 0 aborts and releases both lines
    input  wire       start,       // controller only, taken while idle
    input  wire       target,
    input  wire       fast,        // 0: 100 kHz, 1: 400 kHz
    input  wire [6:0] address,
    input  wire [4:0] wlen,
    input  wire [4:0] rlen,
    input  wire [7:0] tx_data,     // combinational from tx_index
    output wire [3:0] tx_index,
    output wire [7:0] rx_data,
    output wire [3:0] rx_index,
    output reg        rx_valid,
    input  wire       scl_i,       // already synchronized
    input  wire       sda_i,
    output reg        scl_low,     // 1 pulls the line low, 0 releases it
    output reg        sda_low,
    output reg        busy,
    output reg        done,
    output reg  [2:0] error
);
    localparam [2:0] IDLE  = 3'd0,  // target: also ignoring until START or STOP
                     FREE  = 3'd1,  // line high time before START or repeated START
                     START = 3'd2,  // START seen or driven, waiting for SCL low
                     BYTE  = 3'd3,  // eight data bits and an acknowledge
                     STOP  = 3'd4,
                     CHECK = 3'd5;  // SDA must be high after STOP
    localparam [2:0] E_ADDR = 3'd1, E_DATA = 3'd2, E_TIME = 3'd3, E_BUS = 3'd4;

    // Clocks after an observed SCL edge. Pads add about nine to each phase.
    localparam [7:0] HOLD = 8'd8;
    wire [7:0] t_low  = fast ? 8'd60 : 8'd242;
    wire [7:0] t_high = fast ? 8'd48 : 8'd242;

    // ---- Input filter: 4 equal samples on SCL, 8 on SDA -------------------
    // Spikes up to 50 ns are dropped. The extra SDA delay keeps a data change
    // near the SCL falling edge from looking like START or STOP.
    reg       scl, sda, scl_q, sda_q;
    reg [1:0] scl_n;
    reg [2:0] sda_n;
    always @(posedge clk) begin
        if (!rst_n) begin
            {scl, sda, scl_q, sda_q} <= 4'b1111;
            scl_n <= 2'd0;
            sda_n <= 3'd0;
        end else begin
            scl_n <= (scl_i == scl) ? 2'd0 : scl_n + 2'd1;
            sda_n <= (sda_i == sda) ? 3'd0 : sda_n + 3'd1;
            if (scl_i != scl && &scl_n) scl <= scl_i;
            if (sda_i != sda && &sda_n) sda <= sda_i;
            scl_q <= scl;
            sda_q <= sda;
        end
    end
    wire rise     = scl && !scl_q;
    wire fall     = !scl && scl_q;
    wire start_on = scl && scl_q && sda_q && !sda;
    wire stop_on  = scl && scl_q && !sda_q && sda;

    // ---- Shared state -----------------------------------------------------
    reg [2:0]  state;
    reg [20:0] cnt;    // since the last SCL edge or timed step
    reg [7:0]  sh;
    reg [3:0]  bitn;   // 0..7 data, 8 acknowledge; STOP attempts in STOP/CHECK
    reg [4:0]  n;      // byte index; target register pointer
    reg        tx;     // this byte's data bits are ours
    reg        first;  // address byte
    reg        rd;     // controller: read phase
    reg        flag;   // controller: START sent; target: next byte is the pointer

    // Qualified by scl_q because cnt is still stale in the edge cycle itself.
    wire at_low    = !scl && !scl_q && cnt[7:0] == t_low;
    wire at_high   = scl && scl_q && cnt[7:0] == t_high;
    wire at_hold   = !scl && !scl_q && cnt[7:0] == HOLD;
    wire timed_out = cnt[20] && cnt[18];    // 26.2 ms
    wire mid_byte  = state == BYTE && bitn != 4'd0;

    assign tx_index = n[3:0];
    assign rx_index = n[3:0];
    assign rx_data  = sh;

    task finish(input [2:0] code);
        begin
            state   <= IDLE;
            scl_low <= 1'b0;
            sda_low <= 1'b0;
            busy    <= 1'b0;
            done    <= busy;
            error   <= code;
        end
    endtask

    always @(posedge clk) begin
        done     <= 1'b0;
        rx_valid <= 1'b0;
        cnt      <= (scl != scl_q) ? 21'd0 : cnt + 21'd1;
        if (!rst_n || !enable) begin
            state   <= IDLE;
            cnt     <= 21'd0;
            sh      <= 8'd0;
            bitn    <= 4'd0;
            n       <= 5'd0;
            {tx, first, rd, flag} <= 4'd0;
            scl_low <= 1'b0;
            sda_low <= 1'b0;
            busy    <= 1'b0;
            error   <= 3'd0;
        end else begin
            if (rx_valid) n <= n + 5'd1;

            // Controller clock. Stretching holds the count at the low phase.
            if (state != IDLE && !target) begin
                if (fall) scl_low <= 1'b1;
                if (at_low) scl_low <= 1'b0;
                if (at_high && (state == START || state == BYTE)) scl_low <= 1'b1;
            end

            case (state)
                IDLE: if (start && !target) begin
                    state <= FREE;
                    cnt   <= 21'd0;
                    bitn  <= 4'd0;
                    n     <= 5'd0;
                    rd    <= wlen == 5'd0 && rlen != 5'd0;
                    flag  <= 1'b0;
                    busy  <= 1'b1;
                    error <= 3'd0;
                end

                FREE: if (at_high) begin
                    cnt <= 21'd0;
                    if (sda) begin
                        state   <= START;
                        sda_low <= 1'b1;
                        sh      <= {address, rd};
                        tx      <= 1'b1;
                        first   <= 1'b1;
                        flag    <= 1'b1;
                    end else begin
                        // Before the first START this is recovery, later a fault.
                        state   <= STOP;
                        scl_low <= 1'b1;
                        if (flag) error <= E_BUS;
                    end
                end

                START: if (fall) state <= BYTE;

                BYTE: begin
                    if (at_hold)
                        sda_low <= bitn[3] ? !tx && (target || n != rlen) : tx && !sh[7];
                    if (rise) begin
                        sh <= {sh[6:0], sda};
                        if (tx && !bitn[3] && sh[7] != sda) finish(E_BUS);
                    end
                    if (fall) begin
                        bitn <= bitn[3] ? 4'd0 : bitn + 4'd1;
                        if (bitn == 4'd7 && !tx) begin
                            if (!first && !(target && flag))
                                rx_valid <= 1'b1;
                            else if (!first) begin
                                n    <= {1'b0, sh[3:0]};
                                flag <= 1'b0;
                            end else if (sh[7:1] == address)
                                busy <= 1'b1;
                            else
                                finish(3'd0);
                        end
                        if (bitn[3]) begin    // sh[0] is the acknowledge, 0 = ACK
                            first <= 1'b0;
                            if (target) begin
                                if (first) begin
                                    tx   <= sh[1];
                                    flag <= !sh[1];
                                end
                                if (first ? sh[1] : tx) begin
                                    if (sh[0]) state <= IDLE;
                                    else begin
                                        sh <= tx_data;
                                        n  <= n + 5'd1;
                                    end
                                end
                            end else if (tx && sh[0]) begin
                                state <= STOP;
                                error <= first ? E_ADDR : E_DATA;
                            end else if (rd) begin
                                tx <= 1'b0;
                                if (first) n <= 5'd0;
                                else if (n == rlen) state <= STOP;
                            end else if (n != wlen) begin
                                sh <= tx_data;
                                n  <= n + 5'd1;
                            end else begin
                                rd    <= 1'b1;
                                state <= (rlen != 5'd0) ? FREE : STOP;
                            end
                        end
                    end
                end

                STOP: begin
                    if (at_hold) sda_low <= 1'b1;
                    if (at_high) begin
                        sda_low <= 1'b0;
                        cnt     <= 21'd0;
                        state   <= CHECK;
                    end
                end

                CHECK: if (at_high) begin
                    cnt  <= 21'd0;
                    bitn <= bitn + 4'd1;
                    if (sda) begin
                        bitn <= 4'd0;
                        if (flag) finish(error);
                        else state <= FREE;
                    end else if (bitn[3]) finish(E_BUS);
                    else begin                // up to nine clocks free SDA
                        state   <= STOP;
                        scl_low <= 1'b1;
                    end
                end

                default: finish(E_BUS);
            endcase

            if (target) begin
                if (start_on || stop_on) begin
                    sda_low <= 1'b0;
                    if (stop_on || mid_byte) finish(mid_byte ? E_BUS : 3'd0);
                    if (start_on) begin
                        state <= START;
                        tx    <= 1'b0;
                        first <= 1'b1;
                    end
                    bitn <= 4'd0;
                end
                if (timed_out && !scl_q && (busy || state != IDLE)) finish(E_TIME);
            end else if (timed_out && state != IDLE)
                finish(scl ? E_BUS : E_TIME);
        end
    end
endmodule

`default_nettype wire
