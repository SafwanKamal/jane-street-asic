// ASIC 8N1 framed UART host port -> 8-bit register bus master.
// Framing matches live/protocol.py and live/link.v; no bus side effects until CRC passes.
// WRITE carries addr + 1..4 data bytes (staged in 4 bytes until CRC passes); READ streams 1..64 bytes.
`default_nettype none

module host_port #(
    parameter DIV       = 50,
    parameter WDOG_BITS = 16
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       rx,
    output wire       tx,
    output reg        bus_valid,
    output wire       bus_write,
    output reg  [7:0] bus_addr,
    output wire [7:0] bus_wdata,
    output reg        bus_swap_data,
    input  wire [7:0] bus_rdata,
    input  wire       bus_ready,
    output reg  [7:0] rx_errors
);
    localparam DIV_W = (DIV > 2) ? $clog2(DIV) : 2;
    localparam [DIV_W-1:0] DIV_MAX  = DIV - 1;
    localparam [DIV_W-1:0] DIV_HALF = (DIV / 2) - 1;
    localparam [DIV_W-1:0] DIV_ONE  = {{(DIV_W-1){1'b0}}, 1'b1};
    localparam [WDOG_BITS-1:0] WDOG_ONE = {{(WDOG_BITS-1){1'b0}}, 1'b1};

    localparam [1:0] OP_ID    = 2'd0,
                     OP_WRITE = 2'd1,
                     OP_READ  = 2'd2,
                     OP_INV   = 2'd3;
    localparam [1:0] ST_OK    = 2'd0,
                     ST_CRC   = 2'd1,
                     ST_BAD   = 2'd2;

    // Bit [3]: exec/TX (WRITE, SEND); bit [2]: RX CRC-covered states (TAG..BODY).
    localparam [3:0] SYNC  = 4'd0,
                     MAGIC = 4'd1,
                     LOW   = 4'd2,
                     HIGH  = 4'd3,
                     TAG   = 4'd4,
                     OP    = 4'd5,
                     LEN   = 4'd6,
                     BODY  = 4'd7,
                     WRITE = 4'd8,
                     SEND  = 4'd9;

    // Two-flop input synchronizer and 8N1 UART receiver.
    reg [1:0]       rx_sync;
    reg [DIV_W-1:0] rx_timer;
    reg [3:0]       rx_bitno;
    reg [7:0]       shift;
    reg             valid, framing;

    wire rx_tick = (rx_timer == {DIV_W{1'b0}});

    always @(posedge clk) begin
        if (!rst_n) begin
            rx_sync  <= 2'b11;
            rx_bitno <= 4'd0;
            valid    <= 1'b0;
            framing  <= 1'b0;
        end else begin
            rx_sync <= {rx_sync[0], rx};
            valid   <= 1'b0;
            framing <= 1'b0;
            if (rx_bitno == 4'd0) begin
                if (!rx_sync[1])
                    rx_bitno <= 4'd1;
            end else if (rx_tick) begin
                if (rx_bitno == 4'd1 && rx_sync[1])
                    rx_bitno <= 4'd0;
                else if (rx_bitno == 4'd10) begin
                    valid    <= rx_sync[1];
                    framing  <= !rx_sync[1];
                    rx_bitno <= 4'd0;
                end else
                    rx_bitno <= rx_bitno + 4'd1;
            end
        end
    end

    always @(posedge clk) begin
        if (rx_bitno == 4'd0)
            rx_timer <= DIV_HALF;
        else if (!rx_tick)
            rx_timer <= rx_timer - DIV_ONE;
        else begin
            rx_timer <= DIV_MAX;
            if (rx_bitno != 4'd1 && rx_bitno != 4'd10)
                shift <= {rx_sync[1], shift[7:1]};
        end
    end

    // CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), shared by RX and TX.
    function [15:0] crc16;
        input [15:0] old;
        input [7:0]  data;
        integer i;
        reg [15:0] c;
        begin
            c = old ^ {data, 8'h00};
            for (i = 0; i < 8; i = i + 1)
                c = {c[14:0], 1'b0} ^ (c[15] ? 16'h1021 : 16'h0000);
            crc16 = c;
        end
    endfunction

    reg [3:0]           state;
    reg [7:0]           wbuf0, wbuf1, wbuf2, wbuf3; // 4-byte FIFO staging register (32 FFs)
    reg [7:0]           tag;
    reg [1:0]           opcode, code;
    reg [6:0]           cnt;       // RX body bytes left / WRITE bytes left / TX body bytes left
    reg [2:0]           bidx;      // RX body index (sat 6) / WRITE align (to 5) / TX phase (0..7)
    reg                 crc_ok;    // Low CRC byte match flag
    reg [15:0]          check;
    reg [WDOG_BITS-1:0] watchdog;

    reg [8:0]           serial;    // {data[7:0], start=0}; shifts in 1s for stop bit & idle
    reg [DIV_W-1:0]     tx_div;
    reg [3:0]           tx_bits;

    assign tx        = serial[0];
    assign bus_write = (state == WRITE);
    assign bus_wdata = wbuf0;

    wire       tx_busy     = (tx_bits != 4'd0);
    wire       tx_tick     = (tx_div == {DIV_W{1'b0}});
    wire       send_read   = (bidx == 3'd5) && (opcode == OP_READ);
    wire       tx_load     = (state == SEND) && !tx_busy && (!send_read || (bus_valid && bus_ready));
    wire       cnt_one     = (cnt == 7'd1);

    // "AGG1": cnt counts down 4 -> 3 -> 2 -> 1
    wire [7:0] id_byte     = (cnt[1:0] == 2'd0) ? 8'h41 :
                             (cnt[1:0] == 2'd1) ? 8'h31 : 8'h47;
    wire [7:0] tx_hdr      = bidx[0] ? 8'ha5 : 8'h5a;
    wire [7:0] tx_meta     = bidx[0] ? {6'd0, code} : tag;
    wire [7:0] tx_body     = bidx[0] ? ((opcode == OP_READ) ? bus_rdata : id_byte) : {1'b0, cnt};
    wire [7:0] tx_crc      = bidx[0] ? check[15:8] : check[7:0];
    wire [7:0] tx_byte     = bidx[2] ? (bidx[1] ? tx_crc : tx_body)
                                     : (bidx[1] ? tx_meta : tx_hdr);
    wire [7:0] tx_crc_data = bidx[2] ? tx_body : tx_meta;

    wire [7:0]  crc_in     = state[3] ? tx_crc_data : shift;
    wire [15:0] crc_next   = crc16(check, crc_in);
    wire        crc_match  = (shift == (!state[0] ? check[7:0] : check[15:8]));
    wire        rd_cnt_ok  = (wbuf3 != 8'd0) && !wbuf3[7] && !(wbuf3[6] && |wbuf3[5:0]);
    wire        len_over   = shift[7] || (shift[6] && |shift[5:0]);

    wire        rx_active  = !state[3];
    wire        rx_abort   = rx_active && (framing || (state != SYNC && &watchdog));
    wire        rx_byte    = rx_active && !rx_abort && valid;

    wire        crc_pass   = crc_ok && crc_match;
    wire        is_id      = (opcode == OP_ID)    && (bidx == 3'd0);
    wire        is_write   = (opcode == OP_WRITE) && (bidx >= 3'd2) && (bidx <= 3'd5);
    wire        is_read    = (opcode == OP_READ)  && (bidx == 3'd2) && rd_cnt_ok;

    wire        wr_align   = (state == WRITE) && (bidx != 3'd5);
    wire        wr_done    = (state == WRITE) && !wr_align && bus_valid && bus_ready;
    wire        wbuf_en    = (rx_byte && (state == BODY) && (bidx >= 3'd1) && (bidx <= 3'd4))
                           || wr_align || wr_done;

    // Predecode the swap value alongside the head byte. The controller still
    // qualifies it with the write strobe, address and staged-image status.
    // This removes a long bus_wdata -> swap_req -> scheduler path without
    // delaying a write or changing the order of consecutive bytes.
    always @(posedge clk) begin
        if (!rst_n)
            bus_swap_data <= 1'b0;
        else if (wbuf_en)
            bus_swap_data <= wbuf1 == 8'h04;
    end

    // 4-byte staging shift register (0-mux datapath)
    always @(posedge clk) begin
        if (!rst_n) begin
            wbuf0 <= 8'd0;
            wbuf1 <= 8'd0;
            wbuf2 <= 8'd0;
            wbuf3 <= 8'd0;
        end else if (wbuf_en) begin
            wbuf0 <= wbuf1;
            wbuf1 <= wbuf2;
            wbuf2 <= wbuf3;
            wbuf3 <= shift;
        end
    end

    // UART TX shifter (runs independently so RX can re-enter SYNC during final stop bit)
    always @(posedge clk) begin
        if (!rst_n) begin
            serial  <= 9'h1ff;
            tx_bits <= 4'd0;
        end else if (tx_busy) begin
            if (tx_tick) begin
                tx_bits <= tx_bits - 4'd1;
                serial  <= {1'b1, serial[8:1]};
            end
        end else if (tx_load) begin
            serial  <= {tx_byte, 1'b0};
            tx_bits <= 4'd10;
        end
    end
    always @(posedge clk) begin
        if (tx_busy && !tx_tick)
            tx_div <= tx_div - DIV_ONE;
        else
            tx_div <= DIV_MAX;
    end

    // Watchdog
    always @(posedge clk) begin
        if (!rst_n || rx_abort || rx_byte)
            watchdog <= {WDOG_BITS{1'b0}};
        else if (rx_active && state != SYNC)
            watchdog <= watchdog + WDOG_ONE;
    end

    // Saturating error counter
    wire rx_err = rx_abort
               || (rx_byte && (state == LEN)  && len_over)
               || (rx_byte && (state == HIGH) && !crc_pass);
    always @(posedge clk) begin
        if (!rst_n)
            rx_errors <= 8'd0;
        else if (rx_err && !(&rx_errors))
            rx_errors <= rx_errors + 8'd1;
    end

    // Shared CRC-16 accumulator
    wire crc_init = rx_byte && ((state == MAGIC) || (state == HIGH));
    wire crc_en   = (rx_byte && state[2]) || (tx_load && (bidx[2] ^ bidx[1]));
    always @(posedge clk) begin
        if (crc_init)
            check <= 16'hffff;
        else if (crc_en)
            check <= crc_next;
    end

    // Bus address
    always @(posedge clk) begin
        if (!rst_n)
            bus_addr <= 8'd0;
        else if (rx_byte && (state == BODY) && (bidx == 3'd0))
            bus_addr <= shift;
        else if ((tx_load && send_read) || wr_done)
            bus_addr <= bus_addr + 8'd1;
    end

    // Protocol metadata registers (written before read on every frame)
    always @(posedge clk) begin
        if (rx_byte) begin
            case (state)
                TAG: tag    <= shift;
                OP:  opcode <= (shift[7:2] == 6'd0) ? shift[1:0] : OP_INV;
                LOW: crc_ok <= crc_match;
                HIGH: code  <= !crc_pass ? ST_CRC :
                               (is_id || is_read || is_write) ? ST_OK : ST_BAD;
                default: ;
            endcase
        end
    end

    // Byte counter cnt (RX body remaining / WRITE bytes remaining / TX body remaining)
    wire cnt_dec = (rx_byte && (state == BODY)) || wr_done || (tx_load && (bidx == 3'd5));
    always @(posedge clk) begin
        if (rx_byte && (state == LEN))
            cnt <= shift[6:0];
        else if (cnt_dec)
            cnt <= cnt - 7'd1;
        else if (rx_byte && (state == HIGH) && crc_pass) begin
            if (is_id)
                cnt[2] <= 1'b1;         // cnt is 0 -> becomes 4
            else if (is_write)
                cnt[2:0] <= bidx - 3'd1; // cnt is 0 -> becomes 1..4
            else if (is_read)
                cnt <= wbuf3[6:0];
        end
    end

    // Phase / body index counter bidx
    always @(posedge clk) begin
        if (rx_byte && (state == LEN))
            bidx <= 3'd0;
        else if (rx_byte && (state == BODY)) begin
            if (bidx != 3'd6) bidx <= bidx + 3'd1;
        end else if (rx_byte && (state == HIGH)) begin
            if (!(crc_pass && is_write)) bidx <= 3'd0;
        end else if (wr_align)
            bidx <= bidx + 3'd1;
        else if (wr_done && cnt_one)
            bidx <= 3'd0;
        else if (tx_load) begin
            if (bidx == 3'd4)
                bidx <= (cnt == 7'd0) ? 3'd6 : 3'd5;
            else if (bidx == 3'd5) begin
                if (cnt_one) bidx <= 3'd6;
            end else
                bidx <= bidx + 3'd1;
        end
    end

    // Main FSM & bus_valid
    always @(posedge clk) begin
        if (!rst_n) begin
            state     <= SYNC;
            bus_valid <= 1'b0;
        end else begin
            if (state == SEND) begin
                if (!tx_busy) begin
                    if (send_read && !bus_valid)
                        bus_valid <= 1'b1;
                    else if (tx_load) begin
                        bus_valid <= 1'b0;
                        if (bidx == 3'd7)
                            state <= SYNC;
                    end
                end
            end else if (state == WRITE) begin
                if (!wr_align) begin
                    if (!bus_valid)
                        bus_valid <= 1'b1;
                    else if (bus_ready) begin
                        bus_valid <= 1'b0;
                        if (cnt_one)
                            state <= SEND;
                    end
                end
            end else if (rx_abort) begin
                state <= SYNC;
            end else if (rx_byte) begin
                case (state)
                    SYNC:  if (shift == 8'ha5) state <= MAGIC;
                    MAGIC: if (shift == 8'h5a) state <= TAG;
                           else if (shift != 8'ha5) state <= SYNC;
                    TAG:   state <= OP;
                    OP:    state <= LEN;
                    LEN:   state <= len_over ? SYNC : ((shift[6:0] == 7'd0) ? LOW : BODY);
                    BODY:  if (cnt_one) state <= LOW;
                    LOW:   state <= HIGH;
                    HIGH:  state <= (crc_pass && is_write) ? WRITE : SEND;
                    default: state <= SYNC;
                endcase
            end
        end
    end
endmodule
