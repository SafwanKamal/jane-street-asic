`default_nettype none

`ifdef FABRIC_COMPETITION
`ifndef FABRIC_SPI_CS
`error "FABRIC_COMPETITION requires FABRIC_SPI_CS"
`endif
`endif
`ifdef FABRIC_ETH
`ifndef FABRIC_STREAM_RX
`error "FABRIC_ETH requires FABRIC_STREAM_RX"
`endif
`endif
`ifdef FABRIC_BANKS
`ifndef FABRIC_LONG
`error "FABRIC_BANKS requires FABRIC_LONG"
`endif
`ifdef FABRIC_COMPETITION
`error "FABRIC_BANKS and FABRIC_COMPETITION are mutually exclusive"
`endif
`endif

module wire_engine (
    input  wire       clk, rst_n,
`ifdef FABRIC_COMPETITION
    input  wire       image_bank, swap_pair, begin_pair, stage_word,
    input  wire [15:0] stage_data,
    output wire       fits_half, stage_full, stage_rx, stage_tx,
`endif
`ifdef FABRIC_SPI_CS
    input  wire       cancel,
`endif
`ifdef FABRIC_STREAM_RX
    // Control 27 clears lane 0 into streaming mode. Only there does LOOP
    // exist. The route grants another FIFO slot with MORE. EMIT publishes
    // `result` as one received byte while the program loops back.
    input  wire       stream_clear, more,
    output wire       emit,
`endif
`ifdef FABRIC_SHARED_STORE
    // The aggregator's port_store owns the macro and shares it with a queue.
    // It returns each fetched word on the following clock, as the macro does.
    output wire       mem_fetch, mem_store,
    output wire [7:0] mem_address,
    output wire [15:0] mem_data,
    input  wire [15:0] mem_word,
`endif
`ifdef FABRIC_BANKS
    // Dual 32-word program banks (words 0..31 and 32..63). Host stages into
    // the inactive bank while the active bank runs, then swaps when idle.
    input  wire        bank_clear,
    input  wire        bank_stream_clear,
    input  wire        bank_write,
    input  wire [15:0] bank_wdata,
    input  wire        bank_swap,
    output reg         active_bank,
    output wire        bank_ready,
    output wire        bank_full,
    output wire        bank_ack,
    output wire [4:0]  exec_pc,
`endif
`ifdef FABRIC_ETH
    // 3rd sense input (e.g. RMII CRS_DV) and zero-gap byte streaming ports
    // for BSHIFT2 (0x7800..0x7FFF). Streaming RX emits payload+FCS cut-through
    // on rx_push/rx_data, then pulses rx_eof and rx_bad on RX_CHK_CRC.
    input  wire       sense2,
    input  wire [7:0] tx_data,
    input  wire       tx_valid,
    input  wire       tx_eof,
    output wire       tx_pop,
    output wire [7:0] rx_data,
    output wire       rx_push,
    output wire       rx_eof,
    output wire       rx_bad,
    input  wire       rx_ready,
`endif
    input  wire       slow_clear, response_clear, history_clear, handoff,
    output reg        reactive,
    output wire       response_ready,
    output wire [4:0] entry_index,
    input  wire [7:0] entry_data,
    input  wire       entry_valid,
    output wire       commit,
    output reg  [4:0] staged_index,
    output reg  [7:0] staged_value,
    output reg [41:0] history,
`ifdef FABRIC_LONG
    output reg [2:0] history_page,
`endif
    input  wire [1:0] sense,
    input  wire [1:0] command,
    input  wire [7:0] data,
    output reg        busy, fault,
    output reg        valid, timed_out, mismatch,
    output wire       rx_image, tx_image, exchange_image, uses_aux,
    output reg  [7:0] result,
    output reg  [2:0] pins, oe
);
    localparam CLEAR = 2'd1, APPEND = 2'd2, RUN = 2'd3;
    // Long programs and the foundry memory can be evaluated separately.
    // The default build retains the original full/overflow boundary.
`ifdef FABRIC_LONG
    localparam AW = 8;
`else
    localparam AW = 5;
`endif
`ifdef FABRIC_BANKS
    // Split the 64-word program space into two 32-word banks (0..31 and 32..63).
    localparam [AW:0] DEPTH = 32;
`else
`ifdef FABRIC_SHARED_STORE
    // Words 64..255 belong to the port queue. Programs keep words 0..63.
    localparam [AW:0] DEPTH = 64;
`else
    localparam [AW:0] DEPTH = 1 << AW;
`endif
`endif
    reg [AW:0] length, pc;  // include the end position, even at full depth
`ifdef FABRIC_SHARED_STORE
    wire [15:0] instruction = mem_word;
`elsif FABRIC_IHP_SRAM
    wire [15:0] instruction;
`else
`ifdef FABRIC_LONG
    (* ram_style = "block" *)
`endif
`ifdef FABRIC_BANKS
    reg [15:0] memory [0:63];
`else
    reg [15:0] memory [0:DEPTH-1];
`endif
    reg [15:0] instruction;
`endif
    reg [7:0] low_byte, payload;
    reg partial;
    reg slow;
    reg [12:0] remaining;
    reg [12:0] waited;
    // Only the opt-in primary receiver scales dwell and timeout limits.
    // Pin matching still runs on every rising edge of the 50 MHz clock.
    wire [12:0] duration = slow ? {instruction[9:0], 3'b111} : {3'b0, instruction[9:0]};
    reg sampled;
`ifdef FABRIC_STREAM_RX
    reg streaming;
`endif

    // Constant drives never shift. Use that encoding space for input operations.
    localparam WAIT_LEVEL = 2'd0, SAMPLE = 2'd1, EXPECT = 2'd2;
    // Classify complete words on APPEND. Exchanges must release the wire
    // before listening and may never drive it again in the same transaction.
    reg has_sample, has_drive, has_input, has_wait, bad_exchange, has_aux;
    wire complete = !fault && !partial && length != 0 && !(slow && has_drive);
    assign response_ready = reactive && complete;
    // Remember just the first drive selector, without adding a store port.
    // On an exchange the first word is necessarily a drive.
    reg [1:0] first_source;
`ifdef FABRIC_COMPETITION
    // The two halves exchange roles in one cycle. Classify shadow words
    // with exactly the same rules as the ordinary byte loader.
    reg [7:0] shadow_length;
    reg [7:0] shadow_class;
    wire [7:0] active_class = {first_source, has_sample, has_drive, has_input,
                               has_wait, bad_exchange, has_aux};
    function [7:0] classify;
        input [7:0] prior;
        input [7:0] high;
        input first;
        begin
            classify = prior;
            if (first)
                classify[7:6] = high[7:6];
`ifdef FABRIC_ETH
            if (!high[7] && high[5] && high[7:2] != 6'b011110) begin
                classify[3] = 1;
                if (high[4:3] == WAIT_LEVEL)
                    classify[2] = 1;
                if (high[2] || (high[4:3] == SAMPLE && !prior[2]))
                    classify[1] = 1;
                if (high[4:3] == SAMPLE || high[7:2] == 6'b011111)
                    classify[5] = 1;
            end else begin
                classify[4] = 1;
                if (high[4])
                    classify[0] = 1;
                if (prior[3])
                    classify[1] = 1;
            end
`else
            if (!high[7] && high[5]) begin
                classify[3] = 1;
                if (high[4:3] == WAIT_LEVEL)
                    classify[2] = 1;
                if (high[2] || (high[4:3] == SAMPLE && !prior[2]))
                    classify[1] = 1;
                if (high[4:3] == SAMPLE)
                    classify[5] = 1;
            end else begin
                classify[4] = 1;
                if (high[4])
                    classify[0] = 1;
                if (prior[3])
                    classify[1] = 1;
            end
`endif
        end
    endfunction
`ifdef FABRIC_STREAM_RX
    // Keep streaming lanes out of the staged pair until that path is verified.
    assign fits_half = complete && !slow && !reactive && !streaming && length <= 128;
`else
    assign fits_half = complete && !slow && !reactive && length <= 128;
`endif
    assign stage_full = shadow_length[7];
    assign stage_rx = shadow_class[5] && !shadow_class[4];
    assign stage_tx = shadow_length != 0 && (!shadow_class[3] ||
                      (shadow_class[5:4] == 3 && shadow_class[1:0] == 0));
    always @(posedge clk) begin
        if (!rst_n || begin_pair) begin
            shadow_length <= 0;
            shadow_class <= 0;
        end else if (swap_pair) begin
            shadow_length <= length[7:0];
            shadow_class <= active_class;
        end else if (stage_word) begin
            shadow_length <= shadow_length + 1'b1;
            shadow_class <= classify(shadow_class, stage_data[15:8], shadow_length == 0);
        end
    end
`else
`ifdef FABRIC_BANKS
    reg [5:0] shadow_length;
    reg [7:0] shadow_class;
`ifdef FABRIC_STREAM_RX
    reg shadow_streaming;
`endif
    wire [7:0] active_bank_class = {first_source, has_sample, has_drive, has_input,
                                    has_wait, bad_exchange, has_aux};
    function [7:0] bank_classify;
        input [7:0] prior;
        input [7:0] high;
        input first;
        begin
            bank_classify = prior;
            if (first)
                bank_classify[7:6] = high[7:6];
`ifdef FABRIC_ETH
            if (!high[7] && high[5] && high[7:2] != 6'b011110) begin
                bank_classify[3] = 1;
                if (high[4:3] == WAIT_LEVEL)
                    bank_classify[2] = 1;
                if (high[2] || (high[4:3] == SAMPLE && !prior[2]))
                    bank_classify[1] = 1;
                if (high[4:3] == SAMPLE || high[7:2] == 6'b011111)
                    bank_classify[5] = 1;
            end else begin
                bank_classify[4] = 1;
                if (high[4])
                    bank_classify[0] = 1;
                if (prior[3])
                    bank_classify[1] = 1;
            end
`else
            if (!high[7] && high[5]) begin
                bank_classify[3] = 1;
                if (high[4:3] == WAIT_LEVEL)
                    bank_classify[2] = 1;
                if (high[2] || (high[4:3] == SAMPLE && !prior[2]))
                    bank_classify[1] = 1;
                if (high[4:3] == SAMPLE)
                    bank_classify[5] = 1;
            end else begin
                bank_classify[4] = 1;
                if (high[4])
                    bank_classify[0] = 1;
                if (prior[3])
                    bank_classify[1] = 1;
            end
`endif
        end
    endfunction
    assign bank_ready = shadow_length != 0;
    assign bank_full = shadow_length[5];
    assign exec_pc = pc[4:0];
    always @(posedge clk) begin
        if (rst_n && !busy && bank_swap)
            first_source <= shadow_class[7:6];
        else if (rst_n && !busy && !fault && command == APPEND && partial && length == 0)
            first_source <= data[7:6];
    end
`else
    always @(posedge clk)
        if (rst_n && !busy && !fault && command == APPEND && partial && length == 0)
            first_source <= data[7:6];
`endif
`endif
    wire first_bit = first_source[1] ? (first_source[0] ? data[7] : data[0]) : first_source[0];
    assign rx_image = !reactive && complete && has_sample && !has_drive;
    assign tx_image = !reactive && complete && !has_input;
    assign exchange_image = !reactive && complete && has_drive && has_sample && !bad_exchange && !has_aux;
    assign uses_aux = !reactive && has_aux;
    always @(posedge clk) begin
        if (!rst_n || (!busy && command == CLEAR)) begin
            reactive <= rst_n && response_clear;
            slow <= rst_n && slow_clear && !response_clear;
`ifdef FABRIC_STREAM_RX
            streaming <= rst_n && stream_clear && !slow_clear && !response_clear;
`endif
            has_sample <= 0;
            has_drive <= 0;
            has_input <= 0;
            has_wait <= 0;
            bad_exchange <= 0;
            has_aux <= 0;
`ifdef FABRIC_BANKS
        end else if (!busy && bank_swap) begin
`ifdef FABRIC_STREAM_RX
            streaming <= shadow_streaming;
`endif
            {has_sample, has_drive, has_input, has_wait,
             bad_exchange, has_aux} <= shadow_class[5:0];
`endif
`ifdef FABRIC_COMPETITION
        end else if (swap_pair) begin
            {first_source, has_sample, has_drive, has_input, has_wait,
             bad_exchange, has_aux} <= shadow_class;
        end else if (!busy && !fault && command == APPEND && partial) begin
            {first_source, has_sample, has_drive, has_input, has_wait,
             bad_exchange, has_aux} <= classify(active_class, data, length == 0);
`else
        end else if (!busy && !fault && command == APPEND && partial) begin
`ifdef FABRIC_ETH
            if (!data[7] && data[5] && data[7:2] != 6'b011110) begin
                has_input <= 1;
                if (data[4:3] == WAIT_LEVEL)
                    has_wait <= 1;
                if (data[2] || (data[4:3] == SAMPLE && !has_wait))
                    bad_exchange <= 1;
                if (data[4:3] == SAMPLE || data[7:2] == 6'b011111)
                    has_sample <= 1;
            end else begin
                has_drive <= 1;
                if (data[4])
                    has_aux <= 1;
                if (has_input)
                    bad_exchange <= 1;
            end
`else
            if (!data[7] && data[5]) begin
                has_input <= 1;
                if (data[4:3] == WAIT_LEVEL)
                    has_wait <= 1;
                if (data[2] || (data[4:3] == SAMPLE && !has_wait))
                    bad_exchange <= 1;
                if (data[4:3] == SAMPLE)
                    has_sample <= 1;
            end else begin
                has_drive <= 1;
                if (data[4])
                    has_aux <= 1;
                if (has_input)
                    bad_exchange <= 1;
            end
`endif
`endif
        end
    end

    wire receive = !instruction[15] && instruction[13];
    wire [1:0] op = instruction[12:11];
    wire incoming = sense[instruction[10]];
    wire different = incoming != instruction[14];
    wire stalled = receive && op == WAIT_LEVEL && different;
    wire bad_level = receive && op == EXPECT && different;
    wire issue = busy && remaining == 0 && pc < length;
`ifdef FABRIC_STREAM_RX
    // In streaming mode only, LOOP reuses DELAY with the pin bit set. Every
    // other mode keeps the original meaning of that legal word. One clock. With a granted slot and at least one SAMPLE since
    // the last publication it emits the byte and jumps to the 10-bit target.
    // Otherwise it ends the run like the final word, so the route retires
    // the byte through its ordinary path.
`ifdef FABRIC_ETH
    wire is_loop = streaming && receive && !instruction[14] && op == 2'd3 && instruction[10];
`else
    wire is_loop = streaming && receive && op == 2'd3 && instruction[10];
`endif
    wire loop_ok = {1'b0,instruction[9:0]} < {{(10-AW){1'b0}},length};
    wire loop_go = issue && is_loop && more && sampled && loop_ok;
`else
    wire is_loop = 0;
    wire loop_go = 0;
`endif

    // One synchronous port. Fetch word zero on launch, then prefetch the
    // successor on each issue edge, including for single-cycle instructions.
    wire abort_step;
    wire launch = command == RUN && complete;

`ifdef FABRIC_ETH
    // BSHIFT2 (0x7800..0x7FFF): 2-bit/clock block shift and RMII assists.
    // Reuses `waited` for dibit/byte/SFD counting so rank decreases every
    // cycle except on a streaming byte handshake (`tx_pop` or `rx_push`).
    reg [31:0] crc32;
    reg        crs_dv_d;
    reg        seen_pre;
    reg        rx_crc_valid;
    reg        bshift_eof;

    wire [2:0] sense_all = {sense2, sense};
    wire is_bshift2 = instruction[15:11] == 5'b01111;
    wire b_dir   = instruction[10];
    wire b_aux   = instruction[9];
    wire b_ord   = instruction[8];
    wire b_crc   = instruction[7];
    wire b_str   = instruction[6];
    wire [5:0] b_count = instruction[5:0];
    wire b_assist = is_bshift2 && !b_str && (b_count == 6'd0);
    wire is_crc32_init  = b_assist && (instruction[10:7] == 4'b0000);
    wire is_tx_fcs      = b_assist && (instruction[10:7] == 4'b0101);
    wire is_tx_pre_sfd  = b_assist && (instruction[10:7] == 4'b0110);
    wire is_rx_wait_sfd = b_assist && (instruction[10:7] == 4'b1101);
    wire is_rx_chk_crc  = b_assist && (instruction[10:7] == 4'b1111);
    wire b_fixed = is_bshift2 && !b_str && (b_count != 6'd0);
    wire b_fixed_done = (waited[7:2] == (b_count - 6'd1)) && (waited[1:0] == 2'd3);
    wire b_sfd_hit = sense_all[2] && seen_pre && (sense_all[1:0] == 2'b11);
    wire b_rx_eof = b_aux && !sense_all[2] && !crs_dv_d;

    // IEEE 802.3 Ethernet CRC-32 (0x04C11DB7, 2 bits/clock LSB-first).
    // Valid frame + 4-byte FCS produces residue 32'hC704_DD7B.
    function [31:0] crc32_step2;
        input [31:0] c;
        input [1:0]  d;
        reg [31:0] c1;
        begin
            c1 = {c[30:0], 1'b0} ^ ((c[31] ^ d[0]) ? 32'h04C11DB7 : 32'h0);
            crc32_step2 = {c1[30:0], 1'b0} ^ ((c1[31] ^ d[1]) ? 32'h04C11DB7 : 32'h0);
        end
    endfunction

    wire [1:0] b_tx_src_dibit = (b_str && waited[1:0] == 2'd0)
                              ? (b_ord ? tx_data[7:6] : tx_data[1:0])
                              : (b_ord ? payload[7:6] : payload[1:0]);
    wire [1:0] b_tx_dibit = (!b_str && !b_aux) ? 2'b00 : b_tx_src_dibit;
    wire [7:0] b_rx_byte = b_ord ? {result[5:0], sense_all[1:0]}
                                 : {sense_all[1:0], result[7:2]};
    wire [1:0] b_rx_prev_dibit = b_ord ? result[1:0] : result[7:6];
    wire [1:0] b_crc_in = !b_dir ? b_tx_dibit
                        : (b_aux ? b_rx_prev_dibit : sense_all[1:0]);
    wire [31:0] crc32_next = crc32_step2(crc32, b_crc_in);

    wire b_tx_str_start = !b_dir && b_str && (waited[1:0] == 2'd0);
    wire b_tx_str_end   = !b_dir && b_str && (waited[1:0] == 2'd3) && (bshift_eof || !tx_valid);
    wire b_rx_str_push  = b_dir && b_str && !b_rx_eof && (waited[1:0] == 2'd3) && rx_ready;
    wire b_rx_str_stop  = b_dir && b_str && (b_rx_eof || ((waited[1:0] == 2'd3) && !rx_ready));

    wire bshift_advance = is_tx_pre_sfd  ? (waited[4:0] == 5'd31) :
                          is_tx_fcs      ? (waited[3:0] == 4'd15) :
                          is_rx_wait_sfd ? b_sfd_hit :
                          b_assist       ? 1'b1 :
                          b_fixed        ? (b_dir ? (b_rx_eof || b_fixed_done) : b_fixed_done) :
                          !b_dir         ? ((b_tx_str_start && !tx_valid) || b_tx_str_end) :
                                           b_rx_str_stop;

    assign tx_pop  = !reactive && issue && is_bshift2 && b_tx_str_start && tx_valid;
    assign rx_push = !reactive && issue && is_bshift2 && b_rx_str_push;
    assign rx_data = b_rx_byte;
    assign rx_eof  = !reactive && issue && is_rx_chk_crc;
    assign rx_bad  = rx_eof && (crc32 != 32'hC704_DD7B);
`endif

    // Manual response programs use the same synchronous store and one output.
    // A pin instruction drives immediately, samples/shifts on success, and
    // can wait on either or both independent synchronized inputs.
    reg [15:0] elapsed;
    reg [6:0] repeats;
    wire [3:0] action = instruction[15:12];
    wire [1:0] mask = instruction[14:13];
    wire [1:0] target = instruction[12:11];
    wire [2:0] source = instruction[10:8];
    wire [1:0] transfer = instruction[7:6];
    wire [7:0] literal = instruction[7:0];
    wire pin_step = !instruction[15];
    wire match = ((sense ^ target) & mask) == 0;
    wire [12:0] limit = mask == 0 ? {7'b0, instruction[5:0]} : {3'b0,instruction[5:0],4'hf};
    // Experimental receive primitive. Accept the first high phase (the
    // listener can consume the first edge), then require low before high.
`ifdef FABRIC_SHIFT
    localparam SHIFT_ENABLED = 1;
`else
    localparam SHIFT_ENABLED = 0;
`endif
    wire capture = SHIFT_ENABLED && instruction[15:8] == 8'hf9 && literal < 8;
    wire seed16 = SHIFT_ENABLED && instruction == 16'hfb00;
    wire check16 = SHIFT_ENABLED && instruction == 16'hfc00;
    reg [2:0] captured;
    reg need_low, crc16_active;
    reg [15:0] crc16;
    wire sample_now = capture && !need_low && sense[1];
`ifdef FABRIC_COMPETITION
    // FE reads one byte plane without advancing the address in result.
    // Change MISO on the synchronized low phase and hold through the high.
    wire serial_out = instruction[15:8] == 8'hfe;
    reg [2:0] tx_bit;
    reg tx_driven;
    wire tx_rise = tx_driven && sense[1];
    wire waiting = serial_out ? !(tx_rise && &tx_bit) :
                   capture ? (!sample_now || captured != literal[2:0]) :
                   pin_step && (mask == 0 ? waited < limit : !match);
    wire expired = capture ? (!sample_now && waited == 1023) :
                   serial_out ? (!tx_rise && waited == 1023) : (waiting && waited == limit);
    always @(posedge clk) begin
        if (!rst_n || !busy || !serial_out) begin
            tx_bit <= 0;
            tx_driven <= 0;
        end else if (reactive && issue) begin
            tx_driven <= !sense[1];
            if (tx_rise)
                tx_bit <= tx_bit + 1'b1;
        end
    end
`else
    wire waiting = capture ? (!sample_now || captured != literal[2:0]) :
                   pin_step && (mask == 0 ? waited < limit : !match);
    wire expired = capture ? (!sample_now && waited == 1023) : (waiting && waited == limit);
`endif
    // 0 release, 1 low, 2 high, 3/4 open-drain MSB/LSB, 5/6 push-pull MSB/LSB.
    wire shift_bit = (source == 4 || source == 6) ? payload[0] : payload[7];
    wire drive_enable = source != 0 && !((source == 3 || source == 4) && shift_bit);
    wire level = source == 2 || ((source == 5 || source == 6) && shift_bit);
    wire skip = action == 9 && result != literal;
    wire rewind = action == 11 && repeats != instruction[11:5];
    wire [AW:0] distance = {{(AW-4){1'b0}},instruction[4:0]};
    wire [AW+1:0] sequential = {1'b0,pc} + 1'b1;
    wire [AW+1:0] destination = skip ? sequential + {{(AW-2){1'b0}},instruction[11:8]} + 1'b1 :
                             action == 12 ? sequential + {1'b0,distance} + 1'b1 :
                             rewind ? {1'b0,pc} - {1'b0,distance} : sequential;
    // Serial CRC-8 consumes each completed SAMPLE or SHIFT exactly once.
    // A held bit or a stalled wait must never advance the accumulator.
    reg [7:0] polynomial, residue;
    reg reflected;
    wire [3:0] subop = instruction[11:8];
    wire crc_control = action == 15;
    wire crc_begin = subop == 1 || subop == 2;
    // A table write is speculative until the final release edge. Discard it
    // on a later failed comparison, missing edge, watchdog or deselection.
    reg staged;
    // FA checks the same prefix as F7, with an XOR offset into the bank.
    // Keep result intact across byte planes of a wide register.
`ifdef FABRIC_COMPETITION
    wire indexed = (crc_control && subop == 10) || serial_out;
`else
    wire indexed = crc_control && subop == 10;
`endif
    wire lookup = (crc_control && subop == 7) || indexed;
    assign entry_index = result[4:0] ^ (indexed ? literal[4:0] : 5'b0);
    wire stage_write = crc_control && subop == 8;
`ifdef FABRIC_COMPETITION
    // FD00..FD1F stage up to four consecutive slots. Keep the single
    // write port. Once accepted, publish one byte per clock while busy
    // excludes all new transactions, bank loads and mode changes.
    wire append_slot = instruction[15:5] == 11'h7e8;
    reg batch, publishing;
    reg [1:0] extra;
    reg [23:0] tail_bytes;
    // FD consumes exactly one fresh, fully covered byte. A partial shift,
    // F6 copy, second FD or other intervening instruction invalidates it.
    reg covered_byte;
    always @(posedge clk) begin
        if (!rst_n || !busy)
            covered_byte <= 0;
        else if (reactive && issue)
            covered_byte <= crc16_active && capture && literal == 7 && !waiting;
    end
    wire [5:0] next_slot = {1'b0,staged_index} + {4'b0,extra} + 6'd1;
    wire bad_batch = (append_slot && (!crc16_active || !covered_byte ||
                      (staged && (!batch || &extra || next_slot != {1'b0,literal[4:0]})))) ||
                     (batch && seed16);
    wire unchecked_batch = batch && crc16_active && pc == length;
    assign commit = rst_n && reactive && busy && pc == length && staged &&
                    (publishing || (!cancel && !unchecked_batch));
    always @(posedge clk) begin
        if (!rst_n || !busy) begin
            staged <= 0;
            batch <= 0;
            publishing <= 0;
            extra <= 0;
            // The publication increment feeds the index mux. Start it at a
            // known address even before the first speculative write.
            staged_index <= 0;
        end else if (commit && extra != 0) begin
            publishing <= 1;
            extra <= extra - 1'b1;
            staged_index <= staged_index + 1'b1;
            staged_value <= tail_bytes[7:0];
            tail_bytes <= {8'b0,tail_bytes[23:8]};
        end else if (reactive && issue && !abort_step && (append_slot || stage_write)) begin
            staged <= 1;
            batch <= append_slot;
            if (!staged) begin
                staged_index <= append_slot ? literal[4:0] : payload[4:0];
                staged_value <= result;
            end else begin
                tail_bytes[8*extra +: 8] <= result;
                extra <= extra + 1'b1;
            end
        end
    end
    wire bad_crc_op = crc_control && (subop == 0 || bad_batch ||
                      (subop > 8 && !indexed && !capture && !seed16 && !check16 && !append_slot) ||
`else
`ifdef FABRIC_SPI_CS
    assign commit = rst_n && reactive && busy && pc == length && staged && !cancel;
`else
    assign commit = rst_n && reactive && busy && pc == length && staged;
`endif
    always @(posedge clk) begin
        if (!rst_n || !busy)
            staged <= 0;
        else if (reactive && issue && stage_write && !abort_step) begin
            staged <= 1;
            staged_index <= payload[4:0];
            staged_value <= result;
        end
    end
    wire bad_crc_op = crc_control && (subop == 0 ||
                      (subop > 8 && !indexed && !capture && !seed16 && !check16) ||
`endif
                      (capture && polynomial != 0) || (check16 && !crc16_active) ||
                      (crc_begin && literal == 0) ||
                      (subop >= 3 && subop <= 5 && polynomial == 0) ||
                      (stage_write && staged));
    wire feed_bit = transfer == 3 ? shift_bit : sense[0];
    wire feedback = feed_bit ^ (reflected ? residue[0] : residue[7]);
    wire [7:0] crc_next = (reflected ? {1'b0,residue[7:1]} : {residue[6:0],1'b0}) ^
                          (feedback ? polynomial : 8'b0);
    wire malformed = (pin_step && source == 7) || bad_crc_op ||
                     (action == 11 && (distance == 0 || distance > pc)) ||
                     destination > {1'b0,length};
    wire wrong = (check16 && crc16 != 0) ||
                 (lookup && (!entry_valid || result[7:5] != literal[7:5])) ||
                 (stage_write && payload[7:5] != literal[7:5]) ||
                 (crc_control && subop == 4 && residue != literal) ||
                 (action == 8 && result != literal) ||
                 (action == 13 && ((sense ^ instruction[1:0]) & instruction[3:2]) != 0);
    // Independent of the program's loop structure, even for raw host bytes.
    wire watchdog = elapsed == 16'hfffe;
`ifdef FABRIC_SPI_CS
    assign abort_step = cancel || expired || watchdog || wrong || malformed;
`else
    assign abort_step = expired || watchdog || wrong || malformed;
`endif
    wire [1:0] reason = watchdog ? 2'd3 : expired ? 2'd1 : malformed ? 2'd2 : 2'd0;
    wire [15:0] tick = elapsed + 16'd1;
`ifdef FABRIC_SPI_CS
    // A cancelled release reports the last executed word. The end PC
    // itself is one past that word and may not fit the history index.
    wire [AW-1:0] cancelled_pc = issue ? pc[AW-1:0] : pc[AW-1:0] - 1'b1;
`ifdef FABRIC_COMPETITION
    wire cancel_frame = !publishing && (cancel || unchecked_batch);
`endif
`endif
    // CRC-16/CCITT-FALSE over SHIFT_IN bits, including the two wire CRC
    // bytes. Checking the zero remainder avoids a second byte comparator.
    always @(posedge clk) begin
        if (!rst_n || !busy) begin
            captured <= 0;
            need_low <= 0;
            crc16_active <= 0;
            crc16 <= 0;
        end else if (reactive && issue && !abort_step) begin
            if (seed16) begin
                crc16_active <= 1;
                crc16 <= 16'hffff;
            end else if (check16)
                crc16_active <= 0;
            if (!sense[1])
                need_low <= 0;
            if (sample_now) begin
                need_low <= 1;
                captured <= waiting ? captured + 1'b1 : 0;
                if (crc16_active)
                    crc16 <= {crc16[14:0],1'b0} ^ ((crc16[15] ^ sense[0]) ? 16'h1021 : 16'b0);
            end
        end
    end
    always @(posedge clk) begin
        if (!rst_n || (!busy && launch)) begin
            polynomial <= 0;
            residue <= 0;
            reflected <= 0;
        end else if (reactive && issue && !abort_step && !waiting) begin
            if (crc_control) begin
                if (crc_begin) begin
                    polynomial <= literal;
                    reflected <= subop == 2;
                    residue <= 0;
                end else if (subop == 3)
                    residue <= literal;
                else if (subop <= 6)
                    polynomial <= 0;
            end else if (polynomial != 0 && pin_step && transfer != 0)
                residue <= crc_next;
        end
    end
    always @(posedge clk) begin
        if (!rst_n || (!busy && history_clear))
            history <= 0;
`ifdef FABRIC_SPI_CS
`ifdef FABRIC_COMPETITION
        else if (reactive && busy && cancel_frame && !history[31])
`else
        else if (reactive && busy && cancel && !history[31])
`endif
            history <= {residue, sense, 3'b100, cancelled_pc[4:0], tick, result};
`endif
        else if (reactive && issue && abort_step && !history[31])
            history <= {residue, sense, 1'b1, reason, pc[4:0], tick, result};
`ifdef FABRIC_LONG
        if (!rst_n || (!busy && history_clear))
            history_page <= 0;
`ifdef FABRIC_SPI_CS
`ifdef FABRIC_COMPETITION
        else if (reactive && busy && cancel_frame && !history[31])
`else
        else if (reactive && busy && cancel && !history[31])
`endif
            history_page <= cancelled_pc[7:5];
`endif
        else if (reactive && issue && abort_step && !history[31])
            history_page <= pc[7:5];
`endif
    end

`ifdef FABRIC_STREAM_RX
    assign emit = loop_go && !reactive;
    wire [AW:0] next_pc = reactive ? destination[AW:0] :
                          loop_go ? instruction[AW:0] : pc + 1'b1;
`else
    wire [AW:0] next_pc = reactive ? destination[AW:0] : pc + 1'b1;
`endif
`ifdef FABRIC_ETH
    wire advance = reactive ? !waiting && !abort_step :
                   is_bshift2 ? bshift_advance : !stalled && !bad_level;
`else
    wire advance = reactive ? !waiting && !abort_step : !stalled && !bad_level;
`endif
`ifdef FABRIC_COMPETITION
    wire store = stage_word || (rst_n && !busy && !fault && command == APPEND && partial && length < DEPTH);
    wire [15:0] store_data = stage_word ? stage_data : {data,low_byte};
    // XOR permutes both halves bijectively for legacy full-length programs.
    wire fetch = rst_n && ((!busy && launch) || (issue && advance && next_pc < length));
    wire [7:0] logical_address = store ? length[7:0] : busy ? next_pc[7:0] : 8'b0;
    wire [7:0] address_in = stage_word ? {~image_bank,shadow_length[6:0]} :
                            logical_address ^ {image_bank,7'b0};
`else
`ifdef FABRIC_BANKS
    wire active_store = rst_n && !busy && !fault && command == APPEND && partial && length < DEPTH;
    wire fetch = rst_n && ((!busy && launch) || (issue && advance && next_pc < length));
    wire bank_store = rst_n && bank_write && !fetch && !active_store && !shadow_length[5];
    wire store = active_store || bank_store;
    assign bank_ack = bank_write && !fetch && !active_store;
    wire [4:0] active_addr = active_store ? length[4:0] : busy ? next_pc[4:0] : 5'b0;
    wire [AW-1:0] address_in = bank_store ? {{(AW-6){1'b0}}, ~active_bank, shadow_length[4:0]} :
                                            {{(AW-6){1'b0}}, active_bank, active_addr};
    always @(posedge clk) begin
        if (!rst_n) begin
            active_bank <= 0;
            shadow_length <= 0;
            shadow_class <= 0;
`ifdef FABRIC_STREAM_RX
            shadow_streaming <= 0;
`endif
        end else if (!busy && bank_swap) begin
            active_bank <= ~active_bank;
            shadow_length <= complete ? length[5:0] : 6'd0;
            shadow_class <= active_bank_class;
`ifdef FABRIC_STREAM_RX
            shadow_streaming <= streaming;
`endif
        end else if (bank_clear) begin
            shadow_length <= 0;
            shadow_class <= 0;
`ifdef FABRIC_STREAM_RX
            shadow_streaming <= bank_stream_clear;
`endif
        end else if (bank_store) begin
            shadow_length <= shadow_length + 1'b1;
            shadow_class <= bank_classify(shadow_class, bank_wdata[15:8], shadow_length == 0);
        end
    end
`else
    wire store = rst_n && !busy && !fault && command == APPEND && partial && length < DEPTH;
    wire fetch = rst_n && ((!busy && launch) || (issue && advance && next_pc < length));
    wire [AW-1:0] address_in = store ? length[AW-1:0] : busy ? next_pc[AW-1:0] : {AW{1'b0}};
`endif
`endif
`ifdef FABRIC_SHARED_STORE
    assign mem_fetch = fetch;
    assign mem_store = store;
    assign mem_address = address_in;
`ifdef FABRIC_BANKS
    assign mem_data = bank_store ? bank_wdata : {data, low_byte};
`else
`ifdef FABRIC_COMPETITION
    assign mem_data = store_data;
`else
    assign mem_data = {data, low_byte};
`endif
`endif
`elsif FABRIC_IHP_SRAM
    RM_IHPSG13_1P_256x16_c2_bm_bist program_store (
        .A_CLK(clk), .A_MEN(store || fetch), .A_WEN(store), .A_REN(fetch),
`ifdef FABRIC_BANKS
        .A_ADDR({{(8-AW){1'b0}},address_in}), .A_DIN(bank_store ? bank_wdata : {data,low_byte}),
`else
`ifdef FABRIC_COMPETITION
        .A_ADDR(address_in), .A_DIN(store_data),
`else
        .A_ADDR({{(8-AW){1'b0}},address_in}), .A_DIN({data,low_byte}),
`endif
`endif
        .A_BM(16'hffff), .A_DLY(1'b1), .A_DOUT(instruction),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_ADDR(8'b0),
        .A_BIST_DIN(16'b0), .A_BIST_BM(16'b0)
    );
`else
    always @(posedge clk) begin
        if (store)
`ifdef FABRIC_BANKS
            memory[address_in] <= bank_store ? bank_wdata : {data,low_byte};
`else
`ifdef FABRIC_COMPETITION
            memory[address_in] <= store_data;
`else
            memory[address_in] <= {data,low_byte};
`endif
`endif
        else if (fetch)
            instruction <= memory[address_in];
    end
`endif

    wire bit_out = instruction[15] ?
        (instruction[14] ? payload[7] : payload[0]) : instruction[14];

    always @(posedge clk) begin
        if (!rst_n) begin
            busy <= 0;
            fault <= 0;
            valid <= 0;
            timed_out <= 0;
            mismatch <= 0;
            waited <= 0;
            sampled <= 0;
            result <= 0;
            partial <= 0;
            length <= 0;
            pc <= 0;
            remaining <= 0;
            elapsed <= 0;
            repeats <= 0;
            pins <= 0;
            oe <= 0;
`ifdef FABRIC_ETH
            crc32 <= 32'hFFFF_FFFF;
            crs_dv_d <= 1'b1;
            seen_pre <= 0;
            rx_crc_valid <= 0;
            bshift_eof <= 0;
`endif
        end else if (busy) begin
`ifdef FABRIC_SPI_CS
            // CS also wins on the terminal edge, after the final instruction
            // has issued but before a staged write becomes visible.
`ifdef FABRIC_COMPETITION
            if (commit && extra != 0) begin
                pins <= 0;
                oe <= 0;
            end else if (reactive && cancel_frame) begin
`else
            if (reactive && cancel) begin
`endif
                pins <= 0;
                oe <= 0;
                busy <= 0;
                mismatch <= 1;
            end else
`endif
            if (remaining != 0) begin
                remaining <= remaining - 1'b1;
            end else if (!issue) begin
                busy <= 0;
                pins <= 0;
                oe <= 0;
                valid <= sampled;
            end else if (reactive) begin
                elapsed <= tick;
                if (abort_step) begin
                    pins <= 0;
                    oe <= 0;
                    busy <= 0;
                    timed_out <= watchdog || expired;
                    mismatch <= !(watchdog || expired);
                end else begin
                    // Control instructions retain the last pin levels.
`ifdef FABRIC_COMPETITION
                    if (serial_out) begin
                        if (!sense[1]) begin
                            pins <= {2'b0,entry_data[3'd7-tx_bit]};
                            oe <= 1;
                        end
                    end else
`endif
                    if (capture) begin
                        pins <= 0;
                        oe <= 0;
                        if (sample_now) begin
                            sampled <= 1;
                            result <= {result[6:0],sense[0]};
                        end
                    end else if (pin_step) begin
                        oe <= {2'b0, drive_enable};
                        pins <= {2'b0, level};
                    end
                    if (waiting) begin
`ifdef FABRIC_COMPETITION
                        waited <= sample_now || (serial_out && tx_rise) ? 0 : waited + 1'b1;
`else
                        waited <= sample_now ? 0 : waited + 1'b1;
`endif
                    end else begin
                        pc <= next_pc;
                        waited <= 0;
                        if (pin_step) begin
                            if (transfer == 1 || transfer == 2) begin
                                sampled <= 1;
                                result <= transfer == 1 ? {result[6:0],sense[0]} :
                                                         {sense[0],result[7:1]};
                            end else if (transfer == 3)
                                payload <= (source == 4 || source == 6) ?
                                           {1'b0,payload[7:1]} : {payload[6:0],1'b0};
                        end else if (action == 10)
                            payload <= literal;
                        else if (action == 11)
                            repeats <= rewind ? repeats + 1'b1 : 7'b0;
                        else if (action == 14)
                            payload <= result ^ literal;
                        else if (crc_control && subop == 5)
                            payload <= residue ^ literal;
                        else if (lookup)
                            payload <= entry_data;
                        else if (crc_control && subop == 6) begin
                            result <= payload;
                            sampled <= 1;
                        end
                    end
                end
            end else if (stalled || bad_level) begin
                // Keep the last driven level through the OE falling edge.
                pins <= {2'b0, handoff && oe[0] && pins[0]};
                oe <= 0;
                if (bad_level || waited == duration) begin
                    busy <= 0;
                    timed_out <= stalled;
                    mismatch <= bad_level;
                end else begin
                    waited <= waited + 1'b1;
                end
`ifdef FABRIC_STREAM_RX
            end else if (is_loop) begin
                oe <= 0;
                waited <= 0;
                if (loop_go) begin
                    // Publish and restart. The next byte needs fresh samples.
                    pins <= {2'b0, handoff && oe[0] && pins[0]};
                    pc <= next_pc;
                    sampled <= 0;
                end else begin
                    // Identical to running past the final word.
                    pins <= 0;
                    busy <= 0;
                    valid <= sampled;
                end
`endif
`ifdef FABRIC_ETH
            end else if (is_bshift2) begin
                if (is_crc32_init) begin
                    pins <= 0;
                    oe <= 0;
                    crc32 <= 32'hFFFF_FFFF;
                    rx_crc_valid <= 0;
                    pc <= pc + 1'b1;
                    waited <= 0;
                end else if (is_tx_pre_sfd) begin
                    pins <= {1'b1, (waited[4:0] == 5'd31) ? 2'b11 : 2'b01};
                    oe <= 3'b111;
                    crc32 <= 32'hFFFF_FFFF;
                    rx_crc_valid <= 0;
                    if (waited[4:0] == 5'd31) begin
                        pc <= pc + 1'b1;
                        waited <= 0;
                    end else begin
                        waited <= waited + 1'b1;
                    end
                end else if (is_tx_fcs) begin
                    pins <= {1'b1, ~crc32[30], ~crc32[31]};
                    oe <= 3'b111;
                    crc32 <= {crc32[29:0], 2'b00};
                    if (waited[3:0] == 4'd15) begin
                        pc <= pc + 1'b1;
                        waited <= 0;
                    end else begin
                        waited <= waited + 1'b1;
                    end
                end else if (is_rx_wait_sfd) begin
                    pins <= 0;
                    oe <= 0;
                    if (b_sfd_hit) begin
                        crc32 <= 32'hFFFF_FFFF;
                        rx_crc_valid <= 0;
                        seen_pre <= 0;
                        crs_dv_d <= 1'b1;
                        pc <= pc + 1'b1;
                        waited <= 0;
                    end else if (waited == 13'd1023) begin
                        busy <= 0;
                        timed_out <= 1;
                        seen_pre <= 0;
                        waited <= 0;
                    end else begin
                        seen_pre <= sense_all[2] && (sense_all[1:0] == 2'b01);
                        waited <= waited + 1'b1;
                    end
                end else if (is_rx_chk_crc) begin
                    pins <= 0;
                    oe <= 0;
                    rx_crc_valid <= 0;
                    pc <= pc + 1'b1;
                    waited <= 0;
                end else if (b_assist) begin
                    pins <= 0;
                    oe <= 0;
                    pc <= pc + 1'b1;
                    waited <= 0;
                end else if (!b_dir) begin
                    if (b_str) begin
                        if (waited[1:0] == 2'd0) begin
                            if (tx_valid) begin
                                pins <= {b_aux, b_tx_dibit};
                                oe <= 3'b111;
                                payload <= b_ord ? {tx_data[5:0], 2'b00}
                                                 : {2'b00, tx_data[7:2]};
                                bshift_eof <= tx_eof;
                                if (b_crc)
                                    crc32 <= crc32_next;
                                waited <= 13'd1;
                            end else begin
                                pins <= 0;
                                oe <= 0;
                                bshift_eof <= 0;
                                pc <= pc + 1'b1;
                                waited <= 0;
                            end
                        end else begin
                            pins <= {b_aux, b_tx_dibit};
                            oe <= 3'b111;
                            if (b_crc)
                                crc32 <= crc32_next;
                            if (waited[1:0] == 2'd3) begin
                                if (bshift_eof || !tx_valid) begin
                                    bshift_eof <= 0;
                                    pc <= pc + 1'b1;
                                    waited <= 0;
                                end else begin
                                    waited <= 13'd4;
                                end
                            end else begin
                                payload <= b_ord ? {payload[5:0], 2'b00}
                                                 : {2'b00, payload[7:2]};
                                waited <= waited + 1'b1;
                            end
                        end
                    end else begin
                        pins <= {b_aux, b_tx_dibit};
                        oe <= 3'b111;
                        if (b_aux)
                            payload <= b_ord ? {payload[5:0], payload[7:6]}
                                             : {payload[1:0], payload[7:2]};
                        if (b_crc)
                            crc32 <= crc32_next;
                        if (b_fixed_done) begin
                            pc <= pc + 1'b1;
                            waited <= 0;
                        end else begin
                            waited <= waited + 1'b1;
                        end
                    end
                end else begin
                    pins <= 0;
                    oe <= 0;
                    if (b_rx_eof) begin
                        if (b_crc && rx_crc_valid && waited[1:0] == 2'd0)
                            crc32 <= crc32_next;
                        rx_crc_valid <= 0;
                        crs_dv_d <= 0;
                        pc <= pc + 1'b1;
                        waited <= 0;
                    end else begin
                        result <= b_rx_byte;
                        sampled <= 1;
                        crs_dv_d <= sense_all[2];
                        if (b_crc) begin
                            if (b_aux) begin
                                if (rx_crc_valid)
                                    crc32 <= crc32_next;
                                rx_crc_valid <= 1;
                            end else begin
                                crc32 <= crc32_next;
                            end
                        end
                        if (b_str) begin
                            if (waited[1:0] == 2'd3) begin
                                waited <= 0;
                                if (!rx_ready) begin
                                    rx_crc_valid <= 0;
                                    pc <= pc + 1'b1;
                                end
                            end else begin
                                waited <= waited + 1'b1;
                            end
                        end else if (b_fixed_done) begin
                            pc <= pc + 1'b1;
                            waited <= 0;
                        end else begin
                            waited <= waited + 1'b1;
                        end
                    end
                end
`endif
            end else begin
                pc <= pc + 1'b1;
                waited <= 0;
                remaining <= (receive && op == WAIT_LEVEL) ? 13'b0 : duration;
                if (receive) begin
                    pins <= {2'b0, handoff && oe[0] && pins[0]};
                    oe <= 0;
                    if (op == SAMPLE) begin
                        result <= instruction[14] ? {result[6:0], incoming}
                                                  : {incoming, result[7:1]};
                        sampled <= 1;
                    end
                end else begin
                    pins <= {instruction[11:10], bit_out};
                    oe <= {{2{instruction[12]}}, 1'b1};
                    if (instruction[15] && instruction[13])
                        payload <= instruction[14] ? {payload[6:0], 1'b0}
                                                   : {1'b0, payload[7:1]};
                end
            end
`ifdef FABRIC_COMPETITION
        end else if (swap_pair) begin
            length <= {1'b0,shadow_length};
            valid <= 0;
            timed_out <= 0;
            mismatch <= 0;
            pins <= 0;
            oe <= 0;
`endif
`ifdef FABRIC_BANKS
        end else if (bank_swap) begin
            length <= {{(AW-5){1'b0}}, shadow_length};
            partial <= 0;
            fault <= 0;
            valid <= 0;
            timed_out <= 0;
            mismatch <= 0;
            pins <= 0;
            oe <= 0;
`endif
        end else if (command == CLEAR) begin
            pins <= 0;
            length <= 0;
            partial <= 0;
            fault <= 0;
            valid <= 0;
            timed_out <= 0;
            mismatch <= 0;
        end else if (!fault && command == APPEND) begin
            pins <= 0;
            valid <= 0;
            timed_out <= 0;
            mismatch <= 0;
            if (length == DEPTH) begin
                fault <= 1;
            end else begin
                partial <= !partial;
                if (partial)
                    length <= length + 1'b1;
                else
                    low_byte <= data;
            end
        end else if (command == RUN) begin
            pins <= 0;
            valid <= 0;
            timed_out <= 0;
            mismatch <= 0;
            if (launch) begin
                busy <= 1;
                // Set up data a full cycle before acquisition, including a
                // low first bit. OE stays off until word zero executes.
                pins <= {2'b0, handoff && exchange_image && first_bit};
                elapsed <= 0;
                repeats <= 0;
                pc <= 0;
                waited <= 0;
                sampled <= 0;
                result <= 0;
                payload <= data;
`ifdef FABRIC_ETH
                crc32 <= 32'hFFFF_FFFF;
                crs_dv_d <= 1'b1;
                seen_pre <= 0;
                rx_crc_valid <= 0;
                bshift_eof <= 0;
`endif
            end else begin
                fault <= 1;
            end
        end else
            pins <= 0;
`ifdef FABRIC_COMPETITION
        // An idle lane has no pending wait. Break the counter feedback
        // even when the single-port SRAM read bus is still undefined.
        if (!busy)
            waited <= 0;
`endif
    end
`ifdef ENGINE_FORMAL
    `include "formal/engine_properties.vh"
`endif
endmodule
