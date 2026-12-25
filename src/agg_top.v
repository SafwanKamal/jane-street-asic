`default_nettype none

// Programmable N->M interface aggregator. Six symmetric ports, a framed UART
// host port and four assignable extension pins. See docs/aggregator.md and
// docs/aggregator-regs.md. Requires FABRIC_LONG FABRIC_STREAM_RX
// FABRIC_SHARED_STORE FABRIC_BANKS. agg15 includes the runtime Ethernet MAC.
// AGG_ETH/FABRIC_ETH are legacy standalone experiment options, not required.
`ifndef AGG_FRAMED_PORTS
`define AGG_FRAMED_PORTS 6'b111111
`endif
`ifndef AGG_HOST_DIV
`define AGG_HOST_DIV 50
`endif
module tt_um_safwankamal_agg #(parameter DIV = `AGG_HOST_DIV) (
`ifdef AGG_SENSOR_FIXTURE
    output wire [1:0] sensor_select,
`endif
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena, clk, rst_n
);
    localparam P = 6, F = 8;
    localparam [P-1:0] FRAMED_PORTS = `AGG_FRAMED_PORTS;

    // ---- Host port ------------------------------------------------------
    wire bus_valid, bus_write, bus_swap_data;
    wire [7:0] bus_addr, bus_wdata, host_errors;
    reg  [7:0] bus_rdata;
    host_port #(.DIV(DIV)) host (
        .clk(clk), .rst_n(rst_n), .rx(ui_in[7]), .tx(uo_out[7]),
        .bus_valid(bus_valid), .bus_write(bus_write), .bus_addr(bus_addr),
        .bus_wdata(bus_wdata), .bus_swap_data(bus_swap_data),
        .bus_rdata(bus_rdata), .bus_ready(1'b1),
        .rx_errors(host_errors)
    );
    wire wr = bus_valid && bus_write;
    wire [7:0] a = bus_addr;

    // Extension transaction ownership. Conflicting writes are rejected at
    // the same strobe as the host decode; reads and unrelated ports continue.
    wire slot_active, slot_spi, slot_use5, slot_program;
    wire [P-1:0] slot_ready, slot_push, slot_routes, slot_lock;
    wire [7:0] slot_payload, slot_rdata;
    wire slot_staging, slot_commit, slot_mixed, i2c_connect;
    wire [1:0] slot_io, slot_oe, slot_cs;
    wire [31:0] ext_config;
    wire [47:0] native_config;
    wire slot_block = (slot_active && (a == 8'h08 || a == 8'h09)) ||
        ((slot_spi || slot_program) && (a == 8'h06 || a == 8'h07 || a == 8'h2a)) ||
        (slot_use5 && (a == 8'h04 || a == 8'h05 || a == 8'h15)) ||
        (a[7:3] == 5'h02 && |(slot_lock & (6'd1 << a[2:0]))) ||
        (a == 8'h29 && |(slot_lock & bus_wdata[5:0]));
    // ---- Global configuration --------------------------------------------
    wire [P-1:0] eng_busy;
    reg [8*F-1:0] weight;
    reg [5:0] chunk_max;
    reg [F*P-1:0] eligible;
    reg [P-1:0] rx_framed;
    // WIDE_CFG bit 0: ports 4 and 5 become the wide output (dispatch lane 4).
    reg wide;
    wire wide_ready;
    // ALLOC (0x2B): bit 1 AUTO, bit 0 urgency. MIN_CHUNK (0x2C), MAX_AGE (0x2D, x4
    // clocks), PRIO (0x2E, 0x2F: four 2-bit classes per byte).
    wire alloc_mode, alloc_auto, policy_change;
    reg [5:0] min_chunk;
    reg [7:0] max_age4;
    reg [2*F-1:0] prio;
    reg [31:0] ticks;
    reg [23:0] tick_snap;
    integer gi;
    always @(posedge clk) begin
        if (!rst_n) begin
            weight <= 0;
            chunk_max <= 6'd16;
            eligible <= 0;
            rx_framed <= 0;
            wide <= 0;
            min_chunk <= 6'd16;
            max_age4 <= 8'd128;
            prio <= 0;
            ticks <= 32'd0;
            tick_snap <= 24'd0;
        end else begin
            ticks <= ticks + 32'd1;
            if (bus_valid && !bus_write && a == 8'h54)
                tick_snap <= ticks[31:8];
            if (wr) begin
                if (a == 8'h2c) min_chunk <= (bus_wdata[5:0] == 0 || bus_wdata > 32) ? 6'd32 : bus_wdata[5:0];
                if (a == 8'h2d) max_age4 <= bus_wdata;
                if (a == 8'h2e) prio[7:0] <= bus_wdata;
                if (a == 8'h2f) prio[15:8] <= bus_wdata;
                if (a == 8'h2a && !eng_busy[4] && !eng_busy[5])
                    if (!slot_block) wide <= bus_wdata[0];
                for (gi = 0; gi < F; gi = gi + 1)
                    if (a == 8'h20 + gi) weight[8*gi +: 8] <= bus_wdata;
                if (a == 8'h28)
                    chunk_max <= (bus_wdata[5:0] == 0 || bus_wdata > 32) ? 6'd32 : bus_wdata[5:0];
                if (a == 8'h29) begin
                    for (gi = 0; gi < P; gi = gi + 1)
                        // AGG_FRAMED_PORTS limits which ports can check framed
                        // input. Synthesis removes the parser on the others.
                        if (!eng_busy[gi] && !slot_block) rx_framed[gi] <= bus_wdata[gi] && FRAMED_PORTS[gi];
                end
                for (gi = 0; gi < P; gi = gi + 1)
                    if (a == 8'h18 + gi) eligible[F*gi +: F] <= bus_wdata;
            end
        end
    end

    // ---- Six ports ---------------------------------------------------------
    wire [3*P-1:0] eng_pins, eng_oe, eng_sense;
    wire [P-1:0] q_valid, q_pop, o_ready, o_valid, o_first, o_last;
    wire [8*P-1:0] q_head, o_data;
    wire [9*P-1:0] q_count, q_free;
    wire [P-1:0] q_push;
    wire [3*P-1:0] in_flow;
    wire [P-1:0] in_enable;
    wire start_valid;
    wire [2:0] start_out;
    wire [11:0] start_seq;
    wire [5:0] start_len;
    // One grant per clock. Use the existing pending-header clock to distribute
    // metadata; keep start_here on the grant edge to reserve the output.
    // An unconditional capture avoids another grant-to-enable path. The local
    // capture strobes are reset, so an idle cycle's metadata is never used.
    reg [11:0] header_seq;
    reg [4:0] header_len;
    always @(posedge clk) begin
        header_seq <= start_seq;
        header_len <= start_len[4:0];
    end
    wire [4:0] header_len_m1 = header_len - 5'd1; // 32 encodes as 31
    wire [16*F-1:0] sent_bytes;
    wire [12*F-1:0] seq;
    wire [8*P-1:0] role_all, status_all, fill_all, drops_all;
    wire [8*P-1:0] bank_status_all, fail_info_all;
    wire [32*P-1:0] fail_tick_all;
    wire [8*P-1:0] rx_crc_err_all, rx_gap_all, rx_dup_all, rx_flow_err_all;
    // The flow of a chunk is fixed at grant. Outputs read it from dispatch.
    wire [3*P-1:0] o_flow;

    // The on-chip MAC leases the first ganged pair, not the SPI/I2C slot.
    // The ordinary engine roles must be zero. G1 selects a simultaneous
    // receive/transmit pair, G2 permits receive-only service on the same pins.
    wire mac_active, mac_receive, mac_take, mac_tx_busy;
    wire [5:0] queue_empty;
    wire mac_mark, mac_commit, mac_rollback, mac_push;
    wire [7:0] mac_payload, mac_rdata;
    wire [2:0] mac_pins, mac_flow;
    wire mac_conflict = wr && mac_active && (a < 2 || a == 8'h10 || a == 8'h11 ||
        a==8'h38 || a==8'h39 || a[7:4]==4'ha ||
        (a>=6 && a<=9 && bus_wdata[2:1]==0));
    wire mac_free = role_all[15:0]==0 && !eng_busy[0] && !eng_busy[1] &&
        ext_config[2:1]!=0 && ext_config[10:9]!=0 && ext_config[18:17]!=0 && ext_config[26:25]!=0;
    // No replacement grant on the final payload handshake. The on-wire
    // frame still has padding, FCS and IFG after the final queue pop.
    wire [47:0] sched_eligible = {eligible[47:16],mac_tx_busy ? 8'd0 : eligible[15:8],eligible[7:0]};
    agg_mac mac(.clk(clk),.rst_n(rst_n),.wr(wr),.addr(a),.wdata(bus_wdata),.rdata(mac_rdata),
        .free_pair(mac_free),.conflict(mac_conflict),.empty(&queue_empty[1:0]),
        .gang(native_config[6:5]),.active(mac_active),.receive(mac_receive),.flow(mac_flow),
        .sense(eng_sense[2:0]),.pins(mac_pins),.mark(mac_mark),.commit(mac_commit),
        .rollback(mac_rollback),.push(mac_push),.payload(mac_payload),.ready(slot_ready[0]),
        .grant(start_valid && start_out==1),.tx_flow(o_flow[5:3]),.header_seq(header_seq),
        .header_len_m1(header_len_m1),.data(o_data[15:8]),.valid(o_valid[1]),.last(o_last[1]),
        .take(mac_take),.tx_busy(mac_tx_busy));

    genvar k;
    generate for (k = 0; k < P; k = k + 1) begin : port
        wire [7:0] role, bank_status, fail_info;
        wire [23:0] fail_tick_hi;
        wire [3:0] drops, rx_crc_err, rx_gap, rx_dup, rx_flow_err;
        wire rejected, overrun, saw_bad;
        wire [1:0] command;
        wire [7:0] data;
        wire stream_clear, more, emit;
        wire bank_clear, bank_stream_clear, bank_write, bank_swap;
        wire [15:0] bank_wdata;
        wire active_bank, bank_ready, bank_full, bank_ack;
        wire [4:0] exec_pc;
        wire busy, fault, valid, timed_out, mismatch;
        wire rx_image, tx_image;
        wire [7:0] result;
        wire mem_fetch, mem_store;
        wire [7:0] mem_address;
        wire [15:0] mem_data, mem_word;
        wire push, push_ready, mark, commit, rollback;
        wire [7:0] push_data;
        wire [8:0] stored, used;
        wire head_valid;
        wire [1:0] head_count;
        wire [7:0] head;
        wire [7:0] tx_data, rx_data;
        wire tx_valid, tx_eof, rx_ready, tx_pop, rx_push, rx_eof, rx_bad;
        // Conservative headroom for the optional Ethernet handshake only.
        // Byte receivers keep sampling; the store accepts or rejects each push.
        wire room2 = used + 9'd4 <= 9'd384;
        wire port_ready;
        // Keep the SRAM instruction selector on the engine side of the pin
        // mux. Otherwise mapping can fold instruction[10] into extension-pin
        // priority logic, sending the SRAM output to the pad edge and back.
        wire [1:0] engine_sense;
`ifdef AGG_IHP_BUFFERS
        sg13cmos5l_buf_2 sense0 (.A(eng_sense[3*k]),   .X(engine_sense[0]));
        sg13cmos5l_buf_2 sense1 (.A(eng_sense[3*k+1]), .X(engine_sense[1]));
`else
        assign engine_sense = eng_sense[3*k +: 2];
`endif
        wire port_wr = wr && !(k < 2 && mac_active);
        wire role_write = wr && a == 8'h10 + k;
        assign slot_ready[k] = push_ready;
`ifdef AGG_ETH
        assign slot_routes[k] = 1'b0;
        wire run_rx = rx_image;
`else
        // Reuse the otherwise unused byte-stream handshake on this build.
        assign slot_routes[k] = role[7:5] == 3'b110 && role[1:0] == 1 && !rx_framed[k] && !busy;
        wire run_rx = rx_image && !role[6];
`endif
        port_ctl ctl (
            .clk(clk), .rst_n(rst_n),
            // Any address in 0xA0+8k..0xA7+8k appends a program byte, because
            // host writes auto-increment the address within a frame.
            .role_we(role_write && !slot_block && !mac_conflict), .prog_we(port_wr && a[7:3] == 5'h14 + k),
            .ctl_we(port_wr && a == 8'h38 + k), .fail_clr(wr && a == 8'he8 + k),
            .rx_framed(rx_framed[k]), .wdata(bus_wdata), .swap_data(bus_swap_data),
            .tick_hi(ticks[31:8]),
            .role(role), .rejected(rejected), .overrun(overrun), .saw_bad(saw_bad),
            .drops(drops), .bank_status(bank_status),
            .fail_info(fail_info), .fail_tick_hi(fail_tick_hi),
            .rx_crc_err(rx_crc_err), .rx_gap(rx_gap),
            .rx_dup(rx_dup), .rx_flow_err(rx_flow_err),
            .command(command), .data(data), .stream_clear(stream_clear),
            .busy(busy), .valid(valid), .timed_out(timed_out), .mismatch(mismatch),
            .complete_rx(run_rx), .result(result), .exec_pc(exec_pc),
            .bank_clear(bank_clear), .bank_stream_clear(bank_stream_clear),
            .bank_write(bank_write), .bank_wdata(bank_wdata), .bank_swap(bank_swap),
            .active_bank(active_bank), .bank_ready(bank_ready),
            .bank_full(bank_full), .bank_ack(bank_ack),
            .more(more), .emit(emit),
            .tx_data(tx_data), .tx_valid(tx_valid), .tx_eof(tx_eof), .rx_ready(rx_ready),
            .tx_pop(tx_pop), .rx_push(rx_push), .rx_bad_pulse(rx_bad), .rx_data(rx_data),
            .push(push), .push_data(push_data), .push_ready(push_ready), .room2(room2),
            .queue_empty(queue_empty[k]),
            .mark(mark), .commit(commit), .rollback(rollback),
            .o_valid(o_valid[k]), .o_last(o_last[k]),
            .o_data(o_data[8*k +: 8]),
            .start_here(start_valid && start_out == k), .start_flow(o_flow[3*k +: 3]),
            .header_seq(header_seq), .header_len_m1(header_len_m1), .o_ready(port_ready)
        );
        // In wide mode, dispatch lane 4 belongs to the wide output and
        // lane 5 is never ready, so its engine port carries no chunk.
        if (k == 1) begin : lane1
            assign o_ready[k] = mac_active ? mac_take : port_ready;
        end else if (k == 4) begin : lane4
            assign o_ready[k] = wide ? wide_ready : port_ready;
        end else if (k == 5) begin : lane5
            assign o_ready[k] = wide ? 1'b0 : port_ready;
        end else begin : lane
            assign o_ready[k] = port_ready;
        end
        wire_engine engine (
            .clk(clk), .rst_n(rst_n),
            .stream_clear(stream_clear), .more(more), .emit(emit),
            .mem_fetch(mem_fetch), .mem_store(mem_store), .mem_address(mem_address),
            .mem_data(mem_data), .mem_word(mem_word),
`ifdef FABRIC_BANKS
            .bank_clear(bank_clear), .bank_stream_clear(bank_stream_clear),
            .bank_write(bank_write), .bank_wdata(bank_wdata), .bank_swap(bank_swap),
            .active_bank(active_bank), .bank_ready(bank_ready),
            .bank_full(bank_full), .bank_ack(bank_ack), .exec_pc(exec_pc),
`endif
`ifdef AGG_ETH
            .sense2(eng_sense[3*k+2]),
            .tx_data(tx_data), .tx_valid(tx_valid), .tx_eof(tx_eof), .tx_pop(tx_pop),
            .rx_data(rx_data), .rx_push(rx_push), .rx_eof(rx_eof), .rx_bad(rx_bad),
            .rx_ready(rx_ready),
`endif
            .slow_clear(1'b0), .response_clear(1'b0), .history_clear(1'b0),
            .handoff(1'b0), .reactive(), .response_ready(), .entry_index(),
            .entry_data(8'b0), .entry_valid(1'b0), .commit(), .staged_index(),
            .staged_value(), .history(), .history_page(),
            .sense(engine_sense), .command(command), .data(data),
            .busy(busy), .fault(fault), .valid(valid), .timed_out(timed_out),
            .mismatch(mismatch), .rx_image(rx_image), .tx_image(tx_image),
            .exchange_image(), .uses_aux(), .result(result),
            .pins(eng_pins[3*k +: 3]), .oe(eng_oe[3*k +: 3])
        );
`ifndef FABRIC_BANKS
        assign {active_bank, bank_ready, bank_full, bank_ack} = 4'b0;
        assign exec_pc = 5'b0;
        wire _unused_banks = &{bank_clear, bank_stream_clear, bank_write, bank_wdata, bank_swap, 1'b0};
`endif
`ifndef AGG_ETH
        assign {tx_pop, rx_push, rx_eof, rx_bad} = 4'b0;
        assign rx_data = 8'b0;
`endif
        // Inject after the parser: store readiness depends on rollback, so
        // feeding the ready-qualified strobe into the parser creates a loop.
        wire from_mac = k == 0 && mac_active;
        // port_store accepts only the first mark while a region is open.
        // A release before commit restores the ordinary parser rollback.
        wire speculative = slot_lock[k] && slot_staging;
        wire ingress = from_mac ? mac_push : push || slot_push[k];
        wire [7:0] ingress_data = from_mac ? mac_payload : slot_lock[k] ? slot_payload : push_data;
        port_store store (
            .clk(clk), .rst_n(rst_n),
            .fetch(mem_fetch), .store(mem_store), .address(mem_address),
            .store_data(mem_data), .instruction(mem_word),
            .push(ingress), .push_data(ingress_data), .push_ready(push_ready),
            .mark(from_mac ? mac_mark : speculative ? !slot_commit : mark),
            .commit(from_mac ? mac_commit : speculative ? slot_commit : commit),
            .rollback(from_mac ? mac_rollback : !speculative && rollback), .used(used),
            .pop(q_pop[k]), .head_valid(head_valid), .head_count(head_count),
            .head(head), .stored(stored), .empty(queue_empty[k])
        );
        assign eng_busy[k] = busy;
        assign q_valid[k] = head_valid;
        assign q_head[8*k +: 8] = head;
        // Scratch comparison: include both prefetched bytes on reserved result queues only.
        assign q_count[9*k +: 9] = stored + {7'b0, slot_lock[k] ? head_count : {1'b0,head_valid}};
        // Free bytes, counting speculative framed bytes as used.
        assign q_free[9*k +: 9] = 9'd384 - used;
        assign q_push[k] = ingress && push_ready;
        assign in_flow[3*k +: 3] = from_mac ? mac_flow : role[4:2];
        assign in_enable[k] = from_mac ? mac_receive : role[7] && role[1:0] == 2'd1;
        assign role_all[8*k +: 8] = role;
        assign status_all[8*k +: 8] = {rx_image || tx_image, saw_bad, head_valid,
                                       overrun, mismatch, timed_out, fault, busy};
        assign fill_all[8*k +: 8] = stored[8:1] == 8'hff ? 8'hff : stored[8:1];
        assign drops_all[8*k +: 8] = {4'b0, drops};
        assign bank_status_all[8*k +: 8] = bank_status;
        assign fail_info_all[8*k +: 8] = fail_info;
        // Preserve the host byte layout and tick units; round down to 256 clocks.
        assign fail_tick_all[32*k +: 32] = {fail_tick_hi, 8'b0};
        assign rx_crc_err_all[8*k +: 8] = {4'b0, rx_crc_err};
        assign rx_gap_all[8*k +: 8] = {4'b0, rx_gap};
        assign rx_dup_all[8*k +: 8] = {4'b0, rx_dup};
        assign rx_flow_err_all[8*k +: 8] = {4'b0, rx_flow_err};
        wire _unused = &{rx_eof, rejected, 1'b0};
    end endgenerate


`ifdef AGG_NO_ALLOC
    assign {alloc_auto, alloc_mode, policy_change} = 3'b000;
`else
    alloc_policy #(.P(P), .F(F)) policy (
        .clk(clk), .rst_n(rst_n), .cfg_we(wr && a == 8'h2b), .cfg(bus_wdata[1:0]),
        .in_enable(in_enable), .in_flow(in_flow), .q_count(q_count),
        .weight(weight), .eligible(eligible),
        .auto_en(alloc_auto), .urgent(alloc_mode), .change(policy_change)
    );
`endif
    dispatch #(.P(P), .F(F)) sched (
        .clk(clk), .rst_n(rst_n),
        .q_valid(q_valid), .q_head(q_head), .q_pop(q_pop), .q_count(q_count),
        .in_flow(in_flow), .in_enable(in_enable),
        .o_ready(o_ready), .o_valid(o_valid), .o_data(o_data),
        .o_first(o_first), .o_last(o_last), .o_flow(o_flow),
        .start_valid(start_valid), .start_out(start_out), .start_seq(start_seq),
        .start_len(start_len),
        .eligible(sched_eligible), .weight(weight), .chunk_max(chunk_max),
        .alloc_mode(alloc_mode), .alloc_auto(alloc_auto), .policy_change(policy_change),
        .min_chunk(min_chunk), .max_age({max_age4, 2'b00}),
        .prio(prio), .q_push(q_push), .q_free(q_free),
        .sent_bytes(sent_bytes), .seq(seq)
    );

    // ---- Wide output -------------------------------------------------------
    wire wide_valid;
    wire [3:0] wide_data;
    wide_out wide_port (
        .clk(clk), .rst_n(rst_n), .enable(wide),
        .o_valid(o_valid[4]), .o_last(o_last[4]), .o_data(o_data[39:32]),
        .start_here(start_valid && start_out == 3'd4), .start_flow(o_flow[14:12]),
        .header_seq(header_seq), .header_len_m1(header_len_m1), .o_ready(wide_ready),
        .credit_in(ui_in[4]), .dout(wide_data), .valid_out(wide_valid)
    );

    // ---- Pins ------------------------------------------------------------
    wire [7:0] pin_rdata;
    wire pin_reject, event_pin;
    wire [6:0] pin_uo;
    wire [7:0] pin_uio, pin_oe;
    // Wide mode takes uo[4], uo[5], uio[4], uio[5] for data and uo[6] for
    // valid. The pin mux keeps its own outputs for every other pad.
    wire slot_conflict = wr && slot_block;
`ifdef AGG_SENSOR_FIXTURE
    // FPGA-only pad isolation; no fixture pins on the TT top.
    // Arbitrary bytecode is not wired to either on-board sensor.
    assign sensor_select = slot_program ? 2'b0 : {slot_spi && !slot_use5, slot_active && !slot_spi};
`endif
    agg_transaction transactions (
        .clk(clk), .rst_n(rst_n), .wr(wr), .addr(a), .wdata(bus_wdata), .rdata(slot_rdata),
        .sense({ui_in[5],ui_in[6],uio_in[7:6]}), .conflict(slot_conflict),
        .event_pin(event_pin), .packet_commit(mac_commit),
        .io_free(ext_config[18:16] == 7 && ext_config[26:24] == 7),
        .spi_free(!wide && ext_config[2:0] == 7 && ext_config[10:8] == 7),
        .mixed_idle(!native_config[40] && ext_config[13]),
        .mixed_active(slot_mixed), .i2c_connect(i2c_connect),
        .p5_free(role_all[47:40] == 0 && !eng_busy[5] && native_config[38:37] == 0),
        .routes(slot_routes), .ready(slot_ready), .locked(slot_lock),
        .active(slot_active), .spi_owned(slot_spi), .use5(slot_use5), .program_mode(slot_program),
        .push(slot_push), .staging(slot_staging), .publish_commit(slot_commit), .payload(slot_payload), .pad_data(slot_io), .pad_oe(slot_oe), .pad_cs(slot_cs));
    assign uo_out[6:0] = wide ? {wide_valid, wide_data[3:2], pin_uo[3:0]} :
        {slot_spi ? slot_cs[1] : pin_uo[6], slot_mixed ? i2c_connect : slot_use5 ? slot_cs[0] : pin_uo[5], pin_uo[4:0]};
    assign uio_out = {slot_active ? slot_io : pin_uio[7:6], wide ? wide_data[1:0] : pin_uio[5:4], pin_uio[3:0]};
    assign uio_oe = {slot_active ? slot_oe : pin_oe[7:6], wide ? 2'b11 : pin_oe[5:4], pin_oe[3:0]};
    wire pin_write = wr && a <= 8'h09;
    wire [17:0] routed_pins = {eng_pins[17:6],mac_active ? mac_pins : eng_pins[5:3],eng_pins[2:0]};
    wire [17:0] routed_oe = {eng_oe[17:6],mac_active ? 3'b111 : eng_oe[5:3],eng_oe[2:0]};
    port_pins pins (
        .clk(clk), .rst_n(rst_n),
        .eng_pins(routed_pins), .eng_oe(routed_oe), .eng_busy(eng_busy), .eng_sense(eng_sense),
        .ui_in(ui_in[6:0]), .uio_in(uio_in),
        .uo_out(pin_uo), .uio_out(pin_uio), .uio_oe(pin_oe),
        .port_cfg(native_config), .ext_cfg(ext_config), .event_pin(event_pin),
        .cfg_we(pin_write && !slot_block && !mac_conflict), .cfg_addr(a[3:0]), .cfg_wdata(bus_wdata),
        .cfg_rdata(pin_rdata), .cfg_reject(pin_reject)
    );

    // ---- Readback ----------------------------------------------------------
    // 16-bit counters: reading the low byte snapshots the high byte.
    reg [7:0] snap;
    always @(posedge clk)
        if (bus_valid && !bus_write) begin
            if (a[7:4] == 4'h6 && !a[0]) snap <= sent_bytes[16*a[3:1] + 8 +: 8];
            if (a[7:4] == 4'h7 && !a[0]) snap <= {4'b0, seq[12*a[3:1] + 8 +: 4]};
        end
    wire [7:0] fail_tick_off = a - 8'hd0;
    wire [2:0] fail_tick_port = fail_tick_off[4:2];
    wire [1:0] fail_tick_byte = fail_tick_off[1:0];
    always @* begin
        bus_rdata = 8'h00;
        if (a <= 8'h09) bus_rdata = pin_rdata;
        else if (a[7:3] == 5'h02 && a[2:0] < P) bus_rdata = role_all[8*a[2:0] +: 8];      // 0x10
        else if (a[7:3] == 5'h03 && a[2:0] < P) bus_rdata = eligible[F*a[2:0] +: F];      // 0x18
        else if (a[7:3] == 5'h04) bus_rdata = weight[8*a[2:0] +: 8];                     // 0x20
        else if (a == 8'h28) bus_rdata = {2'b0, chunk_max};
        else if (a == 8'h29) bus_rdata = {2'b0, rx_framed};
        else if (a == 8'h2a) bus_rdata = {7'b0, wide};
        else if (a == 8'h2b) bus_rdata = {6'b0, alloc_auto, alloc_mode};
        else if (a == 8'h2c) bus_rdata = {2'b0, min_chunk};
        else if (a == 8'h2d) bus_rdata = max_age4;
        else if (a == 8'h2e) bus_rdata = prio[7:0];
        else if (a == 8'h2f) bus_rdata = prio[15:8];
        else if (a[7:3] == 5'h07 && a[2:0] < P) bus_rdata = bank_status_all[8*a[2:0] +: 8];   // 0x38
        else if (a[7:3] == 5'h08 && a[2:0] < P) bus_rdata = status_all[8*a[2:0] +: 8];        // 0x40
        else if (a[7:3] == 5'h09 && a[2:0] < P) bus_rdata = fill_all[8*a[2:0] +: 8];          // 0x48
        else if (a == 8'h16 || a == 8'h17 || a == 8'h1e || a == 8'h1f ||
                 a == 8'h52 || a == 8'h53 || a == 8'h5e || a == 8'h5f) bus_rdata = mac_rdata;
        else if (a == 8'h50) bus_rdata = host_errors;
        else if (a == 8'h51) bus_rdata = {7'b0, pin_reject};
        else if (a[7:2] == 6'h15)
            bus_rdata = a[1:0] == 2'd0 ? ticks[7:0] :
                        a[1:0] == 2'd1 ? tick_snap[7:0] :
                        a[1:0] == 2'd2 ? tick_snap[15:8] : tick_snap[23:16];                  // 0x54..0x57
        else if (a[7:3] == 5'h0b && a[2:0] < P) bus_rdata = rx_flow_err_all[8*a[2:0] +: 8];   // 0x58
        else if (a[7:4] == 4'h6) bus_rdata = a[0] ? snap : sent_bytes[16*a[3:1] +: 8];
        else if (a[7:4] == 4'h7) bus_rdata = a[0] ? snap : seq[12*a[3:1] +: 8];
        else if (a[7:3] == 5'h10 && a[2:0] < P) bus_rdata = drops_all[8*a[2:0] +: 8];         // 0x80
        else if (a[7:3] == 5'h11 && a[2:0] < P) bus_rdata = rx_crc_err_all[8*a[2:0] +: 8];    // 0x88
        else if (a[7:3] == 5'h12 && a[2:0] < P) bus_rdata = rx_gap_all[8*a[2:0] +: 8];        // 0x90
        else if (a[7:3] == 5'h13 && a[2:0] < P) bus_rdata = rx_dup_all[8*a[2:0] +: 8];        // 0x98
        else if (a >= 8'hd0 && a < 8'he8)
            bus_rdata = fail_tick_all[{fail_tick_port, fail_tick_byte, 3'b000} +: 8];         // 0xD0..0xE7
        else if (a[7:3] == 5'h1d && a[2:0] < P) bus_rdata = fail_info_all[8*a[2:0] +: 8];     // 0xE8..0xED
        else if (a[7:3] == 5'h06 || a >= 8'hf4 || a[7:1] == 7'h77) bus_rdata = slot_rdata;
        else if (a == 8'hf0) bus_rdata = "A";
        else if (a == 8'hf1) bus_rdata = "G";
        else if (a == 8'hf2) bus_rdata = "G";
        else if (a == 8'hf3) bus_rdata = "1";
    end
    wire _unused = &{ena, start_len[5], fail_tick_off[7:5], 1'b0};
endmodule
