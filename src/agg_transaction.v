`default_nettype none
// One transaction slot on the extension pins. Native and bytecode execution
// use the same link, timebase, TX/RX banks and queue publication mechanism.
module agg_transaction (
    input wire clk, rst_n, wr,
    input wire [7:0] addr, wdata,
    output reg [7:0] rdata,
    input wire [3:0] sense, // {ui5,ui6,uio7,uio6}, synchronized here
    input wire spi_free, io_free, p5_free,
    input wire [5:0] routes, ready,
    input wire conflict,
    output wire active, spi_owned, use5, program_mode,
    output wire [5:0] locked,
    output wire [5:0] push,
    output wire [7:0] payload,
    output reg [1:0] pad_data, pad_oe, pad_cs
);
    reg [7:0] control, format, rate, period;
    reg [4:0] wlen, rlen, skip;
    reg scripted, profile;
    // While armed, TX is immutable except for the native register target.
    // The top four bytes double as control words; no new instruction RAM.
    wire [31:0] phases;
    reg [1:0] page;
    reg [7:0] tx [0:15];
    reg [7:0] rx [0:15];
    reg [3:0] meta, pins;
    reg launch, pending, complete, rejected, looping, publishing;
    reg [7:0] completed;
    reg [2:0] fault;
    reg [4:0] received, offset;
    wire target = control[6], i2c = control[5];
    assign active = control[7];
    assign program_mode = active && (scripted || profile);
    assign phases = {tx[15], tx[14], tx[13], tx[12]};
    assign spi_owned = active && !i2c;
    assign use5 = spi_owned && (target || format[3]);
    assign locked = active && control[3] ? (6'd1 << control[2:0]) : 6'b0;
    wire [3:0] link_tx, link_pos, step_addr;
    wire [7:0] link_rx, step_rx;
    wire link_stb, link_busy, link_done, call_link, call_start;
    wire step_busy, step_done, step_emit, step_drive, step_select, select_low;
    wire [1:0] step_data, step_oe;
    wire [2:0] link_error, step_error;
    wire [20:0] elapsed;
    wire tick_clear;
    wire sck, cs, dout, oe, scl_low, sda_low;
    wire [7:0] tx_byte = tx[scripted ? step_addr : link_tx];
    wire [3:0] index = scripted ? received[3:0] : link_pos;
    wire [7:0] incoming = scripted && !call_link ? step_rx : link_rx;
    wire valid = active && (scripted ? (call_link ? link_stb : step_emit) : link_stb);
    wire busy = active && (scripted ? step_busy : link_busy);
    wire done = active && (scripted ? step_done : link_done);
    wire [2:0] code = scripted ? step_error : link_error;
    wire [4:0] nbytes = valid ? {1'b0,index} + 1'b1 : received;
    wire running = pending || busy || publishing || launch;
    // The link is idle during the inter-poll gap. Completion and every
    // stalled publication clock leave elapsed at zero; count only after drain.
    wire poll_gap = looping && !running;
    wire cmd = wr && addr == 8'h35;
    wire stop_auto = cmd && wdata == 4;
    wire abort_slot = wr && addr == 8'h30 && !wdata[7];
    wire profile_ok = !profile || (!scripted && !wdata[6] && wlen >= 1 && wlen <= 12);
    wire config_ok = io_free && profile_ok && (!scripted || (!wdata[6] && spi_free)) &&
        (wdata[5] || (spi_free && (!(wdata[6] || format[3]) || p5_free))) &&
        (!wdata[3] || (!wdata[6] && |(routes & (6'd1 << wdata[2:0])))) &&
        !(wdata[6] && wdata[4]) && wlen <= 16 && rlen <= 16;
    wire [3:0] window = {page[0],addr[2:0]};
    assign payload = rx[offset[3:0]];
    // Only present an accepted push. A full queue holds publication and
    // prevents the next poll; it never advances the index or discards data.
    assign push = publishing && !abort_slot ? locked & ready & routes : 6'b0;

    wire [5:0] tx_span = !i2c && format[7] ? {wlen,1'b0} : {1'b0,wlen};
    agg_steps steps(.clk(clk), .rst_n(rst_n), .enable(active && scripted && !abort_slot),
        .start(launch), .byte_in(tx_byte), .pins(pins[2:0]), .elapsed(elapsed),
        .half_period(rate), .open_drain(i2c),
        .received(received), .tx_span(tx_span), .rx_span(i2c ? {1'b0,rlen} : tx_span),
        .link_index(link_tx), .link_done(link_done), .link_error(link_error),
        .address(step_addr), .tick_clear(tick_clear), .link_enable(call_link), .link_start(call_start),
        .busy(step_busy), .done(step_done), .error(step_error), .drive(step_drive),
        .select_write(step_select), .select_low(select_low), .data(step_data), .oe(step_oe),
        .emit(step_emit), .result(step_rx));
    // Clear the shared timer on a registered return before the first delay.
    agg_link link(.clk(clk), .rst_n(rst_n), .enable(active && (!scripted || (call_link && !link_done))),
        .start(scripted ? call_start : launch), .target(target), .i2c(i2c),
        .profile(profile), .phases(phases),
        .cpol(format[1]), .cpha(format[0]), .lsb(format[2]), .fast(format[7]),
        .rate(rate), .wlen(wlen), .rlen(rlen), .bits_m1(format[7:4]),
        .tx_data(tx_byte), .tx_index(link_tx), .rx_data(link_rx), .rx_index(link_pos),
        .rx_valid(link_stb), .sck_i(pins[1]), .sda_i(pins[0]), .cs_i(pins[3]), .di(pins[2]),
        .sck_o(sck), .cs_o(cs), .dout(dout), .dout_oe(oe),
        .scl_low(scl_low), .sda_low(sda_low), .busy(link_busy), .done(link_done), .error(link_error),
        .poll_gap(poll_gap), .tick_mode(active && scripted && !call_link),
        .tick_clear(tick_clear), .elapsed(elapsed));

    always @(posedge clk) begin
        meta <= sense;
        pins <= meta;
        if (!rst_n || !active || abort_slot || (scripted && (!step_busy || step_done))) begin
            pad_data <= 0;
            pad_oe <= 0;
            pad_cs <= 3;
        end else if (scripted && !call_link) begin
            if (step_drive) begin
                pad_data <= i2c ? 2'b0 : step_data;
                pad_oe <= i2c ? step_oe & ~step_data : step_oe;
            end
            if (step_select && !i2c)
                pad_cs <= {format[3] || !select_low, !format[3] || !select_low};
        end else if (i2c) begin
            pad_data <= 0;
            pad_oe <= {scl_low,sda_low};
            pad_cs <= 3;
        end else begin
            pad_data <= {sck,dout};
            pad_oe <= {!target,oe};
            pad_cs <= {target || format[3] || cs, target || !format[3] || cs};
        end
    end

    // The host can write TX only while disabled; target writes require an
    // active slot. Select one write port before decoding the byte address.
    wire host_tx_write = !active && wr && addr >= 8'hf8;
    wire target_tx_write = valid && i2c && target;
    wire [3:0] tx_wr_addr = active ? index : window;
    wire [7:0] tx_wr_data = active ? incoming : wdata;
    integer i;
    always @(posedge clk) begin
        if (!rst_n) begin
            control <= 0; format <= 8'h70; rate <= 10; period <= 0;
            wlen <= 0; rlen <= 0; skip <= 0; page <= 0; scripted <= 0; profile <= 0;
            launch <= 0; pending <= 0; complete <= 0; rejected <= 0;
            looping <= 0; publishing <= 0; offset <= 0;
            fault <= 0; received <= 0; completed <= 0;
            for (i=0; i<16; i=i+1) begin tx[i] <= 0; rx[i] <= 0; end
        end else begin
            launch <= 0;
            if (wr && addr == 8'hf7) page <= wdata[1:0];
            if (cmd && wdata == 2) begin complete <= 0; rejected <= 0; fault <= 0; end
            if (conflict) rejected <= 1;
            if (wr && addr == 8'h30 && wdata[7]) begin
                if (active || !config_ok) rejected <= 1;
                else begin
                    control <= wdata;
                    complete <= 0;
                    fault <= 0;
                    received <= 0;
                end
            end
            if (wr && ((addr >= 8'h31 && addr <= 8'h34) || addr == 8'hf4 ||
                       addr == 8'hf5 || addr >= 8'hf8)) begin
                if (active) rejected <= 1;
                else case (addr)
                    8'h31: format <= wdata;
                    8'h32: rate <= wdata;
                    8'h33: wlen <= |wdata[7:5] ? 5'd31 : wdata[4:0];
                    8'h34: rlen <= |wdata[7:5] ? 5'd31 : wdata[4:0];
                    8'hf4: begin skip <= wdata[4:0]; scripted <= wdata[7]; profile <= wdata[6]; end
                    8'hf5: period <= wdata;
                    default: ; // TX window handled by the shared write port
                endcase
            end
            if (host_tx_write || target_tx_write) tx[tx_wr_addr] <= tx_wr_data;
            if (valid) begin
                rx[index] <= incoming;
                received <= nbytes;
            end
            if (cmd && wdata == 1) begin
                if (!active || target || running || looping) rejected <= 1;
                else begin
                    launch <= 1; pending <= 1; complete <= 0; fault <= 0;
                    received <= 0; looping <= control[4];
                end
            end else if (poll_gap && !stop_auto && elapsed[15:0] == {period,8'b0}) begin
                launch <= 1; pending <= 1; received <= 0;
            end
            if (stop_auto) looping <= 0;
            if (done) begin
                pending <= 0;
                complete <= 1;
                completed <= completed + 1'b1;
                fault <= code;
                if (code != 0) looping <= 0;
                if (code == 0 && control[3] && nbytes > skip) begin
                    publishing <= 1;
                    offset <= skip;
                end
            end
            if (|push) begin
                offset <= offset + 1'b1;
                if (offset + 1'b1 == received) publishing <= 0;
            end
            if (abort_slot) begin
                control <= 0; pending <= 0; launch <= 0; publishing <= 0; looping <= 0;
            end
        end
    end
    always @* begin
        case (addr)
            8'h30: rdata = control;
            8'h31: rdata = format;
            8'h32: rdata = rate;
            8'h33: rdata = {3'b0,wlen};
            8'h34: rdata = {3'b0,rlen};
            8'h36: rdata = {active,running,complete,rejected,looping,fault};
            8'h37: rdata = {3'b0,received};
            8'hf4: rdata = {scripted,profile,1'b0,skip};
            8'hf5: rdata = period;
            8'hf6: rdata = completed;
            8'hf7: rdata = {6'b0,page};
            default: rdata = addr >= 8'hf8 ? (page[1] ? tx[window] : rx[window]) : 8'd0;
        endcase
    end
`ifdef AGG_TRANSACTION_FORMAL
    `include "formal/agg_transaction_properties.vh"
`endif
endmodule
`default_nettype wire
