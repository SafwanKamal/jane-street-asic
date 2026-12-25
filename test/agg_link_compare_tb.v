// Lockstep comparison of agg_link with the agg_spi/agg_i2c pair it replaces.
// Every defined output is compared on every clock under random traffic.
// With AGG_LINK_ADAPTER, agg_spi and agg_i2c instead become thin shells around
// agg_link, so the unchanged legacy pin-level tests can run against it.
`default_nettype none
`timescale 1ns / 1ps

`ifdef AGG_LINK_ADAPTER
module agg_spi (
    input  wire clk, rst_n, enable, start, target, cpol, cpha, lsb,
    input  wire [7:0] half_period, input wire [4:0] count, input wire [3:0] bits_m1,
    input  wire [7:0] tx_data, output wire [3:0] tx_index,
    output wire [7:0] rx_data, output wire [3:0] rx_index, output wire rx_valid,
    input  wire sck_i, cs_i, di, output wire sck_o, cs_o, dout, dout_oe,
    output wire busy, done, output wire [2:0] error);
    agg_link link (.clk(clk), .rst_n(rst_n), .enable(enable), .start(start),
        .profile(1'b0), .phases(32'd0),
        .target(target), .i2c(1'b0), .cpol(cpol), .cpha(cpha), .lsb(lsb), .fast(1'b1),
        .rate(half_period), .wlen(count), .rlen(5'd3), .bits_m1(bits_m1),
        .tx_data(tx_data), .tx_index(tx_index), .rx_data(rx_data), .rx_index(rx_index),
        .rx_valid(rx_valid), .sck_i(sck_i), .cs_i(cs_i), .di(di), .sda_i(di),
        .sck_o(sck_o), .cs_o(cs_o), .dout(dout), .dout_oe(dout_oe), .scl_low(),
        .sda_low(), .busy(busy), .done(done), .error(error), .tick_mode(1'b0),
        .tick_clear(1'b0), .poll_gap(1'b0), .elapsed());
endmodule

module agg_i2c (
    input  wire clk, rst_n, enable, start, target, fast, input wire [6:0] address,
    input  wire [4:0] wlen, rlen, input wire [7:0] tx_data, output wire [3:0] tx_index,
    output wire [7:0] rx_data, output wire [3:0] rx_index, output wire rx_valid,
    input  wire scl_i, sda_i, output wire scl_low, sda_low,
    output wire busy, done, output wire [2:0] error);
    agg_link link (.clk(clk), .rst_n(rst_n), .enable(enable), .start(start),
        .profile(1'b0), .phases(32'd0),
        .target(target), .i2c(1'b1), .cpol(1'b1), .cpha(1'b1), .lsb(1'b1), .fast(fast),
        .rate({1'b1, address}), .wlen(wlen), .rlen(rlen), .bits_m1(4'd12),
        .tx_data(tx_data), .tx_index(tx_index), .rx_data(rx_data), .rx_index(rx_index),
        .rx_valid(rx_valid), .sck_i(scl_i), .cs_i(sda_i), .di(!sda_i), .sda_i(sda_i),
        .sck_o(), .cs_o(), .dout(), .dout_oe(), .scl_low(scl_low),
        .sda_low(sda_low), .busy(busy), .done(done), .error(error), .tick_mode(1'b0),
        .tick_clear(1'b0), .poll_gap(1'b0), .elapsed());
endmodule
`else

module agg_link_compare_tb;
    reg clk = 0;
    always #10 clk = ~clk;

    reg rst_n = 0, enable = 0, start = 0, target = 0, i2c = 0;
    reg cpol = 0, cpha = 0, lsb = 0, fast = 0, tick_mode = 0, tick_clear = 0;
    reg [7:0] rate = 10;
    reg [4:0] wlen = 1, rlen = 0;
    reg [3:0] bits_m1 = 7;
    reg peer_sck = 1, peer_cs = 1, peer_di = 0, peer_sda = 1;

    // ---- Legacy pair, muxed as agg_transaction does -----------------------
    wire [3:0] s_tx, s_pos, w_tx, w_pos, l_tx, l_pos;
    wire [7:0] s_rx, w_rx, l_rx;
    wire s_stb, s_busy, s_done, w_stb, w_busy, w_done, l_stb, l_busy, l_done;
    wire [2:0] s_err, w_err, l_err;
    wire r_sck, r_cs, r_dout, r_oe, r_scl, r_sda;
    wire l_sck, l_cs, l_dout, l_oe, l_scl, l_sda;
    wire [20:0] elapsed;
    reg [7:0] ref_mem [0:15];
    reg [7:0] new_mem [0:15];

    // Same pin latency as the slot: one output flop, two input flops.
    reg scl_pad = 0, sda_pad = 0;
    reg [1:0] sck_s = 3, cs_s = 3, di_s = 0, sda_s = 3;
    wire scl_bus = i2c ? peer_sck && !scl_pad : peer_sck;
    wire sda_bus = peer_sda && !sda_pad;
    always @(posedge clk) begin
        scl_pad <= r_scl;
        sda_pad <= r_sda;
        sck_s <= {sck_s[0], scl_bus};
        cs_s  <= {cs_s[0], peer_cs};
        di_s  <= {di_s[0], peer_di};
        sda_s <= {sda_s[0], sda_bus};
    end

    agg_spi spi (.clk(clk), .rst_n(rst_n), .enable(enable && !i2c), .start(start),
        .target(target), .cpol(cpol), .cpha(cpha), .lsb(lsb), .half_period(rate),
        .count(wlen), .bits_m1(bits_m1), .tx_data(ref_mem[s_tx]), .tx_index(s_tx),
        .rx_data(s_rx), .rx_index(s_pos), .rx_valid(s_stb), .sck_i(sck_s[1]),
        .cs_i(cs_s[1]), .di(di_s[1]), .sck_o(r_sck), .cs_o(r_cs), .dout(r_dout),
        .dout_oe(r_oe), .busy(s_busy), .done(s_done), .error(s_err));
    agg_i2c twi (.clk(clk), .rst_n(rst_n), .enable(enable && i2c), .start(start),
        .target(target), .fast(fast), .address(rate[6:0]), .wlen(wlen), .rlen(rlen),
        .tx_data(ref_mem[w_tx]), .tx_index(w_tx), .rx_data(w_rx), .rx_index(w_pos),
        .rx_valid(w_stb), .scl_i(sck_s[1]), .sda_i(sda_s[1]), .scl_low(r_scl),
        .sda_low(r_sda), .busy(w_busy), .done(w_done), .error(w_err));
    agg_link link (.clk(clk), .rst_n(rst_n), .enable(enable), .start(start),
        .profile(1'b0), .phases(32'd0),
        .target(target), .i2c(i2c), .cpol(cpol), .cpha(cpha), .lsb(lsb), .fast(fast),
        .rate(rate), .wlen(wlen), .rlen(rlen), .bits_m1(bits_m1),
        .tx_data(new_mem[l_tx]), .tx_index(l_tx), .rx_data(l_rx), .rx_index(l_pos),
        .rx_valid(l_stb), .sck_i(sck_s[1]), .cs_i(cs_s[1]), .di(di_s[1]),
        .sda_i(sda_s[1]), .sck_o(l_sck), .cs_o(l_cs), .dout(l_dout), .dout_oe(l_oe),
        .scl_low(l_scl), .sda_low(l_sda), .busy(l_busy), .done(l_done), .error(l_err),
        .tick_mode(tick_mode), .tick_clear(tick_clear), .poll_gap(1'b0), .elapsed(elapsed));

    wire       r_stb = i2c ? w_stb : s_stb;
    wire [3:0] r_pos = i2c ? w_pos : s_pos;
    wire [7:0] r_rx  = i2c ? w_rx : s_rx;
    wire       r_done = i2c ? w_done : s_done;
    wire [2:0] r_err = i2c ? w_err : s_err;
    wire [12:0] want = {r_sck, r_cs, r_dout, r_oe, r_scl, r_sda, i2c ? w_busy : s_busy,
                        r_done, r_err, r_stb, 1'b0};
    wire [12:0] got  = {l_sck, l_cs, l_dout, l_oe, l_scl, l_sda, l_busy,
                        l_done, l_err, l_stb, 1'b0};

    // ---- Checks ------------------------------------------------------------
    integer cycle = 0, bytes = 0, k;
    integer ends [0:31];            // {i2c, target, error}
    reg [20:0] want_ticks = 0;
    reg cpol_q = 0, settled = 0, enable_q = 0, resting = 0;
    initial for (k = 0; k < 32; k = k + 1) ends[k] = 0;

    task fail(input [8*12-1:0] what);
        begin
            $display("FAIL %0s at cycle %0d i2c=%b target=%b want=%b got=%b", what,
                     cycle, i2c, target, want, got);
            $finish;
            $stop;
        end
    endtask

    always @(negedge clk) begin
        cycle = cycle + 1;
        // Idle SCK follows cpol at once instead of one clock later.
        if (settled && cpol == cpol_q) begin
            if (want !== got) fail("outputs");
            if (r_stb && (r_pos !== l_pos || r_rx !== l_rx)) fail("rx byte");
            if (enable && !i2c && s_tx !== l_tx) fail("tx_index");
            if (resting && elapsed !== 21'd0) fail("idle elapsed");
            if (!enable_q && elapsed !== want_ticks) fail("elapsed");
        end
    end
    always @(posedge clk) begin
        settled <= rst_n;
        cpol_q  <= cpol;
        enable_q <= enable;
        resting  <= rst_n && enable && !target && !start && !l_busy;
        want_ticks <= rst_n && !enable && tick_mode && !tick_clear ? elapsed + 1'b1 : 21'd0;
        if (r_stb) begin
            bytes = bytes + 1;
            if (i2c && target) ref_mem[r_pos] <= r_rx;
        end
        if (l_stb && i2c && target) new_mem[l_pos] <= l_rx;
        if (r_done) ends[{i2c, target, r_err}] = ends[{i2c, target, r_err}] + 1;
    end

    // ---- Stimulus ----------------------------------------------------------
    integer seed = 1, cycles = 100000, only = -1;
    function integer pick(input integer limit);
        pick = $unsigned($random(seed)) % limit;
    endfunction
    task clocks(input integer count);
        begin
            repeat (count) @(posedge clk);
            #1;     // decide on settled outputs, never race the edge
        end
    endtask

    // Jump both timeout counters close to 26.2 ms without waiting for it.
    task near_timeout;
        begin
            @(negedge clk);
            #1 twi.cnt = 21'h13ff80;
            link.cnt = 21'h13ff80;
        end
    endtask

    integer i, bits, half, gap;
    task spi_controller;
        begin
            rate = pick(8) == 0 ? pick(256) : 4 + pick(8);
            for (i = 0; i < 1 + pick(3); i = i + 1) begin
                if (!s_busy && pick(3) == 0) begin   // reconfigure between frames
                    bits_m1 = pick(16);
                    lsb = pick(2);
                    cpha = pick(2);
                    wlen = pick(12) == 0 ? pick(32) : 1 + pick(bits_m1[3] ? 8 : 16);
                end
                start = 1;
                clocks(1);
                start = 0;
                bits = pick(20) == 0 ? pick(400) : 100000;
                while (bits > 0 && (s_busy || bits > 99990)) begin
                    peer_di = pick(2);
                    if (pick(50) == 0) start = 1;
                    clocks(1);
                    start = 0;
                    bits = bits - 1;
                end
                clocks(pick(3));
            end
        end
    endtask

    task spi_target;
        begin
            for (i = 0; i < 1 + pick(3); i = i + 1) begin
                if (pick(4)) peer_sck = cpol;
                clocks(pick(6));
                peer_cs = 0;
                clocks(pick(8));
                bits = wlen * (bits_m1 + 1);
                if (pick(3) == 0) bits = pick(bits + 4);
                half = 1 + pick(6);
                repeat (2 * bits) begin
                    peer_sck = !peer_sck;
                    if (pick(2)) peer_di = pick(2);
                    clocks(half);
                    if (pick(2)) peer_di = pick(2);
                    if (pick(300) == 0) begin peer_cs = 1; clocks(1 + pick(2)); peer_cs = 0; end
                end
                clocks(pick(5));
                peer_cs = 1;
                clocks(1 + pick(5));
                if (pick(4) == 0) repeat (4) begin peer_sck = !peer_sck; clocks(1 + pick(3)); end
            end
        end
    endtask

    // Slave that follows the frame well enough to reach every controller path.
    integer slot, guard;
    reg reading, addressed, scl_was, sda_was, quiet;
    task i2c_controller;
        begin
            peer_sck = 1;
            peer_sda = pick(8) != 0;    // sometimes SDA is stuck at the start
            clocks(12);
            start = 1;
            clocks(1);
            start = 0;
            slot = 0; guard = 0; reading = 0; addressed = 0;
            scl_was = 1; sda_was = 1;
            quiet = pick(3) != 0;
            clocks(2);
            while (w_busy && guard < 60000) begin
                if (scl_bus && scl_was && sda_was && !sda_bus) begin slot = -1; addressed = 0; end
                if (scl_was && !scl_bus) begin
                    slot = slot + 1;
                    if (slot == 9) begin slot = 0; addressed = 1; end
                    clocks(1 + pick(6));
                    if (slot == 8) peer_sda = (addressed && reading) || (pick(quiet ? 60 : 8) == 0);
                    else if (addressed && reading) peer_sda = pick(4) != 0;
                    else peer_sda = pick(quiet ? 2000 : 150) != 0;
                    if (!quiet && pick(40) == 0) begin peer_sck = 0; clocks(pick(400)); peer_sck = 1; end
                    if (pick(400) == 0) begin
                        peer_sck = 0; clocks(20); near_timeout; clocks(300); peer_sck = 1;
                    end
                    if (!quiet && pick(300) == 0) begin near_timeout; clocks(200); end
                end
                if (!scl_was && scl_bus && slot == 7 && !addressed) reading = sda_bus;
                if (!quiet && pick(3000) == 0) begin peer_sda = !peer_sda; clocks(pick(12)); peer_sda = !peer_sda; end
                if (!quiet && pick(3000) == 0) begin peer_sck = !peer_sck; clocks(pick(6)); peer_sck = !peer_sck; end
                if (pick(8000) == 0) guard = 60000;
                scl_was = scl_bus;
                sda_was = sda_bus;
                clocks(1);
                guard = guard + 1;
                if (slot != 8 && !addressed && guard > 700 && !quiet && pick(400) == 0) peer_sda = 1;
            end
            peer_sda = 1;
        end
    endtask

    // Master: legal frames mixed with cut bytes, foreign addresses and glitches.
    reg ack;
    task m_bit(input value);
        begin
            clocks(10 + pick(4));
            peer_sda = value;
            clocks(half);
            peer_sck = 1;
            clocks(half);
            ack = !sda_bus;
            if (pick(400) == 0) begin peer_sda = !peer_sda; clocks(pick(14)); peer_sda = value; clocks(12); end
            peer_sck = 0;
        end
    endtask
    task m_byte(input [7:0] value, input send, input nack);
        integer b;
        begin
            for (b = 7; b >= 0; b = b - 1) m_bit(send ? value[b] : 1'b1);
            m_bit(send ? 1'b1 : nack);
        end
    endtask
    task m_start;
        begin
            clocks(12); peer_sda = 1; clocks(half); peer_sck = 1; clocks(half);
            peer_sda = 0; clocks(half); peer_sck = 0;
        end
    endtask
    task m_stop;
        begin
            clocks(12); peer_sda = 0; clocks(half); peer_sck = 1; clocks(half);
            peer_sda = 1; clocks(half);
        end
    endtask
    reg [7:0] head;
    integer count;
    task i2c_target;
        begin
            peer_sck = 1; peer_sda = 1;
            clocks(14);
            half = 13 + pick(12);
            for (i = 0; i < 1 + pick(5); i = i + 1) begin
                m_start;
                head = {rate[6:0], 1'b0} | pick(2);
                if (pick(6) == 0) head = head ^ (1 << pick(8));
                m_byte(head, 1, 0);
                count = pick(6);
                if (pick(10) == 0) count = 17;
                for (gap = 0; gap < count; gap = gap + 1)
                    if (head[0]) m_byte(0, 0, gap == count - 1 && pick(6) != 0);
                    else m_byte(pick(256), 1, 0);
                if (pick(5) == 0) repeat (1 + pick(9)) m_bit(pick(2));
                if (pick(12) == 0) begin
                    clocks(20); near_timeout; clocks(300);
                end
                if (pick(3)) m_stop;
            end
            m_stop;
        end
    endtask

    integer mode;
    initial begin
        if ($value$plusargs("seed=%d", seed)) ;
        if ($value$plusargs("cycles=%d", cycles)) ;
        if ($value$plusargs("mode=%d", only)) ;
        clocks(4);
        rst_n = 1;
        clocks(12);
        while (cycle < cycles) begin
            // Mode and enable move together, as one control write does it.
            enable = 0;
            tick_mode = pick(2);
            clocks(1);
            clocks(pick(20));
            tick_clear = 1;
            clocks(pick(2));
            tick_clear = 0;
            clocks(pick(20));
            mode = only < 0 ? pick(4) : only;
            {cpol, cpha, lsb, fast} = pick(16);
            bits_m1 = pick(16);
            for (k = 0; k < 16; k = k + 1) begin
                ref_mem[k] = pick(256);
                new_mem[k] = ref_mem[k];
            end
            if (pick(4) == 0) peer_cs = 0;
            if (pick(4)) peer_sck = mode == 1 ? cpol : 1;
            clocks(1 + pick(2) * 12);
            {i2c, target} = mode;
            if (i2c) begin
                rate = pick(256);
                wlen = pick(4) == 0 ? 0 : 1 + pick(4);
                rlen = pick(3) == 0 ? 0 : 1 + pick(4);
                if (pick(10) == 0) wlen = 16;
                if (pick(10) == 0) rlen = 16;
                fast = pick(5) != 0;
            end else
                wlen = pick(12) == 0 ? pick(32) : 1 + pick(bits_m1[3] ? 8 : 16);
            enable = 1;
            if (pick(2)) tick_mode = 0;
            clocks(pick(4));
            peer_cs = 1;
            clocks(1 + pick(3));
            case (mode)
                0: spi_controller;
                1: spi_target;
                2: i2c_controller;
                default: i2c_target;
            endcase
            if (pick(30) == 0) begin rst_n = 0; clocks(2); rst_n = 1; end
        end
        for (k = 0; k < 32; k = k + 1)
            if (ends[k]) $display("ENDS i2c=%0d target=%0d error=%0d count=%0d",
                                  k / 16, (k / 8) % 2, k % 8, ends[k]);
        $display("PASS cycles=%0d bytes=%0d", cycle, bytes);
        $finish;
    end
endmodule
`endif
`default_nettype wire
