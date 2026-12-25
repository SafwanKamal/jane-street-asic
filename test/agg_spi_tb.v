// SPI testbench around agg_spi with the integration's real pin latency:
// one output register on controller/target pins and two input synchronizer flops.
// Default build is driven by cocotb (test/test_agg_spi.py). Define SELF_CHECK
// to run a standalone self-checking Icarus Verilog test directly.
`default_nettype none
`timescale 1ns / 1ps

module agg_spi_tb;
    reg clk = 1'b0;
    always #10 clk = ~clk;

    reg        rst_n       = 1'b0;
    reg        enable      = 1'b0;
    reg        start       = 1'b0;
    reg        target      = 1'b0;
    reg        cpol        = 1'b0;
    reg        cpha        = 1'b0;
    reg        lsb         = 1'b0;
    reg  [7:0] half_period = 8'd6;
    reg  [4:0] count       = 5'd1;
    reg  [3:0] bits_m1     = 4'd7;

    reg        peer_sck    = 1'b0;
    reg        peer_cs     = 1'b1;
    reg        peer_di     = 1'b0;

    wire [3:0] tx_index, rx_index;
    wire [7:0] rx_data;
    wire       rx_valid;
    wire       sck_o, cs_o, dout, dout_oe;
    wire       busy, done;
    wire [2:0] error;

    reg  [7:0] tx_mem [0:15];
    reg  [7:0] rx_mem [0:15];
    wire [7:0] tx_data = tx_mem[tx_index];

    // Real agg_transaction pad latency: 1 output register, 2 input sync flops.
    reg        sck_pad  = 1'b0;
    reg        cs_pad   = 1'b1;
    reg        dout_pad = 1'b0;
    reg        oe_pad   = 1'b0;
    reg  [1:0] sck_s    = 2'b00;
    reg  [1:0] cs_s     = 2'b11;
    reg  [1:0] di_s     = 2'b00;

    wire [3:0] bus_lines = {cs_pad, sck_pad, dout_pad, oe_pad};

    integer    rx_count        = 0;
    integer    done_count      = 0;
    reg  [2:0] last_error      = 3'd0;
    reg        rx_overlap_done = 1'b0;
    reg  [3:0] rx_idx_log [0:31];
    integer    rx_log_len      = 0;

    integer k;
    initial begin
        for (k = 0; k < 16; k = k + 1) begin
            tx_mem[k] = 8'd0;
            rx_mem[k] = 8'd0;
        end
        for (k = 0; k < 32; k = k + 1)
            rx_idx_log[k] = 4'd0;
    end

    always @(posedge clk) begin
        sck_pad  <= sck_o;
        cs_pad   <= cs_o;
        dout_pad <= dout;
        oe_pad   <= dout_oe;
        sck_s    <= {sck_s[0], peer_sck};
        cs_s     <= {cs_s[0],  peer_cs};
        di_s     <= {di_s[0],  peer_di};

        if (rx_valid && done)
            rx_overlap_done <= 1'b1;
        if (rx_valid) begin
            rx_mem[rx_index] <= rx_data;
            rx_count <= rx_count + 1;
            if (rx_log_len < 32) begin
                rx_idx_log[rx_log_len] <= rx_index;
                rx_log_len <= rx_log_len + 1;
            end
        end
        if (done) begin
            done_count <= done_count + 1;
            last_error <= error;
        end
    end

    agg_spi dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .enable     (enable),
        .start      (start),
        .target     (target),
        .cpol       (cpol),
        .cpha       (cpha),
        .lsb        (lsb),
        .half_period(half_period),
        .count      (count),
        .bits_m1    (bits_m1),
        .tx_data    (tx_data),
        .tx_index   (tx_index),
        .rx_data    (rx_data),
        .rx_index   (rx_index),
        .rx_valid   (rx_valid),
        .sck_i      (sck_s[1]),
        .cs_i       (cs_s[1]),
        .di         (di_s[1]),
        .sck_o      (sck_o),
        .cs_o       (cs_o),
        .dout       (dout),
        .dout_oe    (dout_oe),
        .busy       (busy),
        .done       (done),
        .error      (error)
    );

`ifdef SELF_CHECK
    // Standalone self-checking smoke bench (run with iverilog -DSELF_CHECK).
    integer errors = 0;
    reg [7:0] slave_rx [0:15];
    reg [7:0] slave_tx [0:15];
    integer   s_bit, s_byte;

    task check_eq(input [31:0] got, input [31:0] exp, input [8*32-1:0] label);
        begin
            if (got !== exp) begin
                $display("FAIL %0s: got=%0h exp=%0h at %0t", label, got, exp, $time);
                errors = errors + 1;
            end
        end
    endtask

    task do_reset;
        integer j;
        begin
            rst_n = 1'b0; enable = 1'b0; start = 1'b0; target = 1'b0;
            cpol = 1'b0; cpha = 1'b0; lsb = 1'b0;
            half_period = 8'd6; count = 5'd1; bits_m1 = 4'd7;
            peer_sck = 1'b0; peer_cs = 1'b1; peer_di = 1'b0;
            for (j = 0; j < 16; j = j + 1) begin
                tx_mem[j] = 8'd0;
                rx_mem[j] = 8'd0;
            end
            repeat (4) @(negedge clk);
            rst_n = 1'b1;
            repeat (3) @(negedge clk);
            rx_count = 0; done_count = 0; rx_log_len = 0; rx_overlap_done = 1'b0;
        end
    endtask

    task run_ctrl_mode0_8(input [4:0] nbytes, input [7:0] hp);
        integer b_i, w_i, guard;
        reg sck_prev;
        begin
            enable = 1'b0;
            cpol = 1'b0; cpha = 1'b0; lsb = 1'b0; target = 1'b0;
            count = nbytes; bits_m1 = 4'd7; half_period = hp;
            rx_count = 0; done_count = 0; rx_log_len = 0;
            repeat (2) @(negedge clk);
            enable = 1'b1;
            repeat (2) @(negedge clk);
            start = 1'b1;
            @(negedge clk);
            start = 1'b0;

            w_i = 0; b_i = 7; sck_prev = 1'b0; guard = 0;
            peer_di = slave_tx[0][7];
            while (done_count == 0 && guard < 20000) begin
                @(negedge clk);
                guard = guard + 1;
                if (!cs_pad) begin
                    if (sck_pad && !sck_prev) begin
                        slave_rx[w_i][b_i] = dout_pad;
                        if (b_i == 0) begin
                            b_i = 7;
                            w_i = w_i + 1;
                        end else
                            b_i = b_i - 1;
                    end else if (!sck_pad && sck_prev) begin
                        if (w_i < nbytes)
                            peer_di = slave_tx[w_i][b_i];
                    end
                end
                sck_prev = sck_pad;
            end
            check_eq(done_count, 1, "ctrl_done");
            check_eq(last_error, 0, "ctrl_err");
            check_eq(rx_count, nbytes, "ctrl_rx_cnt");
            check_eq(rx_overlap_done, 0, "ctrl_no_ovl");
        end
    endtask

    integer idx;
    reg [15:0] t_got;
    initial begin
        // 1. Controller ADXL362-style 5-byte read at minimum half_period = 5
        do_reset;
        tx_mem[0] = 8'h0B; tx_mem[1] = 8'h00; tx_mem[2] = 8'h00; tx_mem[3] = 8'h00; tx_mem[4] = 8'h00;
        slave_tx[0] = 8'h00; slave_tx[1] = 8'h00; slave_tx[2] = 8'hAD; slave_tx[3] = 8'h1D; slave_tx[4] = 8'hF2;
        run_ctrl_mode0_8(5'd5, 8'd5);
        check_eq(slave_rx[0], 8'h0B, "adxl_cmd");
        check_eq(slave_rx[1], 8'h00, "adxl_addr");
        check_eq(rx_mem[2], 8'hAD, "adxl_devid_ad");
        check_eq(rx_mem[3], 8'h1D, "adxl_devid_mst");
        check_eq(rx_mem[4], 8'hF2, "adxl_partid");

        // 2. Controller invalid count and invalid rate
        do_reset;
        enable = 1'b1; count = 5'd0; half_period = 8'd6;
        @(negedge clk); start = 1'b1; @(negedge clk); start = 1'b0;
        repeat (2) @(negedge clk);
        check_eq(done_count, 1, "inv_cnt_done");
        check_eq(last_error, 1, "inv_cnt_err");
        check_eq(cs_pad, 1, "inv_cnt_cs");

        done_count = 0; count = 5'd9; bits_m1 = 4'd15;
        @(negedge clk); start = 1'b1; @(negedge clk); start = 1'b0;
        repeat (2) @(negedge clk);
        check_eq(done_count, 1, "inv_wide_done");
        check_eq(last_error, 1, "inv_wide_err");

        done_count = 0; count = 5'd1; bits_m1 = 4'd7; half_period = 8'd4;
        @(negedge clk); start = 1'b1; @(negedge clk); start = 1'b0;
        repeat (2) @(negedge clk);
        check_eq(done_count, 1, "inv_rate_done");
        check_eq(last_error, 4, "inv_rate_err");

        // 3. Target 16-bit full-duplex transaction (1 word = 2 LE bytes)
        do_reset;
        target = 1'b1; cpol = 1'b0; cpha = 1'b0; lsb = 1'b0;
        count = 5'd1; bits_m1 = 4'd15;
        tx_mem[0] = 8'h34; tx_mem[1] = 8'h12; // 16'h1234 LE
        enable = 1'b1;
        repeat (3) @(negedge clk);
        check_eq(oe_pad, 0, "targ_idle_oe");
        peer_cs = 1'b0;
        t_got = 16'd0;
        for (idx = 15; idx >= 0; idx = idx - 1) begin
            peer_di = (16'hCAFE >> idx) & 1'b1;
            repeat (8) @(negedge clk);
            check_eq(oe_pad, 1, "targ_sel_oe");
            t_got[idx] = dout_pad;
            peer_sck = 1'b1;
            repeat (8) @(negedge clk);
            peer_sck = 1'b0;
        end
        repeat (8) @(negedge clk);
        peer_cs = 1'b1;
        repeat (6) @(negedge clk);
        check_eq(oe_pad, 0, "targ_desel_oe");
        check_eq(done_count, 1, "targ_done");
        check_eq(last_error, 0, "targ_err");
        check_eq(t_got, 16'h1234, "targ_miso");
        check_eq(rx_mem[0], 8'hFE, "targ_rx_lo");
        check_eq(rx_mem[1], 8'hCA, "targ_rx_hi");
        check_eq(rx_idx_log[0], 4'd0, "targ_idx0");
        check_eq(rx_idx_log[1], 4'd1, "targ_idx1");

        if (errors == 0)
            $display("PASS agg_spi_tb SELF_CHECK");
        else
            $display("FAIL agg_spi_tb SELF_CHECK (%0d errors)", errors);
        $finish;
    end
`endif
endmodule
`default_nettype wire
