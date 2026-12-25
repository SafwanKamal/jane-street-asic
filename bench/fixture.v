`default_nettype none
// FPGA only. No DUT-internal signals. A second packet decoder watches the
// same physical host pin. Fixture writes use holes 0x0b..0x0f in AGG14.
module bench_fixture #(parameter DIV=50) (
    input wire clk, rst_n, rx, dut_tx,
    input wire [5:0] data, sck, oe,
    output wire tx, active, output wire [5:0] stimulus
);
    wire valid, write, monitor_tx;
    wire [7:0] addr, value, rx_errors;
    reg [7:0] reply;
    host_port #(.DIV(DIV)) monitor(.clk(clk), .rst_n(rst_n), .rx(rx), .tx(monitor_tx),
        .bus_valid(valid), .bus_write(write), .bus_addr(addr), .bus_wdata(value),
        .bus_rdata(reply), .bus_ready(1'b1), .rx_errors(rx_errors), .bus_swap_data());
    reg selected;
    assign tx = selected ? monitor_tx : dut_tx;
    wire wr = valid && write;
    reg [5:0] page;
    reg [2:0] lane, inputs;
    reg [7:0] seed;
    reg pressure;
    reg [17:0] tick;
    reg [9:0] gap;
    // 1..5: n sources to 6-n sinks; 6: unequal-rate pressure fixture.
    wire start = wr && addr == 8'h0e && !active && value >= 1 && value <= 6;
    assign active = tick < 18'd120000;
    always @(posedge clk) begin
        if (!rst_n) begin
            selected <= 0; page <= 0; lane <= 0; seed <= 1; inputs <= 0;
            pressure <= 0; tick <= 120000; gap <= 0;
        end else begin
            if (wr && addr == 8'h0f) selected <= value == 8'ha5;
            if (wr && addr == 8'h0b && !active) seed <= value;
            if (wr && addr == 8'h0c) page <= value[5:0];
            if (wr && addr == 8'h0d) lane <= value[2:0];
            if (start) begin
                inputs <= value == 6 ? 3 : value[2:0];
                pressure <= value == 6; tick <= 0; gap <= 0;
            end else if (active) begin
                tick <= tick + 1'b1;
                if (tick >= 2000) gap <= gap == 899 ? 0 : gap + 1'b1;
            end
        end
    end
    wire [31:0] record [0:5];
    wire [10:0] count [0:5];
    wire [5:0] bad, partial, overflow;
    assign record[0] = 0;
    assign count[0] = 0;
    assign bad[0] = 0;
    assign partial[0] = 0;
    assign overflow[0] = 0;
    genvar p;
    generate for (p=0;p<6;p=p+1) begin: ports
        wire line;
        if (p < 5) begin: send
            localparam [7:0] OFFSET = 37*p;
            localparam [7:0] LIMIT = (p==0 ? 240 : p==1 ? 120 : 60);
            localparam [5:0] BIT_TIME = (p==0 ? 10 : p==1 ? 20 : 40);
            bench_source sender(.clk(clk), .rst_n(rst_n), .start(start), .enable(active && tick >= 40 && p < inputs),
                .first(seed + OFFSET), .limit(pressure ? LIMIT : 8'd64),
                .period(pressure ? BIT_TIME : 6'd10), .line(line));
        end else assign line = 1;
        wire credit = !(pressure && p==3 && tick >= 2000 && tick < 26000) || gap >= 896;
        assign stimulus[p] = active && p < inputs ? line : credit;
        if (p > 0) begin: observe
            bench_capture sink(.clk(clk), .rst_n(rst_n), .start(start), .active(active),
                .tick(tick), .sck(sck[p]), .oe(oe[p]), .data(data[p]),
                .pitch(pressure && p==4 ? 4'd10 : 4'd4), .rd({page,addr[5:2]}),
                .record(record[p]), .count(count[p]), .bad(bad[p]),
                .partial(partial[p]), .overflow(overflow[p]));
        end
    end endgenerate
    wire [31:0] word_out = lane < 6 ? record[lane] : 0;
    integer k;
    always @* begin
        reply = 0;
        case (addr)
            8'h40: reply = "B";
            8'h41: reply = "1";
            8'h42: reply = "4";
            8'h43: reply = 1; // fixture ABI, not the chip ID
            8'h44: reply = {7'd0,active};
            8'h45: reply = {2'd0,bad};
            8'h46: reply = {2'd0,partial};
            8'h47: reply = {2'd0,overflow};
            8'h48: reply = rx_errors;
            8'h49: reply = seed;
            8'h4a: reply = pressure ? 8'd6 : {5'd0, inputs};
            default: begin
                for (k=1;k<6;k=k+1) begin
                    if (addr == 8'h50 + k*2) reply = count[k][7:0];
                    if (addr == 8'h51 + k*2) reply = {5'b0,count[k][10:8]};
                end
                if (addr[7:6] == 2'b10) reply = word_out[8*addr[1:0] +: 8];
            end
        endcase
    end
endmodule

// Independent 8N1 peer. 64-byte tests fit even when five inputs share one
// output. The host regenerates the byte recurrence without reading this state.
module bench_source(input wire clk, rst_n, start, enable,
    input wire [7:0] first, limit, input wire [5:0] period, output wire line);
    reg [7:0] value, index;
    reg [5:0] phase;
    reg [3:0] symbol;
    wire [9:0] word = {1'b1,value,1'b0};
    assign line = !enable || index >= limit || word[symbol];
    always @(posedge clk) begin
        if (!rst_n || start) begin
            value <= first; index <= 0; phase <= 0; symbol <= 0;
        end else if (enable && index < limit) begin
            if (phase == period-1'b1) begin
                phase <= 0;
                if (symbol == 9) begin
                    index <= index + 1'b1; symbol <= 0;
                    value <= value * 8'd13 + 8'd73;
                end else symbol <= symbol + 1'b1;
            end else phase <= phase + 1'b1;
        end
    end
endmodule

// Five independent BRAMs: no arbitration or observer backpressure. A record
// contains the timestamp of the last rising edge and the MSB-first wire byte.
module bench_capture(input wire clk, rst_n, start, active, sck, oe, data,
    input wire [17:0] tick, input wire [3:0] pitch, input wire [9:0] rd,
    output reg [31:0] record, output reg [10:0] count,
    output reg bad, overflow, output wire partial);
    reg prev;
    reg [2:0] n;
    reg [6:0] bits;
    reg [17:0] last;
    reg [31:0] ram [0:1023];
    wire rise = active && sck && !prev;
    assign partial = |n;
    always @(posedge clk) begin
        record <= ram[rd];
        if (rise && n == 7 && !count[10]) ram[count[9:0]] <= {6'b0,tick,bits,data};
    end
    always @(posedge clk) begin
        prev <= sck;
        if (!rst_n || start) begin
            bad <= 0; overflow <= 0; count <= 0; n <= 0; last <= 0; bits <= 0;
        end else if (rise) begin
            if (!oe || (n != 0 && tick-last != {14'd0,pitch})) bad <= 1;
            last <= tick; n <= n + 1'b1; bits <= {bits[5:0],data};
            if (n == 7) begin
                if (count[10]) overflow <= 1;
                else count <= count + 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
