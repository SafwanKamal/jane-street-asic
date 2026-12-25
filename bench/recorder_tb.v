`timescale 1ns/1ps
`default_nettype none
// Fast negative controls for the recorder itself, without an aggregator.
module recorder_tb;
    reg clk = 0, rst_n = 0, start = 0, sck = 0, oe = 1, data = 0;
    reg [17:0] tick = 0;
    reg [9:0] rd = 0;
    wire [31:0] record;
    wire [10:0] count;
    wire bad, partial, overflow;
    always #10 clk = !clk;
    always @(posedge clk) tick <= tick + 1'b1;
    bench_capture capture(.clk(clk),.rst_n(rst_n),.start(start),.active(1'b1),
        .sck(sck),.oe(oe),.data(data),.tick(tick),.pitch(4'd4),.rd(rd),
        .record(record),.count(count),.bad(bad),.partial(partial),.overflow(overflow));
    task clear;
        begin
            start = 1; @(negedge clk); start = 0;
            if ({bad,overflow,partial,count} !== 0) $fatal(1,"stale capture status");
        end
    endtask
    task pulse;
        input value;
        begin
            data = value; sck = 1; @(negedge clk); sck = 0;
            repeat(3) @(negedge clk);
        end
    endtask
    integer i,j;
    reg [17:0] base;
    initial begin
        repeat(3) @(negedge clk); rst_n = 1; clear();
        pulse(1);
        if (!partial || bad || count!=0) $fatal(1,"partial byte missed");
        @(negedge clk); pulse(0);
        if (!bad) $fatal(1,"wrong edge spacing accepted");
        clear(); oe = 0; pulse(1); oe = 1;
        if (!bad) $fatal(1,"unowned edge accepted");
        clear(); base = tick;
        for (i=0;i<1025;i=i+1) begin
            for (j=7;j>=0;j=j-1) pulse(i==1024 ? 1'b1 : i[j]);
            if (bad || partial || (overflow !== (i==1024))) $fatal(1,"invalid flags at byte %0d",i);
            if (count !== (i==1024 ? 1024 : i+1)) $fatal(1,"counter wrapped");
        end
        for (i=0;i<1024;i=i+1) begin
            rd = i[9:0]; @(negedge clk);
            if (record[7:0] !== i[7:0] || record[31:8] !== base+32*i+28)
                $fatal(1,"bad record %0d: %h",i,record);
        end
        clear(); $display("PASS 1024 words, partial, bad pitch, OE, overflow, rearm"); $finish;
    end
endmodule
`default_nettype wire
