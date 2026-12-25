`timescale 1ns/1ps
`default_nettype none
// Direct transaction-slot boundary test: no reads of the control internals.
module agg_poll_tb;
    reg clk=0, rst_n=0, wr=0;
    always #10 clk = !clk;
    reg [7:0] addr=0, value=0;
    reg [5:0] ready=0;
    wire [7:0] result, payload;
    wire [5:0] push, locked;
    wire [1:0] data, oe, cs;
    wire active, spi, use5, program_mode;
    agg_transaction dut(.clk(clk),.rst_n(rst_n),.wr(wr),.addr(addr),.wdata(value),
        .rdata(result),.sense(4'hf),.event_pin(1'b0),.packet_commit(1'b0),.spi_free(1'b1),.io_free(1'b1),.p5_free(1'b1),
        .routes(6'h01),.ready(ready),.conflict(1'b0),.active(active),.spi_owned(spi),
        .use5(use5),.program_mode(program_mode),.locked(locked),.push(push),
        .payload(payload),.pad_data(data),.pad_oe(oe),.pad_cs(cs));
    integer cycle=0, sent=0, starts=0, ends=0, last_start=-1, last_send=-1, interval=0;
    reg prev=1, track=0;
    always @(posedge clk) begin
        cycle=cycle+1;
        if (cycle > 400000) $fatal(1,"test timed out");
        if (prev && !cs[1]) begin
            if (track && cycle-last_send != interval+4)
                $fatal(1,"poll interval mismatch %0d, period %0d",cycle-last_send,interval);
            if (track && starts != sent) $fatal(1,"transfer before publication");
            starts=starts+1;
            last_start=cycle;
        end
        if (!prev && cs[1]) ends=ends+1;
        prev=cs[1];
        if (|push) begin
            if (push !== 1 || locked !== 1 || !ready[0] || payload !== 8'ha5)
                $fatal(1,"unexpected publication: %h %h %h",push,locked,payload);
            sent=sent+1;
            last_send=cycle;
        end
    end
    task write;
        input [7:0] a, d;
        begin
            @(negedge clk); wr=1; addr=a; value=d;
            @(negedge clk); wr=0;
        end
    endtask
    task check;
        input [7:0] a, expected;
        begin
            @(negedge clk); addr=a; #1;
            if (result !== expected) $fatal(1,"register %h: %h != %h",a,result,expected);
        end
    endtask
    task poll;
        input [7:0] period;
        integer prev_sent, prev_starts;
        begin
            prev_sent=sent; prev_starts=starts; ready=0;
            interval=period*256;
            write('hf5,period);
            write('h30,'h98); write('h35,1);
            repeat (1000) @(negedge clk);
            if (starts!=prev_starts+1 || ends!=starts || sent!=prev_sent || locked!==1)
                $fatal(1,"repeat escaped backpressure");
            check('h36,'he8);
            write('hf8,0); check('h36,'hf8); // reject mutation while stalled
            write('h35,2);
            @(negedge clk); ready=1; track=1;
            wait (sent == prev_sent+3);
            @(negedge clk); track=0; ready=0;
            // Period zero may already be starting the next iteration.
            write('h30,0);
            if (locked!==0 || oe!==0 || cs!==3) $fatal(1,"abort failed");
            repeat (5) @(negedge clk);
            $display("PASS stalled polling period=%0d",period);
        end
    endtask
    initial begin
        repeat (3) @(negedge clk); rst_n=1;
        write('hf4,'h80); write('hf7,0);
        // SELECT, LOAD 6, EMIT, DESELECT, END, padding, literal A5
        write('hf8,3); write('hf9,'hd6); write('hfa,2); write('hfb,4);
        write('hfc,0); write('hfe,'ha5);
        poll(0); poll(1); poll(255);
        // Failed termination after EMIT retains diagnostics but never routes.
        write('hfc,1); write('hf5,0); write('h30,'h98); ready=1;
        write('h35,1); repeat (200) @(negedge clk);
        check('h36,'ha5); check('h37,1); check('hf8,'ha5);
        if (sent!=9 || oe!==0 || cs!==3) $fatal(1,"error leaked payload or pad state");
        write('h30,0); write('h30,'hc0); check('h36,'h35);
        if (active || |locked) $fatal(1,"scripted target armed");
        $display("PASS error suppression and role rejection");
        $finish;
    end
endmodule
`default_nettype wire
