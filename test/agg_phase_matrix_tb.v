`timescale 1ns/1ps
`default_nettype none
// Differential oracle at the physical pin boundary. Include the same one
// registered pad cycle and two return flops as the full transaction wrapper.
module agg_phase_matrix_tb;
    reg clk=0, rst_n=0, start=0, enable=0, polarity=0, phase=0, little=0;
    reg [7:0] half=5;
    reg [4:0] count=1;
    reg [31:0] words=0;
    reg [7:0] tx[0:15];
    wire [3:0] tx_index, rx_index;
    wire [7:0] rx_data;
    wire rx_valid, busy, done, sck, cs, dout, oe;
    wire [2:0] error;
    reg di=1, d0=1, di_meta=1, di_sync=1, d0_meta=1, d0_sync=1;
    reg clk_out=0, select_n=1, drive=0, data=0;
    always #10 clk=~clk;
    always @(posedge clk) begin
        di_meta <= di; di_sync <= di_meta;
        d0_meta <= d0; d0_sync <= d0_meta;
        clk_out <= sck; select_n <= cs; drive <= oe; data <= dout;
    end
    agg_link dut(.clk(clk),.rst_n(rst_n),.start(start),.enable(enable),
        .profile(1'b1),.phases(words),.target(1'b0),.i2c(1'b0),.cpol(polarity),.cpha(phase),
        .lsb(little),.fast(1'b0),.rate(half),.wlen(count),.rlen(5'd0),.bits_m1(4'd7),
        .tx_index(tx_index),.tx_data(tx[tx_index]),.rx_valid(rx_valid),.rx_index(rx_index),
        .rx_data(rx_data),.sda_i(d0_sync),.di(di_sync),.sck_i(1'b0),.cs_i(1'b1),
        .sck_o(sck),.cs_o(cs),.dout(dout),.dout_oe(oe),.sda_low(),.scl_low(),
        .busy(busy),.done(done),.error(error),.poll_gap(1'b0),.tick_mode(1'b0),
        .tick_clear(1'b0),.elapsed());

    integer i, k, seed, trials=0, failures=0, mode, nbits, ntx, nrx, max_extra=0;
    integer expect_error;
    reg [7:0] want[0:15];
    reg MOSI[0:255], MISO[0:255], shared[0:255], owner[0:255], boundary[0:255];
    task fail;
        input [8*56-1:0] why;
        begin
            $display("FAIL %0s test=%0d list=%08x count=%0d mode=%0d lsb=%b half=%0d bits=%0d rx=%0d",
                why,trials,words,count,mode,little,half,nbits,nrx);
            $finish;
        end
    endtask

    // Derive the expected wire schedule from independent word parameters,
    // not from the DUT cursor or the program bytes after packing.
    task segment;
        input integer slot, width, action, repeats, last;
        integer r, b, pos, size;
        reg [15:0] incoming, outgoing;
        begin
            words[8*slot +: 8] = (width-1) | (action<<4) | (repeats<<6) | (last<<7);
            size = width>8 ? 2 : 1;
            for(r=0;r<(repeats ? count : 1);r=r+1) begin
                if ((action<2 && ntx+size>12) || (action!=1 && nrx+size>16))
                    expect_error=1;
                if (!expect_error) begin
                    outgoing=$random(seed);
                    incoming=$random(seed) & ((1<<width)-1);
                    if (action<2) begin
                        tx[ntx]=outgoing[7:0];
                        if (size==2) tx[ntx+1]=outgoing[15:8];
                        ntx=ntx+size;
                    end
                    if (action!=1) begin
                        want[nrx]=incoming[7:0];
                        if (size==2) want[nrx+1]=incoming[15:8];
                        nrx=nrx+size;
                    end
                    for(b=0;b<width;b=b+1) begin
                        pos=little ? b : width-1-b;
                        owner[nbits]=action<2;
                        MOSI[nbits]=outgoing[pos]; MISO[nbits]=incoming[pos];
                        shared[nbits]=action==2;
                        boundary[nbits]=b==0 && r==0;
                        nbits=nbits+1;
                    end
                end
            end
        end
    endtask
    task init_plan;
        integer j;
        begin
            nbits=0; ntx=0; nrx=0; expect_error=0; words=32'hxxxxxxxx;
            for(j=0;j<16;j=j+1) tx[j]=8'hxx;
        end
    endtask
    task run_plan;
        integer t, idx, rx, edges, since, ended, started;
        reg prev;
        begin
            trials=trials+1;
            for(k=0;k<4;k=k+1) tx[12+k]=words[k*8 +: 8];
            enable=0; start=0;
            repeat(2) @(negedge clk);
            enable=1;
            repeat(3) @(negedge clk);
            t=0; idx=0; rx=0; edges=0; since=0; started=0; ended=0;
            prev=polarity; start=1;
            begin : transaction
                forever begin
                    @(negedge clk); t=t+1; start=0;
                    if (t>500+2*half*(nbits+2)) fail("timeout");
                    if (rx_valid) begin
                        if (rx>=nrx || rx_index!==rx[3:0] || rx_data!==want[rx]) begin
                            $display("rx[%0d] got index %h data %h want %h",rx,rx_index,rx_data,want[rx]);
                            fail("bad RX index/value or wrapped");
                        end
                        rx=rx+1;
                    end
                    if (!select_n) begin
                        if (ended) fail("chip select gap");
                        if (!started) begin
                            if (clk_out!==polarity) fail("clock not idle at select");
                            started=1;
                        end else since=since+1;
                        if (clk_out!=prev) begin
                            if (edges>=nbits*2) fail("extra clock or bank overrun");
                            if (!(edges%2) && boundary[edges/2]) begin
                                if(since<half || since>half+32) fail("bad setup or dead time");
                                if(since-half>max_extra) max_extra=since-half;
                            end else if(since!=half) fail("intra-word or repeated word clock gap");
                            since=0; edges=edges+1;
                            if((clk_out!=polarity)!=phase) begin
                                if (drive!==owner[idx]) fail("wrong direction at sample");
                                if (drive && data!==MOSI[idx]) begin
                                    $display("bit %0d got %b want %b",idx,data,MOSI[idx]);
                                    fail("wrong output bit");
                                end
                                idx=idx+1;
                            end
                        end
                        if(idx<nbits && ((clk_out!=polarity)==phase)) begin
                            di=MISO[idx]^shared[idx];
                            d0=drive ? data : MISO[idx]^!shared[idx];
                        end
                    end else if(started) ended=1;
                    prev=clk_out;
                    if(done) disable transaction;
                end
            end
            if (error!==expect_error[2:0]) fail("wrong completion code");
            if (!expect_error && (idx!=nbits || edges!=2*nbits || rx!=nrx)) fail("short transaction");
            if (expect_error && rx!=0 && rx!=nrx) fail("partial RX on capacity fault");
            if (expect_error) failures=failures+1;
            @(negedge clk);
            if (!select_n || done || busy || rx_valid) fail("failed to release or spurious strobe");
        end
    endtask

    integer width, action, variant, slot, segments, rnd;
    initial begin
        seed=375104;
        repeat(3) @(negedge clk); rst_n=1;
        for(mode=0;mode<4;mode=mode+1) begin
            phase=mode&1; polarity=mode>>1;
            for(variant=0;variant<2;variant=variant+1) begin
                little=variant; count=3; half=5;
                for(width=1;width<=16;width=width+1) begin
                    for(action=0;action<4;action=action+1) begin
                        init_plan; segment(0,width,action,1,1); run_plan;
                        init_plan; segment(0,9,1,0,0); segment(1,width,action,1,0);
                        segment(2,2,2,0,0); segment(3,8,0,0,0); run_plan;
                    end
                end
            end
        end
        for(i=0;i<512;i=i+1) begin
            init_plan; rnd=$random(seed); mode=rnd&3; phase=mode&1; polarity=mode>>1;
            little=(rnd>>2)&1; count=1+((rnd>>3)&15)%12; half=5+((rnd>>7)&7);
            segments=1+((rnd>>10)&3);
            for(slot=0;slot<segments;slot=slot+1) begin
                rnd=$random(seed);
                segment(slot,1+(rnd&15),(rnd>>4)&3,(rnd>>6)&1,slot==segments-1);
            end
            run_plan;
        end
        init_plan; half=255; count=1; segment(0,16,0,0,1); run_plan;
        init_plan; half=4; segment(0,8,0,0,1); expect_error=4; run_plan;
        $display("PASS trials=%0d rejected=%0d max_extra=%0d",trials,failures,max_extra);
        $finish;
    end
endmodule
`default_nettype wire
