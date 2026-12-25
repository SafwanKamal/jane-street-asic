`timescale 1ns/1ps
`default_nettype none
module BUFG(input wire I, output wire O);
    assign O = I;
endmodule

module tb #(parameter DIV=50);
    reg clock = 0, reset_n = 0, rx = 1;
    wire tx, cs, sclk, mosi;
    tri1 scl, sda;
    wire [2:0] led;
    nexys_bench #(.DIV(DIV)) board(.CLK100MHZ(clock), .CPU_RESETN(reset_n),
        .UART_TXD_IN(rx), .UART_RXD_OUT(tx), .ACL_MISO(1'b1), .ACL_CSN(cs),
        .ACL_SCLK(sclk), .ACL_MOSI(mosi), .TMP_SDA(sda), .TMP_SCL(scl), .LED(led));
    always #5 clock = !clock;
    wire clk = board.clk;
    integer ticks = 0, p;
    reg [5:0] prev, lines;
    always @(posedge clk) begin
        if (led[0] && {cs,sclk,mosi,scl,sda} !== 5'b10011) $fatal(1,"sensor pads not parked");
        if (led[2]) begin
            if (ticks == 0 || lines !== board.stimulus) $display("I %0d %h",ticks,board.stimulus);
            for (p=0;p<6;p=p+1) begin
                if (board.io_data[p] && !prev[p]) begin
                    if (board.io_enable[p] !== 1) $fatal(1,"unowned SCK");
                    $display("E %0d %0d %b",ticks,p,board.uo[p]);
                end
            end
            ticks = ticks + 1;
        end
        prev <= board.io_data[5:0]; lines <= board.stimulus;
    end
    task send;
        input [7:0] value;
        integer i;
        reg [9:0] word;
        begin
            word = {1'b1,value,1'b0};
            for (i=0;i<10;i=i+1) begin
                rx = word[i]; repeat(DIV) @(negedge clk);
            end
        end
    endtask
    // Decode the host response independently, including its start and stop bits.
    // Listen before the last transmitted stop bit since the reply may overlap it.
    task receive_byte;
        integer i, timeout;
        reg [7:0] value;
        begin
            timeout = 0;
            while (tx !== 0 && timeout < 10000) begin
                @(negedge clk); timeout = timeout + 1;
            end
            if (timeout >= 10000) $fatal(1,"response timeout");
            repeat(DIV/2) @(negedge clk);
            if (tx !== 0) $fatal(1,"false start");
            for (i=0;i<8;i=i+1) begin
                repeat(DIV) @(negedge clk); value[i] = tx;
            end
            repeat(DIV) @(negedge clk);
            if (tx !== 1) $fatal(1,"bad UART stop");
            $display("R %02h",value);
        end
    endtask
    // Simulation-only dump of the recorder (never the DUT). Compare every
    // BRAM word with the raw edge stream as well as a UART readback sample.
    genvar g;
    generate for (g=1;g<6;g=g+1) begin: dump
        integer r;
        always @(negedge led[2]) if (ticks > 0) begin
            for (r=0;r<board.fixture.count[g];r=r+1)
                $display("T %0d %08h",g,board.fixture.ports[g].observe.sink.ram[r]);
        end
    end endgenerate
    integer f, wait_ticks, length, response, i, j, status;
    reg [7:0] value;
    initial begin
        f = $fopen("commands.txt","r");
        if (!f) $fatal(1,"missing commands");
        repeat(32) @(negedge clk); reset_n = 1;
        repeat(16) @(negedge clk);
        while ($fscanf(f,"%d %d %d",wait_ticks,length,response)==3) begin
            repeat(wait_ticks) @(negedge clk);
            fork
                for (i=0;i<length;i=i+1) begin
                    status = $fscanf(f,"%h",value);
                    if (status != 1) $fatal(1,"bad command");
                    send(value);
                end
                for (j=0;j<response;j=j+1) receive_byte();
            join
            repeat(DIV*2) @(negedge clk);
        end
        $display("END %0d",ticks);
        $finish;
    end
endmodule
`default_nettype wire
