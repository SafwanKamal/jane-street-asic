`default_nettype none

// One engine's single-port program store, shared with that port's queue.
// Words below BASE hold the program. Words BASE..DEPTH-1 hold a byte FIFO,
// two bytes per word written through the byte mask.
//
// The engine always wins: a fetch or program write takes the port on the
// cycle it is requested and is never delayed. Queue traffic uses idle
// cycles only. The macro's output register changes on every read, so a
// queue read would overwrite the executing instruction. HELD keeps the
// last fetched word, and the engine sees the raw output only on the cycle
// after its own fetch. Byte writes leave the output register unchanged.
module port_store #(parameter AW = 8, parameter BASE = 64) (
    input  wire        clk, rst_n,
    // Engine side
    input  wire        fetch, store,
    input  wire [AW-1:0] address,
    input  wire [15:0] store_data,
    output wire [15:0] instruction,
    // Queue input: one staged byte. Accepted while ready.
    // Optional speculative framing: mark starts a tentative region; commit
    // publishes all bytes since mark to the reader; rollback discards them.
    // Reader outputs (head_valid/head/stored) never expose uncommitted bytes.
    input  wire        push,
    input  wire [7:0]  push_data,
    output wire        push_ready,
    input  wire        mark,
    input  wire        commit,
    input  wire        rollback,
    output wire [AW:0] used,
    // Queue output: the head byte is always prefetched when available.
    input  wire        pop,
    output reg         head_valid,
    output reg  [7:0]  head,
    output reg  [AW:0] stored,
    output wire        empty,
    output wire [1:0]  head_count
);
    localparam [AW:0] SLOTS = 2 * ((1 << AW) - BASE);

    // Behavioral twin of RM_IHPSG13_1P_*: registered output, updated by a
    // read, or by a write with read enable. Writes here never set REN.
    wire men, wen, ren;
    wire [AW-1:0] addr;
    wire [15:0] din, mask;
    wire [15:0] dout;
`ifdef FABRIC_IHP_SRAM
`ifdef AGG_IHP_BUFFERS
    // The macro has eight physical mask pins per byte. Give each group and
    // the long enable nets a dedicated driver instead of a minimum NAND.
    wire ram_men, ram_wen, ram_ren;
    wire [1:0] byte_mask;
    sg13cmos5l_buf_4 drive_lo  (.A(mask[0]), .X(byte_mask[0]));
    sg13cmos5l_buf_4 drive_hi  (.A(mask[8]), .X(byte_mask[1]));
    sg13cmos5l_buf_4 drive_men (.A(men), .X(ram_men));
    sg13cmos5l_buf_4 drive_wen (.A(wen), .X(ram_wen));
    sg13cmos5l_buf_4 drive_ren (.A(ren), .X(ram_ren));
    wire [15:0] ram_mask = {{8{byte_mask[1]}}, {8{byte_mask[0]}}};
`else
    wire ram_men = men, ram_wen = wen, ram_ren = ren;
    wire [15:0] ram_mask = mask;
`endif
`ifdef AGG_LOCAL_SRAM
    // Keep the very small load budget on A_DOUT local to the macro. The
    // placement hook groups these drivers along the pin face before repair.
    wire [15:0] ram_dout;
    wire [AW-1:0] ram_addr;
    genvar bitno;
    generate
        for (bitno = 0; bitno < 16; bitno = bitno + 1) begin : local_dout
            sg13cmos5l_buf_4 driver (.A(ram_dout[bitno]), .X(dout[bitno]));
        end
        for (bitno = 0; bitno < AW; bitno = bitno + 1) begin : local_addr
            sg13cmos5l_buf_4 driver (.A(addr[bitno]), .X(ram_addr[bitno]));
        end
    endgenerate
`else
    wire [15:0] ram_dout;
    wire [AW-1:0] ram_addr = addr;
    assign dout = ram_dout;
`endif
    RM_IHPSG13_1P_256x16_c2_bm_bist macro (
        .A_CLK(clk), .A_MEN(ram_men), .A_WEN(ram_wen), .A_REN(ram_ren),
        .A_ADDR(ram_addr), .A_DIN(din), .A_BM(ram_mask), .A_DLY(1'b1), .A_DOUT(ram_dout),
        .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
        .A_BIST_REN(1'b0), .A_BIST_WEN(1'b0), .A_BIST_ADDR(8'b0),
        .A_BIST_DIN(16'b0), .A_BIST_BM(16'b0)
    );
`else
    reg [15:0] memory [0:(1<<AW)-1];
    reg [15:0] out;
    always @(posedge clk) begin
        if (men && wen)
            memory[addr] <= (memory[addr] & ~mask) | (din & mask);
        else if (men && ren)
            out <= memory[addr];
    end
    assign dout = out;
`endif

    reg [AW:0] wr, rd, mark_wr, uncomm;
    reg staged, staged_spec, marked, reading, fresh, lane, pair;
    reg [7:0] stage;
    reg [15:0] held, obuf;
    reg [1:0] oc;

    wire do_mark = mark && !marked;
    wire do_rollback = rollback && marked;
    wire do_commit = commit && !rollback && marked;
    assign used = stored + uncomm;
    // Lease transitions must also exclude a byte in flight from RAM or
    // waiting in the write stage, not just the scheduler's visible count.
    assign empty = !marked && !staged && !reading && oc == 0 && stored == 0;
    // A refill removes one or two committed bytes from stored immediately.
    // Count them while RAM returns the word, then count the occupied head.
    // The refill rule guarantees oc==0 during reading. Never count staged data.
    assign head_count = reading ? {pair, !pair} : oc;

    wire engine = fetch || store;
    wire take = pop && oc != 0;
    // Read a whole word into a two-byte head buffer. Refill when it will be
    // empty after this cycle. Never read past the committed stored bytes.
    wire refill = !engine && !reading && stored != 0 && (oc == 0 || (oc == 1 && take));
    wire spill = !engine && !refill && staged && !(do_rollback && staged_spec);
    wire two = !rd[0] && stored >= 2;
    wire [AW:0] rd_step = rd + (two ? {{(AW-1){1'b0}}, 2'd2} : {{(AW-1){1'b0}}, 2'd1});
    wire [AW:0] wr_next = (wr + {{AW{1'b0}}, 1'b1} == SLOTS) ? {(AW+1){1'b0}} : (wr + {{AW{1'b0}}, 1'b1});
    wire [AW:0] base_stored = do_commit ? used : stored;
    wire spill_comm = spill && (!staged_spec || do_commit);
    wire [AW:0] refill_sub = refill ? (two ? {{(AW-1){1'b0}}, 2'd2} : {{(AW-1){1'b0}}, 2'd1}) : {(AW+1){1'b0}};

    assign men = engine || refill || spill;
    assign wen = store || spill;
    assign ren = fetch || refill;
    assign addr = engine ? address : BASE + (refill ? rd[AW:1] : wr[AW:1]);
    assign din = store ? store_data : {stage, stage};
    assign mask = store ? 16'hffff : wr[0] ? 16'hff00 : 16'h00ff;
    assign instruction = fresh ? dout : held;
    // Memory slots in use are committed + uncommitted bytes plus the staged
    // byte. The stage can take a new byte on the cycle it spills.
    assign push_ready = (!staged || spill) && (used + {{AW{1'b0}}, staged} < SLOTS) && !do_rollback;
    always @* begin
        head_valid = oc != 0;
        head = obuf[7:0];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            wr <= 0;
            rd <= 0;
            mark_wr <= 0;
            uncomm <= 0;
            stored <= 0;
            staged <= 0;
            staged_spec <= 0;
            marked <= 0;
            reading <= 0;
            fresh <= 0;
            oc <= 0;
        end else begin
            fresh <= fetch;
            reading <= refill;
            if (refill) begin
                lane <= rd[0];
                pair <= two;
                rd <= rd_step >= SLOTS ? rd_step - SLOTS : rd_step;
            end
            // Arrival always finds the buffer empty.
            if (reading) begin
                obuf <= lane ? {8'b0, dout[15:8]} : pair ? dout : {8'b0, dout[7:0]};
                oc <= pair ? 2'd2 : 2'd1;
            end else if (take) begin
                obuf <= {8'b0, obuf[15:8]};
                oc <= oc - 1'b1;
            end
            if (do_rollback && (!staged || staged_spec))
                wr <= mark_wr;
            else if (spill)
                wr <= wr_next;
            if (do_mark) begin
                marked <= 1'b1;
                mark_wr <= staged ? wr_next : wr;
            end else if (do_commit || do_rollback) begin
                marked <= 1'b0;
            end
            stored <= base_stored + {{AW{1'b0}}, spill_comm} - refill_sub;
            if (do_commit || do_rollback)
                uncomm <= 0;
            else if (spill && staged_spec)
                uncomm <= uncomm + {{AW{1'b0}}, 1'b1};
            if (do_rollback && staged_spec) begin
                staged <= 0;
                staged_spec <= 0;
            end else if (push && push_ready) begin
                staged <= 1;
                stage <= push_data;
                staged_spec <= (marked && !do_commit && !do_rollback) || do_mark;
            end else if (spill) begin
                staged <= 0;
                staged_spec <= 0;
            end else if (do_commit) begin
                staged_spec <= 0;
            end
        end
        held <= instruction;
    end
`ifdef PORT_STORE_FORMAL
    `include "formal/port_store_properties.vh"
`endif
endmodule
