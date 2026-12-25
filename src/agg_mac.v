`default_nettype none
// Runtime RMII endpoint for the first ganged pair, compact implementation.
// Full-duplex 100 Mb/s, EtherType 88b5, local-link aggregation records.
// Cycle-equivalent to the agg15b controller at every port except the value of
// payload while push is low. See experiments/agg16/opus/README.md.
module agg_mac(
    input wire clk, rst_n, wr, input wire [7:0] addr, wdata,
    output reg [7:0] rdata, input wire free_pair, conflict, empty,
    input wire [1:0] gang, output wire active, receive,
    output wire [2:0] flow,
    input wire [2:0] sense, output wire [2:0] pins,
    output wire mark, commit, rollback, push, output wire [7:0] payload,
    input wire ready,
    input wire grant, input wire [2:0] tx_flow, input wire [11:0] header_seq,
    input wire [4:0] header_len_m1, input wire [7:0] data,
    input wire valid, last, output wire take, tx_busy
);
    // Reflected Ethernet CRC, two wire bits per clock, bit zero first. The
    // caller supplies old[1:0]^data; zero feedback is a plain shift by two.
    // Each direction owns its state: overlap leaves no unused tick.
    function [31:0] advance;
        input [31:0] old;
        input [1:0] mix;
        reg [31:0] c;
        begin
            c = {1'b0,old[31:2],1'b0} ^ (mix[0] ? 32'hedb88320 : 0);
            // Bit zero of c is now the polynomial term (always zero).
            advance = (c >> 1) ^ ((mix[1] ^ c[0]) ? 32'hedb88320 : 0);
        end
    endfunction

    // An accepted enable has at least one direction and zero reserved bits,
    // so neither enable nor the reserved bits need separate storage.
    reg transmit, rx_enable;
    reg [2:0] rx_flow;
    reg [7:0] node, peer;
    reg [4:0] sticky;
    reg [7:0] accepted, sent, rejected, overruns;
    assign active = transmit || rx_enable;
    assign receive = rx_enable;
    assign flow = rx_flow;
    wire [7:0] control = {active,transmit,rx_enable,rx_flow,2'b0};

    // ------------------------------------------------------------------ RX
    // One trailing sample stays tentative: a single low CRS_DV followed by a
    // high is data, not EOF.
    //
    // Between frames, sub counts preamble dibits (saturating at three) and
    // low records a false carrier. Both are zero when a frame starts. All
    // other frame state is initialized by every clock with frame low, so it
    // needs neither a hold path nor a separate reset or start-of-frame load.
    wire dv = sense[2];
    wire [1:0] din = sense[1:0];
    reg frame, low, poison, overflow, residue;
    reg [1:0] sub;
    reg [5:0] shift;
    // place counts frame bytes, but waits at 60 while record bytes remain.
    // Exactly 64 therefore means min-size padding or data, plus the FCS.
    // left is the remaining record length minus one; 11xxxxxxx means none.
    reg [6:0] place;
    reg [8:0] left;
    reg [31:0] rx_crc;
    wire [31:0] rx_next = advance(rx_crc,rx_crc[1:0]^din);
    assign payload = {din,shift};
    wire sfd = receive && !frame && !low && sub==3 && dv && din==3;
    wire finish = frame && low && !dv;
    wire byte_end = frame && !finish && sub==3;
    wire body = (place[5] || (place[4] && |place[3:0])) && !(&left[8:7]);
    wire malformed = poison || !place[6] || sub[1];
    assign mark = sfd;
    assign push = byte_end && body && !poison && !overflow;
    assign commit = finish && !malformed && residue && !overflow;
    assign rollback = finish && !commit;
    // Byte zero picks broadcast (ff) or station (02) by one bit, kept in the
    // otherwise idle high length bits. Any mismatch poisons at once; nothing
    // can be pushed or accepted before the old decision point anyway.
    wire broadcast = place[2:0]==0 ? payload[3] : left[8];
    reg bad;
    always @* begin
        bad = place[6];                         // beyond the FCS
        case (place[5:0])
            0: bad = place[6] || payload != (broadcast ? 8'hff : 8'h02);
            1,2,3,4: bad = payload != {8{broadcast}};
            5: bad = payload != (broadcast ? 8'hff : node);
            6: bad = payload[0];
            12: bad = payload != 8'h88;
            13: bad = payload != 8'hb5;
            14: bad = payload[7:5] != rx_flow;
            16: bad = &payload[3:2];            // more than 384 bytes
            default: ;
        endcase
    end
    always @(posedge clk) begin
        shift <= {din,shift[5:2]};
        if (!rst_n || !receive) begin
            frame <= 0; low <= 0; sub <= 0;
        end else if (frame) begin
            frame <= !finish;
            low <= !dv && !low;
            sub <= finish ? 2'd0 : sub+1'b1;
        end else begin
            // A corrupt preamble must not restart at an embedded SFD in the
            // same carrier. Permit early CRS_DV with idle RXD=00.
            frame <= sfd;
            low <= dv && (low || (!sfd && din!=1 && (din!=0 || sub!=0)));
            sub <= !(dv && din==1) ? 2'd0 : sub==3 ? 2'd3 : sub+1'b1;
        end
        if (!frame) rx_crc <= 32'hffffffff;
        else rx_crc <= rx_next;
        if (!frame) begin
            place <= 0; left <= 0; poison <= 0; overflow <= 0; residue <= 0;
        end else if (byte_end) begin
            residue <= rx_next == 32'hdebb20e3;
            if (bad) poison <= 1;
            if (push && !ready) overflow <= 1;
            if (!(body && &place[5:2])) place <= place+1'b1;
            if (body) left <= left-1'b1;
            else begin
                if (place[3:0]==0 && !place[5]) left[8:5] <= payload[3:0]; // 0, 16
                if (place[5:4]==0 && !place[0]) left[4:0] <= payload[4:0]; // last at 14
            end
        end
    end

    // ------------------------------------------------------------------ TX
    // One counter is the complete transmit timeline. slot = line[8:2]:
    //   6 idle (line 27) | 7-14 preamble | 15-31 headers | 32-63 record
    //   64-74 padding | 75-78 FCS | 79-90 gap | 91 flush (line 364)
    // The offset makes slot[4:0] the record byte number, and the idle code
    // is also the reset value and the tick before the preamble.
    reg [8:0] line;
    reg [7:0] tag_ring, seq_ring;
    reg [3:0] top_ring;
    reg [5:0] tail;
    reg [31:0] tx_crc;
    reg broken, consumed;
    wire [6:0] slot = line[8:2];
    wire first = line[1:0]==0;
    wire idle = slot[6:3]==0 && !slot[0];
    wire lead = slot[6:4]==0 && !(&slot[3:0]);                      // < 15
    wire fcs = slot[6] && (slot[4] || (slot[3] && (slot[2] || &slot[1:0]))); // >= 75
    wire quiet = slot[6] && (slot[4] || &slot[3:0]);                // >= 79
    wire done = slot[6] && slot[3] && slot[2] && slot[1] && !slot[0] && &line[1:0];
    wire gap_end = slot[6] && slot[4] && slot[3] && slot[1] && !slot[0] && &line[1:0];
    wire flush = slot[6] && slot[4] && slot[3] && slot[1] && slot[0];
    // The rings turn one dibit per clock, so the header needs no hold path
    // or byte selector. At every byte boundary the length is back in place.
    wire load = line[8:5]==0 && !(line[2] && |line[1:0]);           // idle or first preamble tick
    wire [7:0] tag_in = load ? {tx_flow,header_len_m1} : tag_ring;
    wire [7:0] seq_in = load ? header_seq[7:0] : seq_ring;
    wire [3:0] top_in = load ? header_seq[11:8] : top_ring;
    wire [4:0] len = tag_ring[4:0];                                 // valid when first
    wire final_byte = slot[4:0]==len;
    wire demand = slot[6:5]==1 && first && slot[4:0]<=len && !consumed;
    wire fault = demand && (!valid || last != final_byte);
    assign tx_busy = !idle;
    assign take = transmit && (idle || demand || flush);
    wire everyone = &peer;
    reg [7:0] octet;
    always @* begin
        octet = 0;
        case (slot)
            7,8,9,10,11,12,13: octet = 8'h55;
            14: octet = 8'hd5;
            15: octet = 8'h02 | {8{everyone}};
            16,17,18,19: octet = {8{everyone}};
            20: octet = peer;
            21: octet = 8'h02;
            26: octet = node;
            27: octet = 8'h88;
            28: octet = 8'hb5;
            default: if (demand && valid) octet = data;
        endcase
    end
    // octet and tail are zero while a ring drives the wire and during FCS.
    wire [1:0] symbols = (first ? octet[1:0] : tail[1:0]) |
                         (slot==29 ? tag_ring[1:0] : 2'b0) |
                         (slot==30 ? seq_ring[1:0] : 2'b0) |
                         (slot==31 && line[1] ? top_ring[1:0] : 2'b0);
    // On starvation deliberately invalidate the FCS, never silently deliver
    // a shorter record as good. Finish discarding that grant before reuse.
    assign pins = (idle || quiet) ? 3'b0 : fcs ?
                  {1'b1,~tx_crc[1:0] ^ {1'b0,broken && first && !slot[2]}} : {1'b1,symbols};
    always @(posedge clk) begin
        tail <= first ? octet[7:2] : {2'b0,tail[5:2]};
        tag_ring <= {tag_in[1:0],tag_in[7:2]};
        seq_ring <= {seq_in[1:0],seq_in[7:2]};
        top_ring <= {top_in[1:0],top_in[3:2]};
        if (lead) tx_crc <= 32'hffffffff;
        else tx_crc <= advance(tx_crc,fcs ? 2'b0 : tx_crc[1:0]^symbols);
        if (idle) begin broken <= 0; consumed <= 0; end
        else begin
            if (fault) broken <= 1;
            if (demand && valid && last) consumed <= 1;
        end
        // Grants remain masked from the preamble until the gap has elapsed.
        if (!rst_n || !transmit || (idle && !grant) || (gap_end && consumed) ||
            (flush && valid && last)) line <= 9'd27;
        else line <= line + {8'b0,!flush};
    end

    // Lease pair only at rest. A coincident grant or SFD wins over release.
    wire configure = wr && addr==8'h16;
    wire set_id = wr && (addr==8'h1e || addr==8'h1f);
    wire can_arm = !active && free_pair && empty && (gang==1 || (gang==2 && !wdata[6])) &&
                   (|wdata[6:5]) && wdata[1:0]==0;
    wire can_stop = !tx_busy && !grant && !frame && !sfd && empty;
    wire reject_cfg = conflict || (set_id && active) || (configure && !(wdata[7] ? can_arm : can_stop));
    wire [4:0] flags = {reject_cfg,finish && overflow,finish && malformed,finish && !residue,fault};
    // Saturating counters take the event as carry-in instead of an enable mux.
    always @(posedge clk) begin
        if (!rst_n) begin
            transmit <= 0; rx_enable <= 0; rx_flow <= 0;
            node <= 1; peer <= 2; sticky <= 0;
            accepted <= 0; sent <= 0; rejected <= 0; overruns <= 0;
        end else begin
            sticky <= (sticky & ~(wr && addr==8'h17 ? wdata[7:3] : 5'b0)) | flags;
            if (set_id && !active) begin
                if (addr[0]) peer <= wdata; else node <= wdata;
            end
            if (configure && !reject_cfg)
                {transmit,rx_enable,rx_flow} <= wdata[6:2] & {5{wdata[7]}};
            accepted <= accepted + {7'b0,commit && !(&accepted)};
            sent <= sent + {7'b0,done && !broken && !(&sent)};
            rejected <= rejected + {7'b0,rollback && !(&rejected)};
            overruns <= overruns + {7'b0,finish && overflow && !(&overruns)};
        end
    end
    always @* begin
        case(addr)
            8'h16: rdata = control;
            8'h17: rdata = {sticky,tx_busy,frame,active};
            8'h1e: rdata = node;
            8'h1f: rdata = peer;
            8'h52: rdata = accepted;
            8'h53: rdata = sent;
            8'h5e: rdata = rejected;
            8'h5f: rdata = overruns;
            default: rdata = 0;
        endcase
    end
`ifdef AGG_MAC_FORMAL
    // Names used by formal/agg_mac_properties.vh that no longer have
    // registers. index and size are proof-only ghosts of the frame position.
    localparam IDLE=0, PRE=1, BODY=2, FCS=3, GAP=4, FLUSH=5;
    wire [2:0] state = idle ? IDLE : flush ? FLUSH : quiet ? GAP : fcs ? FCS : lead ? PRE : BODY;
    wire [8:0] origin = state==PRE ? 9'd28 : state==BODY ? 9'd60 : state==FCS ? 9'd300 : 9'd316;
    wire [7:0] tick = state==IDLE || state==FLUSH ? 8'd0 : line-origin;
    reg [8:0] index, size;
    always @(posedge clk) begin
        if (!frame) begin index <= 0; size <= 0; end
        else if (byte_end) begin
            if (!(&index)) index <= index+1'b1;
            if (index==14) size[4:0] <= payload[4:0];
            if (index==16) size <= {payload[3:0],size[4:0]}+1'b1;
        end
    end
    // Tie the compact state to the ghosts so the properties are inductive.
    wire [9:0] body_end = size+10'd17;
    reg ghost_past = 0;
    always @(posedge clk) begin
        ghost_past <= 1;
        if (ghost_past && rst_n && $past(rst_n)) begin
            assert(line>=27 && line<=364);
            if (frame && index<17) assert(place==index);
            if (frame && index==15) assert(left[4:0]==size[4:0]);
            if (frame && index==16) assert(left[4:0]==size[4:0]);
            if (frame && !poison && index>=17) begin
                assert(size>=1 && size<=384);
                if (index<body_end) begin
                    assert(left==body_end-index-1);
                    assert(place==(index<60 ? index : 60));
                end else begin
                    assert(left==9'h1ff);
                    assert(place==(size<=43 ? index : index-size+43));
                end
                assert(place<=64);
            end
        end
    end
    `include "formal/agg_mac_properties.vh"
`endif
endmodule
`default_nettype wire
