// Inductive safety for arbitrary bus operations, traffic and stalls. CRC
// polynomial correctness is checked separately by the external wire peer.
reg past = 0;
always @(posedge clk) begin
    past <= 1;
    if (past && rst_n && $past(rst_n)) begin
        assert(receive == (active && control[5]));
        assert(!transmit || active);
        assert(!frame || receive);
        assert(!tx_busy || transmit);
        assert(state <= FLUSH);
        if (state == PRE) assert(tick <= 31);
        if (state == BODY) assert(tick <= 239);
        if (state == FCS) assert(tick <= 15);
        if (state == GAP) assert(tick <= 47);
        assert(pins[2] == (state==PRE || state==BODY || state==FCS));
        if (!pins[2]) assert(pins == 0);
        if (tx_busy && state!=FLUSH) assert(take == demand);
        if ($past(state==PRE)) begin
            if ($past(tick)==31) assert(state==BODY && tick==0);
            else assert(state==PRE && tick==$past(tick)+1'b1);
        end
        if ($past(state==BODY)) begin
            if ($past(tick)==239) assert(state==FCS && tick==0);
            else assert(state==BODY && tick==$past(tick)+1'b1);
        end
        if ($past(state==FCS)) begin
            if ($past(tick)==15) assert(state==GAP && tick==0);
            else assert(state==FCS && tick==$past(tick)+1'b1);
        end
        if ($past(state==GAP && tick<47)) assert(state==GAP && tick==$past(tick)+1'b1);
        if ($past(fault)) assert(broken);
        if ($past(broken && (state==BODY || state==FCS))) assert(broken);
        if ($past(frame || tx_busy)) assert(control==$past(control));
        if ($past(active)) assert(node==$past(node) && peer==$past(peer));
        if ($past(mark)) assert(frame && !overflow && !poison);
        if ($past(frame && !finish)) assert(frame);
        if ($past(push && !ready)) assert(overflow && frame);
        if ($past(frame && !finish && overflow)) assert(overflow);
        if ($past(frame && !finish && poison)) assert(poison);
        if (push) assert(frame && !finish && !overflow && !poison && index>=17 && index<401);
        if (frame && index<17) assert(size[8:5]==0);
        if (frame && !poison && index>=17) assert(size>=1 && size<=384);
        assert(!(commit && rollback));
        assert((commit || rollback)==finish);
        if (commit) begin
            assert(receive && frame && !dv && low);
            assert(!poison && !overflow && residue && !sub[1]);
            assert(index>=64 && index<=405);
        end
        if ($past(commit || rollback)) assert(!frame);
    end
end
