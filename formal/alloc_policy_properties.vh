// Independent port/flow enumeration: do not rely on the implementation's
// routed bitmap, threshold slices, or encoded next state.
integer fp, ff, fo;
reg press, drained, match, routed_f;
always @* begin
    press = 0;
    drained = 1;
    for (ff = 0; ff < F; ff = ff + 1) begin
        routed_f = 0;
        for (fo = 0; fo < P; fo = fo + 1)
            routed_f = routed_f || eligible[F*fo + ff];
        for (fp = 0; fp < P; fp = fp + 1) begin
            match = in_enable[fp] && in_flow[3*fp +: 3] == ff[2:0] &&
                    routed_f && weight[8*ff +: 8] != 0;
            if (match && q_count[9*fp +: 9] >= 9'd8) press = 1;
            if (match && q_count[9*fp +: 9] > 9'd3) drained = 0;
        end
    end
end
reg past_valid = 0;
always @(posedge clk) begin
    past_valid <= 1;
    if (!rst_n) assert(!urgent && !auto_en);
    if (past_valid && rst_n && $past(rst_n)) begin
        assert($past(change) == (urgent != $past(urgent)));
        assert(auto_en == $past(cfg_we ? cfg[1] : auto_en));
        if (auto_en) begin
            if ($past(press)) assert(urgent);
            else if ($past(drained)) assert(!urgent);
            else assert(urgent == $past(urgent));
        end else begin
            assert(urgent == $past(cfg_we ? cfg[0] : urgent));
        end
    end
end
