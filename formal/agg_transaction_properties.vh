    reg past_valid = 0;
    always @(posedge clk) begin
        past_valid <= 1;
        if (past_valid) begin
            // Locks are one-hot or empty. Only a willing, reserved port can
            // ever receive data, even with adversarial clock/data inputs.
            assert((locked & (locked - 1'b1)) == 0);
            assert((push & ~(locked & routes & ready)) == 0);
            if (|push) assert(active && !target && publishing && !abort_slot);
            if (!active) assert(!looping && !pending && !publishing && !launch);
            if (target) assert(!control[3] && !control[4] && !launch && !looping && !pending && !publishing);
            if (active) assert(wlen <= 16 && rlen <= 16);
            if (active && scripted) assert(!target);
            if (active && profile) assert(!scripted && !target && wlen >= 1 && wlen <= 12);
            if ($past(rst_n && active && scripted && step_done)) assert(!pad_oe && pad_cs == 3);
            if (active && i2c) assert(pad_data == 0 && pad_cs == 3);
            if (spi_owned && target) assert(!pad_oe[1] && pad_cs == 3);
            if (!$past(rst_n) || $past(abort_slot)) begin
                assert(!active && pad_oe == 0 && pad_cs == 3);
            end else begin
                if (!$past(active) && active) begin
                    assert($past(io_free));
                    if (spi_owned || scripted) assert($past(spi_free));
                    if (use5) assert($past(p5_free));
                    assert((locked & ~$past(routes)) == 0);
                end
                if ($past(active)) begin
                    assert(control == $past(control) && scripted == $past(scripted));
                    assert(profile == $past(profile));
                    if (profile) assert(phases == $past(phases));
                    assert({format,rate,wlen,rlen,skip,period} == $past({format,rate,wlen,rlen,skip,period}));
                end
                if ($past(publishing && !done && !(|push))) begin
                    assert(publishing && offset == $past(offset));
                end
                if ($past(done && code != 0)) assert(!looping);
            end
        end
    end
