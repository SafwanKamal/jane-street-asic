    reg past_valid = 0;
    always @(posedge clk) begin
        past_valid <= 1;
        if (past_valid) begin
            // Locks are one-hot or empty. Only a willing, reserved port can
            // ever receive data, even with adversarial clock/data inputs.
            assert((locked & (locked - 1'b1)) == 0);
            assert((push & ~(locked & routes & ready)) == 0);
            if (|push) assert(active && !target && publishing && !abort_slot);
            if (!active) assert(!looping && !pending && !publishing && !launch && !queued);
            // No event can bypass the existing pin/queue lease or the
            // publication barrier, even with arbitrary link responses.
            if (queued) assert(event_mode && active && looping);
            if (staging) assert(active && publishing && event_mode && !abort_slot);
            if (publish_commit) assert(!( |push ) && offset == received && !issue_event);
            if (active && event_mode) assert(!target && control[4] && period == 0);
            if (looping) assert(active && !target);
            if (issue_event) assert(!running && listening && !poll_gap && !publishing);
            if (event_mode && start_request) assert(issue_event);
            if (event_mode && !packet_commit && !(event_pin && !last_pin) && !queued)
                assert(!start_request);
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
                if ($past(active)) assert(event_mask == $past(event_mask));
                if ($past(event_mode)) begin
                    assert(launch == $past(issue_event));
                    if ($past(stop_auto || !looping || (done && code != 0))) assert(!queued);
                    if ($past(listening && !(done && code != 0))) begin
                        if ($past(issue_event)) assert(queued == $past(queued && event_hit));
                        else assert(queued == $past(queued || event_hit));
                        if ($past(queued && !issue_event && event_hit)) assert(coalesced);
                    end
                end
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
                if ($past(publish_commit)) assert(!publishing);
                if ($past(publishing && !done && !(|push) && !publish_commit)) begin
                    assert(publishing && offset == $past(offset));
                end
                if ($past(done && code != 0)) assert(!looping);
            end
        end
    end
