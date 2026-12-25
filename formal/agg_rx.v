`default_nettype none
// Arbitrary engine completions, queue readiness, programming and bank traffic.
// Start with a reset. No fairness, no relationship between room2 and ready.
module agg_rx(input wire clk, rst_n, busy, emit, valid, complete_rx,
              input wire room2, ready, queue_empty, rx_framed, role_we, ctl_we, prog_we,
              input wire swap_data, bank_ack, bank_ready, bank_full,
              input wire fail_clr, timed_out, mismatch, rx_bad_pulse,
              input wire [7:0] result, wdata, input wire [4:0] exec_pc);
    wire [7:0] role, data, info;
    wire [3:0] drops;
    wire [2:0] phase;
    wire [1:0] command;
    wire more, rx_ready, push, overrun, pending, request, was_busy, stop, stop_req;
    wire mark, commit, rollback, ovf, c1, clear_rx;
    port_ctl ctl(.clk(clk), .rst_n(rst_n), .role_we(role_we), .role(role),
        .wdata(wdata), .ctl_we(ctl_we), .prog_we(prog_we), .swap_data(swap_data),
        .bank_ack(bank_ack), .bank_ready(bank_ready), .bank_full(bank_full),
        .rx_framed(rx_framed), .busy(busy), .emit(emit), .valid(valid),
        .complete_rx(complete_rx), .result(result), .room2(room2), .push_ready(ready),
        .more(more), .rx_ready(rx_ready), .push(push), .push_data(data),
        .stop_pending(stop), .stop_req(stop_req), .queue_empty(queue_empty),
        .command(command), .swap_pending(pending), .swap_req(request),
        .drops(drops), .overrun(overrun), .fail_info(info), .fail_clr(fail_clr),
        .exec_pc(exec_pc), .timed_out(timed_out), .mismatch(mismatch),
        .rx_bad_pulse(rx_bad_pulse), .was_busy(was_busy), .start_here(1'b0),
        .rx_push(1'b0), .phase(phase), .mark(mark), .commit(commit),
        .rollback(rollback), .rx_ovf(ovf), .rx_c1_fire(c1), .rx_reset(clear_rx));

    wire input_role = role[1:0] == 1;
    wire byte_rx = input_role && !role[6];
    wire completed = emit || (was_busy && !busy && valid);
    wire reject = push && !ready;
    wire launch = byte_rx && role[7] && !busy && complete_rx && command != 3 &&
                  !pending && !request && !stop && !ctl_we && !prog_we;
    wire finish = stop && !busy && !was_busy && command!=3 && queue_empty;
    wire prior_failure = was_busy && !busy && (timed_out || mismatch);
    reg past_valid = 0;
    always @(posedge clk) begin
        past_valid <= 1;
        if (rst_n) begin
            if (byte_rx) begin
                assert(more == (!pending && !stop && !stop_req));
                if (!rx_framed) assert(push == completed);
                if (push) assert(data == result);
            end
            if (input_role && role[6]) assert(more == (room2 && !pending));
            assert(rx_ready == (input_role && room2));
            if (pending || stop || stop_req) assert(!more);
            if (past_valid && stop) begin
                assert(byte_rx && role[7] && !pending);
                if (!busy && !was_busy && command!=3 && rx_framed) assert(rollback);
            end
            if (stop_req) assert(ctl_we && wdata==8'h08 && byte_rx && !pending);
            if (ctl_we && wdata==8'h08 && !swap_data && byte_rx && role[7] && !pending) assert(stop_req);
            if (c1 && ovf) assert(rollback && !commit);
        end
        if (past_valid) begin
            if (!$past(rst_n)) begin
                assert(!overrun && drops == 0 && !stop);
            end else begin
                if ($past(launch)) assert(command == 3);
                assert(stop==$past((stop || stop_req) && !finish));
                if ($past(finish)) assert(role==0);
                if ($past((stop || stop_req) && !finish)) assert(role==$past(role));
                if ($past(stop || stop_req)) assert(command!=3);
                assert(overrun == $past(overrun || reject));
                assert(drops == $past(reject && drops != 15 ? drops + 4'd1 : drops));
                if ($past(reject && !prior_failure && (fail_clr || !info[7])))
                    assert(info == {3'b110, $past(exec_pc)});
                if ($past(info[7] && !fail_clr)) assert(info == $past(info));
                if ($past(mark)) assert(!ovf);
                if ($past(input_role && rx_framed && reject)) assert(ovf);
                if ($past(input_role && rx_framed && ovf && !mark && !clear_rx)) assert(ovf);
            end
        end
    end
endmodule
`default_nettype wire
