"""Sender-assisted control for raw UART: bound bursts, then wait for delivery."""
import json
import os
from pathlib import Path
from random import Random

import cocotb
from cocotb.triggers import FallingEdge

import test_agg as agg
import test_agg_pressure as stress


@cocotb.test()
async def paced_raw_uart(dut):
    """Same 704 bytes as raw_limit; apply a receiver-side completion barrier at 352."""
    stress.STARTED.clear()
    rng = Random(43)
    payload = bytes(rng.randrange(256) for _ in range(704))
    bus, host = await stress.configure(dut, 2, {0: 10}, stress.OUTPUTS)
    edges, stop = {p: [] for p in stress.OUTPUTS}, [False]
    monitor = cocotb.start_soon(stress.monitor(dut, edges, stop))
    await FallingEdge(dut.clk)
    windows = []
    for start in (0, 352):
        t0 = stress.now()
        line = [1] * stress.LEAD + list(agg.uart_levels(payload[start:start+352], 10))
        # Reapply the entire stall per burst, not just to the first one.
        credit = {p: lambda t: stress.stalled_credit(t, stress.OVER_STALL, stress.OVER_GAP)
                  for p in stress.OUTPUTS}
        await stress.drive_pins(dut, bus, {0: line}, credit, stress.OVER_STALL[1], t0)
        await stress.wait_quiet(dut, edges, stress.now(), 400_000)
        flows, _ = stress.chunks_by_flow(edges, stress.OUTPUTS)
        assert set(flows) == {0}
        seq = [s for s, *_ in flows[0]]
        assert seq == list(range(len(seq)))
        received = b''.join(b for _, b, *_ in flows[0])
        # A quiet interval by itself is not permission to transmit again.
        assert received == payload[:start+352]
        windows.append(dict(start=t0, last_crc=max(e[-1][0] for e in edges.values() if e),
                            acknowledged=stress.now(), cumulative_bytes=len(received)))
    stop[0] = True
    await monitor
    host_state = await stress.read_counters(host, [0])
    assert host_state['sent'] == [len(payload)] and host_state['seq'] == [len(seq)]
    assert not any(host_state['fill'] + host_state['drops'])
    assert not any(host_state['fail_info'][p] for p in stress.OUTPUTS)
    capture = dict(expected={'0': payload.hex()}, edges=edges, drops={'0': host_state['drops'][0]},
                   metadata=dict(case='paced_raw_uart', host_div=agg.DIV, clock_hz=agg.HZ,
                                 tier='gate' if agg.GATES else 'rtl', overload=False,
                                 windows=windows, credit_gap=stress.OVER_GAP,
                                 stall_cycles=stress.OVER_STALL, host=host_state))
    Path(os.environ.get('AGG_CAPTURE', 'paced.json')).write_text(json.dumps(capture) + '\n')
    dut._log.info('Paced raw UART: %d bytes, %d frames, barriers %s', len(received), len(seq), windows)
