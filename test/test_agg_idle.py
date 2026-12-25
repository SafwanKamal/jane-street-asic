"""Run `python test/run.py agg_idle`. No instrumentation in the chip.

Sample only the 5 MBd UART injection window, not programming or drain.
Engine idle means !busy (a receiver waiting on a pin can be busy). SRAM idle
means no read/write; spare cycles are not necessarily consecutive or lendable.
Queue occupancy counts SRAM bytes, not staging or prefetched bytes.
"""
import json
from pathlib import Path
from random import Random

import cocotb
from cocotb.triggers import RisingEdge
import test_agg as agg


async def measure(dut, cycles):
    # run_traffic prefixes the UART burst with 40 idle clocks.
    for _ in range(40):
        await RisingEdge(dut.clk)
    men = [dut.port[k].store.men for k in range(6)]
    rows = [dict(engine_idle=0, sram_idle=0, peak_queue_bytes=0, queue_byte_cycles=0)
            for _ in range(6)]
    for _ in range(cycles):
        await RisingEdge(dut.clk)
        busy = int(dut.eng_busy.value)
        free = int(dut.q_free.value)
        for k, row in enumerate(rows):
            used = 384 - ((free >> (9*k)) & 511)
            assert 0 <= used <= 384
            row['engine_idle'] += 1 - ((busy >> k) & 1)
            row['sram_idle'] += 1 - int(men[k].value)
            row['peak_queue_bytes'] = max(row['peak_queue_bytes'], used)
            row['queue_byte_cycles'] += used
    return rows


async def profile(dut, n, mode):
    rng = Random(37)
    count = 64
    sent = [bytes(rng.randrange(256) for _ in range(count)) for _ in range(n)]
    outputs = range(n, 6)
    host = await agg.bring_up(dut, period=10, outputs=outputs,
                              eligible={p: (1 << n) - 1 for p in outputs},
                              weights=[16]*n, chunk_max=16, sent=sent)
    await host.write(0x2b, [mode])
    assert await host.read(0x2b, 1) == bytes([mode])
    cycles = count * 100
    monitor = cocotb.start_soon(measure(dut, cycles))
    # Capture the drain too for CRC and exact reassembly, but exclude it from idle counts.
    dec = await agg.run_traffic(dut, 10, sent, outputs, 40 + cycles + 30000)
    rows = await monitor
    chunks = [c for p in outputs for c in agg.deframe(dec[p].bytes)]
    assert agg.reassemble(chunks) == dict(enumerate(sent))
    agg.check_host_receiver({p: dec[p].bytes for p in outputs}, sent)
    assert await host.read(0x80, 6) == bytes(6)
    assert all(row['peak_queue_bytes'] == 0 for row in rows[n:])
    wire = sum(len(dec[p].bytes) for p in outputs)
    result = dict(inputs=n, mode=mode, cycles=cycles, payload_bytes=n*count,
                  wire_bytes=wire, ports=rows)
    Path(f'idle-{n}-{mode}.json').write_text(json.dumps(result, indent=2) + '\n')
    dut._log.info('%d->%d mode %d: idle output engine %.1f%%, SRAM idle %.1f%%, '
                  'mean queue use %.1f/2304 B, wire %d B', n, 6-n, mode,
                  100*sum(r['engine_idle'] for r in rows[n:]) / ((6-n)*cycles),
                  100*sum(r['sram_idle'] for r in rows) / (6*cycles),
                  sum(r['queue_byte_cycles'] for r in rows)/cycles, wire)


@cocotb.test()
async def one_drr(dut):
    await profile(dut, 1, 0)


@cocotb.test()
async def one_urgency(dut):
    await profile(dut, 1, 1)


@cocotb.test()
async def three_drr(dut):
    await profile(dut, 3, 0)


@cocotb.test()
async def three_urgency(dut):
    await profile(dut, 3, 1)


@cocotb.test()
async def five_drr(dut):
    await profile(dut, 5, 0)


@cocotb.test()
async def five_urgency(dut):
    await profile(dut, 5, 1)
