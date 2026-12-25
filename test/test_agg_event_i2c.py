"""An Ethernet commit starts a repeated-START I2C read. Observe only pins."""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import FallingEdge, Timer
import test_agg as agg
import test_agg_mac as mac
import test_agg_transaction as peer
from test_agg_event_profiles import monitor
from live.transactions import i2c


async def request(dut, bus, seq, *, corrupt=False):
    body = mac.rx_body(0, seq, bytes([seq, 0x35, 4]))
    # The I2C device drives the open-drain levels at the falling edge. Add
    # RXD1 one ns later, preserving SDA and SCL before the next rising edge.
    wire = mac.on_wire(body, 1 if corrupt else 0)
    for tick in range(len(wire)*4 + mac.IFG):
        await FallingEdge(dut.clk)
        await Timer(1, 'ns')
        active = tick < len(wire)*4
        symbol = wire[tick//4] >> (2*(tick%4)) & 3 if active else 0
        bus.set(0, active)
        bus.set(1, symbol & 1)
        dut.uio_in.value = (int(dut.uio_in.value) & 0xc0) | (symbol >> 1)


@cocotb.test()
async def packet_sensor(dut):
    bus, host = await peer.init(dut)
    bus.set(0, 0)
    bus.set(1, 0)
    for addr, value in [(0, mac.G1), (0x12, 0xc9), (0x19, 4), (0x22, 32),
                        (0x28, 32), (0x16, 0xe0), (0xee, 1)]:
        await host.write(addr, [value])
    await peer.arm(host, i2c(0x48, b'\x05', 3, fast=True, route=2, period=0))
    frames, trace, stop = [], [], [False]
    watch = cocotb.start_soon(monitor(dut, frames, stop))
    values = bytes.fromhex('1234a5133797')
    # The sensor advances through two three-byte samples on successive reads.
    sensor = cocotb.start_soon(peer.i2c_sensor(dut, stop, trace, values))
    await host.write(0x35, [1])
    assert await host.read(0xef, 1) == b'\x80'
    await request(dut, bus, 0, corrupt=True)
    await Timer(180000, 'ns')
    assert not trace and not frames
    await request(dut, bus, 1)
    await Timer(10000, 'ns')
    assert trace == ['START'] and not frames
    # Exercise RX while SCL/SDA are active. Only the valid packet queues.
    await request(dut, bus, 2, corrupt=True)
    await request(dut, bus, 3)
    await Timer(400000, 'ns')
    stop[0] = True
    await sensor
    await watch
    expected = []
    for x, y, z in (values[:3], values[3:]):
        expected.extend(['START', 0x90, 'A', 5, 'A', 'START', 0x91, 'A', x, 'A', y, 'A', z, 'N', 'STOP'])
    assert trace == expected, trace
    assert [f.seq for f in frames] == list(range(len(frames)))
    assert all(f.flow == 2 for f in frames)
    assert b''.join(f.payload for f in frames) == values
    assert await host.read(0x52, 2) == bytes([2, len(frames)])
    assert await host.read(0x5e, 2) == b'\x02\x00'
    assert await host.read(0x17, 1) == bytes([mac.S_EN | mac.S_FCS])
    assert await host.read(0xef, 1) == b'\x80' and await host.read(0xf6, 1) == b'\x02'
    if path := os.getenv('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(host_div=agg.DIV, trace=trace,
            tx=[[f.start, f.end, f.wire] for f in frames]), sort_keys=True)+'\n')
    dut._log.info('2 accepted, 2 corrupt; two stretched I2C reads -> 1234a5133797')
