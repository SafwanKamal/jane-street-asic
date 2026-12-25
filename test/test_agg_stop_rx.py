"""Stop at a real byte boundary, drain a paused flow and discard only incomplete frames."""
import json
import os
from pathlib import Path
import cocotb
from cocotb.triggers import FallingEdge
import test_agg as agg


async def run(dut,framed):
    # No output is eligible to take a byte until weight is restored.
    await agg.bring_up(dut,period=20,outputs=[3],eligible={3:1},weights=[0],chunk_max=8,
                       sent=[b''],rx_framed=int(framed))
    bus=agg.PinBus(dut)
    host=agg.Host(agg.SimTransport(dut,bus))
    results=[]
    async def clocks(n):
        for _ in range(n):await FallingEdge(dut.clk)
    async def send(data):
        for value in agg.uart_levels(data,20):
            bus.set(0,value);await FallingEdge(dut.clk)
        bus.set(0,1)
    async def stop_at_end(data):
        # Last request stop bit is near 90*DIV. Center it inside the final
        # peer byte; the following byte must not be admitted by a new LOOP.
        await send(data[:-1]);await clocks(40)
        req=cocotb.start_soon(host.write(0x38,[8]))
        await clocks(90*agg.DIV-100)
        await send(data[-1:]+b'\x39')
        await req
    async def drain(payload):
        assert await host.read(0x38,1)==b'\x80','must retain ownership until drained'
        assert await host.read(0x10,1)==b'\xa1'
        assert not (await host.read(0x40,1))[0]&1
        await host.write(0x38,[8])  # idempotent while stopped at backlog
        assert await host.read(0x38,1)==b'\x80'
        watcher=cocotb.start_soon(agg.run_traffic(dut,20,[],[3],90*agg.DIV+8000,bus))
        await host.write(0x20,[16])
        streams=await watcher
        raw=bytes(streams[3].bytes)
        chunks=agg.deframe(raw)
        assert b''.join(c[2] for c in chunks)==payload,(raw,payload)
        assert all(c[0]==0 for c in chunks)
        assert await host.read(0x10,1)==b'\x00'
        assert await host.read(0x38,1)==b'\x00'
        results.append(raw.hex())
    data=bytes.fromhex('125af03c81')
    await stop_at_end(agg.make_chunk(0,0,data) if framed else data)
    await drain(data)
    if framed:
        # One committed chunk followed by a validated header and two staged
        # bytes of the next one. STOP must roll back the latter, not the former.
        await host.write(0x20,[0]);await host.write(0x10,[0xa1])
        await send(agg.make_chunk(0,0,b'good')+agg.make_chunk(0,1,b'bad!')[:5])
        await clocks(150);await host.write(0x38,[8]);await drain(b'good')
    # Busy WAIT eventually times out. No need to catch its one-cycle idle gap.
    await host.write(0x10,[0xa1]);await clocks(50)
    await host.write(0x38,[8]);await clocks(1200)
    assert await host.read(0x10,1)==b'\0' and await host.read(0x38,1)==b'\0'
    assert await host.read(0x80,6)==bytes(6)
    assert await host.read(0x60,2)==bytes((9 if framed else 5,0))
    # Invalid on TX; role and the other five ports are not silently stopped.
    await host.write(0x3b,[8]);assert await host.read(0x3b,1)==b'\x40'
    assert await host.read(0x13,1)==b'\x83'
    if path:=os.environ.get('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(framed=framed,host_div=agg.DIV,wire=results),sort_keys=True)+'\n')


@cocotb.test()
async def raw_stop(dut):
    await run(dut,False)


@cocotb.test()
async def framed_stop(dut):
    await run(dut,True)
