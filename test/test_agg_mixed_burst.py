"""Full-chip repeated mixed reads through saturation. No internal probes or host polling."""
import json
import os
from pathlib import Path
from random import Random

import cocotb
from cocotb.triggers import Timer
import test_agg_mixed_wire as wire
from live.transactions import Transaction


@cocotb.test()
async def mixed_saturation(dut):
    bus, host=await wire.peer.init(dut)
    bus.set(0,0);bus.set(1,0)
    # Intentionally no RX sink: exactly 128 three-byte requests fit in queue 0.
    for addr,value in [(0,wire.mac.G1),(7,0x27),(0x12,0xc9),(0x19,4),(0x22,32),
                       (0x28,32),(0x16,0xe0),(0xee,1)]:
        await host.write(addr,[value])
    await wire.peer.arm(host,Transaction(0x9a,bytes((0x70,25,8,0)),wire.JOB,0xa2,0,10))
    frames, stop, board=[],[False],wire.Board(dut,bus)
    watch=cocotb.start_soon(wire.monitor(dut,frames,stop))
    device=cocotb.start_soon(board.run())
    await host.write(0x35,[1])
    assert await host.read(0xef,1)==b'\x80'
    original=wire.REPLY
    rng=Random(170818)
    expected=bytearray()
    transaction=['START',0x96,'A',0,'A','START',0x97,'A',18,'A',52,'N','STOP']
    try:
        # Change the independent peer's response before each transaction. The
        # sensor does not know whether its triggering packet will be accepted.
        for i in range(129):
            wire.REPLY=b'\0\0'+rng.randbytes(6)
            await wire.request(dut,bus,i)
            if i%16==7:
                await wire.request(dut,bus,160+i//16,corrupt=True)
            await Timer(640,'us')
            count=min(128,i+1)
            if i<128:
                expected.extend(wire.REPLY[2:]+b'\x12\x34')
            assert board.spi==[wire.JOB[7:15]]*count, i
            assert board.i2c==transaction*count, i
            assert b''.join(f.payload for f in frames)==expected, i
        # Catch a delayed extra selection or response after the overflowing frame.
        await Timer(650,'us')
        assert len(board.spi)==128 and board.i2c==transaction*128
        assert b''.join(f.payload for f in frames)==expected
    finally:
        wire.REPLY=original
        stop[0]=board.stop=True
        await device
        await watch
    assert all(f.flow==2 for f in frames)
    assert [f.seq for f in frames]==list(range(len(frames)))
    assert all(b.start-a.end-1>=48 for a,b in zip(frames,frames[1:]))
    assert await host.read(0x52,2)==bytes((128,min(len(frames),255)))
    assert await host.read(0x5e,2)==bytes((9,1))
    assert await host.read(0x17,1)==bytes([wire.mac.S_EN|wire.mac.S_FCS|wire.mac.S_OVF])
    assert await host.read(0xf6,1)==bytes([128])
    assert await host.read(0xef,1)==b'\x80'
    if path:=os.getenv('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(host_div=wire.peer.agg.DIV,
            spi=[c.hex() for c in board.spi],i2c=board.i2c,
            tx=[[f.start,f.end,f.wire] for f in frames]),sort_keys=True)+'\n')
    dut._log.info('128 mixed jobs, %d TX frames, 1024 verified bytes, eight FCS rejects, one overflow',len(frames))
