"""One rising edge → one transaction → one committed Ethernet record.

Only public pin stimulus. The MAC remains enabled across slot profile changes.
"""
import json
import os
from pathlib import Path
import cocotb
from cocotb.triggers import FallingEdge, Timer
import test_agg as agg
from test_agg_mac import TxFrame
import test_agg_transaction as peer
from test_agg_phases import device as phase_device
from live.phases import Phase, transfer
from live.transactions import i2c, spi
from live import steps


async def monitor(dut,frames,stop):
    tick, begin, dibits = 0, 0, []
    while not stop[0]:
        await FallingEdge(dut.clk)
        tick += 1
        tx = int(dut.uo_out.value)
        data = ((tx >> 1) & 1) | (int(dut.uio_out.value) & 2)
        assert int(dut.uio_oe.value) & 3 == 2
        if tx & 1:
            if not dibits:
                begin=tick
            dibits.append(data)
        else:
            assert not data
            if dibits:
                frames.append(TxFrame(dibits,begin,tick-1,1,2))
                dibits=[]
    assert not dibits


@cocotb.test()
async def profiles_to_mac(dut):
    bus,host=await peer.init(dut)
    bus.set(0,0);bus.set(1,0);bus.set(4,0)
    await host.write(0,[0x20]);await host.write(7,[0x27])
    await host.write(0x12,[0xc9]);await host.write(0x22,[32]);await host.write(0x19,[4])
    await host.write(0x28,[32]);await host.write(0x16,[0xc0])
    assert await host.read(0x16,2)==b'\xc0\x01'
    frames,stop,trace=[],[False],[]
    mon=cocotb.start_soon(monitor(dut,frames,stop))
    scripted=steps.program([steps.load(5),steps.EMIT,steps.INVERT,steps.EMIT,steps.END,0xa9],2,route=2,period=0)
    phased=transfer([Phase('tx',9),Phase('rx',12)],[0x182],half=15,route=2,period=0)
    cases=[('spi',spi(b'\x0b\x0e'+bytes(6),skip=2,route=2,period=0),b'\x00\x00abcdef',b'abcdef'),
           ('i2c',i2c(0x48,b'\x05',3,fast=True,route=2,period=0),b'\x12\x34\xa5',b'\x12\x34\xa5'),
           ('phase',phased,b'',b'\xb1\x07'),('script',scripted,b'',b'\xa9\x56'),
           ('nack',i2c(0x48,b'\x05',3,fast=True,route=2,period=0),b'',b'')]
    for i,(kind,desc,reply,expected) in enumerate(cases):
        bus.set(4,0)
        await host.write(0xee,[2])
        assert await host.read(0xee,1)==b'\2'
        await peer.arm(host,desc)
        halt,seen=[False],[]
        if kind in ('i2c','nack'):
            device=cocotb.start_soon(peer.i2c_sensor(dut,halt,seen,reply,kind=='nack'))
        elif kind=='phase':
            segments=[(9,0x182,0,False),(12,None,0x7b1,False)]
            device=cocotb.start_soon(phase_device(dut,bus,halt,seen,segments,half=15))
        elif kind=='spi':
            device=cocotb.start_soon(peer.spi_device(dut,bus,halt,0,reply,seen))
        else:
            device=None
        await host.write(0x35,[1])
        assert await host.read(0xef,1)==b'\x80' and not seen and len(frames)==i
        # High for the whole transfer and long enough to catch a free-running
        # restart. There is no host traffic during this interval.
        bus.set(4,1)
        await Timer(300000,'ns')
        halt[0]=True
        if device is not None:
            await device
        assert await host.read(0xf6,1)==bytes([i+1])
        if kind=='nack':
            assert seen==['START',0x90,'N','STOP']
            assert len(frames)==i and await host.read(0x36,1)==b'\xa1'
            assert await host.read(0xef,1)==b'\0'
        else:
            assert len(frames)==i+1,(kind,len(frames),seen)
            f=frames[i]
            assert (f.flow,f.seq,f.payload)==(2,i,expected)
            if kind=='spi': assert seen==[desc.data]
            if kind=='phase': assert len(seen)==1 and seen[0][0]==21
            if kind=='i2c': assert seen==['START',0x90,'A',5,'A','START',0x91,'A',18,'A',52,'A',165,'N','STOP']
            await host.write(0x35,[4])
            assert await host.read(0xef,1)==b'\0'
        await host.write(0x30,[0])
        assert await host.read(0xee,1)==b'\0'
        trace.append([kind,[x.hex() if isinstance(x,bytes) else x for x in seen]])
        dut._log.info('%s: one trigger, %d user bytes, %d total frames',kind,len(expected),len(frames))
    stop[0]=True
    await mon
    assert await host.read(0x52,2)==b'\0\4' and await host.read(0x80,6)==bytes(6)
    if path:=os.environ.get('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(host_div=agg.DIV,trace=trace,
            tx=[[f.start,f.end,f.wire] for f in frames]),sort_keys=True)+'\n')
