"""Run the same staged chip in the opposite electrical order, with an independent peer."""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import Timer
import test_agg_mixed as peer
from live.transactions import Transaction


@cocotb.test()
async def i2c_first(dut):
    bus,host=await peer.peer.init(dut)
    for k in (0,1,4):
        bus.set(k,0)
    for addr,value in [(0,peer.mac.G1),(5,0),(7,0x27),(0x12,0xc9),(0x19,4),(0x22,32),
                       (0x28,32),(0x16,0xc0),(0xee,2)]:
        await host.write(addr,[value])
    job=Transaction(0x9a,peer.SLOT_DESC,bytes.fromhex('e49f97004b01020b0e00000000000000'),0xa0,0,10)
    await peer.peer.arm(host,job)
    assert await host.read(0xf4,1)==b'\xa0'
    board=peer.SharedBusPeer(dut,bus,spi_reply=bytes.fromhex('ded0aa11bb22cc33'),i2c_regs=b'\x56\x78')
    frames,stop=[],[False]
    watch=cocotb.start_soon(peer.rmii_tx_monitor(dut,frames,stop))
    device=cocotb.start_soon(board.run())
    await host.write(0x35,[1])
    assert await host.read(0xef,1)==b'\x80'
    bus.set(4,1)
    await Timer(750,'us')
    bus.set(4,0)
    assert board.i2c==['START',150,'A',0,'A','START',151,'A',86,'A',120,'N','STOP']
    assert board.spi==[peer.SPI_CMD] and board.stretch_wait_clocks>0
    assert len(board.switch_windows)==len(board.spi_windows)==1
    assert board.spi_windows[0][0]-board.switch_windows[0][1]-1>=64
    assert b''.join(f.payload for f in frames)==bytes.fromhex('5678ded0aa11bb22cc33')
    assert await host.read(0x36,2)==b'\xa8\x0a'
    board.nack=True
    bus.set(4,1)
    await Timer(350,'us')
    assert await host.read(0x36,2)==b'\xa1\x00'
    assert await host.read(0xef,1)==b'\x00'
    await host.write(0x30,[0])
    stop[0]=board.stop=True
    await watch
    await device
    assert board.spi==[peer.SPI_CMD], 'second bus ran after first bus NACK'
    assert board.i2c[13:]==['START',150,'N','STOP'] and len(board.switch_windows)==2
    assert all(f.flow==2 and f.seq==k for k,f in enumerate(frames))
    assert b''.join(f.payload for f in frames)==bytes.fromhex('5678ded0aa11bb22cc33')
    if path:=os.getenv('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(host_div=peer.agg.DIV,spi=[c.hex() for c in board.spi],
            spi_windows=board.spi_windows,switch_windows=board.switch_windows,i2c=board.i2c,
            stretch_wait_clocks=board.stretch_wait_clocks,tx=[[f.start,f.end,f.wire] for f in frames]),sort_keys=True)+'\n')
