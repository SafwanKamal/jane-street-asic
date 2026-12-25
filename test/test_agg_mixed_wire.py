"""AGG17 integrated pin-only variant of mixed/test_mixed_chip.py.

The switch is driven by physical output bit 5, never by a hierarchy probe.
"""
import json
import os
from pathlib import Path
import cocotb
from cocotb.triggers import FallingEdge, Timer
import test_agg_mac as mac
import test_agg_transaction as peer
from test_agg_event_i2c import request
from test_agg_event_profiles import monitor
from live.transactions import Transaction

JOB = bytes.fromhex('97e49f004b01020b0e00000000000000')
REPLY = bytes.fromhex('0000aa11bb22cc33')
RECORD = bytes.fromhex('aa11bb22cc331234')


class Board:
    """SPI device on CS0, I2C target 0x4b behind a switch, pull-ups on both lines."""
    def __init__(self, dut, bus):
        self.dut, self.bus = dut, bus
        self.spi, self.i2c, self.nack, self.stop = [], [], False, False

    async def run(self):
        dut = self.dut
        cs_q, sck_q, seg_q, bits = 1, 0, (1, 1), []
        low = run = read = first = False
        bit = byte = ptr = 0
        while not self.stop:
            await FallingEdge(dut.clk)
            oe, out = int(dut.uio_oe.value) >> 6, int(dut.uio_out.value) >> 6
            cs = int(dut.uo_out.value) >> 6 & 1
            closed = bool(int(dut.uo_out.value) & 0x20)
            if closed:
                assert not oe & out and cs, 'I2C segment attached to a push-pull bus'
            pad = [out >> k & 1 if oe >> k & 1 else int(not (closed and k == 0 and low)) for k in (0, 1)]
            dut.uio_in.value = int(dut.uio_in.value) & 0x3f | pad[1] << 7 | pad[0] << 6

            sck = pad[1]                            # SPI mode 0
            if not cs:
                if cs_q:
                    bits = []
                elif sck and not sck_q:
                    bits.append(pad[0])
                if (cs_q or (sck_q and not sck)) and len(bits) < 64:
                    self.bus.set(6, REPLY[len(bits) // 8] >> (7 - len(bits) % 8) & 1)
            elif not cs_q:
                assert len(bits) == 64
                self.spi.append(int(''.join(map(str, bits)), 2).to_bytes(8, 'big'))
            cs_q, sck_q = cs, sck

            scl = int(not (closed and oe & 2))
            sda = int(not (low or closed and oe & 1))
            old_scl, old_sda = seg_q
            if scl and old_scl and sda != old_sda:
                self.i2c.append('STOP' if sda else 'START')
                run, first, read, bit, byte = not sda, True, False, 0, 0
            elif run and scl and not old_scl:
                if bit < 8:
                    byte = byte << 1 & 255 | sda
                    if bit == 7:
                        self.i2c.append(byte)
                else:
                    self.i2c.append('N' if sda else 'A')
                    run = not sda
                bit += 1
            elif not scl and old_scl:
                if run and bit == 8:
                    if first:
                        read = bool(byte & 1)
                        low = byte >> 1 == 0x4b and not self.nack
                    elif not read:
                        ptr, low = byte, True
                    else:
                        low = False
                else:
                    if bit == 9:
                        ptr += read and not first
                        first, bit, low = False, 0, False
                    if run and read and not first:
                        low = not (0x12, 0x34)[ptr % 2] >> (7 - bit) & 1
            seg_q = scl, sda


@cocotb.test()
async def ethernet_mixed_record(dut):
    bus, host = await peer.init(dut)
    bus.set(0, 0)
    bus.set(1, 0)
    # RMII pair, queue 2 for results on flow 2, output lane 1, idle-high CS0.
    for addr, value in [(0, mac.G1), (7, 0x27), (0x12, 0xc9), (0x19, 4), (0x22, 32),
                        (0x28, 32), (0x16, 0xe0), (0xee, 1)]:
        await host.write(addr, [value])
    job = Transaction(0x9a, bytes((0x70, 25, 8, 0)), JOB, 0xa2, 0, 10)
    # A high idle switch line would reconnect the I2C device at release.
    await host.write(5,[1])
    for addr,data in job.writes():
        await host.write(addr,data)
    assert await host.read(0x30,1)==b'\0' and (await host.read(0x36,1))[0]&0x10
    await host.write(5,[0])
    await peer.arm(host, job)
    await host.write(5,[1])
    assert await host.read(5,1)==b'\0' and (await host.read(0x36,1))[0]&0x10
    await host.write(0x35,[2])
    assert await host.read(0xf4, 1) == b'\xa2'
    frames, stop, board = [], [False], Board(dut, bus)
    watch = cocotb.start_soon(monitor(dut, frames, stop))
    device = cocotb.start_soon(board.run())
    await host.write(0x35, [1])
    assert await host.read(0xef, 1) == b'\x80'

    await request(dut, bus, 0, corrupt=True)
    await Timer(20, 'us')
    assert not board.spi and not frames, 'bad FCS started the job'
    await request(dut, bus, 1)
    await Timer(620, 'us')
    good = ['START', 0x96, 'A', 0, 'A', 'START', 0x97, 'A', 0x12, 'A', 0x34, 'N', 'STOP']
    assert board.spi == [JOB[7:15]] and board.i2c == good, (board.spi, board.i2c)
    assert b''.join(f.payload for f in frames) == RECORD
    assert await host.read(0x36, 2) == bytes((0xa8, 10))

    # Same job, absent I2C device: the SPI bytes must not escape.
    board.nack = True
    await request(dut, bus, 2)
    await Timer(260, 'us')
    assert len(board.spi) == 2 and board.i2c[len(good):] == ['START', 0x96, 'N', 'STOP'], board.i2c
    assert b''.join(f.payload for f in frames) == RECORD, 'partial record published'
    assert await host.read(0x36, 2) == bytes((0xa1, 8))
    assert await host.read(0xef, 1) == b'\0'
    await host.write(0x30, [0])
    stop[0] = board.stop = True
    await device
    await watch
    assert all(f.flow == 2 for f in frames)
    assert [f.seq for f in frames]==list(range(len(frames)))
    assert board.spi==[JOB[7:15]]*2
    assert not int(dut.uo_out.value)&0x20 and int(dut.uo_out.value)&0x40
    assert await host.read(0x52,2)==bytes((2,len(frames)))
    assert await host.read(0x5e,2)==b'\1\0'
    if path:=os.getenv('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(host_div=peer.agg.DIV,spi=[c.hex() for c in board.spi],
            i2c=board.i2c,tx=[[f.start,f.end,f.wire] for f in frames]),sort_keys=True)+'\n')
    dut._log.info('RMII request -> SPI + I2C -> RMII %s; NACK suppressed', RECORD.hex())
