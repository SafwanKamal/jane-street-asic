"""End-to-end peers. No hierarchy access; configuration goes over the host UART."""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import FallingEdge
import test_agg as agg
from examples.uart.receiver import receive_stream
from programs import sync_tx
from live.transactions import spi, i2c
from tools.agg_pin_audit import audit_case


def record(name, **values):
    path = Path(os.environ.get('AGG_CAPTURE', name + '.json'))
    path.write_text(json.dumps(dict(host_div=agg.DIV, tier='gate' if agg.GATES else 'rtl', **values)) + '\n')


async def init(dut):
    await agg.start(dut)
    dut.uio_in.value = 0xc0
    bus = agg.PinBus(dut)
    host = agg.Host(agg.SimTransport(dut, bus))
    assert await host.read(0xf0, 4) == b'AGG1'
    return bus, host


async def arm(host, desc):
    for a, data in desc.writes():
        await host.write(a, data)
    assert (await host.read(0x30, 1))[0] == desc.control
    assert (await host.read(0x36, 1))[0] & 0x90 == 0x80


async def result(host, n, error=0):
    for _ in range(50):
        status = (await host.read(0x36, 1))[0]
        if not status & 0x40:
            break
    assert status == 0xa0 | error, hex(status)
    assert (await host.read(0x37, 1))[0] == n
    out = bytearray()
    for off in range(0, n, 8):
        await host.write(0xf7, [off//8])
        out += await host.read(0xf8, min(8,n-off))
    return bytes(out)


async def spi_device(dut, bus, stop, mode, reply, frames, cs=0, lsb=False):
    idle, phase = mode >> 1, mode & 1
    last, prev, bits = idle, 1, []
    while not stop[0]:
        await FallingEdge(dut.clk)
        select = int(dut.uo_out.value) >> (6-cs) & 1
        scl, data = divmod(int(dut.uio_out.value) >> 6, 2)
        if not select:
            assert int(dut.uio_oe.value) & 0xc0 == 0xc0
            if prev:
                bits = []
                assert scl == idle
            if scl != last and (scl != idle) != bool(phase):
                bits.append(data)
            launch = (prev and not phase) or (scl != last and (scl != idle) == bool(phase))
            if launch and len(bits) < 8*len(reply):
                bit = len(bits) % 8
                bus.set(6, reply[len(bits)//8] >> (bit if lsb else 7-bit) & 1)
        elif not prev:
            assert scl == idle and len(bits) == len(reply)*8, (scl,idle,len(bits))
            frames.append(bytes(sum(b << (i if lsb else 7-i) for i,b in enumerate(bits[j:j+8]))
                                for j in range(0,len(bits),8)))
        prev, last = select, scl


@cocotb.test()
async def spi_registers(dut):
    """ADXL362-style read, both selects, two byte orders, all four modes."""
    bus, host = await init(dut)
    trace = []
    for mode in range(4):
        tx = bytes([0x0b,0,0,0,0])
        reply = bytes([0,0,0xad,0x1d,0xf2])
        cs, lsb = mode >> 1, mode & 1
        await arm(host, spi(tx,mode=mode,cs=cs,lsb=lsb,half=8))
        stop, frames = [False], []
        peer = cocotb.start_soon(spi_device(dut,bus,stop,mode,reply,frames,cs,lsb))
        await host.write(0x35, [1])
        got = await result(host,len(tx))
        stop[0] = True
        await peer
        assert frames == [tx] and got == reply, (mode,frames,got)
        trace.append((mode,cs,tx.hex(),got.hex()))
    record('spi_registers',trace=trace)


async def i2c_sensor(dut, stop, observed, reply, nack=False):
    # Wired AND model: no readback of internal controller state. The target
    # samples at SCL rises, drives only at falls and holds one clock low.
    old_scl, old_sda = 1, 1
    low, stretch, reading, started = False, 0, False, False
    bit, byte, index, address = 0, 0, 0, True
    while not stop[0]:
        await FallingEdge(dut.clk)
        oe = int(dut.uio_oe.value) >> 6
        assert int(dut.uio_out.value) & 0xc0 == 0
        if stretch:
            stretch -= 1
        scl = int(not (oe & 2 or stretch))
        sda = int(not (oe & 1 or low))
        if scl and old_scl and sda != old_sda:
            observed.append('STOP' if sda else 'START')
            started, reading, address = not sda, False, True
            bit, byte = 0, 0
        if started and scl and not old_scl:
            if bit < 8:
                byte = (byte << 1) | sda
                if bit == 7:
                    observed.append(byte)
            else:
                observed.append('N' if sda else 'A')
            bit += 1
        if started and not scl and old_scl:
            if bit == 9:
                low = False
                if address:
                    reading = bool(byte & 1) and not nack
                    address = False
                elif reading:
                    index += 1
                bit, byte = 0, 0
            if bit == 8:
                low = not reading and not nack
            elif reading and index < len(reply):
                low = not (reply[index] >> (7-bit) & 1)
            if bit == 4 and len(observed) == 1:
                stretch = 500
        dut.uio_in.value = (scl << 7) | (int(not (oe & 1 or low)) << 6)
        old_scl, old_sda = scl, sda


@cocotb.test()
async def i2c_registers(dut):
    """Repeated START, stretch, final NACK, slave absent, no failed publication."""
    _, host = await init(dut)
    frames = []
    for fast, nack in [(False,False),(True,False),(True,True)]:
        reply = bytes.fromhex('1234a5')
        await arm(host, i2c(0x48, b'\x05', 3, fast=fast))
        stop, observed = [False], []
        peer = cocotb.start_soon(i2c_sensor(dut,stop,observed,reply,nack))
        await host.write(0x35, [1])
        got = await result(host,0 if nack else 3,1 if nack else 0)
        stop[0] = True
        await peer
        want = ['START',0x90,'N','STOP'] if nack else [
            'START',0x90,'A',5,'A','START',0x91,'A',18,'A',52,'A',165,'N','STOP']
        assert observed == want, observed
        assert nack or got == reply, got
        frames.append(observed)
    record('i2c_registers',trace=frames)


async def capture(dut, stop, edges):
    n = last = 0
    while not stop[0]:
        await FallingEdge(dut.clk)
        sck = int(dut.uio_out.value) >> 3 & 1
        if sck and not last:
            edges.append([n, int(dut.uo_out.value) >> 3 & 1])
        last = sck
        n += 1


@cocotb.test()
async def concurrent_bridge(dut):
    """Autonomous SPI register polling + external UART telemetry -> one framed link."""
    bus, host = await init(dut)
    await agg.load(host, 1, receive_stream(5_000_000, qualify=False).image, streaming=True)
    await agg.load(host, 3, sync_tx(2))
    await host.write(0x1b, [3])
    await host.write(0x20, [16,16])
    await host.write(0x2b, [2])
    await host.write(0x13, [0x83])
    await host.write(0x10, [0xc1,0xa5])
    read = bytes.fromhex('0b0e000000000000')
    sample = bytes.fromhex('112233445566')
    await arm(host, spi(read,route=0,skip=2,period=8))
    edges, frames, stop = [], [], [False]
    peer = cocotb.start_soon(spi_device(dut,bus,stop,0,b'\x00\x00'+sample,frames))
    mon = cocotb.start_soon(capture(dut,stop,edges))
    await host.write(0x35, [1])
    data = bytes((i*89+3)&255 for i in range(192))
    for level in agg.uart_levels(data,10):
        bus.set(1,level)
        await FallingEdge(dut.clk)
    await host.write(0x35,[4])
    for _ in range(8000):
        await FallingEdge(dut.clk)
    stop[0] = True
    await peer
    await mon
    assert len(frames) >= 5 and all(f == read for f in frames), frames
    assert (await host.read(0xf6,1))[0] == len(frames)
    assert (await host.read(0x36,1))[0] == 0xa0
    drops = await host.read(0x80,2)
    case = dict(expected={'0':(sample*len(frames)).hex(),'1':data.hex()},
                drops={'0':drops[0],'1':drops[1]},edges={'3':edges},
                metadata=dict(case='concurrent_bridge',overload=False,polls=len(frames)))
    record('concurrent_bridge',**case)
    audit = audit_case(case)
    assert audit.ok, audit.errors
    dut._log.info('%d SPI polls and %d UART bytes, %d verified bytes', len(frames),len(data),audit.total_bytes)


@cocotb.test()
async def switched_sensors(dut):
    """I2C -> SPI -> missing I2C, with one uninterrupted flow and no chip reset."""
    bus, host = await init(dut)
    await agg.load(host, 3, sync_tx(2))
    await host.write(0x1b, [4])
    await host.write(0x22, [16])
    await host.write(0x2b, [2])
    await host.write(0x13, [0x83])
    await host.write(0x12, [0xc9])
    await host.write(7, [0x27])  # CS0 idles high while not assigned to SPI
    edges, stop = [], [False]
    mon = cocotb.start_soon(capture(dut,stop,edges))
    temp = bytes.fromhex('1980')
    for phase in range(3):
        # Model isolated external peers; never actively connect SPI and I2C
        # devices to the same wires. Stop the previous peer before rearming.
        reply, observed, finish = b'\0\0\xad\x1d\xf2', [], [False]
        if phase == 1:
            await arm(host,spi(b'\x0b\0\0\0\0',route=2,skip=2))
            slave = cocotb.start_soon(spi_device(dut,bus,finish,0,reply,observed))
        else:
            dut.uio_in.value = 0xc0
            await arm(host,i2c(0x48,b'\0',2,fast=True,route=2))
            slave = cocotb.start_soon(i2c_sensor(dut,finish,observed,temp,phase==2))
        await host.write(0x35,[1])
        got = await result(host, [2,5,0][phase], int(phase==2))
        assert got == [temp,reply,b''][phase]
        finish[0] = True
        await slave
        await host.write(0x30,[0])
    stop[0] = True
    await mon
    assert await host.read(0x64,2) == b'\x05\0'
    case = dict(expected={'2':(temp+reply[2:]).hex()}, edges={'3':edges},
                drops={'2':(await host.read(0x82,1))[0]},
                metadata=dict(case='switched_sensors',overload=False))
    audit = audit_case(case)
    assert audit.ok, audit.errors
    record('switched_sensors',**case)


@cocotb.test()
async def spi_peripheral(dut):
    """Register-backed target via real chip-select and bidirectional pins."""
    bus, host = await init(dut)
    await arm(host,spi(b'\xa5\x63',target=True))
    dut.uio_in.value = 0
    assert int(dut.uio_oe.value) & 0xc0 == 0
    bus.set(5,0)
    value = 0
    for i in range(16):
        bus.set(6, 0xc813 >> (15-i) & 1)
        for _ in range(12):
            await FallingEdge(dut.clk)
        assert int(dut.uio_oe.value) & 0xc0 == 0x40
        value = (value << 1) | ((int(dut.uio_out.value) >> 6) & 1)
        dut.uio_in.value = 0x80
        for _ in range(12):
            await FallingEdge(dut.clk)
        dut.uio_in.value = 0
    for _ in range(10):
        await FallingEdge(dut.clk)
    bus.set(5,1)
    assert await result(host,2) == b'\xc8\x13'
    assert int(dut.uio_oe.value) & 0xc0 == 0
    assert value == 0xa563
    record('spi_peripheral',response=value)


@cocotb.test()
async def i2c_peripheral(dut):
    """External controller writes two registers across pointer rollover and reads back."""
    _, host = await init(dut)
    await arm(host,i2c(0x52, target=True, fast=True))

    async def hold(scl,sda,cycles):
        for _ in range(cycles):
            oe = int(dut.uio_oe.value) >> 6
            assert not (oe & 2) and int(dut.uio_out.value) & 0xc0 == 0
            line = sda and not (oe & 1)
            dut.uio_in.value = (scl << 7) | (int(line) << 6)
            await FallingEdge(dut.clk)
        return int(line)

    async def start():
        await hold(0,1,75)
        await hold(1,1,55)
        await hold(1,0,55)
        await hold(0,0,15)

    async def bit(value):
        await hold(0,value,60)
        sample = await hold(1,value,55)
        await hold(0,value,15)
        return sample

    async def send(byte):
        for i in reversed(range(8)):
            await bit(byte >> i & 1)
        assert await bit(1) == 0, f'no ACK for {byte:02x}'

    await start()
    for x in [0xa4,15,0x8a,0x39]:
        await send(x)
    await start()
    await send(0xa4)
    await send(15)
    await start()
    await send(0xa5)
    data = []
    for nack in [0,1]:
        value = 0
        for _ in range(8):
            value = value*2 + await bit(1)
        data.append(value)
        await bit(nack)
    await hold(0,0,60)
    await hold(1,0,55)
    await hold(1,1,75)
    assert data == [0x8a,0x39], data
    assert await host.read(0x36,1) == b'\xa0'
    await host.write(0xf7,[2])
    assert await host.read(0xf8,1) == b'\x39'
    await host.write(0xf7,[3])
    assert await host.read(0xff,1) == b'\x8a'
    record('i2c_peripheral',response=data)


@cocotb.test()
async def lease_and_abort(dut):
    _, host = await init(dut)
    await host.write(0x2a, [1])
    await host.write(0x30, [0x80])
    assert await host.read(0x36,1) == b'\x10'
    await host.write(0x2a,[0])
    await host.write(0x30,[0x88])  # no stream route armed
    assert await host.read(0x30,1) == b'\x00'
    await arm(host,i2c(0x44, read=1))
    await host.write(0x08,[0])
    await host.write(0x32,[0x11])
    assert await host.read(8,1) == b'\x07'
    assert await host.read(0x32,1) == b'\x44'
    assert await host.read(0x36,1) == b'\x90'
    dut.uio_in.value = 0x40  # SCL stuck low
    await host.write(0x35,[1])
    assert (await host.read(0x36,1))[0] & 0x40
    await host.write(0x30,[0])
    assert int(dut.uio_oe.value) & 0xc0 == 0
    assert not (await host.read(0x36,1))[0] & 0xc0
    record('lease_and_abort',released=True)
