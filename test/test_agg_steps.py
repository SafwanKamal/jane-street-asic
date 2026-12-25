"""agg13: only pin access; even the programs arrive on the real UART."""
import cocotb
from cocotb.triggers import FallingEdge
import test_agg_transaction as peer
from live import steps as s
from live.transactions import spi, i2c


async def launch(host, desc):
    await peer.arm(host, desc)
    await host.write(0x35, [1])


def safe(dut):
    assert not (int(dut.uio_oe.value) & 0xc0)
    assert int(dut.uo_out.value) & 0x40


@cocotb.test()
async def bytecode_spi(dut):
    bus, host = await peer.init(dut)
    trace = []
    for desc, tx, reply in [
        (s.shift_byte(0xa7), [b'\xa7'], b'\x95'),
        (s.program([s.call(4), s.call(6), s.END, 0, 0xb, 2, 5, 6], 4,
                   native=spi(b'\0\0')), [b'\x0b\x02', b'\x05\x06'], b'\x7e\x33'),
    ]:
        await peer.arm(host, desc)
        stop, frames = [False], []
        task = cocotb.start_soon(peer.spi_device(dut, bus, stop, 0, reply, frames))
        await host.write(0x35, [1])
        got = await peer.result(host, desc.result_size)
        stop[0] = True
        await task
        assert frames == tx and got == reply * len(tx), (frames, got)
        safe(dut)
        trace.append(([f.hex() for f in frames], got.hex()))
    peer.record('bytecode_spi', trace=trace)


@cocotb.test()
async def bytecode_i2c(dut):
    _, host = await peer.init(dut)
    # Open-drain mode does not own UO6. Park external /CS high first.
    await host.write(7, [0x27])
    trace = []
    for use_call, nack in [(False, False), (False, True), (True, False), (True, True)]:
        desc = (s.program([s.call(2), s.END, 5], 1, native=i2c(0x48, b'\x05', 1, fast=True))
                if use_call else s.probe_address(0x48))
        await peer.arm(host, desc)
        stop, observed = [False], []
        task = cocotb.start_soon(peer.i2c_sensor(dut, stop, observed, b'\xa6', nack))
        await host.write(0x35, [1])
        error = (1 if use_call else 5) if nack else 0
        got = await peer.result(host, 0 if use_call and nack else 1, error)
        stop[0] = True
        await task
        assert got == ((b'' if nack else b'\xa6') if use_call else b'\x90'), got
        want = ['START', 0x90, 'N' if nack else 'A']
        if use_call and not nack:
            want += [5, 'A', 'START', 0x91, 'A', 0xa6, 'N']
        assert observed == want + ['STOP'], observed
        safe(dut)
        trace.append((observed, got.hex(), error))
    peer.record('bytecode_i2c', trace=trace)


@cocotb.test()
async def pulse_response(dut):
    _, host = await peer.init(dut)
    await host.write(7, [0x27])
    trace = []
    # Same image, two different responses and one corrupt challenge. The peer
    # writes LSB first. Its input driver implements wired AND every cycle.
    await peer.arm(host, s.reply())
    for value in (0x53, 0xc6, 0x52):
        await host.write(0x35, [1])
        bad = value.bit_count() % 2
        pulses, response = [], 0
        for slot in range(16):
            low = 50 if slot >= 8 or value & (1 << slot) else 350
            driven = []
            for t in range(500):
                await FallingEdge(dut.clk)
                oe = int(dut.uio_oe.value) >> 6
                assert oe in (0, 1) and not int(dut.uio_out.value) & 0xc0
                line = int(t >= low and not oe)
                dut.uio_in.value = 0x80 | line << 6
                if oe:
                    driven.append(t)
                if slot >= 8 and t == 100:
                    response |= line << (slot - 8)
            if slot < 8 or bad or not (value & (1 << (slot-8))):
                assert not driven, (slot, driven[:2])
            else:
                assert driven[0] in (3, 4, 5) and driven == list(range(driven[0], driven[0]+353))
                pulses.append((driven[0], len(driven)))
        assert response == (255 if bad else value ^ 255), hex(response)
        got = await peer.result(host, 1, 5 if bad else 0)
        assert got[0] == int(f'{value:08b}'[::-1], 2)
        safe(dut)
        trace.append((value, response, pulses, got.hex()))
    peer.record('pulse_response', trace=trace)


@cocotb.test()
async def script_bounds(dut):
    bus, host = await peer.init(dut)
    bus.set(6, 0)
    trace = []
    for code, size, error in [
        ([s.drive(3), s.wait(s.DI, 1, short=True), s.END], 0, 5),
        ([s.drive(3), s.FAIL], 0, 5),
        ([s.groups(3), s.EMIT, s.loop(1), s.END], 16, 6),
        ([s.groups(1), s.loop(0)], 0, 6),
        ([s.drive(0)] * 14 + [s.when(s.DI, 1), s.END], 0, 6),
        ([s.drive(0)] * 15 + [s.END], 0, 0),
        ([s.drive(0)] * 16, 0, 6),
        ([s.EMIT, 0xff], 1, 6),
    ]:
        await launch(host, s.program(code, size))
        assert await peer.result(host, size, error) == bytes(size)
        safe(dut)
        trace.append((bytes(code).hex(), size, error))
    await launch(host, s.program([s.drive(3), s.wait(s.DI, 1), s.END], 0))
    await host.write(0xf7, [2])
    await host.write(0xf8, [0])
    assert (await host.read(0xf8, 1))[0] == s.drive(3)
    assert (await host.read(0x36, 1))[0] == 0xd0
    assert int(dut.uio_oe.value) & 0xc0 == 0xc0
    await host.write(0x30, [0])
    assert not int(dut.uio_oe.value) & 0xc0
    peer.record('script_bounds', trace=trace)
