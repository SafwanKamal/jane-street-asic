"""Digital peer for a DHT22-style one-shot humidity and temperature read."""
import cocotb
from cocotb.triggers import FallingEdge, Timer
from cocotb.utils import get_sim_time
import test_agg_transaction as peer
from live.steps import dht22, decode_dht22


async def sensor(dut, raw, phase):
    # Resolve the controller start pulse. No internal signals or program state.
    start = None
    for _ in range(100000):
        await FallingEdge(dut.clk)
        oe = int(dut.uio_oe.value) >> 6
        assert oe in (0, 1) and not int(dut.uio_out.value) & 0xc0
        if oe:
            if start is None:
                start = int(get_sim_time(unit='ns'))
                dut.uio_in.value = 0x80
        elif start is not None:
            break
    else:
        raise AssertionError('no complete request pulse')
    width = int(get_sim_time(unit='ns')) - start
    assert 1_000_000 <= width <= 10_000_000, width

    async def level(high, ns):
        # After release the peer owns the line. Skew edge times off the chip clock.
        assert not int(dut.uio_oe.value) & 0xc0
        dut.uio_in.value = 0xc0 if high else 0x80
        await Timer(ns, unit='ns')

    await level(1, 30000 + phase)
    await level(0, 80000)
    await level(1, 80000)
    for i in range(40):
        bit = (raw[i//8] >> (7-i%8)) & 1
        await level(0, 50000 + (i*719 % 1501) - 750)
        await level(1, (70000 if bit else 27000) + (i*347 % 1901) - 950)
    await level(0, 50000)
    await level(1, 1000)
    return width


@cocotb.test()
async def humidity(dut):
    _, host = await peer.init(dut)
    await host.write(7, [0x27])
    await peer.arm(host, dht22())
    observations = []
    # Independent peer fixtures. No real device or two-second recovery model.
    for phase, frame, expected in [(1,'022b00f320',(55.5,24.3)),
                                    (9,'02a680365e',(67.8,-5.4)),
                                    (17,'022b00f321',None)]:
        reply = bytes.fromhex(frame)
        task = cocotb.start_soon(sensor(dut, reply, phase))
        await host.write(0x35, [1])
        width = await task
        got = await peer.result(host, 5)
        assert got == reply, (got, reply)
        try:
            reading = decode_dht22(got)
        except ValueError as error:
            assert 'checksum' in str(error)
            reading = None
        assert reading == expected, (reading,expected)
        assert not int(dut.uio_oe.value) & 0xc0
        observations.append((width, got.hex(), reading))
    peer.record('humidity', trace=observations)
