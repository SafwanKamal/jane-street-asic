"""Drive a real result queue into partial publication, abort and drain at the pads."""
import cocotb
import test_agg as agg
import test_agg_mac as mac
import test_agg_transaction as peer
from live import steps


@cocotb.test()
async def abort_full_queue(dut):
    await agg.start(dut)
    b = mac.Bench(dut)
    h = b.host
    b.bus.set(4, 0)
    for addr, value in [(0, mac.G1), (7, 0x27), (0x12, 0xc9), (0x19, 4),
                        (0x28, 32), (0x22, 0), (0x16, 0xc0)]:
        await h.write(addr, [value])
    b.monitor = True

    async def install(literal):
        await h.write(0xee, [2])
        program = steps.program([steps.load(6), steps.groups(2), steps.EMIT, steps.INVERT,
                                 steps.loop(2), steps.END, literal], 16, skip=1, route=2, period=0)
        await peer.arm(h, program)
        await h.write(0x35, [1])
        assert await b.byte(0xef) == 0x80

    async def edge():
        b.bus.set(4, 1)
        await b.clocks(12)
        b.bus.set(4, 0)
        await b.clocks(120)

    # 375 committed bytes leave space for part, but not all, of result 26.
    # Count actual transmitted bytes, not the approximate FILL register.
    await install(0x35)
    for _ in range(25):
        await edge()
    assert await b.byte(0x36) == 0xa8 and await b.byte(0xf6) == 25
    fill = await b.byte(0x4a)
    assert 186 <= fill <= 187
    for _ in range(3):
        await edge()
    assert await b.byte(0x36) == 0xe8 and await b.byte(0xf6) == 26
    assert await b.byte(0xef) == 0xe0 and not b.tx
    assert await b.byte(0x4a) == fill
    # Neither a descriptor write nor an attempted route takeover may tear the result.
    await h.write(0xf8, [steps.FAIL])
    await h.write(0x12, [0])
    assert await b.byte(0x12) == 0xc9 and await b.byte(0x36) == 0xf8
    await h.write(0x30, [0])
    assert await h.read(0xee, 2) == b'\x00\x20'
    assert await b.byte(0x4a) == fill and not b.tx
    await h.write(0x22, [32])
    await b.clocks(12000)
    committed = (b'\xca\x35' * 8)[0:15] * 25
    assert b.sent(2) == committed
    assert await b.byte(0x4a) == 0 and await b.byte(0xf6) == 26
    # A distinct marker must cross the wrapped SRAM tail without stale bytes.
    await install(0x7b)
    await edge()
    await b.clocks(3000)
    assert b.sent(2) == committed + (b'\x84\x7b' * 8)[0:15]
    assert await b.byte(0x36) == 0xa8 and await b.byte(0xf6) == 27
    assert await b.byte(0xef) == 0x80 and await b.byte(0x17) == mac.S_EN
    assert await h.read(0x80, 6) == bytes(6)
    b.save()
    dut._log.info('Aborted partial result 26; 375 committed bytes and 15 recovery bytes verified')
