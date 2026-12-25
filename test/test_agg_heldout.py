"""Post-freeze programs loaded over the two UART pins. No internal DUT reads."""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import FallingEdge

import test_agg as agg
from examples.uart.receiver import receive_stream
from programs import assemble, drive, loop, sense, sync_tx
from agg_observed import decode


def save(index, payload, image, samples, decoded, *, clock_image=None):
    draw = json.loads(Path(__file__).with_name('agg_draw_result.json').read_text())
    profile = draw['selected'][index]
    assert 0 < len(image) <= 64 and len(image) % 2 == 0
    assert decoded == payload, (profile, decoded.hex(), payload.hex())
    transitions = [[t, v] for t, v in enumerate(samples) if t == 0 or samples[t-1] != v]
    capture = dict(profile=profile, index=index, tier='gate' if agg.GATES else 'rtl',
                   host_div=agg.DIV, image_hex=image.hex(), words=len(image)//2,
                   expected_hex=payload.hex(), decoded_hex=decoded.hex(), cycles=len(samples),
                   transitions=transitions)
    if clock_image:
        capture['clock_image_hex'] = clock_image.hex()
    dest = Path(os.environ.get('AGG_CAPTURE', f'profile-{index}.json'))
    dest.write_text(json.dumps(capture, indent=2) + '\n')
    print(f'{profile}: {len(image)//2} words, {len(transitions)} pin changes, {len(payload)} bytes exact')


async def transmit(dut, image, payload, cycles, *, idle_data=0, idle_side=0, idle_ext=0):
    """Port 0 receives UART payload; port 1 runs a raw protocol program per byte.

    Sample the registered outputs each falling edge: [2:0] = UO6, UIO1, UO1.
    UO6 maps to the second side-set bit. UIO1 stays enabled between bytes.
    """
    await agg.start(dut)
    bus = agg.PinBus(dut)
    host = agg.Host(agg.SimTransport(dut, bus))
    assert await host.read(0xf0, 4) == b'AGG1'
    await agg.load(host, 0, receive_stream(5_000_000, qualify=False).image, streaming=True)
    await agg.load(host, 1, image)
    await host.write(0x01, [8 | idle_data | (idle_side << 4)])
    await host.write(0x07, [1 | (idle_ext << 5)])
    await host.write(0x19, [1])
    await host.write(0x20, [16])
    await host.write(0x28, [16])
    await host.write(0x11, [0x82])
    await host.write(0x10, [0xa1])
    samples = []
    line = iter([1]*40 + list(agg.uart_levels(payload, 10)))
    for _ in range(cycles):
        bus.set(0, next(line, 1))
        await FallingEdge(dut.clk)
        out = int(dut.uo_out.value)
        assert int(dut.uio_oe.value) & 2
        samples.append(((out >> 4) & 4) | (int(dut.uio_out.value) & 2) | ((out >> 1) & 1))
    assert await host.read(0x80, 1) == b'\0'
    assert int.from_bytes(await host.read(0x60, 2), 'little') == len(payload)
    return samples


@cocotb.test()
async def dshot150(dut):
    """One digital throttle frame. The source, not the chip, builds the check nibble."""
    command = (723 << 1) | 0
    crc = (command ^ (command >> 4) ^ (command >> 8)) & 15
    payload = ((command << 4) | crc).to_bytes(2, 'big')
    # 333 ticks/bit, high for 125 or 250. Allow the inter-byte rearm in the low phase.
    image = assemble([drive('1', 125), drive('msb', 125, shift=True), drive('0', 83)] * 8)
    samples = await transmit(dut, image, payload, 7500)
    save(0, payload, image, samples, decode(0, samples))


@cocotb.test()
async def shift_and_latch(dut):
    """Separate shift and storage-register clocks; no pin changes from the host."""
    payload = bytes.fromhex('81 2d 00 a7 ff 40')
    image = assemble([drive('msb', 5, aux=0), drive('msb', 5, aux=1, shift=True)] * 8 +
                     [drive('0', 5, aux=0), drive('0', 5, aux=2), drive('0', 5, aux=0)])
    samples = await transmit(dut, image, payload, 1600)
    save(1, payload, image, samples, decode(1, samples))


@cocotb.test()
async def midi_messages(dut):
    """31,250 bit/s DIN logic: Note On and explicit Note Off, channel 3."""
    payload = bytes.fromhex('92 3d 65 82 3d 40')
    # 1600 clocks exceeds a single instruction's duration. Shift only at the end.
    image = assemble([drive('0', 800)] * 2 +
                     [drive('lsb', 800), drive('lsb', 800, shift=True)] * 8 +
                     [drive('1', 800)] * 2)
    samples = await transmit(dut, image, payload, 100000, idle_data=1)
    save(2, payload, image, samples, decode(2, samples))


@cocotb.test()
async def keyscan_response(dut):
    """TM1638 read phase only. External peer owns DIO; no command or bus turnaround."""
    payload = bytes.fromhex('12 04 21 10')
    # Input ports require a pure receive image. Drive CLK on output 2 and
    # loop its external pin to UIO0. Input 3 provides a token per clock burst.
    image = assemble([sense('wait', 1024, pin=1), sense('wait', 1024, pin=1, bit=1),
                      sense('sample', 1)] * 8 + [loop(0)])
    clk_image = assemble([drive('0', 40), drive('1', 40)] * 8)
    await agg.start(dut)
    bus = agg.PinBus(dut)
    host = agg.Host(agg.SimTransport(dut, bus))
    assert await host.read(0xf0, 4) == b'AGG1'
    await agg.load(host, 0, image, streaming=True)
    await agg.load(host, 1, sync_tx(2))
    await agg.load(host, 2, clk_image)
    await agg.load(host, 3, receive_stream(5_000_000, qualify=False).image, streaming=True)
    await host.write(1, [8, 1])  # UIO1 held enabled, UO2 idle high
    await host.write(0x19, [1, 8])  # flow 0 -> port 1, flow 3 -> port 2
    await host.write(0x20, [16, 0, 0, 16])
    await host.write(0x28, [8])
    dut.uio_in.value = 1
    await host.write(0x11, [0x82, 0x82, 0xad])
    await host.write(0x10, [0xa1])
    samples, rx = [], agg.SyncDecoder()
    previous, falls, data = 1, 0, 1
    line = iter([1]*48 + list(agg.uart_levels(bytes(4), 10)))
    for _ in range(4100):
        bus.set(3, next(line, 1))
        await FallingEdge(dut.clk)
        uo = int(dut.uo_out.value)
        assert int(dut.uio_oe.value) & 3 == 2
        rx.step_clock(int(dut.uio_out.value) >> 1 & 1, uo >> 1 & 1)
        clk = uo >> 2 & 1
        dut.uio_in.value = clk
        if previous and not clk:
            assert falls < 32, 'extra clock'
            data = payload[falls // 8] >> (falls % 8) & 1
            bus.set(0, data)
            falls += 1
        samples.append(clk | (data << 1))
        previous = clk
    assert falls == 32 and not rx.bits and bytes(rx.bytes) == payload, (falls, rx.bytes)
    assert await host.read(0x80, 4) == bytes(4)
    assert int.from_bytes(await host.read(0x60, 2), 'little') == 4
    assert int.from_bytes(await host.read(0x66, 2), 'little') == 4
    save(3, payload, image, samples, decode(3, samples), clock_image=clk_image)
