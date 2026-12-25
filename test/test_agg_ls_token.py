"""Offline low-speed IN-token playback on an ordinary engine, not a USB host.

The compiler precomputes the entire fixed token and run-length encodes both
lines. No transmitted payload byte is consumed for anything but the trigger.
"""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import FallingEdge
import test_agg as agg
from programs import assemble, drive
from examples.uart.receiver import receive_stream

J, K, SE0 = 1, 2, 0  # (D+ << 1) | D-


def token(address, endpoint):
    info = address | endpoint << 7
    crc = 31
    for i in range(11):
        crc = (crc >> 1) ^ (0x14 if (crc ^ (info >> i)) & 1 else 0)
    bits = 0x6980 | (info << 16) | ((crc ^ 31) << 27)
    states, state, ones = [], J, 0
    for i in range(32):
        if bits >> i & 1:
            ones += 1
        else:
            ones = 0
            state ^= 3
        states.append(state)
        if ones == 6:
            ones = 0
            state ^= 3
            states.append(state)
    count = len(states)
    states += [SE0, SE0, J]
    # Round absolute boundaries, not individual periods. Coalesce identical
    # consecutive states so that the fixed packet fits the 32 word store.
    words, begin = [], 0
    for i, state in enumerate(states, 1):
        if i < len(states) and state == states[i]:
            continue
        end = (100*i+1)//3
        words.append(drive(str(state >> 1),end-begin,aux=state & 1))
        begin = end
    return assemble(words), count


def decode(trace):
    start = trace.index(K)
    assert start > 0 and all(x == J for x in trace[:start])
    end = trace.index(SE0, start)
    n = round((end-start)*0.03)
    assert n in range(32,39)
    line, bits, run = J, [], 0
    for i in range(n):
        sample = trace[start + round((i + .5)*100/3)]
        assert sample in (J,K)
        bit = int(sample == line)
        line = sample
        if run == 6:
            assert not bit
            run = 0
        else:
            bits.append(bit)
            run = run+1 if bit else 0
    assert run < 6 and len(bits) == 32
    value = sum(v << j for j,v in enumerate(bits))
    assert value & 0xffff == 0x6980
    # Independent residue check over address, endpoint AND transmitted CRC.
    residue = 31
    for bit in bits[16:]:
        mix = (residue & 1) ^ bit
        residue = (residue >> 1) ^ (mix*20)
    assert residue == 0x06, residue  # reflected register; 0x0c in MSB-first notation
    if value >> 16 & 0x7ff == 0:
        assert value == 0x10006980  # published field order: 80 69 00 10
    release = trace.index(J, end)
    assert release - end in (66,67) and all(v == SE0 for v in trace[end:release])
    assert len(trace) - release >= 33 and all(v == J for v in trace[release:])
    for t, v in enumerate(trace[start:release],start):
        assert v != 3
        if trace[t-1] != v:
            pos = (t-start)*3
            assert abs(pos-100*round(pos/100)) <= 1
    return (value >> 16) & 127, (value >> 23) & 15, n


@cocotb.test()
async def play_token(dut):
    await agg.start(dut)
    bus = agg.PinBus(dut)
    host = agg.Host(agg.SimTransport(dut,bus))
    await agg.load(host,0,receive_stream(5_000_000,qualify=False).image,streaming=True)
    await host.write(1,[0x18])
    await host.write(0x19,[1])
    await host.write(0x20,[16])
    await host.write(0x10,[0xa1])
    tests = []
    for address, endpoint in [(0,0),(127,0),(63,15)]:
        image,n = token(address,endpoint)
        await host.write(0x11,[0])
        await agg.load(host,1,image)
        await host.write(0x11,[0x82])
        trace = []
        for level in list(agg.uart_levels([0],10)) + [1]*1500:
            bus.set(0,level)
            await FallingEdge(dut.clk)
            assert int(dut.uio_oe.value)&2
            trace.append((int(dut.uo_out.value)&2) | ((int(dut.uio_out.value)>>1)&1))
        assert decode(trace) == (address,endpoint,n)
        bad = trace[:]
        bad[bad.index(K)+10] = 3
        try:
            decode(bad)
        except AssertionError:
            pass
        else:
            raise AssertionError('accepted illegal SE1')
        tests.append(dict(address=address,endpoint=endpoint,words=len(image)//2,bits=n,
                          transitions=[[i,x] for i,x in enumerate(trace) if i==0 or trace[i-1]!=x]))
        dut._log.info('LS IN(%d,%d) %d line bits, %d instructions',address,endpoint,n,len(image)//2)
    Path(os.environ.get('AGG_CAPTURE','ls.json')).write_text(json.dumps(tests)+'\n')
