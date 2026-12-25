"""Independent external pad peer. No hierarchy access, no knowledge of TX layout."""
from dataclasses import replace

import cocotb
from cocotb.triggers import FallingEdge
import test_agg_transaction as peer
from live.phases import Phase, transfer
from programs import sync_tx
from tools.agg_pin_audit import audit_case


def bits(value, n, lsb):
    return [(value >> (j if lsb else n-1-j)) & 1 for j in range(n)]


async def device(dut, bus, stop, captures, segments, mode=0, lsb=False, half=5, cs=0):
    """Segments are (width, expected TX or None, peer value, shared). Launch
    on the complementary edge, never on a sample edge. A shared-line peer
    doesn't turn on until OE has dropped, and never drives across a TX bit.
    """
    tx, rx, shared, boundaries = [], [], [], set()
    for n, send, response, on_d0 in segments:
        boundaries.add(len(tx))
        tx += [None]*n if send is None else bits(send, n, lsb)
        rx += bits(response, n, lsb)
        shared += [on_d0]*n
    idle, phase = mode >> 1, mode & 1
    selected = False
    t = idx = edges = 0
    prev = idle
    gap = []
    external = False
    while not stop[0]:
        await FallingEdge(dut.clk)
        t += 1
        active = not (int(dut.uo_out.value) >> (6-cs) & 1)
        clk, data = divmod(int(dut.uio_out.value) >> 6, 2)
        clk_oe, oe = divmod(int(dut.uio_oe.value) >> 6, 2)
        if not active:
            if selected:
                assert idx == len(tx) and edges == 2*len(tx), (idx,len(tx),edges)
                assert clk == idle
                captures.append((idx, gap))
            selected = external = False
            dut.uio_in.value = 0xc0
            prev = idle
            continue
        assert clk_oe
        if not selected:
            assert clk == idle
            idx = edges = 0
            gap = []
            last_edge = t
            selected = True
        sample = clk != prev and ((clk != idle) != bool(phase))
        if clk != prev:
            delta = t-last_edge
            if edges % 2 == 0 and edges//2 in boundaries:
                assert half <= delta <= half+32, (idx,delta)
                gap.append(delta-half)
            else:
                assert delta == half, (idx,delta,edges)
            last_edge = t
            edges += 1
        if sample:
            assert idx < len(tx), 'extra sample'
            assert oe == (tx[idx] is not None), ('ownership', idx, oe)
            if oe:
                assert data == tx[idx], ('TX bit', idx, data, tx[idx])
            if shared[idx]:
                assert external and not oe, ('late turnaround', idx)
            idx += 1
            external = False
        # The next bit is supplied only during the launch half cycle. In
        # particular CPHA=0 must hold the old bit through the rising edge.
        if idx < len(rx) and ((clk != idle) == bool(phase)):
            if not shared[idx] or not oe:
                external = shared[idx]
                bus.set(6, rx[idx] ^ int(shared[idx]))
                dut.uio_in.value = 0x80 | ((rx[idx] if shared[idx] else 1-rx[idx]) << 6)
        if external:
            assert not oe, 'two drivers on D0'
        prev = clk


@cocotb.test()
async def mixed_width_turnaround(dut):
    """A 9-bit command, one dummy clock, two 12-bit samples and a 3-bit tag.
    D0 is the only response wire for the samples; DI carries their inverse.
    """
    bus, host = await peer.init(dut)
    trace = []
    for mode in range(4):
        lsb, cs = bool(mode & 1), mode >> 1
        if cs:
            await host.write(0x30, [0])
            await host.write(5, [1])
        desc = transfer([Phase('tx',9), Phase('tx',1), Phase('shared',12,True), Phase('rx',3)],
                        [0x136,1], mode=mode, lsb=lsb, cs=cs, count=2)
        segments = [(9,0x136,0,False), (1,1,0,False), (12,None,0xb31,True),
                    (12,None,0x47a,True), (3,None,5,False)]
        await peer.arm(host, desc)
        stop, captures = [False], []
        slave = cocotb.start_soon(device(dut,bus,stop,captures,segments,mode,lsb,cs=cs))
        await host.write(0x35,[1])
        got = await peer.result(host,5)
        stop[0] = True
        await slave
        assert len(captures) == 1 and got.hex() == '310b7a0405', (captures,got.hex())
        # Repeated 12-bit samples must not have a bubble even across a word boundary.
        assert captures[0][1][3] == 0
        trace.append((mode,cs,captures,got.hex()))
    peer.record('mixed_width_turnaround',trace=trace)


@cocotb.test()
async def reselect(dut):
    """Two very different profiles on the same pads, including RX→TX."""
    bus, host = await peer.init(dut)
    trace = []
    for shape, values, segments, expected in [
        ([Phase('duplex',16,True)], [0x80f3,0x1f6a,0xabcd],
         [(16,0x80f3,0x541a,False),(16,0x1f6a,0x53fe,False),(16,0xabcd,0x9001,False)], '1a54fe530190'),
        ([Phase('shared',5),Phase('duplex',7),Phase('tx',15),Phase('rx',1)], [0x52,0x6f3b],
         [(5,None,0x17,True),(7,0x52,0x24,False),(15,0x6f3b,0,False),(1,None,1,False)], '172401')]:
        await peer.arm(host,transfer(shape,values,count=3,half=8))
        stop, captures = [False], []
        slave = cocotb.start_soon(device(dut,bus,stop,captures,segments,half=8))
        await host.write(0x35,[1])
        got = await peer.result(host,len(expected)//2)
        stop[0] = True
        await slave
        assert len(captures) == 1 and got.hex() == expected, (captures,got.hex())
        trace.append((captures,got.hex()))
    peer.record('reselect',trace=trace)


@cocotb.test()
async def phase_poll(dut):
    bus, host = await peer.init(dut)
    await peer.agg.load(host, 3, sync_tx(2))
    await host.write(0x1b,[4])
    await host.write(0x22,[16])
    await host.write(0x2b,[2])
    await host.write(0x13,[0x83])
    await host.write(0x12,[0xc9])
    await peer.arm(host, transfer([Phase('tx',6),Phase('shared',10)], [0x35], route=2, period=12))
    stop, captures, edges = [False], [], []
    slave = cocotb.start_soon(device(dut,bus,stop,captures,[(6,0x35,0,False),(10,None,0x2c7,True)]))
    mon = cocotb.start_soon(peer.capture(dut,stop,edges))
    await host.write(0x35,[1])
    for _ in range(12000):
        await FallingEdge(dut.clk)
    await host.write(0x35,[4])
    for _ in range(4000):
        await FallingEdge(dut.clk)
    stop[0] = True
    await slave
    await mon
    count = len(captures)
    assert count >= 4 and (await host.read(0xf6,1))[0] == count
    assert (await host.read(0x36,1))[0] == 0xa0
    case = dict(expected={'2':'c702'*count}, edges={'3':edges},
                drops={'2':(await host.read(0x82,1))[0]},
                metadata=dict(case='phase_poll',overload=False,polls=count))
    decoded = audit_case(case)
    assert decoded.ok and decoded.total_drops == 0, decoded.errors
    peer.record('phase_poll',**case)


@cocotb.test()
async def phase_rejection(dut):
    _, host = await peer.init(dut)
    base = transfer([Phase('rx',8)],count=1)
    for invalid in [replace(base,control=0xc0),replace(base,skip=0xc0),
                    replace(base,descriptor=b'\0\x05\0\0'),replace(base,descriptor=b'\0\x05\x0d\0')]:
        for addr, data in invalid.writes():
            await host.write(addr,data)
        assert (await host.read(0x36,1))[0] & 0x90 == 0x10
        assert not int(dut.uio_oe.value) & 0xc0
    await peer.arm(host,base)
    await host.write(0xf7,[1])
    await host.write(0xfc,[0])
    await host.write(0xf7,[3])
    assert (await host.read(0xfc,1))[0] == 0xb7
    assert (await host.read(0x36,1))[0] & 0x90 == 0x90
    peer.record('phase_rejection',refused=4,locked=True)
