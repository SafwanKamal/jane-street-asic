"""Cross-protocol live bank swap on the aggregator, pins only.

Run `python test/run.py agg_change`, with AGG_HOST_DIV=50 for the silicon
host baud. Port 0 streams 5 MBd 8N1 UART (flow 0) while the host stages an
externally clocked receiver in its inactive bank: MSB-first data on ui[0],
peer clock on uio[0], no start or stop bits, 80 clocks per byte. The swap
request lands mid-byte, the byte in flight finishes as UART and the peer
clocks the next byte on the same pins. A second mid-byte request rolls back
to UART without restaging. Port 1 streams independent UART (flow 1) the
whole time and framed sync TX outputs 3 and 4 carry flows 0 and 1.

Set AGG_CAPTURE to a file name to export the pin observations as JSON.
"""
import json
import os
from pathlib import Path
from random import Random

import cocotb
from cocotb.triggers import FallingEdge
from cocotb.utils import get_sim_time

from examples.uart.receiver import receive_stream
from live.protocol import packet
from programs import assemble, loop, sense, sync_tx
import test_agg as agg

UART = 10                # clocks per UART bit, 5 MBd at 50 MHz
HALF = 5                 # clocks per peer clock phase, 5 MHz
TO_UART_GAP = UART       # one mark bit between the last clocked byte and the next start
OUTPUTS = {3: 0, 4: 1}   # output port -> flow
CHUNK_MAX = 16
WEIGHT = 16
LATENCY_MAX = 4000       # clocks from the end of an input byte to its last output edge
MIN_BYTES = 24           # bytes in a segment before its swap request
OUT_BIT = 4              # sync_tx(2) clocks per output bit
# A PROG_CTL write request on ui[7]: start of first bit to end of last stop bit.
SWAP_REQUEST = len(packet(0, 1, bytes([0x38, 0x04]))) * 10 * agg.DIV
BYTE = {"uart": 10 * UART, "clocked": 16 * HALF}


def now():
    """Clock falling edges since time zero."""
    return int(get_sim_time("ns")) // 20


def clocked_rx():
    """Streaming receiver for an external clock on pin 1 (uio[k]).

    Sample pin 0 (ui[k]) one clock after each rising edge, MSB first. LOOP
    publishes the byte after the eighth falling edge.
    """
    bit = [sense("wait", 1024, pin=1, bit=1), sense("sample", 1, bit=1),
           sense("wait", 1024, pin=1)]
    return assemble([sense("wait", 1024, pin=1), *bit * 8, loop(0)])


class Segment:
    """Back-to-back bytes in one protocol on port 0."""
    def __init__(self, protocol, last=False):
        self.protocol, self.last = protocol, last
        self.length = BYTE[protocol]
        self.bytes, self.starts = [], []
        self.start = self.end = self.cut = None

    def data_end(self, i):
        """Cycle after which the receiver has seen every data bit of byte i."""
        if self.protocol == "uart":
            return self.starts[i] + 9 * UART
        return self.starts[i] + self.length - HALF

    def meta(self):
        return dict(protocol=self.protocol, start_cycle=self.start, end_cycle=self.end,
                    byte_cycles=self.length, bytes=len(self.bytes), cut_index=self.cut,
                    data=bytes(self.bytes).hex())


async def wait_for(dut, cond, limit, what):
    for _ in range(limit):
        if cond():
            return
        await FallingEdge(dut.clk)
    raise AssertionError(f"timed out waiting for {what}")


async def uart_byte(dut, bus, pin, byte):
    for bit in (0, *(byte >> i & 1 for i in range(8)), 1):
        bus.set(pin, bit)
        for _ in range(UART):
            await FallingEdge(dut.clk)


async def peer0(dut, bus, segments, rng, stop):
    """Port 0 peer. Switch protocol after the byte each swap request lands in."""
    await FallingEdge(dut.clk)
    for k, seg in enumerate(segments):
        if k and seg.protocol == "uart":
            bus.set(0, 1)
            dut.uio_in.value = 0
            for _ in range(TO_UART_GAP):
                await FallingEdge(dut.clk)
        seg.start = now()
        while not (seg.cut is not None and len(seg.bytes) > seg.cut or seg.last and stop[0]):
            byte = rng.randrange(256)
            seg.bytes.append(byte)
            seg.starts.append(now())
            if seg.protocol == "uart":
                await uart_byte(dut, bus, 0, byte)
                continue
            for i in range(7, -1, -1):
                bus.set(0, byte >> i & 1)
                dut.uio_in.value = 0
                for _ in range(HALF):
                    await FallingEdge(dut.clk)
                dut.uio_in.value = 1
                for _ in range(HALF):
                    await FallingEdge(dut.clk)
        seg.end = now()
    bus.set(0, 1)
    dut.uio_in.value = 0


async def peer1(dut, bus, rng, log, stop):
    """Port 1 peer: independent back-to-back UART until stopped."""
    await FallingEdge(dut.clk)
    while not stop[1]:
        byte = rng.randrange(256)
        log.append((now(), byte))
        await uart_byte(dut, bus, 1, byte)
    bus.set(1, 1)


async def monitor(dut, edges, stop):
    """Record [cycle, MOSI] at each rising SCK seen on a falling clock edge."""
    last = dict.fromkeys(edges, 0)
    while not stop[0]:
        await FallingEdge(dut.clk)
        cycle, uo, uio = now(), int(dut.uo_out.value), int(dut.uio_out.value)
        for p in edges:
            sck = uio >> p & 1
            if sck and not last[p]:
                edges[p].append([cycle, uo >> p & 1])
            last[p] = sck


async def request_swap(dut, host, transport, seg):
    """Send PROG_CTL[0] = SWAP so its last stop bit ends half a peer byte in."""
    await FallingEdge(dut.clk)
    t = now()
    t += (seg.length // 2 - (t + SWAP_REQUEST - seg.start)) % seg.length
    await wait_for(dut, lambda: now() >= t, seg.length + 1, "request slot")
    assert now() == t
    cut = (t + SWAP_REQUEST - seg.start) // seg.length
    assert cut >= len(seg.bytes), "request slot after the cut byte started"
    seg.cut = cut
    done = []
    transport.on_tx_done = lambda: done.append(now())
    await host.write(0x38, [0x04])
    transport.on_tx_done = None
    landed = done[0] - (seg.start + cut * seg.length)
    assert done[0] == t + SWAP_REQUEST and 0 < landed < seg.length, (t, done, landed)
    return dict(protocol_from=seg.protocol, request_start_cycle=t, request_end_cycle=done[0],
                cut_index=cut, cut_byte_start_cycle=seg.start + cut * seg.length,
                request_end_into_byte=landed)


def decode(edges):
    """Group rising edges in eights, MSB first, checking the sync_tx bit pitch."""
    assert len(edges) % 8 == 0, f"{len(edges) % 8} trailing bits"
    data, ends = [], []
    for i in range(0, len(edges), 8):
        group = edges[i:i + 8]
        pitch = {b[0] - a[0] for a, b in zip(group, group[1:])}
        assert pitch == {OUT_BIT}, (i // 8, pitch)
        if i:
            assert group[0][0] - edges[i - 1][0] > OUT_BIT, f"no byte gap before byte {i // 8}"
        data.append(int("".join(str(m) for _, m in group), 2))
        ends.append(group[-1][0])
    return bytes(data), ends


@cocotb.test()
async def uart_to_clocked_and_back(dut):
    """5 MBd UART -> externally clocked MSB-first -> UART on port 0 under live traffic."""
    await agg.start(dut)
    bus = agg.PinBus(dut)
    transport = agg.SimTransport(dut, bus=bus)
    host = agg.Host(transport)
    assert await host.read(0xF0, 4) == b"AGG1"

    uart_rx = receive_stream(agg.HZ // UART, qualify=False).image
    for port in (0, 1):
        await agg.load(host, port, uart_rx, streaming=True)
        await host.write(0x10 + port, [0x80 | 0x20 | port << 2 | 1])
    for port, flow in OUTPUTS.items():
        await agg.load(host, port, sync_tx(2))
        await host.write(0x00 + port, [0x08])
        await host.write(0x18 + port, [1 << flow])
    await host.write(0x28, [CHUNK_MAX])
    await host.write(0x20, [WEIGHT, WEIGHT])
    for port in OUTPUTS:
        await host.write(0x10 + port, [0x80 | 3])

    segments = [Segment("uart"), Segment("clocked"), Segment("uart", last=True)]
    port1, stop, mon_stop = [], [False, False], [False]
    edges = {p: [] for p in OUTPUTS}
    mon = cocotb.start_soon(monitor(dut, edges, mon_stop))
    p0 = cocotb.start_soon(peer0(dut, bus, segments, Random(23), stop))
    p1 = cocotb.start_soon(peer1(dut, bus, Random(29), port1, stop))
    await wait_for(dut, lambda: len(segments[0].bytes) >= 4, 1000, "traffic")

    # Idle-line timeouts before traffic may have latched; start clean.
    await host.write(0xE8, [0, 0])
    assert await host.read(0xE8, 2) == bytes(2)

    # Stage the clocked receiver behind the live UART receiver.
    await agg.load(host, 0, clocked_rx(), streaming=True, inactive=True)
    status = {"staged": (await host.read(0x38, 1))[0]}
    assert status["staged"] == 0x18, f"staged {status['staged']:#x}"

    swaps = []
    for k, expect in ((0, 0x1D), (1, 0x1C)):
        seg = segments[k]
        await wait_for(dut, lambda: len(seg.bytes) >= MIN_BYTES, MIN_BYTES * seg.length + 10,
                       f"segment {k}")
        swaps.append(await request_swap(dut, host, transport, seg))
        await wait_for(dut, lambda: seg.end is not None, 2 * seg.length, f"cut {k}")
        name = ("after_swap", "after_rollback")[k]
        status[name] = (await host.read(0x38, 1))[0]
        swaps[-1].update(status=status[name], next_start_cycle=segments[k + 1].start)
        # Active bank, no pending swap, swap done, old bank kept, nothing rejected.
        assert status[name] == expect, f"{name} {status[name]:#x}"
        dut._log.info("%s -> %s after %d bytes, request ended %d clocks into the byte, status %#x",
                      seg.protocol, segments[k + 1].protocol, len(seg.bytes),
                      swaps[-1]["request_end_into_byte"], status[name])

    # Both cutovers and the independent port must not have latched a failure.
    await wait_for(dut, lambda: len(segments[2].bytes) >= 4, 1000, "rollback traffic")
    fail_info = list(await host.read(0xE8, 2))
    assert segments[2].end is None and not stop[1], "traffic ended before FAIL_INFO read"
    assert fail_info == [0, 0], fail_info

    await wait_for(dut, lambda: len(segments[2].bytes) >= MIN_BYTES, MIN_BYTES * 100 + 10,
                   "rollback segment")
    stop[0] = stop[1] = True
    await p0
    await p1
    quiet = {"since": now(), "count": -1}

    def drained():
        count = sum(map(len, edges.values()))
        if count != quiet["count"]:
            quiet.update(since=now(), count=count)
        return now() - quiet["since"] > 4000

    await wait_for(dut, drained, 100_000, "output drain")
    mon_stop[0] = True
    await mon

    drops = list(await host.read(0x80, 2))
    sent = [int.from_bytes(await host.read(0x60 + 2 * f, 2), "little") for f in (0, 1)]
    seq = [int.from_bytes(await host.read(0x70 + 2 * f, 2), "little") & 0xFFF for f in (0, 1)]
    expected = {0: bytes(b for s in segments for b in s.bytes), 1: bytes(b for _, b in port1)}

    metadata = dict(
        case="uart_to_clocked_and_back", host_div=agg.DIV, clock_hz=agg.HZ,
        cycle="clock falling edges since time zero (20 ns), pins sampled there",
        inputs={
            "0": dict(flow=0, pins="data ui[0], peer clock uio[0]",
                      protocols={"uart": f"8N1 LSB first, {UART} clocks per bit, back-to-back",
                                 "clocked": f"MSB first on uio[0] rising edges, {HALF} clocks "
                                            "per clock phase, data changes on falling edges"}),
            "1": dict(flow=1, pins="ui[1]", protocol=f"8N1 LSB first, {UART} clocks per bit, "
                                                     "back-to-back for the whole run"),
        },
        outputs={str(p): dict(flow=f, mosi=f"uo[{p}]", sck=f"uio[{p}]") for p, f in OUTPUTS.items()},
        output_format="sync_tx(2) framed chunks, MSB first, 8 rising SCK per byte",
        chunk_max=CHUNK_MAX, weights=[WEIGHT, WEIGHT],
        segments=[s.meta() for s in segments],
        port1=dict(start_cycle=port1[0][0], end_cycle=port1[-1][0] + 10 * UART, bytes=len(port1)),
        swaps=swaps, to_uart_gap_cycles=TO_UART_GAP, bank_status=status,
        fail_info_after_rollback=fail_info, host_sent=sent, host_seq=seq,
        limits=dict(latency_max_cycles=LATENCY_MAX, output_bit_cycles=OUT_BIT,
                    min_segment_bytes=MIN_BYTES, host_request_cycles=SWAP_REQUEST),
    )
    capture = os.environ.get("AGG_CAPTURE")
    if capture:
        Path(capture).write_text(json.dumps(dict(
            expected={str(f): d.hex() for f, d in expected.items()},
            edges={str(p): e for p, e in edges.items()},
            drops={str(f): drops[f] for f in (0, 1)},
            metadata=metadata), indent=1) + "\n")

    # Peer timing: back-to-back bytes, the clocked byte follows the cut UART
    # byte with no gap, one mark bit precedes the rollback.
    for seg in segments:
        assert seg.starts == [seg.start + i * seg.length for i in range(len(seg.bytes))]
    assert len(segments[0].bytes) == swaps[0]["cut_index"] + 1
    assert len(segments[1].bytes) == swaps[1]["cut_index"] + 1
    assert segments[1].start == segments[0].end
    assert segments[2].start == segments[1].end + TO_UART_GAP
    assert [t for t, _ in port1] == [port1[0][0] + 10 * UART * i for i in range(len(port1))]

    # Pins: each output carries one flow from sequence 0, in order, exactly.
    lanes, max_latency = {}, {}
    in_times = {0: [(s.data_end(i), s.starts[i] + s.length)
                    for s in segments for i in range(len(s.bytes))],
                1: [(t + 9 * UART, t + 10 * UART) for t, _ in port1]}
    for p, f in OUTPUTS.items():
        data, ends = decode(edges[p])
        lanes[p] = data
        payload, cycles, i = b"", [], 0
        chunks = agg.deframe(data)
        for n, (flow, sq, body) in enumerate(chunks):
            assert flow == f and sq == n & 0xFFF, (p, n, flow, sq)
            payload += body
            cycles += ends[i + 3:i + 3 + len(body)]
            i += len(body) + 5
        assert payload == expected[f], (p, len(payload), len(expected[f]))
        assert seq[f] == len(chunks) & 0xFFF and sent[f] == len(payload) & 0xFFFF, (f, seq, sent)
        latency = []
        for out, (seen, done) in zip(cycles, in_times[f]):
            assert out > seen, f"flow {f} byte left before it arrived"
            latency.append(out - done)
        max_latency[f] = max(latency)
        assert max_latency[f] <= LATENCY_MAX, (f, max_latency[f])
        dut._log.info("output %d: flow %d, %d chunks, %d bytes exact, latency %d..%d clocks",
                      p, f, len(chunks), len(payload), min(latency), max_latency[f])
    agg.check_host_receiver(lanes, [expected[0], expected[1]])
    assert drops == [0, 0], drops
    dut._log.info("flow 0: %d UART + %d clocked + %d UART bytes; flow 1: %d UART bytes; drops %s",
                  *(len(s.bytes) for s in segments), len(port1), drops)
