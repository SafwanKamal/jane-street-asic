"""Mixed-rate congestion and queue overflow on the aggregator.

Run `python test/run.py agg_pressure`, with AGG_HOST_DIV=50 for the silicon
host baud. Three UART inputs at 5, 2.5 and 1.25 MBd (ports 0-2, flows 0-2)
share two framed sync outputs at different speeds: port 3 sends at 4 clocks
per bit, port 4 at 10, and both may carry every flow. Each output program
waits for a credit level on its own ui pin before each byte. The receiver on
port 3 withholds credit for a fixed window and releases one byte every
CREDIT_GAP clocks, so the fast output really stalls mid-burst while the slow
one keeps running. The same inputs, stall and seeds run under DRR, forced
urgency and AUTO (AGG_POLICY selects a comma-separated subset, default all).
Host reads during the stall and after the drain sample ALLOC and FILL.

`overflow_stress` overloads one framed 5 MBd input past its 384-byte queue
on purpose (AUTO). `raw_stress` repeats this as plain UART. Both check
pins and host registers. RTL additionally scores every queue handshake. Set
AGG_CAPTURE to a file name to export the pin observations of every case as JSON.
"""
import json
import os
from pathlib import Path
from random import Random

import cocotb
from cocotb.triggers import FallingEdge
from cocotb.utils import get_sim_time

from examples.uart.receiver import receive_stream
from programs import assemble, drive, sense
import test_agg as agg

INPUTS = {0: 10, 1: 20, 2: 40}    # input port (= flow) -> clocks per UART bit
OUTPUTS = {3: 2, 4: 5}            # framed output port -> clocks per SCK phase
STALLED = 3                       # output whose receiver withholds credit
BURST = {0: 240, 1: 120, 2: 60}   # bytes per input, 24,000 clocks each
STALL = (2000, 26000)             # credit withheld, clocks after traffic starts
CREDIT_GAP = 900                  # one credit level per gap while stalled; WAIT limit 1024
CREDIT_WIDTH = 4
PROBE = 3000                      # congestion reads start this long into the stall
LEAD = 40                         # idle clocks before each input's first start bit
QUIET = 4000                      # no output edge for this long ends the drain
CHUNK_MAX = 16
WEIGHT = 16
POLICIES = {0: "drr", 1: "urgency", 2: "auto"}
SELECTED = [int(p) for p in os.environ.get("AGG_POLICY", "0,1,2").split(",") if p.strip()]
assert SELECTED and set(SELECTED) <= set(POLICIES) and len(set(SELECTED)) == len(SELECTED), SELECTED

CASES = []
STARTED = []


def now():
    """Clock falling edges since time zero."""
    return int(get_sim_time("ns")) // 20


def credit_tx(half):
    """sync_tx(half) behind a WAIT for credit (ui[k] high) before every byte."""
    return assemble([
        sense("wait", 1024, bit=1),
        drive("0", half, aux=2),
        *[drive("msb", half, aux=0), drive("msb", half, aux=1, shift=True)] * 8,
        drive("0", half, aux=0), drive("0", half, aux=2),
    ])


def stalled_credit(t, window, gap=CREDIT_GAP):
    """Credit level for cycle t after traffic start."""
    lo, hi = window
    if not lo <= t < hi:
        return 1
    return int((t - lo) % gap >= gap - CREDIT_WIDTH)


def save(case):
    CASES.append(case)
    capture = os.environ.get("AGG_CAPTURE")
    if capture:
        Path(capture).write_text(json.dumps(dict(cases=CASES), indent=1) + "\n")


async def reset(dut):
    """Fresh chip state (sequence 0) for each case. cocotb stops the clock after each test."""
    if not STARTED:
        STARTED.append(1)
        await agg.start(dut)
        return
    dut.ui_in.value = 0xFF
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    for _ in range(4):
        await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(4):
        await FallingEdge(dut.clk)


async def configure(dut, policy, inputs, outputs, framed=0):
    await reset(dut)
    bus = agg.PinBus(dut)
    host = agg.Host(agg.SimTransport(dut, bus=bus))
    assert await host.read(0xF0, 4) == b"AGG1"
    for port, period in inputs.items():
        await agg.load(host, port, receive_stream(agg.HZ // period, qualify=False).image, streaming=True)
    for port, half in outputs.items():
        await agg.load(host, port, credit_tx(half))
        await host.write(0x00 + port, [0x08])
        await host.write(0x18 + port, [(1 << len(inputs)) - 1])
    await host.write(0x20, [WEIGHT] * len(inputs))
    await host.write(0x28, [CHUNK_MAX])
    await host.write(0x2B, [policy])
    if framed:
        await host.write(0x29, [framed])
    roles = {p: 0x80 | 0x20 | p << 2 | 1 for p in inputs} | {p: 0x80 | 3 for p in outputs}
    for port, role in roles.items():
        await host.write(0x10 + port, [role])
    assert list(await host.read(0x10, 6)) == [roles.get(p, 0) for p in range(6)]
    await host.write(0xE8, [0] * 6)
    return bus, host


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


async def drive_pins(dut, bus, lines, credit, length, t0):
    """Drive input UART lines and output credit lines from cycle t0 on."""
    for t in range(length):
        ui = bus.ui
        for port, line in lines.items():
            ui = ui & ~(1 << port) | (line[t] if t < len(line) else 1) << port
        for port, level in credit.items():
            ui = ui & ~(1 << port) | level(t) << port
        bus.ui = ui
        dut.ui_in.value = ui
        await FallingEdge(dut.clk)
        assert now() == t0 + t + 1
    # Leave the lines idle and the credits at their final level.
    for port in lines:
        bus.set(port, 1)
    for port, level in credit.items():
        bus.set(port, level(length))


async def wait_quiet(dut, edges, after, limit):
    """Wait until no output edge for QUIET clocks after cycle `after`."""
    seen, since = -1, now()
    for _ in range(limit):
        count = sum(map(len, edges.values()))
        if count != seen:
            seen, since = count, now()
        if now() >= after and now() - since > QUIET:
            return
        await FallingEdge(dut.clk)
    raise AssertionError("output did not drain")


def decode(edges, pitch):
    """Group rising edges in eights, MSB first, checking the bit pitch."""
    assert len(edges) % 8 == 0, f"{len(edges) % 8} trailing bits"
    data, ends = [], []
    for i in range(0, len(edges), 8):
        group = edges[i:i + 8]
        assert {b[0] - a[0] for a, b in zip(group, group[1:])} == {pitch}, (i // 8, group)
        if i:
            assert group[0][0] - edges[i - 1][0] > pitch, f"no byte gap before byte {i // 8}"
        data.append(int("".join(str(m) for _, m in group), 2))
        ends.append(group[-1][0])
    return bytes(data), ends


def chunks_by_flow(edges, outputs):
    """Decode, check CRCs and collect (seq, body, byte end cycles, port) per flow."""
    flows, wire = {}, {}
    for port, half in outputs.items():
        data, ends = decode(edges[port], 2 * half)
        wire[port] = len(data)
        i = 0
        for flow, seq, body in agg.deframe(data):
            flows.setdefault(flow, []).append((seq, body, ends[i + 3:i + 3 + len(body)], port))
            i += len(body) + 5
    for items in flows.values():
        items.sort()
    return flows, wire


def percentile(values, q):
    values = sorted(values)
    return values[max(0, -(-len(values) * q // 100) - 1)]


def metrics(flows, wire, done, t0, offered):
    """Goodput including drain, latency per byte, chunk counts."""
    per_flow, latency = {}, []
    last = max(c for items in flows.values() for _, _, cycles, _ in items for c in cycles)
    for flow, items in sorted(flows.items()):
        cycles = [c for _, _, cs, _ in items for c in cs]
        lat = [out - done[flow][j] for j, out in enumerate(cycles)]
        assert min(lat) > 0, f"flow {flow} byte left before its stop bit"
        latency += lat
        sizes = [len(b) for _, b, _, _ in items]
        per_flow[str(flow)] = dict(
            bytes=len(cycles), offered=offered[flow], chunks=len(items),
            chunks_by_output={str(p): sum(1 for *_, q in items if q == p) for p in wire},
            mean_chunk=round(sum(sizes) / len(sizes), 2),
            latency_p50=percentile(lat, 50), latency_p99=percentile(lat, 99), latency_max=max(lat),
            done_cycle=max(cycles) - t0)
    useful = sum(f["bytes"] for f in per_flow.values())
    span = last - t0
    return dict(
        useful_bytes=useful, wire_bytes={str(p): n for p, n in wire.items()},
        chunks=sum(f["chunks"] for f in per_flow.values()),
        completion_cycles=span, input_end_cycles=max(max(d) for d in done.values()) - t0,
        goodput_bytes_per_kcycle=round(1000 * useful / span, 3),
        goodput_mbps=round(useful * 8 * agg.HZ / span / 1e6, 4),
        wire_bytes_per_useful=round(sum(wire.values()) / useful, 4),
        latency_p50=percentile(latency, 50), latency_p99=percentile(latency, 99),
        latency_max=max(latency), flows=per_flow)


async def read_counters(host, flows):
    out = dict(alloc=(await host.read(0x2B, 1))[0], fill=list(await host.read(0x48, 6)),
               drops=list(await host.read(0x80, 6)), status=list(await host.read(0x40, 6)),
               fail_info=list(await host.read(0xE8, 6)))
    out["sent"] = [int.from_bytes(await host.read(0x60 + 2 * f, 2), "little") for f in flows]
    out["seq"] = [int.from_bytes(await host.read(0x70 + 2 * f, 2), "little") & 0xFFF for f in flows]
    return out


async def pressure(dut, policy):
    """One policy on the shared mixed-rate burst with a temporary stall on port 3."""
    rng = Random(41)
    sent = {f: bytes(rng.randrange(256) for _ in range(n)) for f, n in BURST.items()}
    bus, host = await configure(dut, policy, INPUTS, OUTPUTS)
    alloc_idle = (await host.read(0x2B, 1))[0]
    probe = agg.Host(agg.SimTransport(dut, bus=bus))

    lines = {p: [1] * LEAD + list(agg.uart_levels(sent[p], INPUTS[p])) for p in INPUTS}
    length = max(max(map(len, lines.values())), STALL[1])
    edges, stop = {p: [] for p in OUTPUTS}, [False]
    mon = cocotb.start_soon(monitor(dut, edges, stop))
    await FallingEdge(dut.clk)
    t0 = now()
    pins = cocotb.start_soon(drive_pins(dut, bus, lines, {STALLED: lambda t: stalled_credit(t, STALL)},
                                        length, t0))
    while now() < t0 + STALL[0] + PROBE:
        await FallingEdge(dut.clk)
    congestion = dict(start_cycle=now() - t0, alloc=(await probe.read(0x2B, 1))[0])
    congestion["fill"] = list(await probe.read(0x48, 6))
    congestion["end_cycle"] = now() - t0
    assert congestion["end_cycle"] < STALL[1], "congestion reads overran the stall"
    await pins
    await wait_quiet(dut, edges, t0 + length, 400_000)
    stop[0] = True
    await mon
    release = await read_counters(host, list(INPUTS))

    # Input byte f, j: start bit at t0 + LEAD + 10 * period * j.
    done = {f: [t0 + LEAD + 10 * INPUTS[f] * (j + 1) for j in range(len(sent[f]))] for f in INPUTS}
    flows, wire = chunks_by_flow(edges, OUTPUTS)
    for f in INPUTS:
        assert [s for s, *_ in flows[f]] == list(range(len(flows[f]))), f"flow {f} sequence"
        got = b"".join(b for _, b, _, _ in flows[f])
        assert got == sent[f], (f, len(got), len(sent[f]))
    result = metrics(flows, wire, done, t0, {f: len(d) for f, d in sent.items()})

    name = POLICIES[policy]
    dut._log.info("%s: idle ALLOC %#04x, stall ALLOC %#04x FILL %s, release ALLOC %#04x FILL %s",
                  name, alloc_idle, congestion["alloc"], congestion["fill"],
                  release["alloc"], release["fill"])
    dut._log.info("%s: %d B in %d clocks (%.3f B/kclk), %d chunks, wire %s, latency p50 %d p99 %d max %d",
                  name, result["useful_bytes"], result["completion_cycles"],
                  result["goodput_bytes_per_kcycle"], result["chunks"], result["wire_bytes"],
                  result["latency_p50"], result["latency_p99"], result["latency_max"])
    for f, m in result["flows"].items():
        dut._log.info("%s flow %s: %d chunks %s mean %.2f B, latency p99 %d max %d, done %d",
                      name, f, m["chunks"], m["chunks_by_output"], m["mean_chunk"],
                      m["latency_p99"], m["latency_max"], m["done_cycle"])

    # Exact delivery, nothing dropped, credit waits never timed out, queues empty.
    assert release["drops"] == [0] * 6, release["drops"]
    assert [release["fail_info"][p] for p in OUTPUTS] == [0] * len(OUTPUTS), release["fail_info"]
    assert release["fill"] == [0] * 6, release["fill"]
    assert release["sent"] == [len(sent[f]) for f in INPUTS], release["sent"]
    assert release["seq"] == [len(flows[f]) for f in INPUTS], release["seq"]
    # Policy readback: AUTO in urgency under the stall, back to DRR after it.
    expect = {0: (0, 0, 0), 1: (1, 1, 1), 2: (2, 3, 2)}[policy]
    assert (alloc_idle, congestion["alloc"], release["alloc"]) == expect, (alloc_idle, congestion, release)
    assert max(congestion["fill"][f] for f in INPUTS) >= 4, congestion["fill"]

    save(dict(
        expected={str(f): sent[f].hex() for f in INPUTS},
        edges={str(p): e for p, e in edges.items()},
        drops={str(f): release["drops"][f] for f in INPUTS},
        metadata=dict(
            case=f"pressure_{name}", mode=name, alloc=policy, overload=False,
            tier="gate" if agg.GATES else "rtl", host_div=agg.DIV, clock_hz=agg.HZ,
            cycle="clock falling edges since time zero (20 ns), pins sampled there",
            traffic_start_cycle=t0,
            inputs={str(p): dict(flow=p, pin=f"ui[{p}]", clocks_per_bit=INPUTS[p],
                                 baud=agg.HZ // INPUTS[p], bytes=len(sent[p]),
                                 first_start_cycle=t0 + LEAD,
                                 protocol="8N1 LSB first, back-to-back")
                    for p in INPUTS},
            outputs={str(p): dict(mosi=f"uo[{p}]", sck=f"uio[{p}]", credit=f"ui[{p}]",
                                  clocks_per_bit=2 * half, eligible_flows=list(INPUTS))
                     for p, half in OUTPUTS.items()},
            output_format="sync_tx framed chunks, MSB first, 8 rising SCK per byte, "
                          "program waits for credit high before each byte",
            stall=dict(port=STALLED, start_cycle=t0 + STALL[0], end_cycle=t0 + STALL[1],
                       credit_gap=CREDIT_GAP, credit_width=CREDIT_WIDTH),
            chunk_max=CHUNK_MAX, weights=[WEIGHT] * len(INPUTS),
            host_reads=dict(idle_alloc=alloc_idle, congestion=congestion, release=release),
            metrics=result)))
    return result


@cocotb.test()
async def policy_pressure(dut):
    """Same mixed-rate burst and output stall under each selected policy."""
    STARTED.clear()
    results = {}
    for policy in SELECTED:
        results[POLICIES[policy]] = await pressure(dut, policy)
    for key in ("completion_cycles", "goodput_bytes_per_kcycle", "chunks", "latency_p99", "latency_max"):
        dut._log.info("%-26s %s", key, "  ".join(f"{n}={r[key]}" for n, r in results.items()))


OVER_CHUNKS = 44                  # 16-byte framed chunks: 924 wire bytes, 92,400 clocks at 5 MBd
OVER_CHUNK = 16
OVER_STALL = (0, 94000)           # both outputs starved for the whole burst
OVER_GAP = 937                    # not a multiple of the 100-clock byte, so restarts sweep the bit phase
OVER_PROBE = 60000                # FILL read while the queue is full
CAPACITY = 384                    # queue bytes per input port


async def watch_attempts(dut, attempts, stop):
    # RTL only. Sample between active edges, before the store consumes push.
    port = dut.port[0]
    while not stop[0]:
        await FallingEdge(dut.clk)
        if int(port.push.value):
            attempts.append((now(), int(port.push_data.value), int(port.push_ready.value)))


async def overload(dut, framed):
    """One 5 MBd input against two credit-starved outputs, far past queue capacity."""
    rng = Random(43)
    payloads = [bytes(rng.randrange(256) for _ in range(OVER_CHUNK)) for _ in range(OVER_CHUNKS)]
    offered = b"".join(payloads)
    line = b"".join(agg.make_chunk(0, s, b) for s, b in enumerate(payloads)) if framed else offered
    bus, host = await configure(dut, 2, {0: 10}, OUTPUTS, framed=framed)
    probe = agg.Host(agg.SimTransport(dut, bus=bus))
    lines = {0: [1] * LEAD + list(agg.uart_levels(line, 10))}
    length = max(len(lines[0]), OVER_STALL[1])
    edges, stop = {p: [] for p in OUTPUTS}, [False]
    mon = cocotb.start_soon(monitor(dut, edges, stop))
    await FallingEdge(dut.clk)
    t0 = now()
    attempts = []
    if not agg.GATES:
        watcher = cocotb.start_soon(watch_attempts(dut, attempts, stop))
    credit = {p: (lambda t: stalled_credit(t, OVER_STALL, OVER_GAP)) for p in OUTPUTS}
    pins = cocotb.start_soon(drive_pins(dut, bus, lines, credit, length, t0))
    while now() < t0 + OVER_PROBE:
        await FallingEdge(dut.clk)
    full = dict(start_cycle=now() - t0, fill=list(await probe.read(0x48, 6)))
    full["end_cycle"] = now() - t0
    assert full["end_cycle"] < OVER_STALL[1], "FILL read overran the overload"
    await pins
    await wait_quiet(dut, edges, t0 + length, 400_000)
    stop[0] = True
    await mon
    release = await read_counters(host, [0])
    release.update(rx_crc_err=list(await host.read(0x88, 6)), rx_gap=list(await host.read(0x90, 6)),
                   rx_dup=list(await host.read(0x98, 6)), rx_flow_err=list(await host.read(0x58, 6)))
    flows, wire = chunks_by_flow(edges, OUTPUTS)
    assert set(flows) <= {0}, set(flows)
    items = flows.get(0, [])
    assert [s for s, *_ in items] == list(range(len(items))), "output sequence"
    got = b"".join(b for _, b, _, _ in items)
    prefix = next((i for i, (a, b) in enumerate(zip(got, offered)) if a != b), min(len(got), len(offered)))
    if not agg.GATES:
        await watcher
        # Only payload bytes request space. A single rejected payload byte
        # poisons the entire speculative chunk, not just its tail.
        assert bytes(b for _, b, _ in attempts) == offered, 'wire-to-store mismatch'
        step = OVER_CHUNK if framed else 1
        kept = [offered[i:i + step] for i in range(0, len(offered), step)
                if all(ready for _, _, ready in attempts[i:i + step])]
        assert b''.join(kept) == got, 'store-to-wire mismatch'
        rejected = sum(not ready for _, _, ready in attempts)
        assert release['drops'][0] == min(15, rejected)
        dut._log.info('RX attempts=%d, rejected=%d, delivered=%d of %d',
                      len(attempts), rejected, len(got), len(offered))
    assert release['drops'] == [15, 0, 0, 0, 0, 0], release
    assert [s & 0x10 for s in release['status']] == [0x10, 0, 0, 0, 0, 0], release
    assert release['rx_crc_err'] == release['rx_dup'] == release['rx_flow_err'] == [0] * 6, release
    assert release['fill'] == [0] * 6 and release['alloc'] == 2, release
    assert release['sent'] == [len(got)] and release['seq'] == [len(items)], release
    assert all(release['fail_info'][p] == 0 for p in OUTPUTS), release
    return dict(t0=t0, offered=offered, payloads=payloads, line=line, got=got, prefix=prefix,
                attempts=attempts, edges=edges, wire=wire, chunks=len(items), full=full, release=release)


@cocotb.test()
async def overflow_stress(dut):
    """Framed input overloaded past its queue: loss is counted, only whole sent chunks emerge.

    The sender frames 16-byte chunks with sequence and CRC-16. The receiver
    must keep sampling and roll back incomplete chunks, even if the queue
    fills in the middle and frees space before the CRC arrives.
    """
    STARTED.clear()
    r = await overload(dut, framed=1)
    release, got = r["release"], r["got"]
    accepted, pos = [], 0
    for seq, body in enumerate(r["payloads"]):
        if got[pos:pos + OVER_CHUNK] == body:
            accepted.append(seq)
            pos += OVER_CHUNK
    prefix_chunks = next((i for i, s in enumerate(accepted) if s != i), len(accepted))
    dut._log.info("framed overload: offered %d B in %d chunks, delivered %d B, accepted chunks %s",
                  len(r["offered"]), OVER_CHUNKS, len(got), accepted)
    dut._log.info("framed overload: FILL while full %s, rx crc %d gap %d dup %d, drops %s, status %s",
                  r["full"]["fill"], release["rx_crc_err"][0], release["rx_gap"][0],
                  release["rx_dup"][0], release["drops"], release["status"])

    # No fabricated data: the output is exactly a concatenation of sent chunks.
    assert pos == len(got), f"{len(got) - pos} delivered bytes are not whole sent chunks"
    assert got.startswith(r["offered"][:prefix_chunks * OVER_CHUNK])
    # Overload really happened, the queue held its capacity and the host can see the loss.
    assert len(accepted) < OVER_CHUNKS
    assert prefix_chunks * OVER_CHUNK >= CAPACITY - 2 * OVER_CHUNK, prefix_chunks
    assert 2 * r["full"]["fill"][0] >= CAPACITY - 4 - 2 * OVER_CHUNK, r["full"]["fill"]
    gaps = sum(b != a + 1 for a, b in zip([-1] + accepted, accepted))
    assert release['rx_gap'] == [min(gaps, 15), 0, 0, 0, 0, 0], release

    save(dict(
        expected={"0": got.hex()},
        edges={str(p): e for p, e in r["edges"].items()},
        drops={"0": release["drops"][0]},
        metadata=dict(
            case="overflow_framed", mode="auto", alloc=2, overload=True, attempts=r['attempts'],
            tier="gate" if agg.GATES else "rtl", host_div=agg.DIV, clock_hz=agg.HZ,
            cycle="clock falling edges since time zero (20 ns), pins sampled there",
            traffic_start_cycle=r["t0"],
            inputs={"0": dict(flow=0, pin="ui[0]", clocks_per_bit=10, baud=agg.HZ // 10,
                              first_start_cycle=r["t0"] + LEAD, rx_framed=True,
                              protocol="8N1 LSB first, back-to-back framed chunks "
                                       "(flow<<5|len-1, seq, payload, CRC-16/CCITT-FALSE)",
                              line_hex=r["line"].hex())},
            outputs={str(p): dict(mosi=f"uo[{p}]", sck=f"uio[{p}]", credit=f"ui[{p}]",
                                  clocks_per_bit=2 * half, eligible_flows=[0])
                     for p, half in OUTPUTS.items()},
            output_format="sync_tx framed chunks, MSB first, 8 rising SCK per byte, "
                          "program waits for credit high before each byte",
            stall=dict(ports=list(OUTPUTS), start_cycle=r["t0"] + OVER_STALL[0],
                       end_cycle=r["t0"] + OVER_STALL[1], credit_gap=OVER_GAP,
                       credit_width=CREDIT_WIDTH),
            queue_capacity=CAPACITY, chunk_max=CHUNK_MAX,
            offered=dict(bytes=len(r["offered"]), chunks=OVER_CHUNKS, chunk_bytes=OVER_CHUNK,
                         hex=r["offered"].hex()),
            accepted=dict(bytes=len(got), chunks=len(accepted), chunk_seqs=accepted,
                          prefix_chunks=prefix_chunks, lost_bytes=len(r["offered"]) - len(got)),
            expected_note="expected is the accepted data, checked to be whole sent chunks in order",
            host_reads=dict(while_full=r["full"], release=release),
            output_chunks=r["chunks"], wire_bytes={str(p): n for p, n in r["wire"].items()})))


@cocotb.test()
async def raw_stress(dut):
    """Same unpaced traffic as the agg9b counterexample; only deletions allowed."""
    STARTED.clear()
    r = await overload(dut, framed=0)
    got, offered, release = r["got"], r["offered"], r["release"]
    extra, j = 0, r["prefix"]
    for b in got[r["prefix"]:]:
        k = offered.find(b, j)
        if k < 0:
            extra += 1
        else:
            j = k + 1
    dut._log.info("unframed overload: offered %d B, delivered %d B, exact prefix %d B, %d later "
                  "bytes out of sent order, drops %s, status %s, rx crc %s",
                  len(offered), len(got), r["prefix"], extra, release["drops"], release["status"],
                  release["rx_crc_err"])
    assert CAPACITY <= r['prefix'] < len(got) < len(offered), r['prefix']
    assert extra == 0, 'output is not an ordered subsequence of the source'
    assert r['full']['fill'][0] >= 174 and not any(release['rx_gap'])
    save(dict(expected={'0': got.hex()}, edges={str(p): e for p, e in r['edges'].items()},
              drops={'0': release['drops'][0]}, metadata=dict(
                  case='overflow_raw', mode='auto', alloc=2, overload=True,
                  tier='gate' if agg.GATES else 'rtl', host_div=agg.DIV, clock_hz=agg.HZ,
                  traffic_start_cycle=r['t0'], offered={'hex': offered.hex()},
                  exact_prefix=r['prefix'], credit_gap=OVER_GAP, stall=OVER_STALL,
                  attempts=r['attempts'], host_reads=dict(while_full=r['full'], release=release))))


@cocotb.test()
async def saturation_boundary(dut):
    """Pin-only check of exact sub-saturation counts, rollback and recovery."""
    STARTED.clear()
    bus, host = await configure(dut, 2, {0: 10, 1: 10}, OUTPUTS, framed=2)
    await host.write(0x20, [0, 0])  # AUTO pauses both flows; no output can drain.
    rng = Random(918)
    raw = bytes(rng.randrange(256) for _ in range(392))
    bodies = [bytes(rng.randrange(256) for _ in range(16)) for _ in range(24)]
    # With no pops, raw prefetch holds its first byte; the framed first
    # commit enables a two-byte prefetch. Both have 384 more SRAM slots.
    # The seven-byte chunk has two free slots, five rejected pushes. Its
    # rollback must leave space for the next two-byte chunk (one gap).
    bodies += [b'REJECT!', b'OK']
    framed = b''.join(agg.make_chunk(1, i, body) for i, body in enumerate(bodies))
    edges, stop = {p: [] for p in OUTPUTS}, [False]
    mon = cocotb.start_soon(monitor(dut, edges, stop))
    lines = {p: [1] * LEAD + list(agg.uart_levels(line, 10))
             for p, line in enumerate((raw, framed))}
    await FallingEdge(dut.clk)
    t0 = now()
    burst = cocotb.start_soon(drive_pins(dut, bus, lines, {}, max(map(len, lines.values())), t0))
    for _ in range(2000):
        await FallingEdge(dut.clk)
    await host.write(0xE8, [0, 0])  # clear any boot WAIT timeout during live traffic
    assert now() < t0 + 38000
    await burst
    assert not any(edges.values())
    full = await read_counters(host, [0, 1])
    dut._log.info('paused at full: %s', full)
    assert full['sent'] == [0, 0] and full['drops'] == [7, 5, 0, 0, 0, 0], full
    assert all(x >> 5 == 6 for x in full['fail_info'][:2]), full  # first failure = overrun
    assert full['fill'][:2] == [192, 192], full
    await host.write(0x20, [WEIGHT, WEIGHT])
    await wait_quiet(dut, edges, now(), 400_000)
    # No reset or reprogramming before these fresh, distinguishable tails.
    tails = (b'RAW-after-full', b'FRAMED-after-full')
    lines = {p: [1] * LEAD + list(agg.uart_levels(line, 10))
             for p, line in enumerate((tails[0], agg.make_chunk(1, len(bodies), tails[1])))}
    await drive_pins(dut, bus, lines, {}, max(map(len, lines.values())), now())
    await wait_quiet(dut, edges, now(), 400_000)
    stop[0] = True
    await mon
    release = await read_counters(host, [0, 1])
    assert release['fill'] == [0] * 6 and release['drops'] == full['drops'], release
    assert release['fail_info'][:2] == full['fail_info'][:2], release
    assert [x & 16 for x in release['status']] == [16, 16, 0, 0, 0, 0], release
    assert list(await host.read(0x88, 2)) == [0, 0]
    assert list(await host.read(0x90, 2)) == [0, 1]
    expected = [raw[:385] + tails[0], b''.join(bodies[:24]) + bodies[-1] + tails[1]]
    flows, _ = chunks_by_flow(edges, OUTPUTS)
    assert set(flows) == {0, 1}
    for f, data in enumerate(expected):
        assert [s for s, *_ in flows[f]] == list(range(len(flows[f])))
        assert b''.join(body for _, body, *_ in flows[f]) == data
        assert release['sent'][f] == len(data)
    save(dict(expected={str(f): data.hex() for f, data in enumerate(expected)},
              edges={str(p): e for p, e in edges.items()},
              drops={str(f): release['drops'][f] for f in flows},
              metadata=dict(case='saturation_boundary', overload=True, host_div=agg.DIV,
                            tier='gate' if agg.GATES else 'rtl', clock_hz=agg.HZ,
                            host_reads=dict(while_full=full, release=release))))
