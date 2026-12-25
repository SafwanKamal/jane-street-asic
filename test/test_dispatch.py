"""Cocotb tests for src/dispatch.v (fixed-length DRR chunk scheduler + read crossbar).

Models 6 input queues (matching port_store's prefetch interface and byte count q_count,
including mid-chunk refill latency gaps on q_valid) and 6 outputs with per-output framer
latches capturing start_valid/start_out/start_seq/start_len on the grant clock.
Checks exact chunk length == start_len == min(available at grant, chunk_max, deficit),
never closing early on q_valid refill gaps, per-flow byte order and completeness,
per-flow sequence order, lock exclusivity across pauses, output handshake stability
across stalls, 16-bit wrapping sent_bytes telemetry, work conservation, and DRR weight
shares within 10%.
"""
from collections import deque
from random import Random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

P = 6
F = 8


def pack_bits(values, width):
    out = 0
    for i, v in enumerate(values):
        out |= (int(v) & ((1 << width) - 1)) << (i * width)
    return out


def unpack_bits(val, count, width):
    mask = (1 << width) - 1
    return [(val >> (i * width)) & mask for i in range(count)]


class DispatchHarness:
    def __init__(self, dut, in_flows, in_enables, elig_masks, weights, chunk_max):
        self.dut = dut
        self.in_flows = list(in_flows)
        self.in_enables = list(in_enables)
        self.elig_masks = list(elig_masks)
        self.weights = list(weights)
        self.chunk_max = chunk_max

        self.queues = [deque() for _ in range(P)]
        self.head_valid = [False] * P        # port_store head buffer valid
        self.refill_stall = [0] * P          # remaining refill latency cycles after pop/push
        self.def_u = [0] * P                 # golden mirror of hardware 8-bit DRR deficit
        self.pushed = [[] for _ in range(F)]
        self.popped = [[] for _ in range(F)]
        self.received = [[] for _ in range(F)]
        self.expected_seq = [0] * F          # next seq to be granted per flow
        self.expected_chunk_seq = [0] * F    # next seq to appear on o_first per flow
        self.chunk_count = [0] * F
        self.per_out_chunks = [0] * P
        self.per_out_bytes = [0] * P
        self.active_chunk = [None] * P       # [flow, seq, start_len, [bytes]]
        self.latched_start = [None] * P      # (seq, start_len, flow) captured on start_valid
        self.locked_flow = [None] * P        # flow locked to output o (even during refill pause)
        self.prev_stalled = [None] * P       # (data, first, last, flow)
        self.refill_pauses = 0
        self.short_chunks = 0                # chunks with start_len < chunk_max
        self.cycles = 0

    def apply_config(self):
        self.dut.in_flow.value = pack_bits(self.in_flows, 3)
        self.dut.in_enable.value = pack_bits(self.in_enables, 1)
        self.dut.eligible.value = pack_bits(self.elig_masks, F)
        self.dut.weight.value = pack_bits(self.weights, 8)
        self.dut.chunk_max.value = self.chunk_max
        self.dut.alloc_mode.value = 0
        self.dut.alloc_auto.value = 0
        self.dut.policy_change.value = 0
        self.dut.min_chunk.value = 16
        self.dut.max_age.value = 512
        self.dut.prio.value = 0

    def push_port(self, port, data, initial_refill=0):
        assert self.in_enables[port]
        assert len(self.queues[port]) < 384, f"Queue {port} exceeded 384 bytes"
        was_empty = len(self.queues[port]) == 0
        b = data & 0xFF
        self.queues[port].append(b)
        self.pushed[self.in_flows[port]].append(b)
        if was_empty:
            if initial_refill > 0:
                self.head_valid[port] = False
                self.refill_stall[port] = initial_refill
            else:
                self.head_valid[port] = True
                self.refill_stall[port] = 0

    def flow_to_port(self, fl):
        matches = [p for p in range(P) if self.in_enables[p] and self.in_flows[p] == fl]
        assert len(matches) == 1, f"Expected unique enabled port for flow {fl}, got {matches}"
        return matches[0]

    async def reset(self):
        cocotb.start_soon(Clock(self.dut.clk, 20, unit="ns").start())
        self.dut.q_valid.value = 0
        self.dut.q_head.value = 0
        self.dut.q_count.value = 0
        self.dut.q_push.value = 0
        self.dut.q_free.value = pack_bits([384] * P, 9)
        self.dut.o_ready.value = 0
        self.def_u = [0] * P
        self.apply_config()
        self.dut.rst_n.value = 0
        await RisingEdge(self.dut.clk)
        await RisingEdge(self.dut.clk)
        await FallingEdge(self.dut.clk)
        self.dut.rst_n.value = 1

    async def step(self, o_ready_mask, refill_after_pop=None):
        """Drive queue heads/counts and o_ready, advance one clock, check all invariants.

        refill_after_pop: optional list of P ints specifying refill latency cycles
        to inject on port i if port i is popped on this cycle and remains non-empty.
        """
        self.apply_config()
        qv = 0
        qh = 0
        q_counts = [len(self.queues[i]) for i in range(P)]
        for i in range(P):
            if q_counts[i] == 0:
                self.head_valid[i] = False
                self.refill_stall[i] = 0
            elif not self.head_valid[i] and self.refill_stall[i] == 0:
                self.head_valid[i] = True
            if self.head_valid[i]:
                assert q_counts[i] > 0
                qv |= 1 << i
                qh |= self.queues[i][0] << (8 * i)
        self.dut.q_valid.value = qv
        self.dut.q_head.value = qh
        self.dut.q_count.value = pack_bits(q_counts, 9)
        self.dut.q_push.value = 0
        self.dut.q_free.value = pack_bits([384 - c for c in q_counts], 9)
        self.dut.o_ready.value = o_ready_mask

        await RisingEdge(self.dut.clk)
        self.cycles += 1

        q_pop = int(self.dut.q_pop.value)
        o_valid = int(self.dut.o_valid.value)
        o_data = unpack_bits(int(self.dut.o_data.value), P, 8)
        o_first = int(self.dut.o_first.value)
        o_last = int(self.dut.o_last.value)
        o_flow = unpack_bits(int(self.dut.o_flow.value), P, 3)
        start_valid = int(self.dut.start_valid.value)
        start_out = int(self.dut.start_out.value)
        start_seq = int(self.dut.start_seq.value)
        start_len = int(self.dut.start_len.value)

        # 1. Check pop validity and consume input queues.
        popped_byte = {}
        for i in range(P):
            if (q_pop >> i) & 1:
                assert (qv >> i) & 1, f"Popped empty/refilling queue {i} on cycle {self.cycles}"
                assert self.in_enables[i], f"Popped disabled input {i}"
                byte = self.queues[i].popleft()
                popped_byte[i] = byte
                self.popped[self.in_flows[i]].append(byte)
                if not self.queues[i]:
                    self.head_valid[i] = False
                    self.refill_stall[i] = 0
                elif refill_after_pop is not None and refill_after_pop[i] > 0:
                    self.head_valid[i] = False
                    self.refill_stall[i] = refill_after_pop[i]
                else:
                    self.head_valid[i] = True
                    self.refill_stall[i] = 0
            elif self.queues[i] and not self.head_valid[i] and self.refill_stall[i] > 0:
                self.refill_stall[i] -= 1

        # Bytes available for any new grant on this cycle (after finishing chunk's pop).
        avail_at_grant = [len(self.queues[i]) for i in range(P)]

        # 2. Check per-flow lock exclusivity across all locked outputs (including paused).
        locked_set = set()
        for o in range(P):
            if self.locked_flow[o] is not None:
                assert self.locked_flow[o] not in locked_set, (
                    f"Lock exclusivity violated for flow {self.locked_flow[o]} at cycle {self.cycles}"
                )
                locked_set.add(self.locked_flow[o])

        for o in range(P):
            v = (o_valid >> o) & 1
            r = (o_ready_mask >> o) & 1
            first = (o_first >> o) & 1
            last = (o_last >> o) & 1
            fl = o_flow[o]
            dt = o_data[o]

            if not v:
                assert first == 0, f"o_first asserted without o_valid on output {o}"
                assert last == 0, f"o_last asserted without o_valid on output {o}"
                assert self.prev_stalled[o] is None, f"Stalled output {o} dropped o_valid"
                if self.locked_flow[o] is not None:
                    # Active chunk paused due to q_valid == 0 refill latency.
                    p = self.flow_to_port(self.locked_flow[o])
                    assert not ((qv >> p) & 1), (
                        f"Output {o} dropped o_valid while port {p} had q_valid=1"
                    )
                    self.refill_pauses += 1
                continue

            assert self.locked_flow[o] == fl, (
                f"Output {o} drove flow {fl}, expected locked flow {self.locked_flow[o]}"
            )

            # Check AXI-stream stability across backpressure stalls.
            if self.prev_stalled[o] is not None:
                p_dt, p_first, p_last, p_fl = self.prev_stalled[o]
                assert (dt, first, last, fl) == (p_dt, p_first, p_last, p_fl), (
                    f"Output {o} changed while stalled: {(dt, first, last, fl)} vs "
                    f"{(p_dt, p_first, p_last, p_fl)}"
                )

            if not r:
                self.prev_stalled[o] = (dt, first, last, fl)
                continue

            self.prev_stalled[o] = None
            self.per_out_bytes[o] += 1

            # Direct provenance: fired byte must equal the byte popped from its flow's port.
            p = self.flow_to_port(fl)
            assert p in popped_byte and popped_byte[p] == dt, (
                f"Provenance mismatch on output {o} flow {fl} port {p}: "
                f"o_data={dt}, popped={popped_byte.get(p)}"
            )

            # 3. Check exact chunk length == start_len, no early close, and latched seq order.
            cur = self.active_chunk[o]
            if cur is None:
                assert first == 1, f"Output {o} started chunk without o_first"
                assert (self.elig_masks[o] >> fl) & 1, (
                    f"Output {o} carried ineligible flow {fl}"
                )
                latched = self.latched_start[o]
                assert latched is not None, f"Output {o} started chunk without prior start_valid pulse"
                self.latched_start[o] = None
                sq, slen, g_fl = latched
                assert fl == g_fl, f"Output {o} flow {fl} != granted flow {g_fl}"
                assert sq == self.expected_chunk_seq[fl], (
                    f"Flow {fl} seq mismatch: got {sq}, expected {self.expected_chunk_seq[fl]}"
                )
                self.expected_chunk_seq[fl] = (self.expected_chunk_seq[fl] + 1) & 0xFFF
                cur = [fl, sq, slen, [dt]]
                self.active_chunk[o] = cur
            else:
                assert first == 0, f"Output {o} asserted o_first mid-chunk"
                assert fl == cur[0], (
                    f"Output {o} changed flow mid-chunk: {fl} vs {cur[0]}"
                )
                cur[3].append(dt)

            assert len(cur[3]) <= cur[2], (
                f"Chunk len {len(cur[3])} exceeded start_len {cur[2]}"
            )
            if len(cur[3]) < cur[2]:
                assert last == 0, (
                    f"Output {o} closed chunk early at {len(cur[3])} < start_len {cur[2]}"
                )
            else:
                assert last == 1, (
                    f"Output {o} missing o_last on byte {len(cur[3])} == start_len {cur[2]}"
                )

            if last:
                assert len(cur[3]) == cur[2]
                self.received[fl].extend(cur[3])
                self.chunk_count[fl] += 1
                self.per_out_chunks[o] += 1
                self.active_chunk[o] = None
                self.locked_flow[o] = None

        # 4. Latch shared start_valid/start_out/start_seq/start_len pulse on grant clock.
        granted_out = None
        if start_valid:
            assert 0 <= start_out < P, f"Invalid start_out {start_out}"
            assert self.latched_start[start_out] is None, (
                f"Output {start_out} received second start_valid before previous chunk started"
            )
            assert self.active_chunk[start_out] is None, (
                f"Output {start_out} received start_valid while active chunk not finished"
            )
            assert 1 <= start_len <= 32, f"Invalid start_len {start_len}"
            granted_out = start_out

        await FallingEdge(self.dut.clk)

        # Verify granted flow, exact start_len = min(avail, chunk_max, deficit), and seq increment.
        if granted_out is not None:
            o_flow_post = unpack_bits(int(self.dut.o_flow.value), P, 3)
            g_fl = o_flow_post[granted_out]
            g_port = self.flow_to_port(g_fl)
            assert g_fl not in [f for f in self.locked_flow if f is not None], (
                f"Granted flow {g_fl} already locked on another output"
            )
            assert start_seq == self.expected_seq[g_fl], (
                f"Grant start_seq mismatch for flow {g_fl}: got {start_seq}, expected {self.expected_seq[g_fl]}"
            )
            self.expected_seq[g_fl] = (self.expected_seq[g_fl] + 1) & 0xFFF

            c_lim = 1 if self.chunk_max == 0 else min(32, self.chunk_max)
            assert self.weights[g_fl] > 0, f"Granted zero-weight flow {g_fl}"
            eff_def = self.def_u[g_port] if self.def_u[g_port] > 0 else self.weights[g_fl]
            avail = avail_at_grant[g_port]
            assert avail >= 1, f"Granted port {g_port} with avail=0"
            exp_len = min(avail, c_lim, eff_def)
            assert start_len == exp_len, (
                f"start_len mismatch on out {granted_out} port {g_port} flow {g_fl}: "
                f"hw={start_len} exp={exp_len} (avail={avail}, cmax={c_lim}, eff_def={eff_def})"
            )
            self.def_u[g_port] = eff_def - exp_len
            if start_len < c_lim:
                self.short_chunks += 1

            self.latched_start[granted_out] = (start_seq, start_len, g_fl)
            self.locked_flow[granted_out] = g_fl

        # 5. Check live per-flow telemetry (16-bit wrapping sent_bytes, 12-bit seq).
        sent_hw = unpack_bits(int(self.dut.sent_bytes.value), F, 16)
        seq_hw = unpack_bits(int(self.dut.seq.value), F, 12)
        for f in range(F):
            in_flight = 0
            for o in range(P):
                if self.active_chunk[o] is not None and self.active_chunk[o][0] == f:
                    in_flight += len(self.active_chunk[o][3])
            expected_sent = (len(self.received[f]) + in_flight) & 0xFFFF
            assert sent_hw[f] == expected_sent, (
                f"Flow {f} sent_bytes mismatch: hw={sent_hw[f]} exp={expected_sent}"
            )
            assert seq_hw[f] == self.expected_seq[f], (
                f"Flow {f} seq telemetry mismatch: hw={seq_hw[f]} exp={self.expected_seq[f]}"
            )

    async def drain(self, max_cycles=4000):
        for _ in range(max_cycles):
            empty = all(len(q) == 0 for q in self.queues)
            idle = int(self.dut.o_valid.value) == 0
            if (empty and idle and all(c is None for c in self.active_chunk)
                    and all(s is None for s in self.latched_start)):
                break
            await self.step(0x3F)
        assert all(len(q) == 0 for q in self.queues), "Queues did not drain"
        assert int(self.dut.o_valid.value) == 0, "Outputs did not go idle"
        assert all(c is None for c in self.active_chunk), "Output stuck mid-chunk"
        assert all(s is None for s in self.latched_start), "Unconsumed start_valid latch"
        assert all(lf is None for lf in self.locked_flow), "Output still locked after drain"
        for f in range(F):
            assert self.popped[f] == self.pushed[f], f"Flow {f} pop mismatch"
            assert self.received[f] == self.pushed[f], (
                f"Flow {f} order/completeness mismatch: got {len(self.received[f])}, pushed {len(self.pushed[f])}"
            )


def assert_weight_shares(counts, weights, tol=0.10, label=""):
    active = [f for f, w in enumerate(weights) if w > 0]
    total_w = sum(weights[f] for f in active)
    total_b = sum(counts[f] for f in active)
    assert total_b > 0, f"{label}: zero bytes sent"
    for f in active:
        exp = weights[f] / total_w
        got = counts[f] / total_b
        rel = abs(got - exp) / exp
        assert rel <= tol, (
            f"{label} flow {f}: share {got:.4f} vs expected {exp:.4f} "
            f"(rel err {rel:.3f} > {tol}, counts={[counts[i] for i in active]})"
        )


@cocotb.test()
async def five_to_one_drr_weights(dut):
    """5->1 oversubscribed mux: 1 B/clk throughput and weight shares within 10%."""
    rng = Random(101)
    weights = [10, 20, 30, 40, 50, 0, 0, 0]
    h = DispatchHarness(
        dut,
        in_flows=[0, 1, 2, 3, 4, 5],
        in_enables=[1, 1, 1, 1, 1, 0],
        elig_masks=[0b0001_1111, 0, 0, 0, 0, 0],
        weights=weights,
        chunk_max=16,
    )
    await h.reset()

    cycles = 3000
    for _ in range(cycles):
        for p in range(5):
            target = 300 if p == 4 else 20
            while len(h.queues[p]) < target:
                h.push_port(p, rng.getrandbits(8))
        await h.step(0b000001)

    sent_now = unpack_bits(int(dut.sent_bytes.value), F, 16)
    # 1-cycle initial grant, then 1 B/clk continuously across back-to-back chunks.
    assert sum(sent_now[:5]) >= cycles - 2, f"Throughput drop: {sum(sent_now[:5])} / {cycles}"
    assert_weight_shares(sent_now, weights, tol=0.10, label="5->1")

    await h.drain()
    dut._log.info("5->1 DRR counts=%s (sum=%d/%d)", sent_now[:5], sum(sent_now[:5]), cycles)


@cocotb.test()
async def small_weights_and_chunk_max_one(dut):
    """DRR with weight < chunk_max (1..16 vs 32), chunk_max=1, and 6-out 1 B/clk in-flight."""
    rng = Random(202)
    weights = [1, 2, 4, 8, 16, 0, 0, 0]
    h = DispatchHarness(
        dut,
        in_flows=[0, 1, 2, 3, 4, 5],
        in_enables=[1, 1, 1, 1, 1, 0],
        elig_masks=[0b0001_1111, 0, 0, 0, 0, 0],
        weights=weights,
        chunk_max=32,
    )
    await h.reset()

    cycles = 12000
    for _ in range(cycles):
        for p in range(5):
            while len(h.queues[p]) < 8:
                h.push_port(p, rng.getrandbits(8))
        await h.step(0b000001)

    sent_now = unpack_bits(int(dut.sent_bytes.value), F, 16)
    assert sum(sent_now[:5]) >= cycles - 2, f"Throughput drop: {sum(sent_now[:5])} / {cycles}"
    assert_weight_shares(sent_now, weights, tol=0.10, label="small-weights")
    await h.drain()

    # Single-grant chunk_max=1 across 6 outputs: 1 grant/clk shared fairly by rotating out_rr.
    h.in_enables = [1] * P
    h.elig_masks = [1 << o for o in range(P)]
    h.weights = [8] * F
    h.chunk_max = 1
    before = list(h.per_out_bytes)
    run_c = 240
    for _ in range(run_c):
        for p in range(P):
            while len(h.queues[p]) < 4:
                h.push_port(p, rng.getrandbits(8))
        await h.step(0x3F)
    deltas_c1 = [h.per_out_bytes[o] - before[o] for o in range(P)]
    assert sum(deltas_c1) >= run_c - 2, f"chunk_max=1 total grant drop: {deltas_c1}"
    assert min(deltas_c1) >= (run_c // P) - 2, f"chunk_max=1 unfair rotation: {deltas_c1}"
    await h.drain()

    # 6 outputs in parallel with chunks in flight (chunk_max=16): ~1 B/clk per output.
    h.weights = [32] * F
    h.chunk_max = 16
    before = list(h.per_out_bytes)
    run_c = 240
    for _ in range(run_c):
        for p in range(P):
            while len(h.queues[p]) < 20:
                h.push_port(p, rng.getrandbits(8))
        await h.step(0x3F)
    deltas_c16 = [h.per_out_bytes[o] - before[o] for o in range(P)]
    assert all(d >= run_c - P - 2 for d in deltas_c16), (
        f"6-out in-flight 1 B/clk drop: {deltas_c16}"
    )
    await h.drain()
    dut._log.info("small weights=%s, chunk_max=1 per-out=%s, 6-out cmax=16=%s",
                  sent_now[:5], deltas_c1, deltas_c16)


@cocotb.test()
async def one_to_five_split(dut):
    """1->5 split: one input flow stripes across 5 slow outputs with q_count-bounded chunks and refill pauses."""
    rng = Random(303)
    h = DispatchHarness(
        dut,
        in_flows=[2, 0, 1, 3, 4, 5],
        in_enables=[1, 0, 0, 0, 0, 0],
        elig_masks=[1 << 2, 1 << 2, 1 << 2, 1 << 2, 1 << 2, 0],
        weights=[0, 0, 32, 0, 0, 0, 0, 0],
        chunk_max=12,
    )
    await h.reset()

    # Bursty arrivals of 1..20 bytes fix short chunks from q_count; refill pauses test no early close.
    for cyc in range(2500):
        if cyc % 17 == 0 and len(h.queues[0]) < 20:
            burst = rng.randint(1, 20)
            init_gap = 1 if rng.random() < 0.25 else 0
            for _ in range(burst):
                h.push_port(0, rng.getrandbits(8), initial_refill=init_gap)
        ready = 0
        for o in range(5):
            if rng.random() < 0.35:
                ready |= 1 << o
        refill = [1 if rng.random() < 0.20 else 0] + [0] * (P - 1)
        await h.step(ready, refill_after_pop=refill)

    await h.drain()
    used_outputs = sum(1 for o in range(5) if h.per_out_chunks[o] > 0)
    assert used_outputs == 5, f"Expected all 5 outputs used in 1->5, got {h.per_out_chunks[:5]}"
    assert h.per_out_chunks[5] == 0
    assert h.chunk_count[2] > 50
    assert h.short_chunks > 20, f"Expected q_count-bounded short chunks, got {h.short_chunks}"
    assert h.refill_pauses > 20, f"Expected mid-chunk refill pauses, got {h.refill_pauses}"
    dut._log.info("1->5 split: %d bytes across %d chunks (short=%d, refill_pauses=%d), per_out=%s",
                  len(h.received[2]), h.chunk_count[2], h.short_chunks,
                  h.refill_pauses, h.per_out_chunks[:5])


@cocotb.test()
async def oversubscribed_start_stop(dut):
    """Oversubscribed 6->2 mix where flows start and stop; capacity follows weights."""
    rng = Random(404)
    weights = [15, 30, 45, 60, 20, 40, 0, 0]
    h = DispatchHarness(
        dut,
        in_flows=[0, 1, 2, 3, 4, 5],
        in_enables=[1] * P,
        elig_masks=[0b0011_1111, 0b0011_1111, 0, 0, 0, 0],
        weights=weights,
        chunk_max=16,
    )
    await h.reset()

    async def run_phase(active_ports, cycles, label):
        start = unpack_bits(int(dut.sent_bytes.value), F, 16)
        for _ in range(cycles):
            for p in active_ports:
                while len(h.queues[p]) < 20:
                    h.push_port(p, rng.getrandbits(8))
            await h.step(0b000011)
        end = unpack_bits(int(dut.sent_bytes.value), F, 16)
        delta = [(end[f] - start[f]) & 0xFFFF for f in range(F)]
        # Both outputs should stay saturated (~2 B/clk).
        total = sum(delta[p] for p in active_ports)
        assert total >= 2 * cycles - 60, f"{label} under-utilized: {total} / {2 * cycles}"
        phase_w = [weights[f] if f in active_ports else 0 for f in range(F)]
        assert_weight_shares(delta, phase_w, tol=0.10, label=label)
        dut._log.info("%s: deltas=%s", label, [delta[p] for p in range(6)])

    await run_phase([0, 1, 2], 1500, "phase1-012")
    await run_phase([0, 1, 2, 3, 4, 5], 2000, "phase2-all6")
    # Let stopped flows 0, 2, 4 drain first so phase 3 measures pure 1, 3, 5 sharing.
    for _ in range(40):
        for p in (1, 3, 5):
            while len(h.queues[p]) < 20:
                h.push_port(p, rng.getrandbits(8))
        await h.step(0b000011)
    await run_phase([1, 3, 5], 1500, "phase3-135")
    await run_phase([0, 1, 2, 3, 4, 5], 2000, "phase4-resumed")

    await h.drain()


@cocotb.test()
async def random_stress_and_pause(dut):
    """Randomized 6x6 crossbar, random eligibility/weights/ready, pauses, and mid-chunk refill gaps."""
    rng = Random(505)
    for trial, cmax in enumerate((1, 3, 7, 16, 32)):
        flow_ids = list(range(F))
        rng.shuffle(flow_ids)
        in_flows = flow_ids[:P]
        weights = [rng.randint(1, 255) for _ in range(F)]

        elig = [0] * P
        for fl in in_flows:
            elig[rng.randrange(P)] |= 1 << fl
        for o in range(P):
            for fl in in_flows:
                if rng.random() < 0.45:
                    elig[o] |= 1 << fl

        h = DispatchHarness(dut, in_flows, [1] * P, elig, weights, cmax)
        await h.reset()

        paused_flow = in_flows[0]
        saved_w = weights[paused_flow]

        for cyc in range(800):
            if cyc == 250:
                h.weights[paused_flow] = 0
            elif cyc == 450:
                h.weights[paused_flow] = saved_w

            for p in range(P):
                if rng.random() < 0.45 and len(h.queues[p]) < 40:
                    init_gap = rng.randint(0, 2) if rng.random() < 0.25 else 0
                    for _ in range(rng.randint(1, 6)):
                        h.push_port(p, rng.getrandbits(8), initial_refill=init_gap)

            ready = rng.getrandbits(P)
            refill = [rng.randint(1, 2) if rng.random() < 0.25 else 0 for _ in range(P)]
            await h.step(ready, refill_after_pop=refill)

        h.weights[paused_flow] = saved_w
        await h.drain()
        assert h.refill_pauses > 0, f"Trial {trial} did not exercise refill pauses"
        dut._log.info("random trial %d (chunk_max=%d): total_bytes=%d, refill_pauses=%d",
                      trial, cmax, sum(len(r) for r in h.received), h.refill_pauses)
