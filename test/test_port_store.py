"""Shared program store and queue. Engine accesses are never delayed and the
queue loses, duplicates or reorders nothing, under random engine traffic."""
from random import Random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

BASE, DEPTH = 64, 256


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    for name in ("fetch", "store", "push", "pop", "mark", "commit", "rollback",
                 "address", "store_data", "push_data"):
        getattr(dut, name).value = 0
    dut.rst_n.value = 0
    await RisingEdge(dut.clk)
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1


@cocotb.test()
async def engine_priority_and_queue_order(dut):
    await setup(dut)
    rng = Random(1)
    program = {a: rng.getrandbits(16) for a in range(BASE)}
    for a, w in program.items():
        dut.store.value, dut.address.value, dut.store_data.value = 1, a, w
        await FallingEdge(dut.clk)
    dut.store.value = 0
    total = 0
    for fetch_rate, push_rate, pop_rate in ((0.0, 1.0, 1.0), (0.5, 0.5, 0.5), (0.9, 0.3, 0.3),
                                            (0.95, 1.0, 0.1), (0.3, 0.1, 1.0), (1.0, 1.0, 1.0)):
        sent, got = [], []
        last = None       # word the engine must see
        for cycle in range(6000):
            fetch = rng.random() < fetch_rate
            address = rng.randrange(BASE)
            push = rng.random() < push_rate
            value = rng.getrandbits(8)
            pop = rng.random() < pop_rate
            dut.fetch.value, dut.address.value = int(fetch), address
            dut.push.value, dut.push_data.value, dut.pop.value = int(push), value, int(pop)
            await RisingEdge(dut.clk)
            # Handshakes are judged on the values present at this edge.
            if push and int(dut.push_ready.value):
                sent.append(value)
            if pop and int(dut.head_valid.value):
                got.append(int(dut.head.value))
            await FallingEdge(dut.clk)
            # The registered output shows a fetched word right after its edge.
            if fetch:
                last = program[address]
            if last is not None:
                assert int(dut.instruction.value) == last, (fetch_rate, cycle)
        # Drain with the engine idle.
        dut.fetch.value = dut.push.value = 0
        dut.pop.value = 1
        for _ in range(3 * 400):
            await RisingEdge(dut.clk)
            if int(dut.head_valid.value):
                got.append(int(dut.head.value))
            await FallingEdge(dut.clk)
        assert got == sent, (fetch_rate, len(sent), len(got))
        total += len(sent)
        if fetch_rate == 0.0:
            # Idle engine: one byte in and one out per two clocks. RMII needs
            # one byte per four clocks in each direction.
            assert len(sent) >= 2900, len(sent)
        if fetch_rate == 1.0:
            # A fetch every clock starves the queue by design.
            assert len(sent) <= 2
        dut._log.info("fetch %.2f push %.2f pop %.2f: %d bytes in order, instruction never disturbed",
                      fetch_rate, push_rate, pop_rate, len(sent))


@cocotb.test()
async def mark_commit_rollback(dut):
    """Speculative mark/commit/rollback: reader never sees uncommitted bytes,
    concurrent pops and engine fetches preserve order across ring wraps."""
    await setup(dut)
    rng = Random(42)
    program = {a: rng.getrandbits(16) for a in range(BASE)}
    for a, w in program.items():
        dut.store.value, dut.address.value, dut.store_data.value = 1, a, w
        await FallingEdge(dut.clk)
    dut.store.value = 0

    # 1. Directed check: uncommitted bytes stay invisible to reader until commit,
    #    and rollback discards them completely.
    dut.mark.value = 1
    await FallingEdge(dut.clk)
    dut.mark.value = 0
    for b in (0xAA, 0xBB, 0xCC, 0xDD, 0xEE):
        dut.push.value, dut.push_data.value = 1, b
        while True:
            await RisingEdge(dut.clk)
            ok = int(dut.push_ready.value)
            assert int(dut.head_valid.value) == 0, "reader saw uncommitted byte"
            assert int(dut.stored.value) == 0, "stored exposed uncommitted byte"
            await FallingEdge(dut.clk)
            if ok:
                break
    dut.push.value = 0
    for _ in range(8):
        await RisingEdge(dut.clk)
        assert int(dut.head_valid.value) == 0
        assert int(dut.stored.value) == 0
        await FallingEdge(dut.clk)
    assert int(dut.used.value) == 5

    # Rollback discards all 5 bytes.
    dut.rollback.value = 1
    await FallingEdge(dut.clk)
    dut.rollback.value = 0
    for _ in range(4):
        await RisingEdge(dut.clk)
        assert int(dut.head_valid.value) == 0
        assert int(dut.stored.value) == 0
        assert int(dut.used.value) == 0
        await FallingEdge(dut.clk)

    # 2. Randomized stress: mix direct committed pushes, marked chunks that
    #    commit or roll back (including 0-byte rollback and staged-on-edge),
    #    concurrent reader pops, and engine fetches across >1000 bytes (wraps).
    committed, got = [], []
    last = None

    async def step(*, fetch_rate, pop_rate, push=0, push_data=0,
                   mark=0, commit=0, rollback=0):
        nonlocal last
        fetch = rng.random() < fetch_rate
        address = rng.randrange(BASE)
        pop = rng.random() < pop_rate
        dut.fetch.value, dut.address.value = int(fetch), address
        dut.push.value, dut.push_data.value = push, push_data
        dut.mark.value, dut.commit.value, dut.rollback.value = mark, commit, rollback
        dut.pop.value = int(pop)
        await RisingEdge(dut.clk)
        accepted = bool(push and int(dut.push_ready.value))
        # Pre-edge check: reader must never see more bytes than have been committed.
        outstanding = len(committed) - len(got)
        assert int(dut.stored.value) <= outstanding, (int(dut.stored.value), outstanding)
        if outstanding == 0:
            assert int(dut.head_valid.value) == 0, "head_valid with 0 committed bytes"
        if pop and int(dut.head_valid.value):
            got.append(int(dut.head.value))
        await FallingEdge(dut.clk)
        if fetch:
            last = program[address]
        if last is not None:
            assert int(dut.instruction.value) == last
        return accepted

    for trial in range(120):
        fetch_rate = 0.0 if trial < 20 else 0.65
        pop_rate = 0.45 if trial % 3 else 0.9

        # Occasionally push 1-2 normal committed bytes right before mark
        # (exercises mark while a pre-mark committed byte is still in stage).
        if rng.random() < 0.35:
            for _ in range(rng.randint(1, 2)):
                val = rng.getrandbits(8)
                while not await step(fetch_rate=fetch_rate, pop_rate=pop_rate,
                                     push=1, push_data=val):
                    pass
                committed.append(val)

        # Start marked region (sometimes on same cycle as first push).
        chunk_len = rng.randint(0, 32)
        chunk = [rng.getrandbits(8) for _ in range(chunk_len)]
        do_commit = rng.random() < 0.55

        if chunk and rng.random() < 0.3:
            # Mark on the same cycle as the first push if push_ready; otherwise mark alone.
            accepted = await step(fetch_rate=fetch_rate, pop_rate=pop_rate,
                                  mark=1, push=1, push_data=chunk[0])
            idx = 1 if accepted else 0
        else:
            await step(fetch_rate=fetch_rate, pop_rate=pop_rate, mark=1)
            idx = 0

        while idx < len(chunk):
            if await step(fetch_rate=fetch_rate, pop_rate=pop_rate,
                          push=1, push_data=chunk[idx]):
                idx += 1

        # Optionally wait 0-2 idle cycles before commit/rollback so we hit both
        # staged-in-flight and already-spilled cases.
        for _ in range(rng.randint(0, 2)):
            await step(fetch_rate=fetch_rate, pop_rate=pop_rate)

        if do_commit:
            await step(fetch_rate=fetch_rate, pop_rate=pop_rate, commit=1)
            committed.extend(chunk)
        else:
            await step(fetch_rate=fetch_rate, pop_rate=pop_rate, rollback=1)

    # Drain remaining committed bytes with engine idle.
    for name in ("fetch", "push", "mark", "commit", "rollback"):
        getattr(dut, name).value = 0
    dut.pop.value = 1
    for _ in range(3 * 400):
        await RisingEdge(dut.clk)
        if int(dut.head_valid.value):
            got.append(int(dut.head.value))
        await FallingEdge(dut.clk)
    assert got == committed, (len(got), len(committed))
    assert int(dut.stored.value) == 0 and int(dut.used.value) == 0
    dut._log.info("mark_commit_rollback: %d committed bytes exact across 120 trials", len(committed))
