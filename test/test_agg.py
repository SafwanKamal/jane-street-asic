"""End-to-end aggregator: pins only, host commands over the 2-pin UART.

Three UART inputs on ports 0-2 feed flows 0-2. Ports 3-5 are framed or raw
synchronous outputs. A software model decodes every output pin waveform,
checks framing CRCs, reassembles each flow by sequence number and compares
it with what was sent.
"""
from binascii import crc_hqx
import os
from pathlib import Path
from random import Random
import re

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer

from examples.uart.receiver import receive_stream
from live.agg_host import AggHost
from programs import assemble, loop, sense, sync_tx

# Host UART divider: clk/8 in RTL for speed, the silicon default of 50 on gates.
DIV = int(os.environ.get("AGG_HOST_DIV", "8"))
# Mapped netlists need not keep internal names, so tools/agg_gates.py observes pins only.
GATES = os.environ.get("AGG_GATES") == "1"
HZ = 50_000_000


class PinBus:
    """Shared ui_in driver so host UART (bit 7) and port inputs never clobber each other."""
    def __init__(self, dut):
        self.dut = dut
        self.ui = 0xFF
        dut.ui_in.value = 0xFF

    def set(self, bit_idx, value):
        if value:
            self.ui |= 1 << bit_idx
        else:
            self.ui &= ~(1 << bit_idx)
        self.dut.ui_in.value = self.ui


class SimTransport:
    """Bit-bangs host frames on ui[7] and collects the reply from uo[7]."""
    def __init__(self, dut, bus=None):
        self.dut = dut
        self.bus = bus
        self.on_tx_done = None

    async def exchange(self, request):
        rx = cocotb.start_soon(self._recv_frame(len(request) * 10 * DIV + 20000))
        for byte in request:
            for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
                if self.bus is not None:
                    self.bus.set(7, bit)
                else:
                    ui = int(self.dut.ui_in.value) & 0x7F
                    self.dut.ui_in.value = ui | bit << 7
                for _ in range(DIV):
                    await FallingEdge(self.dut.clk)
        if self.on_tx_done is not None:
            self.on_tx_done()
        return await rx

    async def _recv_byte(self, timeout):
        for _ in range(timeout):
            await FallingEdge(self.dut.clk)
            if int(self.dut.uo_out.value) >> 7 == 0:
                break
        else:
            raise AssertionError("host reply timeout")
        for _ in range(DIV // 2 - 1):
            await FallingEdge(self.dut.clk)
        value = 0
        for i in range(8):
            for _ in range(DIV):
                await FallingEdge(self.dut.clk)
            value |= (int(self.dut.uo_out.value) >> 7 & 1) << i
        for _ in range(DIV):
            await FallingEdge(self.dut.clk)
        return value

    async def _recv_frame(self, timeout):
        head = bytes([await self._recv_byte(timeout) for _ in range(5)])
        rest = bytes([await self._recv_byte(timeout) for _ in range(head[4] + 2)])
        return head + rest


class Host(AggHost):
    """AggHost with awaitable commands for the simulator."""
    async def command(self, opcode, payload=b"", *, bad_crc=False):
        from live.protocol import packet, parse
        self.tag = (self.tag + 1) & 0xFF
        return parse(await self.transport.exchange(packet(self.tag, opcode, payload)), self.tag)

    async def write(self, addr, data):
        data = bytes(data)
        for i in range(0, len(data), 4):
            await self.command(1, bytes([(addr + i) & 255]) + data[i:i + 4])

    async def read(self, addr, n):
        return await self.command(2, bytes([addr, n]))


async def start(dut):
    dut.ui_in.value = 0xFF          # UART lines and host RX idle high
    dut.uio_in.value = 0
    dut.ena.value = 1
    dut.rst_n.value = 0
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start(start_high=False))
    for _ in range(4):
        await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    for _ in range(4):
        await FallingEdge(dut.clk)


async def load(host, port, image, *, streaming=False, inactive=False):
    ctl = (0x10 if inactive else 0x00) | (2 if streaming else 1)
    await host.write(0x38 + port, [ctl])
    for i in range(0, len(image), 4):
        await host.write(0xA0 + 8 * port, image[i:i + 4])


def receive_stream_msb(baud, hz=HZ, *, qualify=False):
    """Streaming 8N1 UART receiver identical to receive_stream, sampling MSB-first."""
    centers = [1 + ((2 * i + 1) * hz - 2 * baud) // (2 * baud) for i in range(10)]
    centers[9] = min(centers[9], 10 * hz // baud - 4)
    words = [sense("wait", 1024, bit=1)] if qualify else []
    target = len(words)
    words.append(sense("wait", 1024))
    words.append(sense("delay", centers[0] - 1))
    for i, (left, right) in enumerate(zip(centers, centers[1:])):
        words.append(sense("expect" if i == 0 else "sample", right - left,
                           bit=0 if i == 0 else 1))
    words.append(sense("expect", 1, bit=1))
    words.append(loop(target))
    return assemble(words)


def uart_levels(payload, period, *, msb=False):
    bit_order = range(7, -1, -1) if msb else range(8)
    for byte in payload:
        for bit in (0, *((byte >> i) & 1 for i in bit_order), 1):
            yield from [bit] * period


def bit_reverse(byte):
    return int(f"{byte:08b}"[::-1], 2)


async def read_u32(host, addr):
    return int.from_bytes(await host.read(addr, 4), "little")


class SyncDecoder:
    """Decode sync_tx output: pins {select_n, clock, data} on uo, uio, ext."""
    def __init__(self):
        self.bytes, self.bits, self.last = [], None, (1, 0)

    def step_clock(self, sck, mosi):
        """Frame bytes as groups of eight rising clock edges."""
        if sck and not self.last[1]:
            self.bits = (self.bits or []) + [mosi]
            if len(self.bits) == 8:
                self.bytes.append(int("".join(map(str, self.bits)), 2))
                self.bits = []
        self.last = (0, sck)

    def step(self, cs, sck, mosi):
        pcs, psck = self.last
        if pcs and not cs:
            self.bits = []
        elif not cs and sck and not psck and self.bits is not None:
            self.bits.append(mosi)
        elif cs and not pcs and self.bits is not None:
            assert len(self.bits) == 8, self.bits
            self.bytes.append(int("".join(map(str, self.bits)), 2))
            self.bits = None
        self.last = (cs, sck)


def deframe(data):
    """Split a framed output byte stream into (flow, seq, payload) chunks."""
    chunks, i = [], 0
    while i < len(data):
        if len(data) - i < 5:
            raise AssertionError(f"truncated header at {i}")
        h0, h1, h2 = data[i:i + 3]
        n = (h0 & 31) + 1
        end = i + 3 + n
        body = bytes(data[i:end])
        crc = data[end] | data[end + 1] << 8
        assert crc_hqx(body, 0xffff) == crc, f"chunk CRC at {i}"
        chunks.append((h0 >> 5, h1 | (h2 >> 4) << 8, bytes(data[i + 3:end])))
        i = end + 2
    return chunks


def make_chunk(flow, seq, payload, *, flags=0, bad_crc=False, corrupt_payload_idx=None):
    """Build a framed chunk matching docs/aggregator-regs.md."""
    assert 1 <= len(payload) <= 32
    hdr = bytes([
        (flow << 5) | (len(payload) - 1),
        seq & 0xFF,
        ((seq >> 8) & 0x0F) << 4 | (flags & 0x0F),
    ])
    body = bytearray(hdr + bytes(payload))
    crc = crc_hqx(bytes(body), 0xFFFF)
    if bad_crc:
        crc ^= 0x0001
    if corrupt_payload_idx is not None:
        body[3 + corrupt_payload_idx] ^= 0x80
    return bytes(body) + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


async def bring_up(dut, *, period, outputs, eligible, weights, chunk_max, sent, rx_framed=0):
    """Inputs on ports 0..len(sent)-1 (flow = port), framed outputs given."""
    await start(dut)
    host = Host(SimTransport(dut))
    assert await host.read(0xF0, 4) == b"AGG1"
    if rx_framed:
        await host.write(0x29, [rx_framed])
    rx = receive_stream(HZ // period, qualify=False).image
    for p in range(len(sent)):
        await load(host, p, rx, streaming=True)
        await host.write(0x10 + p, [0x80 | 0x20 | (p << 2) | 1])
    for p in outputs:
        await load(host, p, sync_tx(2))
        # Clock on uio[p]: keep it driven between bytes.
        await host.write(0x00 + p, [0x08])
        await host.write(0x18 + p, [eligible[p]])
    await host.write(0x28, [chunk_max])
    for f, w in enumerate(weights):
        await host.write(0x20 + f, [w])
    for p in outputs:
        await host.write(0x10 + p, [0x80 | 3])
    return host


async def run_traffic(dut, period, sent, outputs, cycles, bus=None):
    """Drive UART inputs; with a PinBus, host commands may run concurrently on ui[7]."""
    lines = [iter([1] * 40 + list(uart_levels(s, period))) for s in sent]
    decoders = {p: SyncDecoder() for p in outputs}
    for _ in range(cycles):
        if bus is not None:
            for p, line in enumerate(lines):
                bus.ui = bus.ui & ~(1 << p) | next(line, 1) << p
            dut.ui_in.value = bus.ui
        else:
            ui = 0xFF
            for p, line in enumerate(lines):
                ui &= ~(1 << p)
                ui |= next(line, 1) << p
            dut.ui_in.value = ui
        await FallingEdge(dut.clk)
        uo, uio = int(dut.uo_out.value), int(dut.uio_out.value)
        for p, dec in decoders.items():
            # sync_tx: data on pins[0] -> uo[p], clock on pins[1] -> uio[p].
            # Without an extension select pin, frame each byte by 8 rises.
            dec.step_clock(uio >> p & 1, uo >> p & 1)
    return decoders


def check_host_receiver(lanes, sent):
    """Cross-check captured RTL bytes, including split reads and lane skew."""
    from live.agg_receive import AggReceiver, Data, reassemble as join_payloads
    rx = AggReceiver()
    for lane in lanes:
        rx.add_lane(lane)
    events = []
    for offset in range(0, max(map(len, lanes.values())), 7):
        for lane, data in reversed(list(lanes.items())):
            events.extend(rx.feed(lane, data[offset:offset + 7]))
    events.extend(rx.finish())
    errors = [e for e in events if not isinstance(e, Data)]
    assert not errors, errors[:3]
    assert join_payloads(events) == {(0, f): data for f, data in enumerate(sent)}


def reassemble(chunks):
    flows = {}
    for flow, seq, body in chunks:
        flows.setdefault(flow, []).append((seq, body))
    out = {}
    for flow, items in flows.items():
        items.sort()
        seqs = [s for s, _ in items]
        assert seqs == list(range(seqs[0], seqs[0] + len(seqs))), f"flow {flow} gap {seqs}"
        out[flow] = b"".join(b for _, b in items)
    return out


@cocotb.test()
async def three_to_three(dut):
    """3->3: UART inputs 0-2 at 5 MBd, framed outputs 3-5, output k carries flow k-3."""
    rng = Random(5)
    sent = [bytes(rng.randrange(256) for _ in range(40)) for _ in range(3)]
    outputs = (3, 4, 5)
    await bring_up(dut, period=10, outputs=outputs,
                   eligible={3: 0b001, 4: 0b010, 5: 0b100},
                   weights=[16, 16, 16], chunk_max=8, sent=sent)
    host = Host(SimTransport(dut))
    dut._log.info("roles %s", (await host.read(0x10, 6)).hex())
    dut._log.info("status %s", (await host.read(0x40, 6)).hex())
    decoders = await run_traffic(dut, 10, sent, outputs, 40 * 100 + 30000)
    dut._log.info("status after %s fill %s", (await host.read(0x40, 6)).hex(), (await host.read(0x48, 6)).hex())
    dut._log.info("sent %s seq %s", (await host.read(0x60, 6)).hex(), (await host.read(0x70, 6)).hex())
    for p in outputs:
        dut._log.info("port %d raw bytes %d", p, len(decoders[p].bytes))
    for p in outputs:
        chunks = deframe(decoders[p].bytes)
        flows = reassemble(chunks)
        assert set(flows) == {p - 3}, (p, set(flows))
        assert flows[p - 3] == sent[p - 3], (p, flows[p - 3].hex(), sent[p - 3].hex())
        dut._log.info("output %d: flow %d, %d chunks, %d bytes exact", p, p - 3,
                      len(chunks), len(flows[p - 3]))


@cocotb.test()
async def mid_stream_bank_swap(dut):
    """Stage MSB-first RX in inactive bank while streaming 5 MBd LSB-first, swap mid-stream, then roll back."""
    rng = Random(19)
    # Use only non-palindromic bytes so wrong bit-order decoding is always detectable.
    pool = [b for b in range(256) if bit_reverse(b) != b]
    period = 10  # 5 MBd at 50 MHz

    await start(dut)
    bus = PinBus(dut)
    transport = SimTransport(dut, bus=bus)
    host = Host(transport)
    assert await host.read(0xF0, 4) == b"AGG1"

    lsb_rx = receive_stream(HZ // period, qualify=False).image
    msb_rx = receive_stream_msb(HZ // period, qualify=False)
    await load(host, 0, lsb_rx, streaming=True)
    await host.write(0x10 + 0, [0x80 | 0x20 | 1])        # port 0: streaming RX, flow 0
    await load(host, 3, sync_tx(2))
    await host.write(0x00 + 3, [0x08])
    await host.write(0x18 + 3, [0b001])                  # port 3 carries flow 0
    await host.write(0x28, [8])
    await host.write(0x20 + 0, [16])
    await host.write(0x10 + 3, [0x80 | 3])               # port 3: framed output

    dec = SyncDecoder()
    stop_mon = False

    async def monitor():
        while not stop_mon:
            await FallingEdge(dut.clk)
            uo, uio = int(dut.uo_out.value), int(dut.uio_out.value)
            dec.step_clock(uio >> 3 & 1, uo >> 3 & 1)

    mon_task = cocotb.start_soon(monitor())

    async def send_byte(byte, *, msb=False):
        for level in uart_levels([byte], period, msb=msb):
            bus.set(0, level)
            await FallingEdge(dut.clk)

    # Stream LSB-first bytes continuously while the host stages MSB-first in bank 1
    # and issues the swap request mid-stream.
    pre_sent = []
    phase = "stream_pre"  # -> "wait_boundary" -> "pause"
    tx_done = False

    def mark_tx_done():
        nonlocal tx_done
        tx_done = True

    async def sender_pre():
        nonlocal phase
        # Align a few idle cycles then stream back-to-back 5 MBd bytes.
        for _ in range(40):
            bus.set(0, 1)
            await FallingEdge(dut.clk)
        while phase != "pause":
            b = rng.choice(pool)
            pre_sent.append(b)
            await send_byte(b, msb=False)
            if phase == "wait_boundary" and tx_done:
                # The swap request landed during the byte we just finished;
                # its LOOP boundary retired this byte and swapped banks.
                phase = "pause"
        bus.set(0, 1)

    pre_task = cocotb.start_soon(sender_pre())

    # Stage MSB-first receiver in the inactive bank while port 0 streams live traffic.
    await load(host, 0, msb_rx, streaming=True, inactive=True)
    st = (await host.read(0x38 + 0, 1))[0]
    assert (st & 0x01) == 0, f"expected active bank 0 before swap, got {st:#x}"
    assert (st & 0x18) == 0x18, f"expected stage_sel & stage_complete, got {st:#x}"
    assert (st & 0x60) == 0, f"unexpected fault/reject during staging: {st:#x}"

    # Align the swap request so its final stop bit lands mid-byte (~cycle 50 of a byte).
    # Wait until the sender is at the start of a byte, offset by 30 cycles, then send 0x04.
    n0 = len(pre_sent)
    while len(pre_sent) == n0:
        await FallingEdge(dut.clk)
    for _ in range(30):
        await FallingEdge(dut.clk)

    tx_done = False
    transport.on_tx_done = mark_tx_done
    phase = "wait_boundary"
    await host.write(0x38 + 0, [0x04])
    transport.on_tx_done = None
    await pre_task

    # Poll BANK_STATUS[0] for swap_done == 1 and active_bank == 1.
    for _ in range(4):
        st = (await host.read(0x38 + 0, 1))[0]
        if (st & 0x04) and not (st & 0x02):
            break
    assert (st & 0x07) == 0x05, f"expected bank=1, pending=0, swap_done=1, got {st:#x}"
    assert (st & 0x40) == 0, f"unexpected reject on swap: {st:#x}"
    dut._log.info("swapped bank 0 -> 1 after %d LSB-first bytes (status=%#x)", len(pre_sent), st)

    # Stream MSB-first bytes (decoded by bank 1), then trigger rollback SWAP (0x04)
    # mid-stream without re-staging and switch back to LSB-first with ZERO idle clocks
    # across the boundary byte.
    post_sent = []
    rollback_sent = [rng.choice(pool) for _ in range(20)]
    rb_phase = "stream_post"
    rb_tx_done = False

    def mark_rb_tx_done():
        nonlocal rb_tx_done
        rb_tx_done = True

    async def sender_post_and_rollback():
        nonlocal rb_phase
        while rb_phase != "done_post":
            b = rng.choice(pool)
            post_sent.append(b)
            await send_byte(b, msb=True)
            if rb_phase == "wait_rb" and rb_tx_done:
                rb_phase = "done_post"
        # Immediately switch back to LSB-first with zero gap after the boundary byte.
        for b in rollback_sent:
            await send_byte(b, msb=False)
        bus.set(0, 1)

    rb_task = cocotb.start_soon(sender_post_and_rollback())
    while len(post_sent) < 10:
        await FallingEdge(dut.clk)
    n1 = len(post_sent)
    while len(post_sent) == n1:
        await FallingEdge(dut.clk)
    for _ in range(30):
        await FallingEdge(dut.clk)

    rb_tx_done = False
    transport.on_tx_done = mark_rb_tx_done
    rb_phase = "wait_rb"
    await host.write(0x38 + 0, [0x04])
    transport.on_tx_done = None
    await rb_task

    st = (await host.read(0x38 + 0, 1))[0]
    assert (st & 0x07) == 0x04, f"expected rollback to bank=0, swap_done=1, got {st:#x}"
    assert (st & 0x40) == 0, f"unexpected reject on rollback: {st:#x}"
    dut._log.info("rolled back bank 1 -> 0 zero-gap after %d MSB-first bytes (status=%#x)",
                  len(post_sent), st)

    # Drain port 3 output.
    for _ in range(15000):
        await FallingEdge(dut.clk)
    stop_mon = True
    await mon_task

    chunks = deframe(dec.bytes)
    flows = reassemble(chunks)
    expected = bytes(pre_sent + post_sent + rollback_sent)
    assert flows[0] == expected, (
        f"stream mismatch: got {len(flows[0])} bytes vs {len(expected)} expected\n"
        f"got: {flows[0].hex()}\nexp: {expected.hex()}"
    )
    dut._log.info("mid-stream swap + rollback exact: %d pre + %d post + %d rollback = %d bytes",
                  len(pre_sent), len(post_sent), len(rollback_sent), len(expected))


@cocotb.test()
async def failure_timestamp(dut):
    """Force timeout, mismatch, and framed-input CRC error; verify latched tick, reason, PC, and clear."""
    period = 10  # 5 MBd at 50 MHz
    await start(dut)
    bus = PinBus(dut)
    host = Host(SimTransport(dut, bus=bus))
    assert await host.read(0xF0, 4) == b"AGG1"

    rx = receive_stream(HZ // period, qualify=False).image
    await load(host, 0, rx, streaming=True)
    await host.write(0x10 + 0, [0x80 | 0x20 | 1])  # port 0: streaming RX, flow 0

    # Keep port 0 busy receiving valid bytes while clearing any boot-time idle timeout.
    keep_sending = True

    async def keepalive():
        # Space bytes under the 1024-clock WAIT timeout. Nothing drains flow 0,
        # so back-to-back bytes fill the store during slow (DIV=50) host
        # commands and park the engine before the mismatch can be forced.
        while keep_sending:
            for level in uart_levels([0x55], period):
                bus.set(0, level)
                await FallingEdge(dut.clk)
            for _ in range(400):
                await FallingEdge(dut.clk)

    ka_task = cocotb.start_soon(keepalive())
    await host.write(0xE8 + 0, [0])  # clear failure latch for port 0
    assert (await host.read(0xE8 + 0, 1))[0] == 0
    t0 = await read_u32(host, 0x54)
    keep_sending = False
    await ka_task

    # Stop UART mid-byte (drive start + 3 data bits then leave line idle high):
    # after the truncated byte, WAIT 0 stalls for 1024 clocks and latches a timeout.
    for bit in (0, 1, 0, 1):
        bus.set(0, bit)
        for _ in range(period):
            await FallingEdge(dut.clk)
    bus.set(0, 1)
    for _ in range(1500):
        await FallingEdge(dut.clk)

    t1 = await read_u32(host, 0x54)
    info = (await host.read(0xE8 + 0, 1))[0]
    ftick = await read_u32(host, 0xD0 + 0)
    assert info >> 7 == 1, f"expected fail_valid=1, got {info:#x}"
    assert (info >> 5) & 3 == 0, f"expected reason=0 (timeout), got {(info >> 5) & 3}"
    assert (info & 0x1F) == 0, f"expected pc=0 (WAIT 0), got {info & 0x1F}"
    assert ftick & 0xff == 0 and t0 & ~0xff <= ftick < t1, (t0, ftick, t1)
    dut._log.info("timeout latched: tick=%d (window %d..%d) reason=%d pc=%d",
                  ftick, t0, t1, (info >> 5) & 3, info & 0x1F)

    # A second timeout must NOT overwrite the first latched failure.
    for _ in range(1500):
        await FallingEdge(dut.clk)
    assert (await host.read(0xE8 + 0, 1))[0] == info
    assert await read_u32(host, 0xD0 + 0) == ftick

    # Clear the latch, then force a stop-bit mismatch (hold line LOW mid-byte through stop bit).
    keep_sending = True
    ka_task = cocotb.start_soon(keepalive())
    await host.write(0xE8 + 0, [0])
    assert (await host.read(0xE8 + 0, 1))[0] == 0
    assert await read_u32(host, 0xD0 + 0) == 0
    keep_sending = False
    await ka_task

    # Drive start + 8 data bits + LOW during stop bit (framing error at PC 11: EXPECT 1).
    bus.set(0, 0)
    for _ in range(10 * period):
        await FallingEdge(dut.clk)
    bus.set(0, 1)
    for _ in range(40):
        await FallingEdge(dut.clk)

    t2 = await read_u32(host, 0x54)
    info2 = (await host.read(0xE8 + 0, 1))[0]
    ftick2 = await read_u32(host, 0xD0 + 0)
    assert info2 >> 7 == 1, f"expected fail_valid=1 on mismatch, got {info2:#x}"
    assert (info2 >> 5) & 3 == 1, f"expected reason=1 (mismatch), got {(info2 >> 5) & 3}"
    assert (info2 & 0x1F) == 11, f"expected pc=11 (EXPECT 1), got {info2 & 0x1F}"
    assert ftick2 & 0xff == 0 and ftick < ftick2 < t2, (ftick, ftick2, t2)
    dut._log.info("mismatch latched: tick=%d (after %d, before %d) reason=%d pc=%d",
                  ftick2, ftick, t2, (info2 >> 5) & 3, info2 & 0x1F)

    # Verify framed-input CRC-16 failure latches reason=3 (crc) on port 1.
    await host.write(0x29, [0b000010])            # enable framed input on port 1
    await load(host, 1, rx, streaming=True)
    await host.write(0x10 + 1, [0x80 | 0x20 | (1 << 2) | 1])
    bad_chunk = make_chunk(1, 0, b"BADCRC!", bad_crc=True)
    send_bad = False

    async def feed_port1():
        # Wait for clear to finish while feeding valid framed chunks so port 1 never times out.
        seq = 0
        while not send_bad:
            for level in uart_levels(make_chunk(1, seq, b"OK"), period):
                bus.set(1, level)
                await FallingEdge(dut.clk)
            seq = (seq + 1) & 0xFFF
        for level in uart_levels(bad_chunk, period):
            bus.set(1, level)
            await FallingEdge(dut.clk)
        bus.set(1, 1)

    p1_task = cocotb.start_soon(feed_port1())
    await host.write(0xE8 + 1, [0])
    assert (await host.read(0xE8 + 1, 1))[0] == 0
    t_crc0 = await read_u32(host, 0x54)
    send_bad = True
    await p1_task
    for _ in range(40):
        await FallingEdge(dut.clk)
    t_crc1 = await read_u32(host, 0x54)
    info3 = (await host.read(0xE8 + 1, 1))[0]
    ftick3 = await read_u32(host, 0xD0 + 4 * 1)
    assert (await host.read(0x88 + 1, 1))[0] == 1, "expected RX_CRC_ERR[1] == 1"
    assert info3 >> 7 == 1, f"expected fail_valid=1 on framed CRC error, got {info3:#x}"
    assert (info3 >> 5) & 3 == 3, f"expected reason=3 (crc), got {(info3 >> 5) & 3}"
    assert ftick3 & 0xff == 0 and t_crc0 & ~0xff <= ftick3 < t_crc1, (t_crc0, ftick3, t_crc1)
    dut._log.info("framed-input CRC latched: tick=%d (window %d..%d) reason=%d pc=%d",
                  ftick3, t_crc0, t_crc1, (info3 >> 5) & 3, info3 & 0x1F)


@cocotb.test()
async def auto_repeated_bursts(dut):
    """No host writes between setup and verification, even as demand changes.

    ALLOC readback (bit 1 auto, bit 0 urgent) checks the policy from the pins.
    Each large burst holds urgency from about 840 to 9370 clocks after it
    starts, so one read sampled 5100 clocks in must see it engaged.
    """
    host = await bring_up(dut, period=10, outputs=(5,), eligible={5: 31},
                          weights=[16]*5, chunk_max=16, sent=[b'']*5)
    await host.write(0x2b, [2])
    assert await host.read(0x2b, 1) == b'\x02'
    bus = PinBus(dut)
    probe = Host(SimTransport(dut, bus=bus))
    changes = []
    stop = False

    async def monitor():
        previous = 0
        while not stop:
            await FallingEdge(dut.clk)
            current = int(dut.alloc_mode.value)
            if previous != current:
                changes.append(current)
                previous = current

    async def sample_alloc(delay):
        # The register is sampled once the 9-byte request has arrived.
        for _ in range(delay):
            await FallingEdge(dut.clk)
        return await probe.read(0x2b, 1)

    # Internal names are an RTL-only cross-check; readback covers both.
    task = None if GATES else cocotb.start_soon(monitor())
    sent = [b'']*5
    wire = []
    for burst in range(2):
        for n, size, cycles in ((1, 3, 2500), (5, 32, 16000)):
            payloads = [bytes([64*burst + 8*p + i for i in range(size)]) for p in range(n)]
            for p, data in enumerate(payloads):
                sent[p] += data
            during = None
            if n == 5:
                during = cocotb.start_soon(sample_alloc(max(0, 5100 - 9 * 10 * DIV)))
            dec = await run_traffic(dut, 10, payloads, (5,), cycles, bus=bus)
            wire.extend(dec[5].bytes)
            if during is not None:
                assert during.done(), "ALLOC read overran the burst"
                assert during.result() == b'\x03', (burst, during.result())
            assert await probe.read(0x2b, 1) == b'\x02', (burst, n)
            if task is not None:
                assert changes == [1, 0] * (burst + int(n == 5)), changes
    if task is not None:
        stop = True
        await task
    check_host_receiver({5: wire}, sent)
    assert await host.read(0x80, 5) == bytes(5)


@cocotb.test()
async def auto_policy_pause_and_recovery(dut):
    """Observe AUTO through ALLOC readback and two bursts on the same pins."""
    sent = [bytes(range(24)), bytes(range(80, 112))]
    host = await bring_up(dut, period=10, outputs=(), eligible={},
                          weights=[16, 0], chunk_max=16, sent=sent)
    await host.write(0x2b, [2])
    await host.write(0x1d, [2])  # only paused flow 1 is eligible
    await run_traffic(dut, 10, sent, (), 3600)
    assert await host.read(0x2b, 1) == b'\x02'  # neither queue may trigger urgency
    await host.write(0x1d, [3])  # both eligible, output still stalled
    assert await host.read(0x2b, 1) == b'\x03'
    await host.write(0x2b, [0])  # manual override under pressure
    assert await host.read(0x2b, 1) == b'\x00'
    await host.write(0x2b, [2])
    assert await host.read(0x2b, 1) == b'\x03'
    await load(host, 5, sync_tx(2))
    await host.write(5, [8])
    dec = SyncDecoder()
    stop = False

    async def monitor():
        while not stop:
            await FallingEdge(dut.clk)
            dec.step_clock(int(dut.uio_out.value) >> 5 & 1, int(dut.uo_out.value) >> 5 & 1)

    task = cocotb.start_soon(monitor())
    await host.write(0x15, [0x83])
    for _ in range(3500):
        await FallingEdge(dut.clk)
    assert await host.read(0x2b, 1) == b'\x02'
    assert reassemble(deframe(dec.bytes)) == {0: sent[0]}
    await host.write(0x21, [16])  # resume flow 1, no additional ALLOC command
    for _ in range(3500):
        await FallingEdge(dut.clk)
    stop = True
    await task
    assert await host.read(0x2b, 1) == b'\x02'
    assert reassemble(deframe(dec.bytes)) == dict(enumerate(sent))
    assert await host.read(0x80, 2) == bytes(2)


@cocotb.test()
async def compact_diagnostics(dut):
    """All six ports retain staging and framed RX; error counts stop at 15."""
    await start(dut)
    host = Host(SimTransport(dut))
    await host.write(0x29, [0x3f])
    assert await host.read(0x29, 1) == b'\x3f'
    await host.write(0x38, [0x11] * 6)
    assert list(await host.read(0x38, 6)) == [0x08] * 6
    await load(host, 5, receive_stream(HZ // 10, qualify=False).image, streaming=True)
    await host.write(0x15, [0xa1])  # port 5, streaming input, flow 0
    stream = bytearray()
    for seq in range(1, 34, 2):
        stream.extend(make_chunk(0, seq, b'x', bad_crc=True))
        stream.extend(make_chunk(1, seq, b'x'))  # wrong flow
        stream.extend(make_chunk(0, seq, b'x'))  # gap
        stream.extend(make_chunk(0, seq, b'x'))  # duplicate
    for level in uart_levels(stream, 10):
        dut.ui_in.value = 0xdf | (level << 5)
        await FallingEdge(dut.clk)
    dut.ui_in.value = 0xff
    for base in (0x88, 0x58, 0x90, 0x98):
        assert list(await host.read(base, 6)) == [0] * 5 + [15], hex(base)
    assert list(await host.read(0x80, 6)) == [0] * 6


@cocotb.test()
async def framed_loopback(dut):
    """3->3 with port 0 as framed input: valid, bad CRC, duplicate, gap, wrong flow."""
    rng = Random(9)
    p0_stream = b"".join([
        make_chunk(0, 0, b"ALPHA-0!"),                                # valid, exp 0->1
        make_chunk(0, 1, b"BADCRC!!", bad_crc=True),                  # CRC err (1), drop
        make_chunk(0, 0, b"DUP-ZERO"),                                # dup (1), drop
        make_chunk(0, 1, b"BETA-1"),                                  # valid, exp 1->2
        make_chunk(2, 2, b"WRONGFLW"),                                # wrong flow (1), drop
        make_chunk(0, 4, b"GAMMA-4..."),                              # gap (1, skipped 2,3), deliver, exp 2->5
        make_chunk(0, 3, b"STALE-3!"),                                # stale/dup (2), drop
        make_chunk(0, 5, b"DELTA-5-END"),                             # valid, exp 5->6
        make_chunk(0, 6, b"X", flags=3),                              # valid 1-byte + flags, exp 6->7
        make_chunk(0, 7, b"CORRUPTPAY", corrupt_payload_idx=4),       # payload CRC err (2), drop
        make_chunk(0, 7, b"FINAL-OK!"),                               # valid recovery, exp 7->8
    ])
    expected_p0 = b"ALPHA-0!" + b"BETA-1" + b"GAMMA-4..." + b"DELTA-5-END" + b"X" + b"FINAL-OK!"
    p1_plain = bytes(rng.randrange(256) for _ in range(40))
    p2_plain = bytes(rng.randrange(256) for _ in range(40))
    sent = [p0_stream, p1_plain, p2_plain]
    outputs = (3, 4, 5)

    host = await bring_up(dut, period=10, outputs=outputs,
                          eligible={3: 0b001, 4: 0b010, 5: 0b100},
                          weights=[16, 16, 16], chunk_max=8, sent=sent,
                          rx_framed=0b000001)
    assert await host.read(0x29, 1) == b"\x01"
    decoders = await run_traffic(dut, 10, sent, outputs, len(p0_stream) * 100 + 35000)

    crc_errs = list(await host.read(0x88, 6))
    gaps = list(await host.read(0x90, 6))
    dups = list(await host.read(0x98, 6))
    flow_errs = list(await host.read(0x58, 6))
    drops = list(await host.read(0x80, 6))
    dut._log.info("counters crc=%s gap=%s dup=%s flow=%s drops=%s",
                  crc_errs, gaps, dups, flow_errs, drops)

    assert crc_errs == [2, 0, 0, 0, 0, 0], crc_errs
    assert gaps == [1, 0, 0, 0, 0, 0], gaps
    assert dups == [2, 0, 0, 0, 0, 0], dups
    assert flow_errs == [1, 0, 0, 0, 0, 0], flow_errs
    assert drops == [0, 0, 0, 0, 0, 0], drops

    expected = [expected_p0, p1_plain, p2_plain]
    for p in outputs:
        chunks = deframe(decoders[p].bytes)
        flows = reassemble(chunks)
        assert set(flows) == {p - 3}, (p, set(flows))
        assert flows[p - 3] == expected[p - 3], (p, flows[p - 3], expected[p - 3])
        dut._log.info("framed_loopback output %d: flow %d, %d chunks, %d bytes exact",
                      p, p - 3, len(chunks), len(flows[p - 3]))


class WideDecoder:
    """Sample the wide port on both edges and return one credit per byte."""
    def __init__(self, dut, credit_every=1, seed=9):
        self.dut, self.bytes = dut, []
        self.credit_every, self.rng = credit_every, Random(seed)

    async def run(self, cycles):
        for _ in range(cycles):
            await RisingEdge(self.dut.clk)
            await Timer(5, unit="ns")
            uo, uio = int(self.dut.uo_out.value), int(self.dut.uio_out.value)
            valid = uo >> 6 & 1
            low = (uio >> 4 & 3) | (uo >> 4 & 3) << 2
            await FallingEdge(self.dut.clk)
            await Timer(5, unit="ns")
            uo, uio = int(self.dut.uo_out.value), int(self.dut.uio_out.value)
            high = (uio >> 4 & 3) | (uo >> 4 & 3) << 2
            if valid:
                self.bytes.append(low | high << 4)
            # Random credit gaps exercise backpressure.
            grant = self.rng.random() < 1 / self.credit_every
            ui = int(self.dut.ui_in.value)
            self.dut.ui_in.value = (ui & ~(1 << 4)) | int(grant) << 4


@cocotb.test()
async def wide_aggregation(dut):
    """4->1: UART inputs 0-3 at 5 MBd into the wide DDR output, random credits."""
    rng = Random(11)
    sent = [bytes(rng.randrange(256) for _ in range(48)) for _ in range(4)]
    await start(dut)
    host = Host(SimTransport(dut))
    period = 10
    rx = receive_stream(HZ // period, qualify=False).image
    for p in range(4):
        await load(host, p, rx, streaming=True)
        await host.write(0x10 + p, [0x80 | 0x20 | (p << 2) | 1])
    await host.write(0x2A, [1])                    # ports 4-5 become the wide output
    await host.write(0x18 + 4, [0b1111])
    await host.write(0x28, [16])
    for f in range(4):
        await host.write(0x20 + f, [16])
    lines = [iter([1] * 40 + list(uart_levels(s, period))) for s in sent]
    wide = WideDecoder(dut, credit_every=2)
    cocotb.start_soon(wide.run(48 * 100 + 20000))
    for _ in range(48 * 100 + 20000):
        ui = int(dut.ui_in.value) | 0x8F
        for p, line in enumerate(lines):
            ui &= ~(1 << p)
            ui |= next(line, 1) << p
        dut.ui_in.value = ui
        await FallingEdge(dut.clk)
    flows = reassemble(deframe(wide.bytes))
    check_host_receiver({4: wide.bytes}, sent)
    for f in range(4):
        assert flows.get(f) == sent[f], (f, (flows.get(f) or b"").hex()[:40])
    dut._log.info("wide output: %d bytes on the wire, 4 flows x 48 bytes exact",
                  len(wide.bytes))


async def wide_mode_run(dut, mode, *, credit_every, nbytes, seed=21):
    rng = Random(seed)
    sent = [bytes(rng.randrange(256) for _ in range(nbytes)) for _ in range(4)]
    await start(dut)
    host = Host(SimTransport(dut))
    period = 10
    rx = receive_stream(HZ // period, qualify=False).image
    for p in range(4):
        await load(host, p, rx, streaming=True)
        await host.write(0x10 + p, [0x80 | 0x20 | (p << 2) | 1])
    await host.write(0x2A, [1])
    await host.write(0x18 + 4, [0b1111])
    await host.write(0x28, [32])
    await host.write(0x2B, [mode])
    await host.write(0x2C, [16])
    await host.write(0x2D, [128])
    for f in range(4):
        await host.write(0x20 + f, [32])
    lines = [iter([1] * 40 + list(uart_levels(s, period))) for s in sent]
    wide = WideDecoder(dut, credit_every=credit_every, seed=4)
    cycles = nbytes * 100 + 60000
    cocotb.start_soon(wide.run(cycles))
    for _ in range(cycles):
        ui = int(dut.ui_in.value) | 0x8F
        for p, line in enumerate(lines):
            ui &= ~(1 << p)
            ui |= next(line, 1) << p
        dut.ui_in.value = ui
        await FallingEdge(dut.clk)
    chunks = deframe(wide.bytes)
    flows = reassemble(chunks)
    drops = list(await host.read(0x80, 4))
    useful = 0
    for f in range(4):
        got = flows.get(f, b"")
        # Dropped bytes leave holes inside a flow, so only check what arrived
        # is an in-order subsequence of what was sent.
        it = iter(sent[f])
        assert all(b in it for b in got), f"flow {f} out of order"
        useful += len(got)
    sizes = [len(b) for _, _, b in chunks]
    return useful, sum(drops), sum(sizes) / max(1, len(sizes)), len(wide.bytes)


@cocotb.test()
async def wide_allocator_comparison(dut):
    """4->1 into the wide port, oversubscribed when chunks are small.

    Four 5 MBd inputs offer 0.04 B/clk. The receiver grants a credit every
    10 clocks (0.1 B/clk). With 1-byte chunks each payload byte costs 6 wire
    bytes (0.24 B/clk needed), so small chunks overflow; with 16-byte chunks
    it needs 0.053 B/clk and fits. Same traffic, DRR (0) then urgency (1).
    """
    results = {}
    for mode in (0, 1):
        results[mode] = await wide_mode_run(dut, mode, credit_every=10, nbytes=400)
        useful, drops, mean, wire = results[mode]
        dut._log.info("mode %d: useful %d of 1600, drops %d, mean chunk %.1f B, wire %d B",
                      mode, useful, drops, mean, wire)
    assert results[1][0] >= results[0][0]
    assert results[1][1] <= results[0][1]
    # At 5 MBd (100 clks/byte), max_age=512 caps coalescing at floor(512/100)+1 = 6 B/chunk.
    assert results[1][2] >= 5.5, f"mode 1 mean chunk {results[1][2]:.2f} < 5.5"
    assert results[1][3] < results[0][3], (
        f"mode 1 wire bytes {results[1][3]} not fewer than mode 0 {results[0][3]}"
    )


def _eval_addr_cond(expr, **env):
    """Evaluate a Verilog address predicate over `a` (0..255)."""
    s = re.sub(r"&&\s*!eng_busy\[[^\]]+\]", "", expr)
    s = re.sub(r"\b(?:port_)?wr\s*&&\s*", "", s.replace('\n', ' '))
    s = re.sub(
        r"\ba\[(\d+):(\d+)\]",
        lambda m: f"((a >> {m.group(2)}) & {(1 << (int(m.group(1)) - int(m.group(2)) + 1)) - 1})",
        s,
    )
    s = re.sub(r"\ba\[(\d+)\]", lambda m: f"((a >> {m.group(1)}) & 1)", s)
    s = re.sub(r"\d+'h([0-9a-fA-F]+)", r"0x\1", s)
    s = re.sub(r"\d+'d(\d+)", r"\1", s)
    s = s.replace("&&", " and ").replace("||", " or ")
    return {a for a in range(256) if eval(s, {"__builtins__": {}}, {"a": a, **env})}


def _check_agg_top_address_decode():
    """Parse src/agg_top.v and verify no readback or write address is decoded twice."""
    # Gate runs parse the frozen source that produced the netlist.
    source = os.environ.get("AGG_TOP_RTL") or Path(__file__).resolve().parent.parent / "src" / "agg_top.v"
    rtl = Path(source).read_text()
    P, F = 6, 8

    # 1. Readback mux: every if / else if branch in the always @* readback block.
    rb_match = re.search(r"always\s+@\*\s+begin\s+bus_rdata\s*=\s*8'h00;(.*?)end", rtl, re.S)
    assert rb_match, "readback always @* block not found in src/agg_top.v"
    rb_seen = {}
    for m in re.finditer(r"(?:else\s+)?if\s*\(([^)]+)\)", rb_match.group(1)):
        cond = m.group(1).strip()
        addrs = _eval_addr_cond(cond, P=P, F=F)
        assert addrs, f"empty readback decode: {cond}"
        for addr in addrs:
            assert addr not in rb_seen, (
                f"duplicate readback decode at 0x{addr:02X}: {rb_seen[addr]!r} vs {cond!r}"
            )
            rb_seen[addr] = cond

    # 2. Write decodes: global `if (wr)` block + `wr &&` port connections.
    wr_seen = {}

    def record_writes(label, addrs):
        assert addrs, f"empty write decode: {label}"
        for addr in addrs:
            assert addr not in wr_seen, (
                f"duplicate write decode at 0x{addr:02X}: {wr_seen[addr]!r} vs {label!r}"
            )
            wr_seen[addr] = label

    wr_block = re.search(r"if\s*\(wr\)\s*begin(.*?)end\s*end\s*end", rtl, re.S)
    assert wr_block, "global if (wr) block not found in src/agg_top.v"
    loop_bound = None
    for line in wr_block.group(1).splitlines():
        fm = re.search(r"for\s*\(\s*gi\s*=\s*0;\s*gi\s*<\s*([PF]);", line)
        if fm:
            loop_bound = P if fm.group(1) == "P" else F
            continue
        im = re.search(r"if\s*\(([^)]+)\)", line)
        if not im:
            continue
        cond = im.group(1).strip()
        if "a" not in re.findall(r"\b[a-zA-Z_]\w*\b", cond):
            continue
        if re.search(r"\bgi\b", cond):
            assert loop_bound is not None
            for gi in range(loop_bound):
                record_writes(f"{cond} [gi={gi}]", _eval_addr_cond(cond, P=P, F=F, gi=gi))
            loop_bound = None
        else:
            record_writes(cond, _eval_addr_cond(cond, P=P, F=F))

    for m in re.finditer(r"\.(\w+)\(\s*((?:port_)?wr\s*&&\s*[^)]+)\)", rtl):
        port_name, cond = m.group(1), m.group(2).strip()
        if re.search(r"\bk\b", cond):
            for k in range(P):
                record_writes(f".{port_name}({cond}) [k={k}]", _eval_addr_cond(cond, P=P, F=F, k=k))
        else:
            record_writes(f".{port_name}({cond})", _eval_addr_cond(cond, P=P, F=F))

    # Slot and legacy decodes with independent ownership gates. Extract the
    # raw address predicate, not the runtime lease conditions.
    for name in ('role_write', 'pin_write'):
        cond = re.search(rf'wire {name} = wr && ([^;]+);', rtl)[1]
        if name == 'role_write':
            for k in range(P):
                record_writes(f'{name}{k}', _eval_addr_cond(cond, k=k))
        else:
            record_writes(name, _eval_addr_cond(cond))
    record_writes('transaction', set(range(0x30, 0x36)) | {0xee, 0xf4, 0xf5} | set(range(0xf7, 0x100)))
    assert {0xee, 0xef} <= rb_seen.keys()
    record_writes('MAC', {0x16, 0x17, 0x1e, 0x1f})
    assert {0x16, 0x17, 0x1e, 0x1f, 0x52, 0x53, 0x5e, 0x5f} <= rb_seen.keys()
    return rb_seen, wr_seen


@cocotb.test()
async def register_map_no_overlap(dut):
    """Verify no readback/write address overlaps in agg_top.v and RW registers don't alias."""
    rb_seen, wr_seen = _check_agg_top_address_decode()
    dut._log.info("agg_top.v decode check OK: %d read addrs, %d write addrs, 0 overlaps",
                  len(rb_seen), len(wr_seen))

    await start(dut)
    host = Host(SimTransport(dut))
    assert await host.read(0xF0, 4) == b"AGG1"

    # Write distinct patterns to all non-running RW registers and confirm exact readback.
    rw_checks = [
        (0x00, [0x01, 0x02, 0x04, 0x08, 0x09, 0x0A, 0x01, 0x02, 0x03, 0x04]),  # PIN_CFG
        (0x10, [0x01, 0x02, 0x03, 0x05, 0x06, 0x07]),                          # ROLE (run=0)
        (0x18, [0x11, 0x22, 0x33, 0x44, 0x55, 0x66]),                          # ELIG
        (0x20, [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80]),              # WEIGHT
        (0x1e, [0x45, 0x76]),                                                   # MAC local/peer IDs
        (0x28, [24]),                                                           # CHUNK_MAX
        (0x29, [0x2A]),                                                         # RX_FRAMED
        (0x2A, [0x01]),                                                         # WIDE_CFG
        (0x2B, [0x01]),                                                         # ALLOC
        (0x2C, [12]),                                                           # MIN_CHUNK
        (0x2D, [99]),                                                           # MAX_AGE
        (0x2E, [0xE4, 0x1B]),                                                   # PRIO
    ]
    for base, vals in rw_checks:
        await host.write(base, vals)
    for base, vals in rw_checks:
        got = list(await host.read(base, len(vals)))
        assert got == vals, f"aliasing/mismatch at 0x{base:02X}: got {got}, expected {vals}"

    # Writing FAIL_INFO clear (0xE8..0xED) must not alias PROG or RX_CRC_ERR (0x88..0x8D).
    await host.write(0xE8, [0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF])
    assert list(await host.read(0xE8, 6)) == [0] * 6
    assert list(await host.read(0x88, 6)) == [0] * 6
    assert list(await host.read(0x38, 6)) == [0] * 6
    t_a = await read_u32(host, 0x54)
    t_b = await read_u32(host, 0x54)
    assert t_b > t_a, f"TICKS did not advance: {t_a} -> {t_b}"
