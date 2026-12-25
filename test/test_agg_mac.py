"""Aggregate Ethernet MAC, ASIC pins only: a software PHY on the RMII pads.

The PHY model builds and decodes complete frames itself (preamble, addresses,
chunk header, padding, FCS), so the RTL is never checked against its own CRC
or framing. MAC receive traffic leaves on synchronous ports 3 and 5; MAC
transmit traffic enters on UART ports 2 and 4. Ports 0 and 1 keep role 0.
"""
import json
import os
from pathlib import Path
from binascii import crc32
from collections import deque
from random import Random

import cocotb
from cocotb.triggers import FallingEdge, Timer

import test_agg as agg
from examples.uart.receiver import receive_stream
from programs import sync_tx

G1, G2 = 0x20, 0x40                         # PIN_CFG[0] gang modes
MAC_CFG, MAC_STATUS, LOCAL_ID, PEER_ID = 0x16, 0x17, 0x1e, 0x1f
RX_OK, TX_OK, RX_BAD, RX_OVF = 0x52, 0x53, 0x5e, 0x5f
ENABLE, TX, RX = 0x80, 0x40, 0x20
S_CFG, S_OVF, S_FORM, S_FCS, S_TXF, S_TXB, S_RXB, S_EN = (1 << i for i in range(7, -1, -1))
FAULTS = S_CFG | S_OVF | S_FORM | S_FCS | S_TXF
ETHERTYPE = b"\x88\xb5"
BROADCAST = b"\xff" * 6
IFG = 48                                    # 96 bit times at two bits per clock
UART_PERIOD = 10                            # 5 MBd
TX_FLOW, RX_FLOW = 2, 5


def station(ident):
    return bytes([2, 0, 0, 0, 0, ident])


def rx_body(flow, seq, payload, *, da=station(1), sa=station(2), etype=ETHERTYPE,
            claim=None, pad=60):
    """Frame without FCS. `claim` overrides the length in the header."""
    n1 = (len(payload) if claim is None else claim) - 1
    header = bytes([flow << 5 | n1 & 31, seq & 255, (seq >> 8 & 15) << 4 | n1 >> 5])
    return (da + sa + etype + header + payload).ljust(pad, b"\0")


def on_wire(body, fcs_xor=0):
    return b"\x55" * 7 + b"\xd5" + body + (crc32(body) ^ fcs_xor).to_bytes(4, "little")


class Span:
    """Clock interval of one transfer; `end` is the last clock it was active."""
    start = end = None


class TxFrame(Span):
    def __init__(self, dibits, start, end, local, peer):
        self.start, self.end = start, end
        assert len(dibits) % 4 == 0, f"TX ended inside a byte: {len(dibits)} dibits"
        raw = bytes(sum(dibits[i + j] << 2 * j for j in range(4)) for i in range(0, len(dibits), 4))
        assert raw[:8] == b"\x55" * 7 + b"\xd5", f"preamble {raw[:8].hex()}"
        self.wire = raw.hex()
        body, fcs = raw[8:-4], raw[-4:]
        assert fcs == crc32(body).to_bytes(4, "little"), f"FCS {fcs.hex()}"
        assert body[:6] == station(peer) and body[6:12] == station(local), body[:12].hex()
        assert body[12:14] == ETHERTYPE, body[12:14].hex()
        h0, h1, h2 = body[14:17]
        self.flow, self.n, self.seq = h0 >> 5, (h0 & 31) + 1, h1 | (h2 >> 4) << 8
        assert h2 & 15 == 0, f"n is at most 32, header {body[14:17].hex()}"
        # 17 header bytes and at most 32 user bytes always need padding.
        assert len(body) == 60, f"{len(body)} bytes before FCS"
        self.payload = body[17:17 + self.n]
        assert not any(body[17 + self.n:]), "padding is not zero"


class Bench:
    """Drives and samples every pad on each falling clock edge."""
    def __init__(self, dut):
        self.dut = dut
        self.bus = agg.PinBus(dut)
        self.bus.ui = 0xfc                  # CRS_DV and RXD0 low, UART lines idle
        dut.ui_in.value = 0xfc
        dut.uio_in.value = 0
        self.host = agg.Host(agg.SimTransport(dut, bus=self.bus))
        self.clock = 0
        self.uart = {}                      # port -> pending line levels
        self.rmii = deque()                 # (CRS_DV, dibit, Span or None)
        self.local, self.peer = 1, 2
        self.tx_active = False
        self.monitor = False                # RMII pads configured
        self.tx = []
        self.sync = {}                      # port -> decoder
        self.stamps = {}                    # port -> clock of each byte's first bit
        self.framed = {}
        self.last_out = 0
        self.task = cocotb.start_soon(self._run())

    async def _run(self):
        dut, bus = self.dut, self.bus
        dibits, start = [], 0
        while True:
            await FallingEdge(dut.clk)
            self.clock += 1
            uo, uio = int(dut.uo_out.value), int(dut.uio_out.value)
            if self.monitor:
                assert int(dut.uio_oe.value) & 3 == 2, "RXD1 must be an input and TXD1 driven"
                data = uo >> 1 & 1 | uio & 2
                if uo & 1:
                    if not dibits:
                        start = self.clock
                    dibits.append(data)
                else:
                    assert not data, "TXD active without TXEN"
                    if dibits:
                        frame = TxFrame(dibits, start, self.clock - 1, self.local, self.peer)
                        if self.tx:
                            gap = frame.start - self.tx[-1].end - 1
                            assert gap >= IFG, f"inter-frame gap {gap} clocks"
                        self.tx.append(frame)
                        dibits = []
            self.tx_active = bool(dibits)
            for p, dec in self.sync.items():
                idle = not dec.bits
                dec.step_clock(uio >> p & 1, uo >> p & 1)
                if idle and dec.bits:
                    self.stamps[p].append(self.clock)
                    self.last_out = self.clock
            for p, line in self.uart.items():
                level = line.popleft() if line else 1
                bus.ui = bus.ui & ~(1 << p) | level << p
            dv = dibit = 0
            if self.rmii:
                dv, dibit, span = self.rmii.popleft()
                if span:
                    span.start = span.start or self.clock
                    span.end = self.clock
            bus.ui = bus.ui & ~3 | (dibit & 1) << 1 | dv
            dut.ui_in.value = bus.ui
            dut.uio_in.value = dibit >> 1

    # ---- Stimulus ------------------------------------------------------
    def uart_send(self, port, payload):
        self.uart.setdefault(port, deque([1] * 40)).extend(agg.uart_levels(payload, UART_PERIOD))

    def phy_send(self, body, *, fcs_xor=0, toggle=False, cut=None, gap=IFG):
        """Queue one received frame. `toggle` drains the PHY FIFO as RMII permits:
        CRS_DV drops on the first dibit of each nibble before the frame ends."""
        raw = on_wire(body, fcs_xor)[:cut]
        span, count = Span(), 4 * len(raw)
        for j in range(count):
            dv = j & 1 if toggle and j >= count - 8 else 1
            self.rmii.append((dv, raw[j // 4] >> 2 * (j % 4) & 3, span))
        self.rmii.extend([(0, 0, None)] * gap)
        return span

    # ---- Waiting -------------------------------------------------------
    async def clocks(self, n):
        await Timer(20 * n, "ns")
        assert not self.task.done(), "pin monitor stopped"

    async def until(self, condition, what, limit=60000):
        end = self.clock + limit
        while not condition():
            assert self.clock < end, f"timeout: {what}"
            await self.clocks(4)

    async def uart_done(self):
        await self.until(lambda: not any(self.uart.values()), "UART input")
        await self.clocks(100)

    async def drained(self, quiet=400):
        """All received frames were driven and the outputs then stayed silent."""
        await self.until(lambda: not self.rmii, "RMII input")
        begin = self.clock
        await self.until(lambda: self.clock - max(begin, self.last_out) > quiet, "output drain")

    # ---- Results -------------------------------------------------------
    def received(self, port, flow):
        """Exact payload of one output port, checking its framing if it has any."""
        dec = self.sync[port]
        assert not dec.bits, f"port {port} stopped inside a byte"
        if not self.framed[port]:
            return bytes(dec.bytes)
        chunks = agg.deframe(dec.bytes)
        assert [(f, s) for f, s, _ in chunks] == [(flow, i) for i in range(len(chunks))]
        return b"".join(data for _, _, data in chunks)

    def save(self):
        # Record decoded pad observations, never constructed expectations.
        if path := os.getenv('AGG_CAPTURE'):
            out = dict(host_div=agg.DIV, tx=[dict(start=f.start, end=f.end, wire=f.wire) for f in self.tx],
                       sync={k:bytes(v.bytes).hex() for k,v in self.sync.items()}, stamps=self.stamps)
            Path(path).write_text(json.dumps(out,sort_keys=True)+'\n')

    def sent(self, flow):
        """MAC TX payload of one flow; sequence numbers start at 0 without gaps."""
        frames = [f for f in self.tx if f.flow == flow]
        assert [f.seq for f in frames] == [i & 0xfff for i in range(len(frames))]
        return b"".join(f.payload for f in frames)

    # ---- Configuration -------------------------------------------------
    async def byte(self, addr):
        return (await self.host.read(addr, 1))[0]

    async def counters(self):
        ok, sent = await self.host.read(RX_OK, 2)
        bad, ovf = await self.host.read(RX_BAD, 2)
        return {"ok": ok, "sent": sent, "bad": bad, "ovf": ovf}

    async def uart_input(self, port, flow, weight):
        await agg.load(self.host, port, receive_stream(agg.HZ // UART_PERIOD).image, streaming=True)
        await self.host.write(0x20 + flow, [weight])
        await self.host.write(0x10 + port, [0xa0 | flow << 2 | 1])

    async def sync_output(self, port, flow, *, framed=True):
        await agg.load(self.host, port, sync_tx(2))
        await self.host.write(port, [8])    # keep the output clock driven
        await self.host.write(0x18 + port, [1 << flow])
        await self.host.write(0x10 + port, [0x83 if framed else 0x82])
        self.sync[port], self.stamps[port], self.framed[port] = agg.SyncDecoder(), [], framed

    async def enable(self, mode=TX | RX, rx_flow=RX_FLOW):
        value = ENABLE | mode | rx_flow << 2
        await self.host.write(MAC_CFG, [value])
        assert await self.byte(MAC_CFG) == value, "MAC configuration not accepted"
        assert await self.byte(MAC_STATUS) & ~(S_TXB | S_RXB) == S_EN
        self.monitor = True


async def bring_up(dut, *, gang=G1, mode=TX | RX, rx_out=3, framed=True, tx_flows=(), rx_weight=64):
    """Reset, route MAC RX to a synchronous port and UART flows to MAC TX, enable.

    `tx_flows` maps UART port to flow. Those flows start paused (weight 0) so a
    test can fill the queue and then release grants of a known length.
    """
    await agg.start(dut)
    b = Bench(dut)
    assert await b.host.read(0xf0, 4) == b"AGG1"
    await b.host.write(0x00, [gang])
    assert await b.byte(0x00) == gang
    await b.host.write(0x28, [32])
    await b.host.write(0x20 + RX_FLOW, [rx_weight])
    await b.sync_output(rx_out, RX_FLOW, framed=framed)
    for port, flow in dict(tx_flows).items():
        await b.uart_input(port, flow, 0)
    await b.host.write(0x19, [sum(1 << flow for flow in dict(tx_flows).values())])
    await b.enable(mode)
    return b


@cocotb.test()
async def configuration(dut):
    """Defaults, rejected settings, W1C, station IDs, and a silent disabled MAC."""
    await agg.start(dut)
    b = Bench(dut)
    host, rng = b.host, Random(1501)
    assert await host.read(MAC_CFG, 2) == b"\0\0"
    assert await host.read(LOCAL_ID, 2) == b"\1\2"
    assert await b.counters() == dict(ok=0, sent=0, bad=0, ovf=0)

    async def refused(value, why):
        await host.write(MAC_CFG, [value])
        assert await b.byte(MAC_CFG) == 0, why
        assert await b.byte(MAC_STATUS) == S_CFG, why
        await host.write(MAC_STATUS, [S_CFG])
        assert await b.byte(MAC_STATUS) == 0, "W1C"

    full = ENABLE | TX | RX | RX_FLOW << 2
    await refused(full, "enabled without the RMII pin gang")
    await host.write(0x00, [G2])
    await refused(full, "TX enabled on the RX-only gang")
    await host.write(0x00, [G1])
    await host.write(0x10, [1])
    await refused(full, "enabled while port 0 has a role")
    await host.write(0x10, [0])

    # Everything else is configured; only the enable differs below.
    await host.write(0x28, [32])
    await host.write(0x20 + RX_FLOW, [64])
    await b.sync_output(3, RX_FLOW)
    await b.uart_input(2, TX_FLOW, 64)
    await host.write(0x19, [1 << TX_FLOW])
    await host.write(LOCAL_ID, [0x35, 0x9a])
    assert await host.read(LOCAL_ID, 2) == b"\x35\x9a"
    b.local, b.peer, b.monitor = 0x35, 0x9a, True   # gang mode already owns the pads

    ids = dict(da=station(0x35), sa=station(0x9a))
    queued, first, second = rng.randbytes(5), rng.randbytes(20), rng.randbytes(21)
    b.phy_send(rx_body(RX_FLOW, 0, rng.randbytes(30), **ids))
    b.uart_send(2, queued)
    await b.uart_done()
    await b.drained()
    assert not b.tx and not b.sync[3].bytes, "traffic through a disabled MAC"
    assert await b.counters() == dict(ok=0, sent=0, bad=0, ovf=0)

    await b.enable()
    await host.write(LOCAL_ID, [0x11, 0x22])
    assert await host.read(LOCAL_ID, 2) == b"\x35\x9a", "IDs changed while enabled"
    assert await b.byte(MAC_STATUS) & S_CFG
    await host.write(MAC_STATUS, [S_CFG])
    await host.write(0x00, [0])
    await host.write(0x10, [1])
    assert await b.byte(0x00) == G1 and await b.byte(0x10) == 0, "pair changed while in use"
    assert await b.byte(MAC_STATUS) & S_CFG
    await host.write(MAC_STATUS, [FAULTS])
    b.phy_send(rx_body(RX_FLOW, 1, rng.randbytes(19)))           # still the default ID
    b.phy_send(rx_body(RX_FLOW, 2, first, **ids))
    await b.drained()
    assert b.received(3, RX_FLOW) == first
    assert b.sent(TX_FLOW) == queued
    count = await b.counters()
    assert count == dict(ok=1, sent=len(b.tx), bad=1, ovf=0), count
    assert await b.byte(MAC_STATUS) == S_FORM | S_EN

    await host.write(MAC_CFG, [0])
    assert await b.byte(MAC_CFG) == 0 and not await b.byte(MAC_STATUS) & S_EN
    frames = len(b.tx)
    b.phy_send(rx_body(RX_FLOW, 3, rng.randbytes(40), **ids))
    await b.drained()
    assert b.received(3, RX_FLOW) == first and len(b.tx) == frames

    await host.write(MAC_STATUS, [FAULTS])
    await b.enable()
    b.phy_send(rx_body(RX_FLOW, 4, second, **ids))
    await b.drained()
    assert b.received(3, RX_FLOW) == first + second
    b.save()


@cocotb.test()
async def transmit_frames(dut):
    """Two flows share the wire: exact frames, 32-byte crossing, padding, IFG, sequences."""
    b = await bring_up(dut, tx_flows={2: TX_FLOW, 4: 6})
    rng = Random(1502)
    data = {TX_FLOW: rng.randbytes(100), 6: rng.randbytes(33)}
    b.uart_send(2, data[TX_FLOW])
    b.uart_send(4, data[6])
    await b.uart_done()
    assert not b.tx, "a paused flow was transmitted"
    for flow in data:
        await b.host.write(0x20 + flow, [64])
    await b.until(lambda: sum(f.n for f in b.tx) >= 133, "both complete bursts")
    # Dispatch advertises only the first prefetched byte. If two remain
    # buffered the final grant can leave a one-byte tail for the next grant.
    assert [f.n for f in b.tx if f.flow == TX_FLOW] == [32, 32, 32, 3, 1]
    assert [f.n for f in b.tx if f.flow == 6] == [32, 1]
    assert all(b.sent(flow)==payload for flow,payload in data.items())

    # Live arrivals: grants are now whatever is queued when the wire frees up.
    tail = rng.randbytes(20)
    b.uart_send(2, tail)
    await b.uart_done()
    await b.clocks(1500)
    assert b.sent(TX_FLOW) == data[TX_FLOW] + tail
    assert b.sent(6) == data[6]
    count = await b.counters()
    assert count == dict(ok=0, sent=len(b.tx), bad=0, ovf=0), count
    # The header sequence is the dispatcher's own per-flow sequence.
    for flow in data:
        frames = sum(f.flow == flow for f in b.tx)
        assert int.from_bytes(await b.host.read(0x70 + 2 * flow, 2), "little") == frames
    assert await b.byte(MAC_STATUS) == S_EN
    assert not b.sync[3].bytes, "TX flow leaked to another output"
    gaps = [y.start - x.end - 1 for x, y in zip(b.tx, b.tx[1:])]
    dut._log.info("%d frames, gaps %d..%d clocks", len(b.tx), min(gaps), max(gaps))
    b.save()


@cocotb.test()
async def receive_frames(dut):
    """Every length boundary is stored, checked, then forwarded as payload only."""
    b = await bring_up(dut)
    rng = Random(1503)
    expected, last_seq = b"", 0xffd         # sequence wraps; RX does not filter on it
    cases = [(n, {}) for n in (1, 2, 31, 32, 33, 43, 44, 64, 65)]
    cases += [(50, dict(da=BROADCAST)), (51, dict(sa=bytes.fromhex("0c1234567809")))]
    for i, (n, address) in enumerate(cases):
        payload = rng.randbytes(n)
        already = len(b.stamps[3])
        span = b.phy_send(rx_body(RX_FLOW, last_seq + i & 0xfff, payload, **address), toggle=bool(i & 1))
        await b.drained()
        expected += payload
        assert b.received(3, RX_FLOW) == expected, f"{n} bytes {address}"
        assert b.stamps[3][already] > span.end, "payload left before the FCS was received"
    count = await b.counters()
    assert count == dict(ok=len(cases), sent=0, bad=0, ovf=0), count
    # Largest frame, directly after one just as large that is thrown away. At the
    # simulation baud the status read lands in the first and the disable in the second.
    payload, already = rng.randbytes(384), len(b.stamps[3])
    b.phy_send(rx_body(RX_FLOW, 0, rng.randbytes(384)), fcs_xor=1)
    span = b.phy_send(rx_body(RX_FLOW, 1, payload))
    if agg.DIV == 8:
        assert await b.byte(MAC_STATUS) == S_RXB | S_EN
        await b.host.write(MAC_CFG, [0])
        assert span.start and b.rmii, "the disable missed the frame"
        assert await b.byte(MAC_CFG) == ENABLE | TX | RX | RX_FLOW << 2, "disabled during a frame"
    await b.drained()
    assert b.received(3, RX_FLOW) == expected + payload
    assert b.stamps[3][already] > span.end
    assert await b.byte(MAC_STATUS) == S_FCS | S_EN | (S_CFG if agg.DIV == 8 else 0)
    assert not b.tx
    b.save()


@cocotb.test()
async def rejected_frames(dut):
    """Nothing of a bad frame escapes, its cause is reported, and the next frame is fine."""
    b = await bring_up(dut)
    rng = Random(1504)
    seq, bad, good = 0, 0, []

    async def deliver():
        payload = rng.randbytes(rng.randrange(20, 60))
        b.phy_send(rx_body(RX_FLOW, seq, payload))
        good.append(payload)
        await b.drained()
        assert b.received(3, RX_FLOW) == b"".join(good), name

    name = "first clean frame"
    await deliver()

    user = rng.randbytes(60)
    long = rx_body(RX_FLOW, 1, rng.randbytes(384))
    flipped = bytearray(rx_body(RX_FLOW, 2, user))
    clean_crc = crc32(bytes(flipped))
    flipped[40] ^= 0x10                     # sent with the FCS of the original
    flipped = bytes(flipped)
    body = lambda **kw: rx_body(kw.pop("flow", RX_FLOW), 3, kw.pop("payload", user), **kw)
    # name, body, wire options, status bits of which one is required, bits that must stay clear
    form = (S_FORM, S_FCS | S_OVF)
    cases = [
        ("FCS bit", body(), dict(fcs_xor=1 << 31), S_FCS, S_FORM | S_OVF),
        ("payload bit", flipped, dict(fcs_xor=clean_crc ^ crc32(flipped)), S_FCS, S_FORM | S_OVF),
        ("384 bytes, bad FCS", long, dict(fcs_xor=1), S_FCS, S_FORM | S_OVF),
        ("other station", body(da=station(7)), {}, *form),
        ("multicast", body(da=bytes.fromhex("01005e000001")), {}, *form),
        ("multicast source", body(sa=bytes.fromhex("030000000002")), {}, *form),
        ("EtherType", body(etype=b"\x08\x00"), {}, *form),
        ("other flow", body(flow=RX_FLOW ^ 1), {}, *form),
        ("claims one more byte", body(claim=61), {}, *form),
        ("claims fewer bytes", body(claim=50), {}, *form),
        ("385 bytes", body(payload=rng.randbytes(385)), {}, S_FORM | S_OVF, S_FCS),
        ("runt, good FCS", body(payload=user[:20], pad=0), {}, *form),
        ("carrier lost", body(), dict(cut=50), S_FORM | S_FCS, S_OVF),
    ]
    for name, frame, options, need, forbid in cases:
        seq += 1
        bad += 1
        await b.host.write(MAC_STATUS, [FAULTS])
        b.phy_send(frame, **options)        # the clean frame follows after a minimum gap
        await deliver()
        status = await b.byte(MAC_STATUS)
        assert status & need and not status & (forbid | S_CFG | S_TXF), f"{name}: status {status:02x}"
        assert status & (S_EN | S_RXB) == S_EN, f"{name}: status {status:02x}"
    count = await b.counters()
    assert (count["ok"], count["bad"], count["sent"]) == (len(good), bad, 0), count

    # Faults are sticky across clean traffic and clear one bit at a time.
    name = "sticky faults"
    await b.host.write(MAC_STATUS, [FAULTS])
    b.phy_send(cases[0][1], **cases[0][2])
    b.phy_send(cases[3][1])
    await deliver()
    assert await b.byte(MAC_STATUS) == S_FCS | S_FORM | S_EN
    await b.host.write(MAC_STATUS, [S_FCS])
    assert await b.byte(MAC_STATUS) == S_FORM | S_EN
    await b.host.write(MAC_STATUS, [S_FORM])
    assert await b.byte(MAC_STATUS) == S_EN
    b.save()


@cocotb.test()
async def overflow_is_atomic(dut):
    """A frame that does not fit disappears whole; smaller and later frames still fit."""
    b = await bring_up(dut, rx_weight=0)
    rng = Random(1505)
    kept, lost, small, after = (rng.randbytes(n) for n in (300, 200, 60, 100))
    for seq, payload in enumerate((kept, lost, small)):
        b.phy_send(rx_body(RX_FLOW, seq, payload))
    await b.drained()
    assert not b.sync[3].bytes, "a paused flow was forwarded"
    count = await b.counters()
    assert (count["ok"], count["ovf"]) == (2, 1), count
    assert await b.byte(MAC_STATUS) == S_OVF | S_EN
    await b.host.write(MAC_STATUS, [S_OVF])
    await b.host.write(0x20 + RX_FLOW, [64])
    await b.drained()
    assert b.received(3, RX_FLOW) == kept + small
    b.phy_send(rx_body(RX_FLOW, 3, after))
    await b.drained()
    assert b.received(3, RX_FLOW) == kept + small + after
    count = await b.counters()
    assert (count["ok"], count["ovf"]) == (3, 1), count
    assert await b.byte(MAC_STATUS) == S_EN
    b.save()


@cocotb.test()
async def full_duplex(dut):
    """TX and RX share the same clocks while UART port 4 streams to raw port 5."""
    b = await bring_up(dut, tx_flows={2: TX_FLOW})
    rng = Random(1506)
    await b.uart_input(4, 4, 32)
    await b.sync_output(5, 4, framed=False)
    out, side = rng.randbytes(160), rng.randbytes(150)
    b.uart_send(2, out)
    await b.uart_done()
    b.uart_send(4, side)
    # At DIV=50 the host ACK alone outlasts this six-frame burst. Observe
    # TXEN while that reply is still on the wire, not after command return.
    release = cocotb.start_soon(b.host.write(0x20 + TX_FLOW, [64]))
    await b.until(lambda: b.tx_active, "first TX frame")
    first, last = rng.randbytes(250), rng.randbytes(120)
    spans = [b.phy_send(rx_body(RX_FLOW, 0, first)),
             b.phy_send(rx_body(RX_FLOW, 1, rng.randbytes(100)), fcs_xor=0x100),
             b.phy_send(rx_body(RX_FLOW, 2, last), toggle=True)]
    await release
    await b.until(lambda: sum(f.n for f in b.tx) >= len(out), "full TX burst")
    await b.uart_done()
    await b.drained()
    inside = sum(r.start <= t.start and t.end <= r.end for r in spans for t in b.tx)
    overlap = sum(max(0, min(r.end, t.end) - max(r.start, t.start) + 1) for r in spans for t in b.tx)
    dut._log.info("%d TX frames entirely inside an RX frame, %d shared clocks", inside, overlap)
    assert inside >= 1 and overlap >= 4 * 72
    assert [f.n for f in b.tx] == [32,32,32,32,31,1] and b.sent(TX_FLOW) == out
    assert b.received(3, RX_FLOW) == first + last
    assert b.received(5, 4) == side, "traffic beside the MAC was disturbed"
    count = await b.counters()
    assert count == dict(ok=2, sent=6, bad=1, ovf=0), count
    assert await b.byte(MAC_STATUS) == S_FCS | S_EN
    b.save()


@cocotb.test()
async def receive_only_g2(dut):
    """RX without TX on the receive gang, forwarded to a raw output."""
    b = await bring_up(dut, gang=G2, mode=RX, framed=False)
    rng = Random(1507)
    one, two = rng.randbytes(33), rng.randbytes(90)
    b.phy_send(rx_body(RX_FLOW, 0, one))
    b.phy_send(rx_body(RX_FLOW, 1, rng.randbytes(70)), fcs_xor=2)
    b.phy_send(rx_body(RX_FLOW, 2, two), toggle=True)
    await b.drained()
    assert b.received(3, RX_FLOW) == one + two, "raw output must carry payload only"
    count = await b.counters()
    assert count == dict(ok=2, sent=0, bad=1, ovf=0), count
    assert not b.tx
    b.save()


@cocotb.test()
async def sequence_and_saturation(dut):
    """260 one-byte frames against 260 runts: sequence bit 8, busy flag, 8-bit limits."""
    b = await bring_up(dut, tx_flows={2: TX_FLOW})
    rng = Random(1508)
    out, clean = rng.randbytes(260), rng.randbytes(40)
    await b.host.write(0x28, [1])
    b.uart_send(2, out)
    await b.uart_done()
    await b.host.write(0x20 + TX_FLOW, [64])
    for seq in range(260):
        b.phy_send(rx_body(RX_FLOW, seq, b"\xa5", pad=0))
    b.phy_send(rx_body(RX_FLOW, 260, clean))
    assert any([await b.byte(MAC_STATUS) & S_TXB for _ in range(3)]), "tx_busy never seen"
    await b.until(lambda: len(b.tx) == 260, "260 frames", limit=150000)
    await b.drained()
    assert b.sent(TX_FLOW) == out and all(f.n == 1 for f in b.tx)
    assert b.received(3, RX_FLOW) == clean
    count = await b.counters()
    assert count == dict(ok=1, sent=255, bad=255, ovf=0), count
    assert int.from_bytes(await b.host.read(0x70 + 2 * TX_FLOW, 2), "little") == 260
    assert not await b.byte(MAC_STATUS) & (S_TXB | S_RXB | S_TXF)
    b.save()


@cocotb.test()
async def cold_loop(dut):
    """Minimum startup regression: first frame after reset must not drive X."""
    await agg.start(dut)
    b = Bench(dut)
    for address, value in ((0,G1), (0x19,1), (0x20,32), (MAC_CFG,ENABLE|TX|RX)):
        await b.host.write(address,[value])
    b.monitor = True
    payload = bytes(range(17))
    span = b.phy_send(rx_body(0,0,payload))
    await b.clocks(2200)
    assert b.sent(0)==payload and len(b.tx)==2
    assert b.tx[0].start>span.end
    assert await b.byte(MAC_STATUS)==S_EN
    b.save()
