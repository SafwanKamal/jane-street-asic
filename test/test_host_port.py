"""Cocotb tests for the ASIC 8N1 framed UART host_port and AggHost helper."""
from random import Random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

from live.agg_host import AggHost, OP_ID, OP_READ, OP_WRITE
from live.protocol import Reject, packet, parse

DIV = 8
WDOG_CYCLES = 1 << 9


class RegFileSlave:
    """256-byte register file responding immediately or with 0..max_delay wait cycles."""

    def __init__(self, dut, *, max_delay=0, seed=0x4057):
        self.dut = dut
        self.max_delay = max_delay
        self.rng = Random(seed)
        self.mem = bytearray(256)
        self.writes = 0
        self.reads = 0
        self._stop = False
        self._task = None

    def start(self):
        self._stop = False
        self._task = cocotb.start_soon(self._run())
        return self

    def stop(self):
        self._stop = True
        if self._task is not None:
            self._task.cancel()
            self._task = None

    async def _run(self):
        dut = self.dut
        wait_left = None
        captured = None
        dut.bus_ready.value = 1 if self.max_delay == 0 else 0
        dut.bus_rdata.value = 0
        while not self._stop:
            await FallingEdge(dut.clk)
            if int(dut.bus_valid.value):
                req = (int(dut.bus_write.value), int(dut.bus_addr.value), int(dut.bus_wdata.value))
                if wait_left is None:
                    captured = req
                    wait_left = 0 if self.max_delay == 0 else self.rng.randint(0, self.max_delay)
                else:
                    # Valid/ready contract: master holds bus signals stable while waiting.
                    assert req == captured, f"bus changed during wait: {captured} -> {req}"
                if wait_left == 0:
                    dut.bus_ready.value = 1
                    write, addr, wdata = captured
                    if write:
                        self.mem[addr] = wdata
                        self.writes += 1
                    else:
                        dut.bus_rdata.value = self.mem[addr]
                        self.reads += 1
                    wait_left = None
                    captured = None
                else:
                    dut.bus_ready.value = 0
                    wait_left -= 1
            else:
                assert wait_left is None, "bus_valid dropped before bus_ready"
                dut.bus_ready.value = 1 if self.max_delay == 0 else 0
                dut.bus_rdata.value = 0


async def reset_dut(dut):
    dut.rst_n.value = 0
    dut.rx.value = 1
    dut.bus_ready.value = 0
    dut.bus_rdata.value = 0
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start(start_high=False))
    await RisingEdge(dut.clk)
    for _ in range(4):
        await FallingEdge(dut.clk)
    assert int(dut.tx.value) == 1
    assert int(dut.bus_valid.value) == 0
    assert int(dut.rx_errors.value) == 0
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


async def send_byte(dut, byte, *, div=DIV, stop_bit=1):
    bits = [0] + [(byte >> i) & 1 for i in range(8)] + [stop_bit]
    for bit in bits:
        dut.rx.value = bit
        for _ in range(div):
            await FallingEdge(dut.clk)
    if not stop_bit:
        dut.rx.value = 1


async def send_frame(dut, data, *, div=DIV):
    for byte in data:
        await send_byte(dut, byte, div=div)


async def recv_byte(dut, *, div=DIV, timeout=4000):
    for _ in range(timeout):
        await FallingEdge(dut.clk)
        if int(dut.tx.value) == 0:
            break
    else:
        raise AssertionError("timed out waiting for UART start bit")
    # Advance to center of start bit, then sample 8 LSB-first bits and stop bit.
    for _ in range(div // 2 - 1):
        await FallingEdge(dut.clk)
    assert int(dut.tx.value) == 0, "glitched start bit on TX"
    value = 0
    for i in range(8):
        for _ in range(div):
            await FallingEdge(dut.clk)
        value |= int(dut.tx.value) << i
    for _ in range(div):
        await FallingEdge(dut.clk)
    assert int(dut.tx.value) == 1, "missing stop bit on TX"
    return value


async def recv_frame(dut, *, div=DIV, timeout=4000):
    header = bytes([await recv_byte(dut, div=div, timeout=timeout) for _ in range(5)])
    assert header[:2] == b"\x5a\xa5", f"bad reply magic: {header[:2].hex()}"
    length = header[4]
    rest = bytes([await recv_byte(dut, div=div, timeout=timeout) for _ in range(length + 2)])
    return header + rest


async def exchange(dut, request, *, div=DIV):
    timeout = len(request) * 10 * div + 4000
    rx_task = cocotb.start_soon(recv_frame(dut, div=div, timeout=timeout))
    await send_frame(dut, request, div=div)
    return await rx_task


async def expect_reject(dut, tag, opcode, payload=b"", *, bad_crc=False, code):
    req = packet(tag, opcode, payload)
    if bad_crc:
        req = req[:-1] + bytes([req[-1] ^ 1])
    raw = await exchange(dut, req)
    try:
        parse(raw, tag)
    except Reject as exc:
        assert exc.code == code, f"expected status {code}, got {exc.code}"
        assert raw[4] == 0, f"expected empty error body, got length {raw[4]}"
        return
    raise AssertionError(f"expected status {code}, got OK")


@cocotb.test()
async def id_and_64b_rw_immediate(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=0).start()
    try:
        # Check ID
        raw = await exchange(dut, packet(1, OP_ID))
        assert parse(raw, 1) == b"AGG1"
        assert int(dut.rx_errors.value) == 0

        # Write 64 bytes in 4-byte frames (max WRITE payload = addr + 4 data bytes) and read all 64 back in one frame.
        base = 0x40
        pattern = bytes((i * 37 + 11) & 0xFF for i in range(64))
        tag = 2
        for off in range(0, 64, 4):
            assert parse(await exchange(dut, packet(tag, OP_WRITE, bytes([base + off]) + pattern[off:off + 4])), tag) == b""
            tag += 1
        assert slave.mem[base:base + 64] == pattern
        assert slave.writes == 64

        got = parse(await exchange(dut, packet(tag, OP_READ, bytes([base, 64]))), tag)
        tag += 1
        assert got == pattern
        assert slave.reads == 64

        # Check 8-bit address wraparound at 0xFE..0x01.
        wrap = bytes([0xDE, 0xAD, 0xBE, 0xEF])
        assert parse(await exchange(dut, packet(tag, OP_WRITE, bytes([0xFE]) + wrap)), tag) == b""
        tag += 1
        assert bytes([slave.mem[0xFE], slave.mem[0xFF], slave.mem[0x00], slave.mem[0x01]]) == wrap
        assert parse(await exchange(dut, packet(tag, OP_READ, bytes([0xFE, 4]))), tag) == wrap
        assert int(dut.rx_errors.value) == 0
    finally:
        slave.stop()


@cocotb.test()
async def rw_with_random_bus_delays(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=3, seed=0x1234).start()
    try:
        rng = Random(0xBEEF)
        base = 0x80
        pattern = bytes(rng.randrange(256) for _ in range(64))
        tag = 10
        for off in range(0, 64, 4):
            assert parse(await exchange(dut, packet(tag, OP_WRITE, bytes([base + off]) + pattern[off:off + 4])), tag) == b""
            tag += 1
        assert slave.mem[base:base + 64] == pattern

        got = parse(await exchange(dut, packet(tag, OP_READ, bytes([base, 64]))), tag)
        tag += 1
        assert got == pattern

        # Exercise varied write (1..4 bytes per frame) and read lengths under random 0..3 cycle wait states.
        for length in (1, 2, 3, 4, 7, 16, 63):
            addr = rng.randrange(256)
            data = bytes(rng.randrange(256) for _ in range(length))
            for off in range(0, length, 4):
                chunk = data[off:off + 4]
                assert parse(await exchange(dut, packet(tag, OP_WRITE, bytes([(addr + off) & 0xFF]) + chunk)), tag) == b""
                tag = (tag + 1) & 0xFF
            got = parse(await exchange(dut, packet(tag, OP_READ, bytes([addr, length]))), tag)
            assert got == data
            tag = (tag + 1) & 0xFF
        assert int(dut.rx_errors.value) == 0
    finally:
        slave.stop()


@cocotb.test()
async def crc_failure_has_no_side_effects(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=1, seed=0x77).start()
    try:
        for i in range(256):
            slave.mem[i] = (i ^ 0xA5) & 0xFF
        snapshot = bytes(slave.mem)

        # Flip a CRC bit on a WRITE frame -> status 1, zero bus writes.
        await expect_reject(dut, 30, OP_WRITE, bytes([0x10, 0x11, 0x22, 0x33]), bad_crc=True, code=1)
        assert bytes(slave.mem) == snapshot
        assert slave.writes == 0 and slave.reads == 0
        assert int(dut.rx_errors.value) == 1

        # Corrupt a body byte directly on the wire -> status 1, zero bus writes.
        corrupt = bytearray(packet(31, OP_WRITE, bytes([0x20, 0x55, 0x66])))
        corrupt[6] ^= 0x80
        raw = await exchange(dut, bytes(corrupt))
        try:
            parse(raw, 31)
        except Reject as exc:
            assert exc.code == 1 and raw[4] == 0
        else:
            raise AssertionError("corrupted body byte was not rejected")
        assert bytes(slave.mem) == snapshot
        assert slave.writes == 0 and slave.reads == 0
        assert int(dut.rx_errors.value) == 2

        # Link remains healthy after CRC errors.
        assert parse(await exchange(dut, packet(32, OP_ID)), 32) == b"AGG1"
    finally:
        slave.stop()


@cocotb.test()
async def bad_opcode_and_bad_length(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=0).start()
    try:
        cases = [
            (40, 0x03, b""),                  # unknown opcode
            (41, 0xFF, b"\x01\x02"),          # unknown opcode with body
            (42, OP_ID, b"\x00"),             # ID expects empty body
            (43, OP_WRITE, b""),                    # WRITE missing addr and data
            (44, OP_WRITE, b"\x10"),                # WRITE missing data
            (45, OP_WRITE, b"\x10" + bytes(5)),     # WRITE too long (len 6 > 5)
            (46, OP_WRITE, b"\x10" + bytes(63)),    # WRITE too long (len 64 > 5)
            (47, OP_READ, b""),                     # READ wrong length (0)
            (48, OP_READ, b"\x10"),                 # READ wrong length (1)
            (49, OP_READ, b"\x10\x01\x02"),         # READ wrong length (3)
            (50, OP_READ, b"\x10\x00"),             # READ count == 0
            (51, OP_READ, b"\x10\x41"),             # READ count == 65 (> 64)
        ]
        for tag, op, payload in cases:
            await expect_reject(dut, tag, op, payload, code=2)

        assert slave.writes == 0 and slave.reads == 0
        assert int(dut.rx_errors.value) == 0

        # Valid command still works immediately after rejections.
        assert parse(await exchange(dut, packet(52, OP_ID)), 52) == b"AGG1"
    finally:
        slave.stop()


@cocotb.test()
async def watchdog_and_framing_recovery(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=0).start()
    try:
        # Truncated WRITE frame mid-body: stalls until watchdog returns receiver to SYNC.
        truncated = b"\xa5\x5a\x60\x01\x05\x30\xaa\xbb"
        await send_frame(dut, truncated)
        for _ in range(WDOG_CYCLES + 40):
            await FallingEdge(dut.clk)
            assert int(dut.tx.value) == 1, "unexpected TX activity on truncated frame"
        assert slave.writes == 0
        assert int(dut.rx_errors.value) == 1

        # Valid frame succeeds immediately after watchdog recovery.
        assert parse(await exchange(dut, packet(61, OP_ID)), 61) == b"AGG1"

        # Truncated header also recovers via watchdog.
        await send_frame(dut, b"\xa5\x5a\x62")
        for _ in range(WDOG_CYCLES + 40):
            await FallingEdge(dut.clk)
            assert int(dut.tx.value) == 1
        assert int(dut.rx_errors.value) == 2

        # Framing error (bad stop bit) increments rx_errors and recovers cleanly.
        await send_byte(dut, 0xA5, stop_bit=0)
        for _ in range(DIV * 2):
            await FallingEdge(dut.clk)
        assert int(dut.rx_errors.value) == 3

        assert parse(await exchange(dut, packet(63, OP_WRITE, bytes([0x30, 0x99]))), 63) == b""
        assert slave.mem[0x30] == 0x99
        assert parse(await exchange(dut, packet(64, OP_READ, bytes([0x30, 1]))), 64) == b"\x99"
    finally:
        slave.stop()


@cocotb.test()
async def back_to_back_frames(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=3, seed=0x999).start()
    try:
        # Send mixed frames with zero extra idle clocks between reply stop bit and next 0xA5.
        payload = bytes(range(1, 33))
        assert parse(await exchange(dut, packet(70, OP_ID)), 70) == b"AGG1"
        tag = 71
        for off in range(0, len(payload), 4):
            assert parse(await exchange(dut, packet(tag, OP_WRITE, bytes([0x20 + off]) + payload[off:off + 4])), tag) == b""
            tag += 1
        assert parse(await exchange(dut, packet(tag, OP_READ, bytes([0x20, len(payload)]))), tag) == payload
        tag += 1
        await expect_reject(dut, tag, OP_WRITE, bytes([0x20, 0x00]), bad_crc=True, code=1)
        tag += 1
        await expect_reject(dut, tag, 0x77, b"", code=2)
        tag += 1
        assert parse(await exchange(dut, packet(tag, OP_READ, bytes([0x20, len(payload)]))), tag) == payload
        tag += 1
        assert parse(await exchange(dut, packet(tag, OP_ID)), tag) == b"AGG1"
        assert int(dut.rx_errors.value) == 1
    finally:
        slave.stop()


@cocotb.test()
async def agg_host_matches_rtl(dut):
    """Verify AggHost helper packets/chunking match RTL host_port byte-for-byte."""
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=2, seed=0x555).start()
    try:
        # Reference synchronous transport mirroring host_port so we can record AggHost traffic
        # and replay every wire request through the RTL DUT to assert identical replies.
        ref_mem = bytearray(256)
        transcript = []

        class RefTransport:
            def exchange(self, req):
                tag, op, length = req[2], req[3], req[4]
                body = req[5:-2]
                if op == OP_ID and length == 0:
                    st, rbody = 0, b"AGG1"
                elif op == OP_WRITE and 2 <= length <= 5:
                    addr = body[0]
                    for i, b in enumerate(body[1:]):
                        ref_mem[(addr + i) & 0xFF] = b
                    st, rbody = 0, b""
                elif op == OP_READ and length == 2 and 1 <= body[1] <= 64:
                    addr, cnt = body[0], body[1]
                    st, rbody = 0, bytes(ref_mem[(addr + i) & 0xFF] for i in range(cnt))
                else:
                    st, rbody = 2, b""
                from binascii import crc_hqx
                import struct
                core = bytes((tag, st, len(rbody))) + rbody
                reply = b"\x5a\xa5" + core + struct.pack("<H", crc_hqx(core, 0xFFFF))
                transcript.append((req, reply))
                return reply

        host = AggHost(RefTransport())
        assert host.id() == b"AGG1"
        block = bytes((i * 19 + 5) & 0xFF for i in range(64))
        host.write(0x50, block)
        assert host.read(0x50, 64) == block
        big = bytes((i * 7 + 3) & 0xFF for i in range(130))
        host.write(0xA0, big)
        assert host.read(0xA0, 130) == big

        # Replay every frame emitted by AggHost against the real RTL DUT.
        for req, expected_reply in transcript:
            actual_reply = await exchange(dut, req)
            assert actual_reply == expected_reply
        assert slave.mem == ref_mem
        assert int(dut.rx_errors.value) == 0
    finally:
        slave.stop()


@cocotb.test()
async def rx_errors_saturation_and_sync_edges(dut):
    await reset_dut(dut)
    slave = RegFileSlave(dut, max_delay=0).start()
    try:
        # Glitch shorter than DIV/2 on RX must be ignored without incrementing rx_errors.
        dut.rx.value = 0
        await FallingEdge(dut.clk)
        dut.rx.value = 1
        for _ in range(DIV * 2):
            await FallingEdge(dut.clk)
        assert int(dut.rx_errors.value) == 0

        # Overlapping 0xA5 preamble (A5 A5 5A ...) must still sync cleanly.
        assert parse(await exchange(dut, b"\xa5" + packet(80, OP_ID)), 80) == b"AGG1"

        # Header length > 64 increments rx_errors and returns to SYNC without replying.
        await send_frame(dut, b"\xa5\x5a\x51\x01\x41")
        for _ in range(DIV * 4):
            await FallingEdge(dut.clk)
            assert int(dut.tx.value) == 1
        assert int(dut.rx_errors.value) == 1
        assert parse(await exchange(dut, packet(81, OP_ID)), 81) == b"AGG1"

        # Saturate the 8-bit rx_errors counter past 255 and confirm it holds at 255.
        for _ in range(260):
            await send_byte(dut, 0x00, stop_bit=0)
            await FallingEdge(dut.clk)
        # Allow idle-high recovery time after a line-low break before the next frame.
        for _ in range(DIV * 12):
            await FallingEdge(dut.clk)
        assert int(dut.rx_errors.value) == 255
        assert parse(await exchange(dut, packet(82, OP_ID)), 82) == b"AGG1"
        assert int(dut.rx_errors.value) == 255
    finally:
        slave.stop()
