"""Pin-level verification of src/agg_spi.v against independent Python SPI peers.

The peers observe and drive only the registered pad signals around the DUT
(1 output register, 2 input synchronizer flops). No internal DUT state is read.
"""
from random import Random

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge, Timer, with_timeout
from cocotb.utils import get_sim_time

OK, ERR_COUNT, ERR_SHORT, ERR_LONG, ERR_RATE = range(5)
CLK_NS = 20

peers = []


def ns():
    return get_sim_time("ps") / 1000.0


def attach(coro):
    task = cocotb.start_soon(coro)
    peers.append(task)
    return task


def pack_words(words, bits):
    """Pack integer words (1..16 bits) into external TX/RX byte bank format."""
    out = bytearray()
    if bits <= 8:
        for w in words:
            out.append(w & 0xFF)
    else:
        for w in words:
            out.append(w & 0xFF)
            out.append((w >> 8) & 0xFF)
    return bytes(out)


def unpack_words(data, bits):
    """Unpack external RX byte bank into integer words."""
    if bits <= 8:
        return list(data)
    assert len(data) % 2 == 0
    return [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]


def word_to_bits(word, bits, lsb):
    order = range(bits) if lsb else range(bits - 1, -1, -1)
    return [(word >> i) & 1 for i in order]


def bits_to_word(bit_list, lsb):
    val = 0
    for i, bit in enumerate(bit_list):
        if lsb:
            val |= bit << i
        else:
            val = (val << 1) | bit
    return val


async def reset(dut, *, target=0, cpol=0, cpha=0, lsb=0, half=6, count=1, bits=8):
    while peers:
        peers.pop().cancel()
    dut.rst_n.value = 0
    dut.enable.value = 0
    dut.start.value = 0
    dut.target.value = target
    dut.cpol.value = cpol
    dut.cpha.value = cpha
    dut.lsb.value = lsb
    dut.half_period.value = half
    dut.count.value = count
    dut.bits_m1.value = bits - 1
    dut.peer_sck.value = cpol
    dut.peer_cs.value = 1
    dut.peer_di.value = 0
    for i in range(16):
        dut.tx_mem[i].value = 0
        dut.rx_mem[i].value = 0xAA
    await Timer(105, "ns")
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await Timer(80, "ns")
    await FallingEdge(dut.clk)
    dut.rx_count.value = 0
    dut.done_count.value = 0
    dut.rx_log_len.value = 0
    dut.rx_overlap_done.value = 0
    dut.enable.value = 1
    await Timer(60, "ns")


def load_tx(dut, tx_bytes):
    for i, b in enumerate(tx_bytes):
        dut.tx_mem[i].value = b


def read_rx(dut, nbytes):
    return [int(dut.rx_mem[i].value) for i in range(nbytes)]


def check_rx_log(dut, expected_len):
    assert int(dut.rx_overlap_done.value) == 0, "rx_valid overlapped done"
    got_len = int(dut.rx_log_len.value)
    assert got_len == expected_len, f"rx_log_len={got_len} expected={expected_len}"
    seq = [int(dut.rx_idx_log[i].value) for i in range(got_len)]
    assert seq == list(range(expected_len)), f"non-monotonic rx_index: {seq}"


class SpiSlave:
    """Independent wire-only SPI peripheral peer for controller tests.

    Drives peer_di after optional clock-to-out delay t_v_ns, monitors MOSI,
    SCK polarity/phase, OE, and exact half-period / CS setup & hold timing.
    """

    def __init__(self, dut, *, cpol, cpha, lsb, bits, reply_words,
                 t_v_ns=0, change_on_sample=False):
        self.dut = dut
        self.cpol = cpol
        self.cpha = cpha
        self.lsb = lsb
        self.bits = bits
        self.reply_bits = [b for w in reply_words for b in word_to_bits(w, bits, lsb)]
        self.t_v_ns = t_v_ns
        self.change_on_sample = change_on_sample
        self.frames = []
        self.cur_bits = []
        self.wave = []
        self.tx_pos = 0
        attach(self._run())

    def _schedule_miso(self, val):
        if self.t_v_ns <= 0:
            self.dut.peer_di.value = val
        else:
            async def delayed():
                await Timer(self.t_v_ns, "ns")
                self.dut.peer_di.value = val
            attach(delayed())

    async def _run(self):
        d = self.dut
        cs_prev = int(d.cs_pad.value)
        sck_prev = int(d.sck_pad.value)
        dout_prev = int(d.dout_pad.value)
        while True:
            await d.bus_lines.value_change
            cs = int(d.cs_pad.value)
            sck = int(d.sck_pad.value)
            dout = int(d.dout_pad.value)
            oe = int(d.oe_pad.value)
            t = ns()

            if cs != cs_prev:
                self.wave.append((t, "cs", cs, sck, dout, oe))
                if cs == 0:
                    assert sck == self.cpol, f"SCK != CPOL on CS fall ({sck} vs {self.cpol})"
                    assert oe == 1, "MOSI OE must be 1 when CS falls"
                    self.cur_bits = []
                    self.tx_pos = 0
                    if (self.cpha == 0 or self.change_on_sample) and self.reply_bits:
                        self._schedule_miso(self.reply_bits[0])
                        self.tx_pos = 1
                else:
                    assert sck == self.cpol, f"SCK != CPOL on CS rise ({sck} vs {self.cpol})"
                    assert len(self.cur_bits) % self.bits == 0, \
                        f"incomplete word: {len(self.cur_bits)} bits for W={self.bits}"
                    words = [
                        bits_to_word(self.cur_bits[i:i + self.bits], self.lsb)
                        for i in range(0, len(self.cur_bits), self.bits)
                    ]
                    self.frames.append(words)
                cs_prev = cs

            if sck != sck_prev:
                self.wave.append((t, "sck", cs, sck, dout, oe))
                if cs == 0:
                    assert oe == 1, "MOSI OE dropped during transfer"
                    leading = (sck_prev == self.cpol) and (sck != self.cpol)
                    sample = (not leading) if self.cpha else leading
                    if sample:
                        self.cur_bits.append(dout)
                        if self.change_on_sample:
                            nxt = self.reply_bits[self.tx_pos] if self.tx_pos < len(self.reply_bits) else 0
                            self.tx_pos += 1
                            self._schedule_miso(nxt)
                    else:
                        if not self.change_on_sample:
                            nxt = self.reply_bits[self.tx_pos] if self.tx_pos < len(self.reply_bits) else 0
                            self.tx_pos += 1
                            self._schedule_miso(nxt)
                sck_prev = sck

            if dout != dout_prev:
                self.wave.append((t, "dout", cs, sck, dout, oe))
                dout_prev = dout

    def check_timing(self, half_period, expected_edges):
        half_ns = half_period * CLK_NS
        cs_fell = None
        last_sck = None
        last_dout = None
        sck_edges = 0
        cs_hold = None
        for t, kind, cs, sck, dout, _ in self.wave:
            if kind == "cs" and cs == 0:
                cs_fell = t
                last_sck = None
                sck_edges = 0
            elif kind == "sck" and cs == 0:
                sck_edges += 1
                if last_sck is None:
                    assert abs((t - cs_fell) - half_ns) < 1.0, \
                        f"CS setup {t - cs_fell} ns != {half_ns} ns"
                else:
                    assert abs((t - last_sck) - half_ns) < 1.0, \
                        f"SCK half-period {t - last_sck} ns != {half_ns} ns at edge {sck_edges}"
                leading = (sck != self.cpol)
                sample = (not leading) if self.cpha else leading
                if sample and last_dout is not None:
                    assert t - last_dout >= half_ns - 1.0, \
                        f"MOSI setup {t - last_dout} ns < {half_ns} ns"
                last_sck = t
            elif kind == "dout" and cs == 0:
                last_dout = t
            elif kind == "cs" and cs == 1:
                assert sck_edges == expected_edges, \
                    f"expected {expected_edges} SCK edges, saw {sck_edges}"
                cs_hold = t - last_sck
                assert abs(cs_hold - half_ns) < 1.0, \
                    f"CS hold {cs_hold} ns != {half_ns} ns"
        assert cs_hold is not None, "no completed CS frame observed"


async def controller_xfer(dut, tx_bytes, *, count, bits=8, half=6, expect_err=OK):
    await FallingEdge(dut.clk)
    dut.count.value = count
    dut.bits_m1.value = bits - 1
    dut.half_period.value = half
    dut.rx_log_len.value = 0
    dut.rx_overlap_done.value = 0
    load_tx(dut, tx_bytes)
    done_before = int(dut.done_count.value)
    rx_before = int(dut.rx_count.value)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    if expect_err == OK:
        assert int(dut.busy.value) == 1
        await with_timeout(FallingEdge(dut.busy), 5, "ms")
        await FallingEdge(dut.clk)
        assert int(dut.done.value) == 1, "done must rise as busy falls"
        assert int(dut.cs_pad.value) == 1, "CS pad must already be high when done"
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        assert int(dut.done.value) == 0, "done must be a single-cycle pulse"
    else:
        assert int(dut.busy.value) == 0 and int(dut.done.value) == 1
        await FallingEdge(dut.clk)
        assert int(dut.busy.value) == 0 and int(dut.done.value) == 0
    assert int(dut.done_count.value) == done_before + 1, "done must pulse once"
    err = int(dut.last_error.value)
    assert err == expect_err, f"error={err} expected={expect_err}"
    got_n = int(dut.rx_count.value) - rx_before
    return err, read_rx(dut, got_n)


# ---- Controller Tests ----------------------------------------------------

@cocotb.test()
async def controller_modes_and_orders(dut):
    """All four SPI modes and both bit orders with exact wire timing checks."""
    rng = Random(101)
    for mode in range(4):
        cpol, cpha = mode >> 1, mode & 1
        for lsb in (0, 1):
            await reset(dut, target=0, cpol=cpol, cpha=cpha, lsb=lsb, half=6)
            tx_words = [rng.randrange(256) for _ in range(5)]
            rx_words = [rng.randrange(256) for _ in range(5)]
            slave = SpiSlave(dut, cpol=cpol, cpha=cpha, lsb=lsb, bits=8,
                             reply_words=rx_words, t_v_ns=20)
            _, got = await controller_xfer(dut, pack_words(tx_words, 8), count=5, bits=8, half=6)
            assert slave.frames == [tx_words], (mode, lsb, slave.frames, tx_words)
            assert got == rx_words, (mode, lsb, got, rx_words)
            check_rx_log(dut, 5)
            slave.check_timing(6, 5 * 8 * 2)
            # Independent RX bank leaves untouched slots intact.
            assert [int(dut.rx_mem[i].value) for i in range(5, 16)] == [0xAA] * 11
            # TX bank is never modified by RX traffic.
            assert [int(dut.tx_mem[i].value) for i in range(5)] == tx_words


@cocotb.test()
async def controller_word_widths(dut):
    """Every word width 1..16 bits, both bit orders, dirty TX high bits, max counts."""
    rng = Random(202)
    for bits in range(1, 17):
        mask = (1 << bits) - 1
        max_cnt = 16 if bits <= 8 else 8
        for lsb in (0, 1):
            cpol, cpha = (bits >> 1) & 1, bits & 1
            await reset(dut, target=0, cpol=cpol, cpha=cpha, lsb=lsb, half=5)
            for cnt in (1, max_cnt):
                tx_clean = [rng.randrange(mask + 1) for _ in range(cnt)]
                # Put non-zero junk in unused upper bits of TX bytes to ensure masking.
                junk = (~mask) & (0xFF if bits <= 8 else 0xFFFF)
                tx_dirty = [w | junk for w in tx_clean]
                rx_words = [rng.randrange(mask + 1) for _ in range(cnt)]
                slave = SpiSlave(dut, cpol=cpol, cpha=cpha, lsb=lsb, bits=bits,
                                 reply_words=rx_words, t_v_ns=15)
                tx_bytes = pack_words(tx_dirty, bits)
                _, got_bytes = await controller_xfer(dut, tx_bytes, count=cnt, bits=bits, half=5)
                nbytes = cnt * (2 if bits > 8 else 1)
                assert len(got_bytes) == nbytes
                assert slave.frames == [tx_clean], (bits, lsb, cnt, slave.frames, tx_clean)
                assert got_bytes == list(pack_words(rx_words, bits)), \
                    (bits, lsb, cnt, got_bytes, list(pack_words(rx_words, bits)))
                assert unpack_words(got_bytes, bits) == rx_words
                check_rx_log(dut, nbytes)
                slave.check_timing(5, cnt * bits * 2)


@cocotb.test()
async def controller_rates_and_sync(dut):
    """Min half_period=5 with slow slave t_V, sample-edge peer, and max half_period=255."""
    # Min half_period=5 (100 ns) with slave t_V up to 85 ns (proves full 3-cycle pipeline compensation).
    for t_v in (0, 25, 50, 85):
        for cpha in (0, 1):
            await reset(dut, target=0, cpol=cpha, cpha=cpha, lsb=0, half=5)
            tx = [0xA5, 0x3C, 0xF0]
            rx = [0x5A, 0xC3, 0x0F]
            slave = SpiSlave(dut, cpol=cpha, cpha=cpha, lsb=0, bits=8,
                             reply_words=rx, t_v_ns=t_v)
            _, got = await controller_xfer(dut, bytes(tx), count=3, bits=8, half=5)
            assert slave.frames == [tx] and got == rx
            slave.check_timing(5, 3 * 8 * 2)

    # Peer that shifts MISO right after the sample edge (like agg_transaction test peer).
    for mode in range(4):
        cpol, cpha = mode >> 1, mode & 1
        await reset(dut, target=0, cpol=cpol, cpha=cpha, lsb=mode & 1, half=5)
        tx = [0x0B, 0x00, 0x12, 0x34]
        rx = [0x00, 0xAD, 0x1D, 0xF2]
        slave = SpiSlave(dut, cpol=cpol, cpha=cpha, lsb=mode & 1, bits=8,
                         reply_words=rx, t_v_ns=10, change_on_sample=True)
        _, got = await controller_xfer(dut, bytes(tx), count=4, bits=8, half=5)
        assert slave.frames == [tx] and got == rx

    # Max half_period = 255 (no 8-bit timer overflow, exact 5100 ns half-period).
    await reset(dut, target=0, cpol=1, cpha=1, lsb=0, half=255)
    tx, rx = [0x81], [0x7E]
    slave = SpiSlave(dut, cpol=1, cpha=1, lsb=0, bits=8, reply_words=rx, t_v_ns=30)
    _, got = await controller_xfer(dut, bytes(tx), count=1, bits=8, half=255)
    assert slave.frames == [tx] and got == rx
    slave.check_timing(255, 16)


class Adxl362Peer:
    """Behavioral ADXL362 SPI accelerometer (Mode 0, MSB-first, t_V = 30 ns)."""

    def __init__(self, dut):
        self.dut = dut
        self.regs = {
            0x00: 0xAD,  # DEVID_AD
            0x01: 0x1D,  # DEVID_MST
            0x02: 0xF2,  # PARTID
            0x03: 0x02,  # REVID
            0x0E: 0x34,  # XDATA_L (12-bit signed +0x134)
            0x0F: 0x01,  # XDATA_H
            0x10: 0xC0,  # YDATA_L (-0x040 = 0xFC0)
            0x11: 0x0F,  # YDATA_H
            0x12: 0x00,  # ZDATA_L (+0x400 = 1g)
            0x13: 0x04,  # ZDATA_H
            0x2C: 0x13,  # FILTER_CTL reset default
            0x2D: 0x00,  # POWER_CTL reset default
        }
        self.fifo = [0x0134, 0x4FC0, 0x8400]  # X, Y, Z tagged 16-bit LE entries
        self.fifo_bytes = pack_words(self.fifo, 16)
        self.cs_times = []
        attach(self._run())

    def _drive(self, val):
        async def later():
            await Timer(30, "ns")  # ADXL362 max t_V = 30 ns
            self.dut.peer_di.value = val
        attach(later())

    async def _run(self):
        d = self.dut
        cs_prev = int(d.cs_pad.value)
        sck_prev = int(d.sck_pad.value)
        cs_fell = cs_rose = last_sck = None
        state = "idle"
        cmd = addr = bit_idx = rx_byte = tx_byte = fifo_pos = 0
        while True:
            await d.bus_lines.value_change
            cs, sck, mosi = int(d.cs_pad.value), int(d.sck_pad.value), int(d.dout_pad.value)
            t = ns()
            if cs != cs_prev:
                if cs == 0:
                    assert sck == 0, "ADXL362 requires CPOL=0 at CS fall"
                    if cs_rose is not None:
                        assert t - cs_rose >= 20.0, f"ADXL362 t_CSD violated: {t - cs_rose} ns"
                    cs_fell, last_sck = t, None
                    state, bit_idx, rx_byte, tx_byte = "cmd", 0, 0, 0
                    self._drive(0)
                else:
                    assert sck == 0, "ADXL362 requires CPOL=0 at CS rise"
                    assert last_sck is not None and t - last_sck >= 20.0, "ADXL362 t_CSH violated"
                    cs_rose = t
                    self.cs_times.append((cs_fell, cs_rose))
                    state = "idle"
                cs_prev = cs
            if sck != sck_prev:
                if cs == 0:
                    if sck == 1:  # Mode 0 rising edge: sample MOSI
                        if last_sck is None:
                            assert t - cs_fell >= 20.0, "ADXL362 t_CSS violated"
                        else:
                            assert t - last_sck >= 100.0, "ADXL362 SCLK > 5 MHz"
                        rx_byte = ((rx_byte << 1) | mosi) & 0xFF
                        bit_idx += 1
                        if bit_idx == 8:
                            bit_idx = 0
                            if state == "cmd":
                                cmd = rx_byte
                                if cmd == 0x0D:
                                    state = "fifo"
                                    fifo_pos = 0
                                    tx_byte = self.fifo_bytes[0]
                                else:
                                    state = "addr"
                                    tx_byte = 0
                            elif state == "addr":
                                addr = rx_byte
                                if cmd == 0x0B:
                                    state = "read"
                                    tx_byte = self.regs.get(addr, 0)
                                elif cmd == 0x0A:
                                    state = "write"
                                    tx_byte = 0
                            elif state == "write":
                                if 0x20 <= addr <= 0x2E:
                                    self.regs[addr] = rx_byte
                                addr = (addr + 1) & 0xFF
                                tx_byte = 0
                            elif state == "read":
                                addr = (addr + 1) & 0xFF
                                tx_byte = self.regs.get(addr, 0)
                            elif state == "fifo":
                                fifo_pos += 1
                                tx_byte = self.fifo_bytes[fifo_pos] if fifo_pos < len(self.fifo_bytes) else 0
                    else:  # Mode 0 falling edge: drive next MISO bit
                        self._drive((tx_byte >> (7 - bit_idx)) & 1)
                    last_sck = t
                sck_prev = sck


@cocotb.test()
async def controller_adxl362_transactions(dut):
    """End-to-end ADXL362 ID read, register write/verify, XYZ burst, and FIFO read."""
    await reset(dut, target=0, cpol=0, cpha=0, lsb=0, half=5)
    adxl = Adxl362Peer(dut)

    # 1. Burst read ID registers 0x00..0x03 under one CS at 5 MHz (half_period=5).
    _, got = await controller_xfer(dut, bytes([0x0B, 0x00, 0, 0, 0, 0]), count=6, bits=8, half=5)
    assert got[2:] == [0xAD, 0x1D, 0xF2, 0x02], got

    # 2. Write FILTER_CTL (0x2C = 0x52) and POWER_CTL (0x2D = 0x02: measurement mode).
    _, _ = await controller_xfer(dut, bytes([0x0A, 0x2C, 0x52, 0x02]), count=4, bits=8, half=6)
    assert adxl.regs[0x2C] == 0x52 and adxl.regs[0x2D] == 0x02

    # 3. Read back FILTER_CTL and POWER_CTL.
    _, got = await controller_xfer(dut, bytes([0x0B, 0x2C, 0, 0]), count=4, bits=8, half=6)
    assert got[2:] == [0x52, 0x02], got

    # 4. Burst read 6-byte 12-bit XYZ data registers 0x0E..0x13.
    _, got = await controller_xfer(dut, bytes([0x0B, 0x0E, 0, 0, 0, 0, 0, 0]), count=8, bits=8, half=5)
    assert got[2:] == [0x34, 0x01, 0xC0, 0x0F, 0x00, 0x04], got

    # 5. Read 3 FIFO entries (1 command byte + 6 LE sample bytes).
    _, got = await controller_xfer(dut, bytes([0x0D, 0, 0, 0, 0, 0, 0]), count=7, bits=8, half=5)
    assert unpack_words(got[1:], 16) == adxl.fifo, got
    assert len(adxl.cs_times) == 5


@cocotb.test()
async def controller_invalid_and_abort(dut):
    """Invalid count/rate, start while busy, back-to-back CS high, disable abort."""
    await reset(dut, target=0, cpol=1, cpha=0, lsb=0, half=6)

    # Track any CS fall or SCK edge during rejected launches.
    wire_events = []

    async def watch():
        while True:
            await dut.bus_lines.value_change
            wire_events.append((int(dut.cs_pad.value), int(dut.sck_pad.value)))
    watcher = attach(watch())

    # Invalid counts for narrow (8-bit) and wide (9-bit, 16-bit).
    for bits, bad_counts in ((8, (0, 17, 31)), (9, (0, 9, 16, 31)), (16, (0, 9, 12))):
        for cnt in bad_counts:
            _, got = await controller_xfer(dut, b"\x55", count=cnt, bits=bits,
                                           half=6, expect_err=ERR_COUNT)
            assert got == []
    # Invalid half_period (0..4).
    for hp in (0, 1, 2, 3, 4):
        _, got = await controller_xfer(dut, b"\x55", count=1, bits=8,
                                       half=hp, expect_err=ERR_RATE)
        assert got == []
    # Invalid count takes priority over invalid rate.
    await controller_xfer(dut, b"\x55", count=0, bits=8, half=2, expect_err=ERR_COUNT)
    assert not wire_events, f"rejected starts moved pins: {wire_events}"
    watcher.cancel()

    # Start while busy is ignored; back-to-back start on done keeps CS high >= half_period.
    await reset(dut, target=0, cpol=0, cpha=0, lsb=0, half=6)
    slave = SpiSlave(dut, cpol=0, cpha=0, lsb=0, bits=8, reply_words=[0x11, 0x22])
    load_tx(dut, bytes([0xA1, 0xB2]))
    dut.count.value = 2
    dut.bits_m1.value = 7
    dut.half_period.value = 6
    await FallingEdge(dut.clk)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await Timer(500, "ns")
    await FallingEdge(dut.clk)
    assert int(dut.busy.value) == 1
    dut.start.value = 1  # ignored while busy
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await with_timeout(RisingEdge(dut.done), 500, "us")
    # Issue a second start immediately while done is high.
    load_tx(dut, bytes([0xC3, 0xD4]))
    dut.start.value = 1
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await with_timeout(FallingEdge(dut.busy), 500, "us")
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    assert int(dut.done_count.value) == 2 and int(dut.last_error.value) == OK
    assert slave.frames == [[0xA1, 0xB2], [0xC3, 0xD4]]
    # Verify CS high gap between the two back-to-back frames is >= half_period * 20 ns.
    cs_edges = [(t, cs) for t, kind, cs, _, _, _ in slave.wave if kind == "cs"]
    assert len(cs_edges) == 4
    cs_high_gap = cs_edges[2][0] - cs_edges[1][0]
    assert cs_high_gap >= 6 * CLK_NS, f"CS high gap too short: {cs_high_gap} ns"

    # Disable mid-transaction aborts without done, releases CS=1 and OE=0, then recovers.
    await reset(dut, target=0, cpol=0, cpha=0, lsb=0, half=8)
    load_tx(dut, bytes([0x99, 0x88, 0x77]))
    dut.count.value = 3
    await FallingEdge(dut.clk)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await Timer(600, "ns")
    assert int(dut.busy.value) == 1 and int(dut.cs_pad.value) == 0
    await FallingEdge(dut.clk)
    dut.enable.value = 0
    await Timer(60, "ns")
    assert int(dut.busy.value) == 0 and int(dut.done_count.value) == 0
    assert int(dut.cs_pad.value) == 1 and int(dut.oe_pad.value) == 0
    await FallingEdge(dut.clk)
    dut.enable.value = 1
    await Timer(40, "ns")
    slave = SpiSlave(dut, cpol=0, cpha=0, lsb=0, bits=8, reply_words=[0x42])
    _, got = await controller_xfer(dut, b"\x24", count=1, bits=8, half=6)
    assert slave.frames == [[0x24]] and got == [0x42]


# ---- Target (Peripheral) Tests -------------------------------------------

class SpiMaster:
    """Independent wire-only SPI controller for peripheral tests.

    Drives peer_cs, peer_sck, peer_di with arbitrary async phase jitter and
    verifies MISO OE (tristated when deselected, active while selected).
    """

    def __init__(self, dut, *, cpol, cpha, lsb, half_ns=160):
        self.dut = dut
        self.cpol = cpol
        self.cpha = cpha
        self.lsb = lsb
        self.half_ns = half_ns

    async def xfer_bits(self, tx_bits, *, cs_setup_ns=None, cs_hold_ns=None,
                        expect_oe=True, trailing_clock=True):
        d = self.dut
        cs_setup = self.half_ns if cs_setup_ns is None else cs_setup_ns
        cs_hold = self.half_ns if cs_hold_ns is None else cs_hold_ns
        d.peer_sck.value = self.cpol
        assert int(d.oe_pad.value) == 0, "target drove MISO while deselected"
        d.peer_cs.value = 0
        rx_bits = []
        if not tx_bits:
            await Timer(cs_setup, "ns")
            assert int(d.oe_pad.value) == (1 if expect_oe else 0)
            d.peer_cs.value = 1
            await Timer(120, "ns")
            assert int(d.oe_pad.value) == 0, "target failed to tristate MISO"
            return rx_bits

        if self.cpha == 0:
            d.peer_di.value = tx_bits[0]
            await Timer(cs_setup, "ns")
            for idx, bit in enumerate(tx_bits):
                d.peer_di.value = bit
                assert int(d.oe_pad.value) == (1 if expect_oe else 0)
                rx_bits.append(int(d.dout_pad.value))
                d.peer_sck.value = 1 - self.cpol
                await Timer(self.half_ns, "ns")
                if idx + 1 < len(tx_bits) or trailing_clock:
                    d.peer_sck.value = self.cpol
                    if idx + 1 < len(tx_bits):
                        d.peer_di.value = tx_bits[idx + 1]
                        await Timer(self.half_ns, "ns")
        else:
            await Timer(cs_setup, "ns")
            for idx, bit in enumerate(tx_bits):
                assert int(d.oe_pad.value) == (1 if expect_oe else 0)
                d.peer_sck.value = 1 - self.cpol
                await Timer(30, "ns")  # hold prior MOSI across leading edge (CPHA=1)
                d.peer_di.value = bit
                await Timer(self.half_ns - 30, "ns")
                rx_bits.append(int(d.dout_pad.value))
                d.peer_sck.value = self.cpol
                if idx + 1 < len(tx_bits):
                    await Timer(self.half_ns, "ns")

        await Timer(cs_hold, "ns")
        d.peer_cs.value = 1
        await Timer(120, "ns")
        assert int(d.oe_pad.value) == 0, "target failed to tristate MISO after CS rise"
        return rx_bits

    async def xfer_words(self, tx_words, bits, **kwargs):
        tx_bits = [b for w in tx_words for b in word_to_bits(w, bits, self.lsb)]
        rx_bits = await self.xfer_bits(tx_bits, **kwargs)
        return [
            bits_to_word(rx_bits[i:i + bits], self.lsb)
            for i in range(0, len(rx_bits), bits)
        ]


@cocotb.test()
async def target_modes_orders_widths(dut):
    """Peripheral across all 4 modes, both bit orders, narrow/wide widths, max counts."""
    rng = Random(303)
    # All 4 modes x both bit orders at 8-bit, including tight 6-clock (120 ns) half-period.
    for mode in range(4):
        cpol, cpha = mode >> 1, mode & 1
        for lsb in (0, 1):
            await reset(dut, target=1, cpol=cpol, cpha=cpha, lsb=lsb, count=4, bits=8)
            tx_words = [rng.randrange(256) for _ in range(4)]
            rx_words = [rng.randrange(256) for _ in range(4)]
            load_tx(dut, pack_words(tx_words, 8))
            dut.start.value = 1  # start pulse must be ignored in target mode
            await Timer(rng.randrange(1, 19), "ns")  # async phase offset
            master = SpiMaster(dut, cpol=cpol, cpha=cpha, lsb=lsb, half_ns=140)
            miso = await master.xfer_words(rx_words, 8)
            dut.start.value = 0
            assert miso == tx_words, (mode, lsb, miso, tx_words)
            assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == OK
            assert int(dut.busy.value) == 0
            assert read_rx(dut, 4) == rx_words
            check_rx_log(dut, 4)

    # Narrow (1, 5, 7, 8) and wide (9, 12, 15, 16) widths including max capacity & dirty TX.
    configs = [(1, 16), (5, 3), (7, 16), (9, 1), (12, 4), (15, 2), (16, 8)]
    for bits, cnt in configs:
        mask = (1 << bits) - 1
        junk = (~mask) & (0xFF if bits <= 8 else 0xFFFF)
        for lsb in (0, 1):
            cpol, cpha = (bits & 1), ((bits >> 1) & 1)
            await reset(dut, target=1, cpol=cpol, cpha=cpha, lsb=lsb, count=cnt, bits=bits)
            tx_clean = [rng.randrange(mask + 1) for _ in range(cnt)]
            rx_words = [rng.randrange(mask + 1) for _ in range(cnt)]
            load_tx(dut, pack_words([w | junk for w in tx_clean], bits))
            await Timer(rng.randrange(1, 19), "ns")
            master = SpiMaster(dut, cpol=cpol, cpha=cpha, lsb=lsb, half_ns=160)
            miso = await master.xfer_words(rx_words, bits)
            nbytes = cnt * (2 if bits > 8 else 1)
            assert miso == tx_clean, (bits, cnt, lsb, miso, tx_clean)
            assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == OK
            assert read_rx(dut, nbytes) == list(pack_words(rx_words, bits))
            check_rx_log(dut, nbytes)


@cocotb.test()
async def target_short_long_invalid_abort(dut):
    """Short frames, overlength frames, invalid counts, rapid CS rise, shared bus & abort."""
    # 1. Short frames: 0 clocks, mid-word, fewer words, fewer words + partial word.
    for cpha in (0, 1):
        await reset(dut, target=1, cpol=0, cpha=cpha, lsb=0, count=3, bits=8)
        load_tx(dut, bytes([0xA1, 0xB2, 0xC3]))
        master = SpiMaster(dut, cpol=0, cpha=cpha, lsb=0, half_ns=160)

        # 0 clocks (CS pulse only)
        dut.rx_log_len.value = 0
        await master.xfer_bits([])
        assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == ERR_SHORT
        assert int(dut.rx_count.value) == 0

        # 5 bits only (mid first word -> no byte emitted)
        dut.rx_log_len.value = 0
        await master.xfer_bits([1, 0, 1, 1, 0])
        assert int(dut.done_count.value) == 2 and int(dut.last_error.value) == ERR_SHORT
        assert int(dut.rx_count.value) == 0

        # 2 complete words + 3 bits of word 3 -> only 2 complete bytes stored
        dut.rx_log_len.value = 0
        tx_bits = word_to_bits(0x4D, 8, 0) + word_to_bits(0x9E, 8, 0) + [1, 1, 0]
        await master.xfer_bits(tx_bits)
        assert int(dut.done_count.value) == 3 and int(dut.last_error.value) == ERR_SHORT
        assert int(dut.rx_count.value) == 2
        assert read_rx(dut, 2) == [0x4D, 0x9E]
        check_rx_log(dut, 2)

    # Partial wide word (8 of 12 bits) must emit ZERO bytes.
    await reset(dut, target=1, cpol=0, cpha=0, lsb=1, count=2, bits=12)
    load_tx(dut, pack_words([0x123, 0x456], 12))
    master = SpiMaster(dut, cpol=0, cpha=0, lsb=1, half_ns=160)
    await master.xfer_bits([1, 0, 1, 0, 1, 1, 0, 0])
    assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == ERR_SHORT
    assert int(dut.rx_count.value) == 0

    # 2. Overlength frames in all 4 modes + max-capacity wrap protection.
    for mode in range(4):
        cpol, cpha = mode >> 1, mode & 1
        await reset(dut, target=1, cpol=cpol, cpha=cpha, lsb=0, count=2, bits=8)
        load_tx(dut, bytes([0x55, 0xAA]))
        master = SpiMaster(dut, cpol=cpol, cpha=cpha, lsb=0, half_ns=160)
        miso = await master.xfer_words([0x12, 0x34, 0x99], 8)
        assert miso[:2] == [0x55, 0xAA] and miso[2] == 0x00, (mode, miso)
        assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == ERR_LONG
        assert int(dut.rx_count.value) == 2
        assert read_rx(dut, 2) == [0x12, 0x34]
        assert int(dut.rx_mem[2].value) == 0xAA  # untouched sentinel
        check_rx_log(dut, 2)

    # Max capacity (16 bytes) + 1 extra bit must NOT overwrite rx_mem[0]!
    await reset(dut, target=1, cpol=0, cpha=0, lsb=0, count=16, bits=8)
    load_tx(dut, bytes(range(16)))
    master = SpiMaster(dut, cpol=0, cpha=0, lsb=0, half_ns=140)
    payload = [0xF0 ^ i for i in range(16)]
    bits_129 = [b for w in payload for b in word_to_bits(w, 8, 0)] + [1]
    await master.xfer_bits(bits_129)
    assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == ERR_LONG
    assert int(dut.rx_count.value) == 16 and read_rx(dut, 16) == payload

    # 3. Invalid count in target mode keeps MISO tristated and reports ERR_COUNT on CS rise.
    for bits, bad_cnt in ((8, 0), (8, 17), (16, 0), (16, 9)):
        await reset(dut, target=1, cpol=0, cpha=0, lsb=0, count=bad_cnt, bits=bits)
        master = SpiMaster(dut, cpol=0, cpha=0, lsb=0, half_ns=160)
        await master.xfer_bits([1, 0, 1, 0], expect_oe=False)
        assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == ERR_COUNT
        assert int(dut.rx_count.value) == 0 and int(dut.busy.value) == 0

    # 4. Rapid CS rise (1 clock after final sample edge of wide word -> T_FIN flush).
    await reset(dut, target=1, cpol=0, cpha=1, lsb=0, count=1, bits=12)
    load_tx(dut, pack_words([0xABC], 12))
    master = SpiMaster(dut, cpol=0, cpha=1, lsb=0, half_ns=160)
    # Wait aligned to clock so peer_cs rises exactly 1 clock (20 ns) after final sample edge.
    await FallingEdge(dut.clk)
    miso = await master.xfer_words([0x6D5], 12, cs_hold_ns=20)
    assert miso == [0xABC]
    assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == OK
    assert unpack_words(read_rx(dut, 2), 12) == [0x6D5]
    check_rx_log(dut, 2)

    # 5. Traffic on shared bus while CS=1 is ignored completely.
    await reset(dut, target=1, cpol=0, cpha=0, lsb=0, count=2, bits=8)
    load_tx(dut, bytes([0xDE, 0xAD]))
    for _ in range(16):
        dut.peer_di.value = 1
        dut.peer_sck.value = 1
        await Timer(120, "ns")
        assert int(dut.oe_pad.value) == 0 and int(dut.busy.value) == 0
        dut.peer_sck.value = 0
        await Timer(120, "ns")
    assert int(dut.done_count.value) == 0 and int(dut.rx_count.value) == 0

    # 6. Enabling target while CS is already low ignores the ongoing foreign frame.
    await reset(dut, target=1, cpol=0, cpha=0, lsb=0, count=1, bits=8)
    load_tx(dut, bytes([0x77]))
    await FallingEdge(dut.clk)
    dut.enable.value = 0
    dut.peer_cs.value = 0
    await Timer(100, "ns")
    await FallingEdge(dut.clk)
    dut.enable.value = 1
    for _ in range(8):
        dut.peer_di.value = 1
        await Timer(140, "ns")
        assert int(dut.oe_pad.value) == 0 and int(dut.busy.value) == 0
        dut.peer_sck.value = 1
        await Timer(140, "ns")
        dut.peer_sck.value = 0
    dut.peer_cs.value = 1
    await Timer(120, "ns")
    assert int(dut.done_count.value) == 0 and int(dut.rx_count.value) == 0
    # Next proper CS fall works normally.
    master = SpiMaster(dut, cpol=0, cpha=0, lsb=0, half_ns=160)
    assert await master.xfer_words([0x3A], 8) == [0x77]
    assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == OK
    assert read_rx(dut, 1) == [0x3A]

    # 7. Disable mid-transfer releases MISO without done, then recovers cleanly.
    await reset(dut, target=1, cpol=0, cpha=0, lsb=0, count=2, bits=8)
    load_tx(dut, bytes([0xFF, 0xFF]))
    dut.peer_cs.value = 0
    await Timer(140, "ns")
    assert int(dut.oe_pad.value) == 1 and int(dut.busy.value) == 1
    await FallingEdge(dut.clk)
    dut.enable.value = 0
    await Timer(60, "ns")
    assert int(dut.oe_pad.value) == 0 and int(dut.busy.value) == 0
    assert int(dut.done_count.value) == 0
    dut.peer_cs.value = 1
    await Timer(100, "ns")
    await FallingEdge(dut.clk)
    dut.enable.value = 1
    await Timer(60, "ns")
    master = SpiMaster(dut, cpol=0, cpha=0, lsb=0, half_ns=160)
    assert await master.xfer_words([0x12, 0x34], 8) == [0xFF, 0xFF]
    assert int(dut.done_count.value) == 1 and int(dut.last_error.value) == OK
    assert read_rx(dut, 2) == [0x12, 0x34]
