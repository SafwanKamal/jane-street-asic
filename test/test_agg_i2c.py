"""Pin-level checks of src/agg_i2c.v against independent Python I2C peers.

The peers see only the two bus wires. Wire timing is judged in nanoseconds
against the Standard-mode and Fast-mode limits of the I2C specification.
"""
from random import Random

import cocotb
from cocotb.triggers import FallingEdge, Timer, with_timeout
from cocotb.utils import get_sim_time

ADDR = 0x2A
OK, ADDR_NACK, DATA_NACK, TIMEOUT, BUS = range(5)
# tLOW, tHIGH, tSU;STA, tHD;STA, tSU;STO, tBUF, tSU;DAT, SCL period
LIMITS = {0: (4700, 4000, 4700, 4000, 4000, 4700, 250, 10000),
          1: (1300, 600, 600, 600, 600, 1300, 100, 2500)}


peers = []      # bus observers of the current case, cancelled by reset()


def attach(dut, callback):
    peers.append(cocotb.start_soon(edges(dut, callback)))


def ns():
    return get_sim_time("ps") / 1000


async def edges(dut, callback):
    """Call back once per wire change; simultaneous changes report SCL first."""
    scl, sda = int(dut.scl.value), int(dut.sda.value)
    while True:
        await dut.lines.value_change
        new_scl, new_sda = int(dut.scl.value), int(dut.sda.value)
        if new_scl != scl:
            scl = new_scl
            callback("scl", scl, sda)
        if new_sda != sda:
            sda = new_sda
            callback("sda", scl, sda)


class Monitor:
    """Decodes wire traffic and collects timing of a DUT-driven bus."""

    def __init__(self, dut):
        self.log, self.bits, self.wave = [], [], []
        attach(dut, self.edge)

    def edge(self, line, scl, sda):
        self.wave.append((ns(), line, scl, sda))
        if line == "sda" and scl:
            self.log.append("P" if sda else "S")
            self.bits = []
        elif line == "scl" and scl:
            self.bits.append(sda)
            if len(self.bits) == 9:
                byte = int("".join(map(str, self.bits[:8])), 2)
                self.log.append((byte, "N" if sda else "A"))
                self.bits = []

    def check_timing(self, fast):
        low, high, su_sta, hd_sta, su_sto, buf, su_dat, period = LIMITS[fast]
        rose = fell = data = start = stop = None
        periods = []

        def need(what, begin, limit):
            assert begin is None or ns_now - begin >= limit, \
                f"{what} {ns_now - begin:.0f} ns < {limit} at {ns_now:.0f}"

        for ns_now, line, scl, sda in self.wave:
            if line == "scl" and scl:
                need("tLOW", fell, low)
                need("tSU;DAT", data, su_dat)
                rose = ns_now
            elif line == "scl":
                need("tHIGH", rose, high)
                need("tHD;STA", start, hd_sta)
                if fell is not None and (stop is None or stop < fell):
                    periods.append(ns_now - fell)
                fell, start = ns_now, None
            elif not scl:
                data = ns_now
                need("data hold", fell, 0)
            elif sda:
                need("tSU;STO", rose, su_sto)
                stop = ns_now
            else:
                need("tSU;STA", rose, su_sta)
                need("tBUF", stop, buf)
                start = ns_now
        assert not periods or min(periods) >= period, f"period {min(periods):.0f} ns"
        return min(periods) if periods else None


class Slave:
    """Behavioural target for controller tests."""

    def __init__(self, dut, address=ADDR, data=(), nack_byte=None, stretch=0,
                 stretch_every_bit=False, hang_after=None):
        self.dut, self.address, self.data = dut, address, list(data)
        self.nack_byte, self.stretch, self.hang_after = nack_byte, stretch, hang_after
        self.every_bit = stretch_every_bit
        self.got, self.acks = [], []
        self.sent = self.falls = 0
        self.mode, self.bits, self.count = "off", [], 0
        attach(dut, self.edge)

    def pull(self, value):
        async def later():
            await Timer(100, "ns")
            self.dut.peer_sda_low.value = value
        cocotb.start_soon(later())

    async def hold_clock(self, time):
        self.dut.peer_scl_low.value = 1
        if time:
            await Timer(time, "ns")
            self.dut.peer_scl_low.value = 0

    def edge(self, line, scl, sda):
        if line == "sda":
            if scl:
                self.mode, self.bits, self.count = ("off" if sda else "addr"), [], -1
            return
        if scl:
            self.bits.append(sda)
            return
        if self.mode == "off":
            return
        self.count += 1
        self.falls += 1
        if self.hang_after == self.falls:
            cocotb.start_soon(self.hold_clock(0))
        elif self.stretch and (self.every_bit or self.count == 9):
            cocotb.start_soon(self.hold_clock(self.stretch))
        if self.count == 8:
            byte = int("".join(map(str, self.bits[:8])), 2)
            if self.mode == "addr":
                self.reading = byte & 1
                self.pull(byte >> 1 == self.address)
                if byte >> 1 != self.address:
                    self.mode = "off"
            elif self.mode == "write":
                self.got.append(byte)
                self.pull(len(self.got) - 1 != self.nack_byte)
            else:
                self.pull(0)
        elif self.count == 9:
            ack = self.bits[8]
            self.bits, self.count = [], 0
            if self.mode == "addr":
                self.mode = "read" if self.reading else "write"
            elif self.mode == "read":
                self.acks.append(ack)
                self.sent += 1
                if ack:
                    self.mode = "off"
                    return
            self.drive_bit()
        elif self.count > 0:
            self.drive_bit()

    def drive_bit(self):
        if self.mode == "read":
            self.pull(not self.data[self.sent % len(self.data)] >> (7 - self.count) & 1)
        else:
            self.pull(0)


async def reset(dut, *, target=0, fast=1, rise=20, address=ADDR):
    while peers:
        peers.pop().cancel()
    for name in ("rst_n", "enable", "start", "peer_scl_low", "peer_sda_low",
                 "scl_spike", "sda_spike", "stuck_high", "wlen", "rlen"):
        getattr(dut, name).value = 0
    dut.target.value, dut.fast.value = target, fast
    dut.address.value, dut.rise_ns.value = address, rise
    for index in range(16):
        dut.tx_mem[index].value = 0
        dut.rx_mem[index].value = 0
    await Timer(205, "ns")
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await Timer(400, "ns")
    await FallingEdge(dut.clk)
    dut.enable.value = 1
    await Timer(200, "ns")


async def launch(dut, write=(), read=0):
    await FallingEdge(dut.clk)
    for index, byte in enumerate(write):
        dut.tx_mem[index].value = byte
    dut.wlen.value, dut.rlen.value = len(write), read
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    assert dut.busy.value == 1


async def transfer(dut, write=(), read=0, limit_us=4000):
    """Run one controller transaction, return (error, received bytes)."""
    before = int(dut.done_count.value), int(dut.rx_count.value)
    await launch(dut, write, read)
    await with_timeout(FallingEdge(dut.busy), limit_us, "us")
    await Timer(100, "ns")
    assert int(dut.done_count.value) == before[0] + 1, "done must pulse once"
    count = int(dut.rx_count.value) - before[1]
    return int(dut.last_error.value), [int(dut.rx_mem[i].value) for i in range(count)]


def expected(address, write, read):
    """Wire log of a successful transaction."""
    log = []
    if write or not read:
        log += ["S", (address << 1, "A")] + [(b, "A") for b in write]
    if read:
        log += ["S", (address << 1 | 1, "A")]
        log += [(b, "A") for b in read[:-1]] + [(read[-1], "N")]
    return log + ["P"]


async def controller_case(dut, fast, write, read, rise, address=ADDR, **options):
    await reset(dut, fast=fast, rise=rise, address=address)
    monitor = Monitor(dut)
    slave = Slave(dut, data=read, address=address, **options)
    error, got = await transfer(dut, write, len(read), 20000)
    assert error == OK and got == list(read), (error, got)
    assert slave.got == list(write)
    assert monitor.log == expected(address, write, read), monitor.log
    assert dut.scl.value == 1 and dut.sda.value == 1
    return monitor.check_timing(fast)


# ---- Controller ----------------------------------------------------------

@cocotb.test()
async def controller_transfers(dut):
    """Random lengths and data, both speeds, slow and quick rise times."""
    rng = Random(12)
    shapes = [(0, 0), (1, 0), (0, 1), (16, 0), (0, 16), (16, 16), (1, 2)]
    shapes += [(rng.randrange(17), rng.randrange(17)) for _ in range(5)]
    for fast in (1, 0):
        for wlen, rlen in shapes if fast else shapes[:4] + shapes[6:8]:
            await controller_case(
                dut, fast, rng.randbytes(wlen), rng.randbytes(rlen),
                rng.choice((1, 300) if fast else (1, 1000)), rng.randrange(8, 120))


@cocotb.test()
async def controller_rate(dut):
    """The clock is legal and within 12% of the nominal rate."""
    for fast, nominal in ((1, 2500), (0, 10000)):
        for rise in (1, 100):
            period = await controller_case(dut, fast, b"\x55\xaa", b"\x0f", rise)
            dut._log.info(f"fast={fast} rise={rise} SCL period {period:.0f} ns")
            assert period <= nominal * 1.12


@cocotb.test()
async def controller_nacks(dut):
    """Address and data NACK stop at once with STOP and a distinct error."""
    await reset(dut)
    Slave(dut, address=0x11)
    for write, read, control in ((b"\x01", 0, 0), (b"", 3, 1), (b"", 0, 0)):
        monitor = Monitor(dut)
        assert await transfer(dut, write, read) == (ADDR_NACK, [])
        assert monitor.log == ["S", (ADDR << 1 | control, "N"), "P"]
    for index in (0, 2, 4):
        await reset(dut)
        monitor = Monitor(dut)
        slave = Slave(dut, data=b"\x99", nack_byte=index)
        assert await transfer(dut, b"\x10\x20\x30\x40\x50", 2) == (DATA_NACK, [])
        assert slave.got == [0x10, 0x20, 0x30, 0x40, 0x50][:index + 1]
        assert monitor.log[-2:] == [(slave.got[-1], "N"), "P"]
        monitor.check_timing(1)


@cocotb.test()
async def controller_stretch(dut):
    """Stretching after a byte or after every bit only slows the transfer."""
    for fast, stretch, every in ((1, 20_000, False), (1, 3_000, True), (0, 9_000, True)):
        await controller_case(dut, fast, b"\x81\x7e", b"\x5a\xc3", 20,
                              stretch=stretch, stretch_every_bit=every)
    for clocks in range(60, 330, 5):    # every phase of the 8-bit compares
        await controller_case(dut, 1, b"\x96", b"", 20,
                              stretch=20 * clocks, stretch_every_bit=True)


@cocotb.test()
async def controller_timeout(dut):
    """A clock held low ends in error 3 after 25 to 35 ms, then the bus works."""
    await reset(dut)
    Slave(dut, hang_after=12)
    await launch(dut, b"\x12\x34")
    while dut.peer_scl_low.value == 0:
        await FallingEdge(dut.clk)
    begin = ns()
    await with_timeout(FallingEdge(dut.busy), 40, "ms")
    assert 25e6 < ns() - begin < 35e6
    await Timer(100, "ns")
    assert int(dut.last_error.value) == TIMEOUT and int(dut.done_count.value) == 1
    assert dut.scl_low.value == 0 and dut.sda_low.value == 0
    await controller_case(dut, 1, b"\x12", b"\x34", 20)


@cocotb.test()
async def controller_bus_faults(dut):
    """A forced-low data bit and an SCL short to supply give error 4."""
    await reset(dut)
    await launch(dut, b"\xff")
    await FallingEdge(dut.sda)
    await Timer(3, "us")
    dut.peer_sda_low.value = 1      # the address has ones the peer overrides
    await with_timeout(FallingEdge(dut.busy), 6, "us")   # within two bits
    await Timer(100, "ns")
    assert int(dut.last_error.value) == BUS
    assert dut.scl_low.value == 0 and dut.sda_low.value == 0
    await reset(dut)
    dut.stuck_high.value = 1
    before = int(dut.done_count.value)
    await launch(dut, b"\xff")
    await with_timeout(FallingEdge(dut.busy), 40, "ms")
    await Timer(100, "ns")
    assert int(dut.last_error.value) == BUS and int(dut.done_count.value) == before + 1


@cocotb.test()
async def controller_recovery(dut):
    """SDA held low: up to nine clocks and STOP, then the queued transfer runs."""
    for fast in (1, 0):
        for release in (1, 4, 9, None):
            await reset(dut, fast=fast)
            monitor = Monitor(dut)
            falls = 0
            dut.peer_sda_low.value = 1
            await Timer(1, "us")
            base = len(monitor.wave)

            def count(line, scl, sda):
                nonlocal falls
                if line == "scl" and not scl:
                    falls += 1
                    if falls == release:
                        dut.peer_sda_low.value = 0
            attach(dut, count)
            Slave(dut)
            error, _ = await transfer(dut, b"\x77")
            if release:
                assert error == OK
                assert monitor.log[-4:] == ["S", (ADDR << 1, "A"), (0x77, "A"), "P"]
                assert falls == release + 19, falls
            else:
                assert error == BUS and falls == 9, (error, falls)
                assert dut.scl.value == 1 and dut.sda_low.value == 0
            del monitor.wave[:base]
            monitor.check_timing(fast)


@cocotb.test()
async def controller_recovers_reading_target(dut):
    """Abort at every bit of a read; the next transfer frees the slave itself."""
    for byte in (0x00, 0x55, 0xAA, 0xFE):
        for clocks in range(9, 20):
            await reset(dut)
            slave = Slave(dut, data=[byte])
            await launch(dut, read=4)
            while slave.falls < clocks:
                await FallingEdge(dut.scl)
            await Timer(400, "ns")
            await FallingEdge(dut.clk)
            dut.enable.value = 0
            await Timer(60, "ns")
            assert dut.scl_low.value == 0 and dut.sda_low.value == 0
            assert dut.busy.value == 0 and dut.done.value == 0
            await Timer(2, "us")
            await FallingEdge(dut.clk)
            dut.enable.value = 1
            slave.got.clear()
            error, _ = await transfer(dut, b"\x3c")
            assert error == OK and slave.got == [0x3C], (byte, clocks, error, slave.got)


@cocotb.test()
async def controller_spikes(dut):
    """50 ns spikes on either line change nothing."""
    rng = Random(5)

    async def noise():
        while True:
            await Timer(rng.randrange(400, 900), "ns")
            line = rng.choice((dut.scl_spike, dut.sda_spike))
            line.value = 1
            await Timer(50, "ns")
            line.value = 0
    task = cocotb.start_soon(noise())
    for _ in range(4):
        await reset(dut)
        slave = Slave(dut, data=b"\xa5\x18")
        assert await transfer(dut, b"\x5a\x81", 2) == (OK, [0xA5, 0x18])
        assert slave.got == [0x5A, 0x81]
    task.cancel()


@cocotb.test()
async def controller_back_to_back(dut):
    """Start while busy is ignored; start right after done keeps tBUF."""
    await reset(dut)
    monitor = Monitor(dut)
    slave = Slave(dut)
    await launch(dut, b"\x21")
    await Timer(10, "us")
    await FallingEdge(dut.clk)
    dut.start.value = 1
    await FallingEdge(dut.clk)
    dut.start.value = 0
    await FallingEdge(dut.busy)
    await launch(dut, b"\x22")
    await FallingEdge(dut.busy)
    await Timer(20, "us")
    assert slave.got == [0x21, 0x22] and int(dut.busy.value) == 0
    assert monitor.log == expected(ADDR, b"\x21", b"") + expected(ADDR, b"\x22", b"")
    monitor.check_timing(1)


# ---- Target --------------------------------------------------------------

class Master:
    """Bit-banged controller at the specification's minimum times."""

    def __init__(self, dut, fast, rng):
        self.dut, self.rng = dut, rng
        (self.low, self.high, self.su_sta, self.hd_sta, self.su_sto, self.buf,
         self.su_dat, _) = LIMITS[fast]
        self.fell, self.clock_low = 0, False
        self.max_valid = 900 if fast else 3450
        peers.append(cocotb.start_soon(self.watch()))

    async def watch(self):
        """Target data must change 300 ns to tVD after SCL falls, only while low."""
        while True:
            await self.dut.sda_pad_low.value_change
            if self.dut.enable.value == 1:
                assert self.dut.scl.value == 0, "target moved SDA while SCL high"
                assert 300 <= ns() - self.fell <= self.max_valid, ns() - self.fell

    async def start(self):
        d = self.dut
        d.peer_sda_low.value = 0
        if self.clock_low:
            await Timer(self.low, "ns")
            d.peer_scl_low.value = 0
        await Timer(self.su_sta + 20, "ns")
        assert d.sda.value == 1
        d.peer_sda_low.value = 1
        await Timer(self.hd_sta, "ns")
        d.peer_scl_low.value = 1
        self.clock_low = True
        self.fell = ns()

    async def stop(self):
        d = self.dut
        await Timer(500, "ns")
        d.peer_sda_low.value = 1
        await Timer(self.low - 500, "ns")
        d.peer_scl_low.value = 0
        self.clock_low = False
        await Timer(self.su_sto + 20, "ns")
        d.peer_sda_low.value = 0
        await Timer(self.buf, "ns")

    async def bit(self, value=1):
        """SDA changes just after SCL falls or at the last legal moment."""
        d = self.dut
        late = self.rng.choice((0, 1))
        wait = self.low - self.su_dat if late else self.rng.randrange(1, 40)
        await Timer(wait, "ns")
        d.peer_sda_low.value = 1 - value
        await Timer(self.low - wait, "ns")
        d.peer_scl_low.value = 0
        await Timer(self.high + self.rng.randrange(20, 41), "ns")
        seen = int(d.sda.value)
        if value == 0 and self.rng.random() < 0.3:
            # The slow SCL edge crosses its threshold after SDA already moved.
            d.peer_sda_low.value = 0
            await Timer(60, "ns")
        d.peer_scl_low.value = 1
        self.fell = ns()
        return seen

    async def send(self, byte):
        for index in range(7, -1, -1):
            assert await self.bit(byte >> index & 1) == byte >> index & 1
        return await self.bit() == 0

    async def receive(self, ack):
        value = 0
        for _ in range(8):
            value = value << 1 | await self.bit()
        await self.bit(0 if ack else 1)
        return value

    async def write(self, pointer, data, address=ADDR):
        await self.start()
        acks = [await self.send(address << 1)]
        for byte in (pointer, *data):
            acks.append(await self.send(byte))
        return all(acks)

    async def read(self, count, address=ADDR):
        await self.start()
        assert await self.send(address << 1 | 1)
        return [await self.receive(i + 1 < count) for i in range(count)]


async def result(dut, done, error):
    await Timer(200, "ns")
    assert int(dut.done_count.value) == done, int(dut.done_count.value)
    assert int(dut.last_error.value) == error, int(dut.last_error.value)
    assert dut.busy.value == 0


@cocotb.test()
async def target_register_file(dut):
    """Random pointer writes, repeated-start reads and wrap against a model."""
    rng = Random(77)
    for fast, rounds in ((1, 25), (0, 5)):
        await reset(dut, target=1, fast=fast)
        done = int(dut.done_count.value)
        master, model, pointer = Master(dut, fast, rng), [0] * 16, 0
        for _ in range(rounds):
            await Timer(rng.randrange(20000), "ps")
            kind = rng.randrange(4)
            if kind < 3:
                pointer = rng.randrange(256)
                data = rng.randbytes(rng.randrange(1, 19) if kind < 2 else 0)
                assert await master.write(pointer, data)
                assert dut.busy.value == 1
                pointer %= 16
                for byte in data:
                    model[pointer] = byte
                    pointer = (pointer + 1) % 16
            if kind > 0:
                count = rng.randrange(1, 19)
                want = [model[(pointer + i) % 16] for i in range(count)]
                assert await master.read(count) == want
                pointer = (pointer + count) % 16
            await master.stop()
            done += 1
            await result(dut, done, OK)
        assert [int(dut.tx_mem[i].value) for i in range(16)] == model


@cocotb.test()
async def target_ignores_others(dut):
    """Every other address is silent: no ACK, no busy, no done, no store."""
    await reset(dut, target=1)
    master = Master(dut, 1, Random(3))
    base = int(dut.done_count.value)
    for address in [ADDR ^ 1 << i for i in range(7)] + [0]:
        for control in (0, 1):
            await master.start()
            assert not await master.send(address << 1 | control)
            assert not await master.send(ADDR << 1)
            assert dut.busy.value == 0
            await master.stop()
    assert int(dut.done_count.value) == base and int(dut.rx_count.value) == 0
    # Leaving us through a repeated START to someone else completes our part.
    assert await master.write(4, b"\x44")
    await master.start()
    assert not await master.send(0x10 << 1)
    await result(dut, base + 1, OK)
    await master.stop()
    await result(dut, base + 1, OK)
    assert await master.write(4, b"")
    assert await master.read(1) == [0x44]
    await master.stop()
    await result(dut, base + 2, OK)


@cocotb.test()
async def target_probe_and_breaks(dut):
    """Address probe is a success; START or STOP inside a byte is error 4."""
    await reset(dut, target=1)
    master = Master(dut, 1, Random(4))
    base = int(dut.done_count.value)
    await master.start()
    assert await master.send(ADDR << 1)
    await master.stop()
    await result(dut, base + 1, OK)
    assert await master.write(2, b"\x5c")
    for bit in (1, 0, 1):
        await master.bit(bit)
    await master.stop()
    await result(dut, base + 2, BUS)
    assert int(dut.rx_count.value) == 1
    assert await master.write(2, b"")
    for bit in (1, 0, 1):
        await master.bit(bit)
    await master.start()              # restart mid-byte still selects us
    assert await master.send(ADDR << 1 | 1)
    assert int(dut.done_count.value) == base + 3 and int(dut.last_error.value) == BUS
    assert await master.receive(False) == 0x5C
    await master.stop()
    await result(dut, base + 4, OK)


@cocotb.test()
async def target_timeout_and_abort(dut):
    """A dead clock frees SDA with error 3; a long idle bus is not a timeout."""
    await reset(dut, target=1)
    await Timer(27, "ms")
    master = Master(dut, 1, Random(6))
    base = int(dut.done_count.value)
    assert await master.write(0, b"\x00")
    assert await master.write(0, b"")
    await master.start()
    assert await master.send(ADDR << 1 | 1)
    await Timer(1, "us")
    assert dut.sda_low.value == 1
    dut.enable.value = 0
    await Timer(60, "ns")
    assert dut.sda_low.value == 0 and dut.busy.value == 0
    dut.enable.value = 1
    await master.stop()
    await result(dut, base, OK)
    assert await master.write(0, b"")
    await master.start()
    assert await master.send(ADDR << 1 | 1)
    master.fell += 2**20 * 20 + 2**18 * 20 - 400   # only the timeout may move SDA now
    master.max_valid = 1000
    assert dut.busy.value == 1
    await with_timeout(FallingEdge(dut.busy), 35, "ms")
    await result(dut, base + 1, TIMEOUT)
    assert dut.sda_low.value == 0 and dut.scl_low.value == 0


@cocotb.test()
async def target_never_drives_clock(dut):
    """The target has its byte ready in time and never stretches."""
    await reset(dut, target=1)
    seen = []

    async def watch():
        await dut.scl_low.value_change
        seen.append(ns())
    task = cocotb.start_soon(watch())
    master = Master(dut, 1, Random(8))
    dut.start.value = 1               # start has no meaning for a target
    assert await master.write(3, b"\x01\x02")
    assert len(await master.read(3)) == 3
    await master.stop()
    dut.start.value = 0
    task.cancel()
    assert not seen
