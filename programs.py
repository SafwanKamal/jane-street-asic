"""Assembler, example images and pin-level startup sequences for the wire engine."""

SOURCES = {"0": 0, "1": 1, "lsb": 2, "msb": 3}
INPUT_OPS = {"wait": 0, "sample": 1, "expect": 2, "delay": 3}


def sense(op, cycles, *, pin=0, bit=0):
    """For wait/expect bit is the target level. For sample it selects MSB-first."""
    if op not in INPUT_OPS or not isinstance(cycles, int) or not 1 <= cycles <= 1024:
        raise ValueError("expected wait, sample, expect or delay and 1..1024 cycles")
    if any(not isinstance(x, int) or x not in (0, 1) for x in (pin, bit)):
        raise ValueError("pin and bit must be 0 or 1")
    return 0x2000 | bit << 14 | INPUT_OPS[op] << 11 | pin << 10 | (cycles - 1)


def loop(target):
    """FABRIC_STREAM_RX, lane 0 cleared by control 27. Publish the byte and
    jump to `target` while the route grants another slot, otherwise end the
    run. One clock. In any other mode the same word is a DELAY."""
    if type(target) is not int or not 0 <= target <= 1023:
        raise ValueError("loop target must be a word index")
    return 0x2000 | 3 << 11 | 1 << 10 | target


BSHIFT2_SUBOPS = {
    "crc32_init": 0x7800,
    "tx_fcs": 0x7A80,
    "tx_pre_sfd": 0x7B00,
    "rx_wait_sfd": 0x7E80,
    "rx_chk_crc": 0x7F80,
}


def bshift2(subop=None, *, rx=False, aux=0, msb=False, crc=False, stream=False, count=0):
    """FABRIC_ETH 2-bit/clock block shift or Ethernet assist word (0x7800..0x7FFF)."""
    if subop is not None:
        if subop not in BSHIFT2_SUBOPS:
            raise ValueError(f"expected one of {tuple(BSHIFT2_SUBOPS)}, got {subop!r}")
        if any((rx, aux, msb, crc, stream, count)):
            raise ValueError("bshift2 sub-op takes no field overrides")
        return BSHIFT2_SUBOPS[subop]
    for name, value in (("rx", rx), ("aux", aux), ("msb", msb),
                        ("crc", crc), ("stream", stream)):
        if not isinstance(value, (bool, int)) or value not in (0, 1):
            raise ValueError(f"{name} must be 0, 1 or bool")
    if type(count) is not int or not 0 <= count <= 63:
        raise ValueError("count must be 0..63")
    if stream and count:
        raise ValueError("count must be 0 in stream mode")
    return (0x7800 | int(rx) << 10 | int(aux) << 9 | int(msb) << 8
            | int(crc) << 7 | int(stream) << 6 | count)


def rmii_tx_program():
    """4-word 100 Mb/s RMII TX image: preamble+SFD, streamed payload+CRC, FCS, 48-clk IFG."""
    return assemble([
        bshift2("tx_pre_sfd"),
        bshift2(rx=False, aux=1, msb=False, crc=True, stream=True),
        bshift2("tx_fcs"),
        bshift2(rx=False, aux=0, msb=False, crc=False, stream=False, count=12),
    ])


def rmii_rx_program():
    """3-word 100 Mb/s RMII RX image: wait SFD, cut-through payload+FCS stream, CRC check.

    Streaming RX emits every received byte (payload + 4-byte FCS) on rx_push/rx_data,
    followed by a 1-cycle rx_eof pulse with rx_bad indicating CRC-32 mismatch.
    """
    return assemble([
        bshift2("rx_wait_sfd"),
        bshift2(rx=True, aux=1, msb=False, crc=True, stream=True),
        bshift2("rx_chk_crc"),
    ])


def drive(source, cycles, *, shift=False, aux=None):
    """Hold the selected bit and optional two-bit side output for 1..1024 clocks."""
    if source not in SOURCES or not isinstance(cycles, int) or not 1 <= cycles <= 1024:
        raise ValueError("expected 0, 1, lsb or msb and 1..1024 cycles")
    if not isinstance(shift, bool) or (shift and source in ("0", "1")):
        raise ValueError("only payload bits can shift")
    if aux is not None and (not isinstance(aux, int) or aux not in range(4)):
        raise ValueError("aux must fit two pins")
    side = 0 if aux is None else 0x1000 | (aux << 10)
    return SOURCES[source] << 14 | int(shift) << 13 | side | (cycles - 1)


def assemble(words):
    """Serialize in the byte order expected by APPEND."""
    if not 1 <= len(words) <= 32:
        raise ValueError("a program needs 1..32 instructions")
    if any(not isinstance(word, int) or not 0 <= word <= 0xffff for word in words):
        raise ValueError("instructions must fit 16 bits")
    return b"".join(word.to_bytes(2, "little") for word in words)


# The primary manual lane selects this instruction set with control 28.
# All timed steps consume at least one clock, including REPEAT and branches.
RESPONSE_DRIVES = ("z", "low", "high", "od-msb", "od-lsb", "msb", "lsb")
RESPONSE_MOVES = ("none", "sample-msb", "sample-lsb", "shift")


def _field(n, lo, hi):
    if type(n) is not int or not lo <= n <= hi:
        raise ValueError(f"expected {lo}..{hi}, got {n!r}")
    return n


def pin_step(mask=0, target=0, *, clocks=1, drive="z", move="none"):
    """Match masked levels within 16..1024 clocks, or hold for 1..64 clocks.

    Drive throughout. Transfer on the final clock, sampling sense[0].
    """
    _field(mask, 0, 3)
    _field(target, 0, 3)
    scale = 16 if mask else 1
    if target & ~mask or _field(clocks, scale, 64*scale) % scale:
        raise ValueError("target outside mask or invalid clock granularity")
    return (mask << 13 | target << 11 | RESPONSE_DRIVES.index(drive) << 8 |
            RESPONSE_MOVES.index(move) << 6 | (clocks//scale - 1))


def repeat_body(count, *body):
    """One non-nesting hardware loop. The final iteration also pays one clock."""
    _field(len(body), 1, 31)
    if any(_field(word, 0, 0xffff) >= 0x8000 for word in body):
        raise ValueError("loop body must contain only pin instructions")
    return [*body, 0xb000 | (_field(count, 2, 128)-1) << 5 | len(body)]


def choose_reply(table):
    """Compile a byte dispatch. An unrecognized command fails before output."""
    _field(len(table), 1, 11)
    words = []
    for i, (key, value) in enumerate(table.items()):
        _field(key, 0, 255)
        _field(value, 0, 255)
        following = len(table) - i - 1
        if following:
            # Skip literal + jump on mismatch. Matching paths skip the tail.
            words += [0x9100 | key, 0xa000 | value, 0xc000 | (3*following - 2)]
        else:
            words += [0x8000 | key, 0xa000 | value]
    return words


def register_target(address, registers, timeout=512):
    """I2C subset. Select one byte, repeated START, read one byte and NACK."""
    _field(address, 8, 0x77)

    def wait(mask, target, drive="z", move="none"):
        return pin_step(mask, target, clocks=timeout, drive=drive, move=move)

    start = [wait(3, 2), wait(2, 0)]
    receive = repeat_body(8, wait(2, 2, move="sample-msb"), wait(2, 0))
    ack = [wait(2, 2, "low"), wait(2, 0, "low")]
    send = repeat_body(8, wait(2, 2, "od-msb"), wait(2, 0, "od-msb", "shift"))
    return assemble([*start, *receive, 0x8000 | address << 1, *ack,
                     *receive, *([0xf700] if registers is None else choose_reply(registers)), *ack,
                     wait(3, 3), *start, *receive, 0x8001 | address << 1, *ack,
                     *send, wait(2, 2), 0xd005])  # require SDA high


def table_image():
    """Single resident 32-word sensor bank. R index or W index value CRC."""
    rx = repeat_body(8, pin_step(1, 1, clocks=64), pin_step(clocks=6, move="sample-msb"),
                     pin_step(1, 0, clocks=32))
    tx = [pin_step(clocks=8, drive="low"),
          *repeat_body(8, pin_step(clocks=7, drive="lsb", move="shift")),
          pin_step(clocks=8, drive="high")]
    # W stages the write before the CRC arrives. Commit only on success.
    # R looks up a valid byte and sends it asynchronously.
    read = [0x8000 | ord("R"), *rx, 0xf700, *tx]
    write = [*rx, 0xe000, *rx, 0xf800, *rx, 0xf400, 0xc000 | (len(read)-1)]
    return assemble([crc8_begin(7), *rx, 0x9000 | (len(write)-1) << 8 | ord("W"),
                     *write, *read])


def preload(index, value):
    """Two single-mode host rows while the primary response lane is idle."""
    return [(32 + _field(index, 0, 31), 0x60), (_field(value, 0, 255), 0x80)]


def crc8_begin(polynomial, *, reflected=False):
    """Select a wire-order CRC polynomial and zero its accumulator."""
    return (0xf200 if reflected else 0xf100) | _field(polynomial, 1, 255)


def pec_target(address, *, read):
    """SMBus-style Send or Receive Byte with packet error checking.

    For a read the launch payload is the data byte. For a write, reject the
    final ACK on a bad packet and return the validated data to the host.
    """
    _field(address, 8, 0x77)

    def clk(high, source="z", move="none"):
        return pin_step(2, 2*high, clocks=512, drive=source, move=move)

    receive = repeat_body(8, clk(1, move="sample-msb"), clk(0))
    ack = [clk(1, "low"), clk(0, "low")]
    head = [crc8_begin(7), pin_step(3, 2, clocks=512), clk(0), *receive,
            0x8000 | address << 1 | int(read), *ack]
    if read:
        send = repeat_body(8, clk(1, "od-msb"), clk(0, "od-msb", "shift"))
        return assemble([*head, *send, clk(1), 0xd004, clk(0), 0xf500,
                         *send, clk(1), 0xd005])
    return assemble([*head, *receive, 0xe000, *ack, *receive, 0xf400, 0xf600, *ack])


def checked_pulses():
    """Transmit a response only for a valid 16-bit request, with a new TX CRC."""
    rx = repeat_body(8, pin_step(1, 1, clocks=64), pin_step(clocks=6, move="sample-msb"),
                     pin_step(1, 0, clocks=32))
    tx = [pin_step(clocks=8, drive="low"),
          *repeat_body(8, pin_step(clocks=7, drive="lsb", move="shift")),
          pin_step(clocks=8, drive="high")]
    return assemble([crc8_begin(7), *rx, 0xe05a, *rx, 0xf400,
                     crc8_begin(0x8c, reflected=True), *tx, 0xf500, *tx])


def pulse_responder(table):
    """MSB-first 4/10-clock pulses in, LSB-first 8-clock async symbols out."""
    receive = repeat_body(8, pin_step(1, 1, clocks=64),
                          pin_step(clocks=6, move="sample-msb"),
                          pin_step(1, 0, clocks=32))
    send = repeat_body(8, pin_step(clocks=7, drive="lsb", move="shift"))
    return assemble([*receive, *choose_reply(table), pin_step(clocks=8, drive="low"),
                     *send, pin_step(clocks=8, drive="high")])


def uart_8n1(period=434):
    # 50 MHz / 434 is approximately 115200 baud. Begin with a mark bit.
    return assemble([
        drive("1", period), drive("0", period),
        *[drive("lsb", period, shift=True)] * 8,
        drive("1", period),
    ])


def sync_tx(half=2):
    # aux = {select_n, clock}. Sample MSB first on rising edges.
    return assemble([
        drive("0", half, aux=2),
        *[drive("msb", half, aux=0), drive("msb", half, aux=1, shift=True)] * 8,
        drive("0", half, aux=0), drive("0", half, aux=2),
    ])


def uart_rx():
    # Qualify idle, find the start bit, then check and sample near bit centers.
    return assemble([
        sense("wait", 1024, bit=1), sense("wait", 1024),
        sense("delay", 216), sense("expect", 434),
        *[sense("sample", 434)] * 8,
        sense("expect", 1, bit=1),
    ])


def sync_rx():
    # Observe an external clock on input 1, sample input 0 one tick after rise.
    return assemble([
        sense("wait", 1024, pin=1),
        *[sense("wait", 1024, pin=1, bit=1), sense("sample", 1, bit=1),
          sense("wait", 1024, pin=1)] * 8,
    ])


def pulse_tx():
    """Eight LSB-first 12-clock symbols. High for four clocks (0) or eight (1)."""
    return assemble([
        drive("0", 4),
        *[drive("1", 4), drive("lsb", 4, shift=True), drive("0", 4)] * 8,
    ])


def pulse_rx():
    """Sample six clocks into each pulse, then require return to zero."""
    return assemble([
        sense("wait", 64, bit=1), sense("delay", 5),
        sense("sample", 1), sense("wait", 5),
    ] * 8)


def sensor_read(period=8, timeout=192):
    """One-wire read. Send an 8N1 command, release, qualify idle, check an 8N1 reply."""
    if not isinstance(period, int) or period < 6 or period % 2:
        raise ValueError("use an even bit period of at least six clocks")
    return assemble([
        drive("1", period), drive("0", period),
        *[drive("lsb", period, shift=True)] * 8,
        drive("1", period),
        sense("delay", 3), sense("wait", timeout, bit=1), sense("wait", timeout),
        sense("delay", period // 2 - 1), sense("expect", period),
        *[sense("sample", period)] * 8,
        sense("expect", period // 2, bit=1),
    ])


def sensor_pulse_read():
    """Same request, idle-high wire, eight MSB-first pulse-width reply symbols."""
    return assemble([
        drive("1", 8), drive("0", 8),
        *[drive("lsb", 8, shift=True)] * 8,
        drive("1", 8),
        sense("delay", 3), sense("wait", 16, bit=1), sense("wait", 192),
        sense("delay", 5),
        *[sense("sample", 12, bit=1)] * 8,
        sense("expect", 1, bit=1),
    ])


if __name__ == "__main__":
    for example in (uart_8n1, sync_tx, uart_rx, sync_rx, pulse_tx, pulse_rx,
                        sensor_read, sensor_pulse_read):
        print(example.__name__, example().hex(" "))
