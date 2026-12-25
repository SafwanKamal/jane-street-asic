"""Independent external-pin cocotb peer integration test for AGG17 mixed SPI+I2C.

One rising UI4 edge runs a staged mixed bytecode job on shared wires:
  1. SPI mode 0 on CS0 (UO6 active low): 0b0e000000000000 -> reply 0000aa11bb22cc33
  2. CS0 release, then switch to open-drain I2C (UO5 active high):
     address 0x4b, write 0x00, repeated START, read 0x12 0x34 with clock stretch
  3. Skip first 2 received bytes and publish aa11bb22cc331234 on MAC TX (port 2, flow 2)

No internal hierarchy access: all configuration travels over the host UART and
all observations come from external chip pads.
"""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import FallingEdge, Timer

import test_agg as agg
import test_agg_mac as mac
import test_agg_transaction as peer
from live.transactions import Transaction

EVENT_CFG, EVENT_STATUS = 0xEE, 0xEF
EVT_GPIO = 0x02

SLOT_CTRL = 0x9A
SLOT_DESC = bytes.fromhex('70190800')
SLOT_SKIP = 0xA2
SLOT_PERIOD = 0x00
JOB_TX = bytes.fromhex('97e49f004b01020b0e00000000000000')

SPI_CMD = bytes.fromhex('0b0e000000000000')
SPI_REPLY = bytes.fromhex('0000aa11bb22cc33')
I2C_ADDR = 0x4B
I2C_REGS = bytes.fromhex('1234')
EXPECTED_RECORD = bytes.fromhex('aa11bb22cc331234')
STRETCH_CLOCKS = 600


async def rmii_tx_monitor(dut, frames, stop):
    """Decode complete RMII TX frames and verify IFG and pad direction."""
    tick, begin, dibits = 0, 0, []
    while not stop[0]:
        await FallingEdge(dut.clk)
        tick += 1
        uo = int(dut.uo_out.value)
        uio_out = int(dut.uio_out.value)
        assert int(dut.uio_oe.value) & 0x03 == 0x02, 'RXD1 must be input and TXD1 driven'
        data = ((uo >> 1) & 1) | (uio_out & 2)
        if uo & 1:
            if not dibits:
                begin = tick
            dibits.append(data)
        else:
            assert not data, 'RMII TXD active without TXEN'
            if dibits:
                frame = mac.TxFrame(dibits, begin, tick - 1, 1, 2)
                if frames:
                    gap = frame.start - frames[-1].end - 1
                    assert gap >= mac.IFG, f'short inter-frame gap {gap} clocks'
                frames.append(frame)
                dibits = []
    assert not dibits, 'RMII TX stopped mid-frame'


class SharedBusPeer:
    """External SPI mode-0 target (CS0=UO6) and stretched I2C target (0x4b) on shared pins.

    Models external pull-ups on both shared lines (UIO7=SCK/SCL, UIO6=MOSI/SDA)
    and CS-gated / switch-gated isolation (UO5 active-high I2C isolator).
    """

    def __init__(self, dut, bus, *, spi_reply=SPI_REPLY, i2c_regs=I2C_REGS,
                 stretch_clocks=STRETCH_CLOCKS):
        self.dut = dut
        self.bus = bus
        self.spi_reply = spi_reply
        self.i2c_regs = i2c_regs
        self.stretch_clocks = stretch_clocks
        self.nack = False
        self.stop = False
        self.spi = []
        self.i2c = []
        self.spi_windows = []
        self.switch_windows = []
        self.stretch_wait_clocks = 0
        self.open_drain_clocks = 0

    async def run(self):
        dut, bus = self.dut, self.bus
        tick = 0
        cs_q, sck_q, sw_q = 1, 0, 0
        spi_start = sw_start = None
        spi_bits = []

        seg_q = (1, 1)
        i2c_run = False
        i2c_first = False
        i2c_read = False
        i2c_matched = False
        i2c_sda_low = False
        i2c_bit = i2c_byte = i2c_ptr = 0
        stretch = 0
        stretched_read = False

        while not self.stop:
            await FallingEdge(dut.clk)
            tick += 1

            uo = int(dut.uo_out.value)
            oe = (int(dut.uio_oe.value) >> 6) & 0x03
            out = (int(dut.uio_out.value) >> 6) & 0x03
            cs = (uo >> 6) & 1          # UO6: SPI CS0 (active low)
            sw = (uo >> 5) & 1          # UO5: I2C isolation switch (active high)

            # Never overlap SPI select (CS0 low) and I2C select (UO5 high).
            assert not (cs == 0 and sw == 1), (
                f'overlapping selects at tick {tick}: CS0=0 and I2C switch=1'
            )

            # Track select windows and check break-before-make release on switch edges.
            if sw != sw_q:
                assert cs == 1 and oe == 0 and out == 0, (
                    f'unsafe I2C switch edge {sw_q}->{sw} at tick {tick}: '
                    f'cs={cs} oe={oe:#x} out={out:#x}'
                )
                if sw:
                    sw_start = tick
                else:
                    self.switch_windows.append([sw_start, tick - 1])
                    sw_start = None
                    stretched_read = False

            # After switching to I2C, enforce strict open-drain pad levels.
            attached = bool(sw) and bool(cs)
            if attached:
                assert out == 0 and (oe & out) == 0, (
                    f'push-pull high drive after I2C switch at tick {tick}: '
                    f'oe={oe:#x} out={out:#x}'
                )
                self.open_drain_clocks += 1

            if stretch > 0:
                stretch -= 1

            # Shared-wire wired-AND + pull-up model with CS/switch isolation.
            if attached:
                scl = 0 if ((oe & 2) or stretch > 0) else 1
                sda = 0 if ((oe & 1) or i2c_sda_low) else 1
                pad_scl, pad_sda = scl, sda
                if stretch > 0 and not (oe & 2):
                    self.stretch_wait_clocks += 1
            else:
                pad_scl = ((out >> 1) & 1) if (oe & 2) else 1
                pad_sda = (out & 1) if (oe & 1) else 1
                # Detached I2C segment stays pulled high by its local pull-ups.
                scl = 0 if stretch > 0 else 1
                sda = 0 if i2c_sda_low else 1

            dut.uio_in.value = (
                (int(dut.uio_in.value) & 0x3F) | (pad_scl << 7) | (pad_sda << 6)
            )

            # ---- SPI mode 0 target gated by CS0 ----------------------------
            if cs == 0:
                assert oe == 0x03, (
                    f'SPI mode 0 expects push-pull OE=0x3 while CS0=0, got {oe:#x}'
                )
                if cs_q == 1:
                    assert pad_scl == 0, f'SPI mode 0 SCK high on CS0 fall at tick {tick}'
                    spi_bits = []
                    spi_start = tick
                elif pad_scl == 1 and sck_q == 0:
                    spi_bits.append(pad_sda)
                if (cs_q == 1 or (sck_q == 1 and pad_scl == 0)) and len(spi_bits) < 8 * len(self.spi_reply):
                    idx = len(spi_bits)
                    bit_val = (self.spi_reply[idx // 8] >> (7 - (idx % 8))) & 1
                    bus.set(6, bit_val)
            elif cs_q == 0:
                assert pad_scl == 0, f'SPI mode 0 SCK high on CS0 rise at tick {tick}'
                assert len(spi_bits) == 8 * len(self.spi_reply), (
                    f'unexpected SPI bit count {len(spi_bits)}'
                )
                self.spi.append(
                    int(''.join(str(b) for b in spi_bits), 2).to_bytes(len(self.spi_reply), 'big')
                )
                self.spi_windows.append([spi_start, tick - 1])
                spi_start = None
                bus.set(6, 1)

            # ---- I2C target 0x4b behind isolation switch -------------------
            old_scl, old_sda = seg_q
            if scl and old_scl and sda != old_sda:
                self.i2c.append('STOP' if sda else 'START')
                i2c_run = not sda
                i2c_first = not sda
                i2c_read = False
                i2c_matched = False
                i2c_sda_low = False
                i2c_bit = i2c_byte = 0
            elif i2c_run and scl and not old_scl:
                if i2c_bit < 8:
                    i2c_byte = ((i2c_byte << 1) | sda) & 0xFF
                    if i2c_bit == 7:
                        self.i2c.append(i2c_byte)
                else:
                    self.i2c.append('N' if sda else 'A')
                    if sda:
                        i2c_run = False
                i2c_bit += 1
            elif not scl and old_scl:
                if i2c_run and i2c_bit == 8:
                    if i2c_first:
                        i2c_read = bool(i2c_byte & 1)
                        i2c_matched = ((i2c_byte >> 1) == I2C_ADDR) and not self.nack
                        i2c_sda_low = i2c_matched
                    elif not i2c_read:
                        i2c_ptr = i2c_byte
                        i2c_sda_low = i2c_matched
                    else:
                        i2c_sda_low = False
                else:
                    if i2c_bit == 9:
                        i2c_sda_low = False
                        if i2c_read and not i2c_first:
                            i2c_ptr += 1
                        i2c_first = False
                        i2c_bit = i2c_byte = 0
                        if i2c_run and i2c_read and i2c_matched and not stretched_read:
                            stretch = self.stretch_clocks
                            stretched_read = True
                    if i2c_run and i2c_read and i2c_matched and not i2c_first:
                        reg_val = self.i2c_regs[i2c_ptr % len(self.i2c_regs)]
                        i2c_sda_low = not ((reg_val >> (7 - i2c_bit)) & 1)

            cs_q, sck_q, sw_q = cs, pad_scl, sw
            seg_q = (scl, sda)

        assert spi_start is None and sw_start is None, 'stopped while select was still active'


@cocotb.test()
async def gpio_mixed_spi_i2c_to_mac(dut):
    """One rising UI4 edge -> SPI + stretched I2C -> MAC TX; NACK suppresses partial data."""
    bus, host = await peer.init(dut)
    bus.set(0, 0)   # RMII CRS_DV idle low
    bus.set(1, 0)   # RMII RXD0 idle low
    bus.set(4, 0)   # GPIO UI4 trigger idle low

    # Configure RMII TX (port 1 / flow 2 via port 2) and safe idle select levels:
    # UO5 (I2C switch) idles low via reg 0x05=0x00; UO6 (CS0) idles high via reg 0x07=0x27.
    for addr, value in (
        (0x00, mac.G1),
        (0x05, 0x00),
        (0x07, 0x27),
        (0x12, 0xC9),
        (0x19, 0x04),
        (0x22, 0x20),
        (0x28, 0x20),
        (0x16, 0xC0),
    ):
        await host.write(addr, [value])
    assert await host.read(0x16, 2) == bytes((0xC0, mac.S_EN))

    # Safe idle pins before arming: CS0 high, I2C switch low, shared pads Hi-Z.
    assert (int(dut.uo_out.value) & 0x60) == 0x40
    assert (int(dut.uio_oe.value) & 0xC0) == 0x00

    # Stage GPIO event mode and the mixed SPI+I2C bytecode job.
    await host.write(EVENT_CFG, [EVT_GPIO])
    assert await host.read(EVENT_CFG, 1) == bytes((EVT_GPIO,))
    job = Transaction(SLOT_CTRL, SLOT_DESC, JOB_TX, SLOT_SKIP, SLOT_PERIOD, 10)
    await peer.arm(host, job)
    assert await host.read(0x31, 4) == SLOT_DESC
    assert await host.read(0xF4, 2) == bytes((SLOT_SKIP, SLOT_PERIOD))
    assert await host.read(EVENT_CFG, 1) == bytes((EVT_GPIO,))

    frames, stop_mon = [], [False]
    board = SharedBusPeer(dut, bus)
    mon_task = cocotb.start_soon(rmii_tx_monitor(dut, frames, stop_mon))
    peer_task = cocotb.start_soon(board.run())

    # Arm listener; no transfer may run before a rising UI4 edge.
    await host.write(0x35, [1])
    assert await host.read(EVENT_STATUS, 1) == b'\x80'
    assert await host.read(0x36, 1) == b'\x88'
    await Timer(20, 'us')
    assert not board.spi and not board.i2c and not frames, 'transfer started without UI4 edge'

    # ---- 1. One rising UI4 edge, held high past completion -----------------
    bus.set(4, 1)
    await Timer(950, 'us')

    expected_i2c_good = [
        'START', 0x96, 'A', 0x00, 'A',
        'START', 0x97, 'A', 0x12, 'A', 0x34, 'N', 'STOP',
    ]
    assert board.spi == [SPI_CMD], board.spi
    assert board.i2c == expected_i2c_good, board.i2c
    assert board.stretch_wait_clocks > 0, 'controller never waited for I2C clock stretch'
    assert len(board.spi_windows) == 1 and len(board.switch_windows) == 1
    assert board.spi_windows[0][1] < board.switch_windows[0][0], (
        board.spi_windows, board.switch_windows
    )
    assert board.open_drain_clocks > 0

    # Ordered payload on MAC TX flow 2; multiple grants allowed.
    assert len(frames) >= 1, 'no MAC TX frames received'
    assert all(f.flow == 2 for f in frames)
    assert [f.seq for f in frames] == list(range(len(frames)))
    assert b''.join(f.payload for f in frames) == EXPECTED_RECORD
    good_frame_count = len(frames)

    # Still armed, completed once, no repeated trigger while UI4 remains held high.
    assert await host.read(0xF6, 1) == b'\x01'
    assert await host.read(0x36, 2) == bytes((0xA8, 10))
    assert await host.read(EVENT_STATUS, 1) == b'\x80'
    assert len(board.spi) == 1 and len(frames) == good_frame_count

    # Falling UI4 edge must not trigger.
    bus.set(4, 0)
    await Timer(30, 'us')
    assert len(board.spi) == 1 and len(frames) == good_frame_count
    assert await host.read(0xF6, 1) == b'\x01'

    # ---- 2. Second rising UI4 edge with I2C NACK: no partial SPI data ------
    board.nack = True
    bus.set(4, 1)
    await Timer(320, 'us')

    expected_i2c_nack = ['START', 0x96, 'N', 'STOP']
    assert board.spi == [SPI_CMD, SPI_CMD], board.spi
    assert board.i2c == expected_i2c_good + expected_i2c_nack, board.i2c
    assert len(board.spi_windows) == 2 and len(board.switch_windows) == 2
    assert board.spi_windows[1][1] < board.switch_windows[1][0]

    # Partial SPI bytes (aa11bb22cc33) must NOT escape onto MAC TX.
    assert len(frames) == good_frame_count, 'partial record published after I2C NACK'
    assert b''.join(f.payload for f in frames) == EXPECTED_RECORD
    assert await host.read(0xF6, 1) == b'\x02'
    assert await host.read(0x36, 2) == bytes((0xA1, 8))
    assert await host.read(EVENT_STATUS, 1) == b'\x00'

    # Further UI4 edges after NACK disarm must not trigger.
    bus.set(4, 0)
    await Timer(20, 'us')
    bus.set(4, 1)
    await Timer(20, 'us')
    bus.set(4, 0)
    await Timer(50, 'us')
    assert len(board.spi) == 2 and len(frames) == good_frame_count
    assert await host.read(0xF6, 1) == b'\x02'

    # ---- 3. Clean release and post-release checks --------------------------
    await host.write(0x30, [0x00])
    assert await host.read(0x30, 1) == b'\x00'
    assert await host.read(EVENT_CFG, 2) == b'\x00\x00'
    assert (int(dut.uo_out.value) & 0x60) == 0x40
    assert (int(dut.uio_oe.value) & 0xC0) == 0x00
    assert await host.read(0x80, 6) == bytes(6)
    assert await host.read(0x52, 2) == bytes((0, len(frames)))

    stop_mon[0] = True
    board.stop = True
    await peer_task
    await mon_task

    if path := os.environ.get('AGG_CAPTURE'):
        capture = dict(
            host_div=agg.DIV,
            tier='gate' if agg.GATES else 'rtl',
            spi=[cmd.hex() for cmd in board.spi],
            i2c=board.i2c,
            spi_windows=board.spi_windows,
            switch_windows=board.switch_windows,
            stretch_wait_clocks=board.stretch_wait_clocks,
            open_drain_clocks=board.open_drain_clocks,
            tx=[[f.start, f.end, f.wire] for f in frames],
        )
        Path(path).write_text(json.dumps(capture, sort_keys=True) + '\n')

    dut._log.info(
        'AGG17 GPIO mixed peer: %d MAC TX frame(s) -> %s, stretch wait %d clocks, NACK suppressed',
        len(frames), EXPECTED_RECORD.hex(), board.stretch_wait_clocks,
    )
