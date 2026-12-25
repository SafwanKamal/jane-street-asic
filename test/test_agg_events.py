"""External digital peer integration tests for event-driven transactions.

No hierarchy access: all setup goes over the host UART and all observations
come from the RMII, SPI, I2C, synchronous output, and GPIO pads.
"""
import json
import os
from pathlib import Path

import cocotb
from cocotb.triggers import FallingEdge

import test_agg_mac as mac
import test_agg_transaction as devices
from live.transactions import i2c, spi

EVENT_CFG, EVENT_STATUS = 0xEE, 0xEF
EVT_ETH, EVT_GPIO = 0x01, 0x02
EVS_ARMED, EVS_QUEUED, EVS_OVERFLOW = 0x80, 0x40, 0x20


async def _responses(b, expected):
    # A published result becomes visible together, but the dispatcher grants
    # bytes, not records. One grant may not count the second prefetched byte.
    await b.until(lambda: sum(len(f.payload) for f in b.tx) >= len(expected),
                  'complete SPI response stream', limit=120000)
    await b.drained(3000)
    await b.clocks(4000)
    assert all(f.flow == mac.TX_FLOW for f in b.tx)
    assert b.sent(mac.TX_FLOW) == expected
    return len(b.tx)


async def _setup_mac_bridge(dut):
    """Bring up RMII MAC with RX drained on sync port 3 and queue 2 reserved for slot TX."""
    b = await mac.bring_up(dut)
    host = b.host
    b.bus.set(4, 0)                                     # keep GPIO ui[4] idle low
    await host.write(7, [0x27])                         # CS0 idles high when slot released
    await host.write(0x12, [0xc1 | mac.TX_FLOW << 2])   # reserve port 2 for slot publication
    await host.write(0x20 + mac.TX_FLOW, [32])
    await host.write(0x19, [1 << mac.TX_FLOW])
    await host.write(0x2b, [2])
    return b


async def _pulse_gpio(bus, clocks_fn, high=12, low=12):
    bus.set(4, 1)
    await clocks_fn(high)
    bus.set(4, 0)
    await clocks_fn(low)


@cocotb.test()
async def ethernet_rx_triggers_spi_tx(dut):
    """Valid Ethernet RX -> one SPI poll -> Ethernet TX reply; bad FCS ignored."""
    b = await _setup_mac_bridge(dut)
    host = b.host

    command = bytes.fromhex('0b0e000000000000')
    sample = bytes.fromhex('aa11bb22cc33')

    # Configure EVENT_CFG before arming; no transfer may occur on arm or START.
    await host.write(EVENT_CFG, [EVT_ETH])
    assert await b.byte(EVENT_CFG) == EVT_ETH
    await devices.arm(host, spi(command, route=2, skip=2, period=0))
    assert await b.byte(EVENT_STATUS) == 0x00

    frames, stop = [], [False]
    peer = cocotb.start_soon(devices.spi_device(dut, b.bus, stop, 0, b'\0\0' + sample, frames))

    await b.clocks(1500)
    assert not frames and not b.tx, 'transfer started on arm before START'

    await host.write(0x35, [1])
    assert await b.byte(EVENT_STATUS) == EVS_ARMED
    assert await b.byte(0x36) == 0x88                   # active + looping, idle

    await b.clocks(2000)
    assert not frames and not b.tx, 'transfer started on START without an event'

    # No host writes between START and STOP.
    b.phy_send(mac.rx_body(mac.RX_FLOW, 0, b'bad fcs must not trigger'), fcs_xor=0x10000000)
    await b.drained(2000)
    assert not frames and not b.tx, 'bad FCS frame triggered a transaction'
    assert not b.sync[3].bytes, 'bad FCS frame leaked to sync sink'

    payload1 = bytes((i * 59 + 21) & 255 for i in range(64))
    span1 = b.phy_send(mac.rx_body(mac.RX_FLOW, 1, payload1), toggle=True)
    first = await _responses(b, sample)
    assert frames == [command]
    assert b.tx[0].start > span1.end
    assert b.sent(mac.TX_FLOW) == sample
    assert b.received(3, mac.RX_FLOW) == payload1

    # Second bad FCS + second valid frame, still with zero host writes.
    b.phy_send(mac.rx_body(mac.RX_FLOW, 2, b'second bad fcs'), fcs_xor=0x00000001)
    payload2 = bytes((i * 37 + 9) & 255 for i in range(48))
    span2 = b.phy_send(mac.rx_body(mac.RX_FLOW, 3, payload2))
    total = await _responses(b, sample * 2)
    assert len(frames) == 2 and all(x == command for x in frames)
    assert b.tx[first].start > span2.end
    assert b.sent(mac.TX_FLOW) == sample * 2
    assert b.received(3, mac.RX_FLOW) == payload1 + payload2

    await host.write(0x35, [4])                         # STOP listening
    assert await b.byte(EVENT_STATUS) == 0x00
    assert await b.byte(0x36) == 0xa0                   # active, complete, not looping
    assert await b.byte(0xf6) == 2
    assert await host.read(0x80, 6) == bytes(6)
    assert await b.counters() == dict(ok=2, sent=total, bad=2, ovf=0)
    assert await b.byte(mac.MAC_STATUS) == mac.S_EN | mac.S_FCS

    # Valid Ethernet RX after STOP still drains to port 3 but must not trigger SPI.
    payload3 = b'after-stop-rx-only'
    b.phy_send(mac.rx_body(mac.RX_FLOW, 4, payload3))
    await b.drained(2000)
    assert len(frames) == 2 and len(b.tx) == total
    assert b.received(3, mac.RX_FLOW) == payload1 + payload2 + payload3
    assert await b.counters() == dict(ok=3, sent=total, bad=2, ovf=0)

    stop[0] = True
    await peer
    b.save()
    dut._log.info('Event bridge: 2 valid RX -> 2 SPI polls -> TX lengths %s; 2 bad FCS ignored',
                  [len(f.payload) for f in b.tx])


@cocotb.test()
async def ethernet_burst_queue_coalesce_and_stop(dut):
    """Fast valid RX burst against slow SPI: 1 active + 1 queued + sticky coalesce, then STOP."""
    b = await _setup_mac_bridge(dut)
    host = b.host

    command = bytes.fromhex('0b0e000000000000')
    sample = bytes.fromhex('123456789abc')
    # Slow SPI (~25.6k clocks per 8-byte transfer) so 3-4 back-to-back RMII frames
    # (~336 clocks each) complete well inside one transaction even at DIV=50.
    await host.write(EVENT_CFG, [EVT_ETH])
    await devices.arm(host, spi(command, half=200, route=2, skip=2, period=0))

    frames, stop = [], [False]
    peer = cocotb.start_soon(devices.spi_device(dut, b.bus, stop, 0, b'\0\0' + sample, frames))

    await host.write(0x35, [1])
    assert await b.byte(EVENT_STATUS) == EVS_ARMED

    # Burst 1: four fast valid frames -> 1 launches immediately, 1 queues, 2 coalesce.
    burst1 = [bytes([0x10 + i, i, 0xa0 + i, 0x55]) for i in range(4)]
    for seq, data in enumerate(burst1):
        b.phy_send(mac.rx_body(mac.RX_FLOW, seq, data))

    await _responses(b, sample * 2)
    assert len(frames) == 2 and all(x == command for x in frames)
    assert await b.byte(0xf6) == 2
    assert await b.byte(EVENT_STATUS) == EVS_ARMED | EVS_OVERFLOW
    assert b.received(3, mac.RX_FLOW) == b''.join(burst1)

    # Command 2 clears sticky overflow while keeping event listener armed.
    await host.write(0x35, [2])
    assert await b.byte(EVENT_STATUS) == EVS_ARMED

    # Burst 2: three fast valid frames -> active + queued + coalesced, then STOP mid-transfer.
    burst2 = [bytes([0x40 + i, i, 0xb0 + i, 0xaa]) for i in range(3)]
    for i, data in enumerate(burst2):
        b.phy_send(mac.rx_body(mac.RX_FLOW, 4 + i, data))

    await b.until(lambda: not b.rmii, 'burst 2 RMII frames driven')
    status_live = await b.byte(EVENT_STATUS)
    assert status_live == EVS_ARMED | EVS_QUEUED | EVS_OVERFLOW, hex(status_live)

    # STOP must discard the queued event and stop listening, but finish the in-flight SPI + TX.
    await host.write(0x35, [4])
    total = await _responses(b, sample * 3)
    assert len(frames) == 3 and all(x == command for x in frames)
    assert await b.byte(0xf6) == 3
    assert await b.byte(0x36) == 0xa0
    assert await b.byte(EVENT_STATUS) == EVS_OVERFLOW   # sticky survives STOP until cleared
    assert b.received(3, mac.RX_FLOW) == b''.join(burst1 + burst2)
    assert await b.counters() == dict(ok=7, sent=total, bad=0, ovf=0)
    assert await host.read(0x80, 6) == bytes(6)

    await host.write(0x35, [2])
    assert await b.byte(EVENT_STATUS) == 0x00

    stop[0] = True
    await peer
    b.save()
    dut._log.info('Coalesce & STOP: 7 RX frames -> 3 SPI polls (2 burst1 + 1 mid-STOP burst2)')


@cocotb.test()
async def event_cfg_guards_and_gpio_or_mask(dut):
    """Register guards, GPIO rising-edge trigger (ui[4]), and Ethernet|GPIO OR mask."""
    b = await _setup_mac_bridge(dut)
    host = b.host

    assert await host.read(EVENT_CFG, 2) == b'\x00\x00'

    # Upper reserved bits in EVENT_CFG are rejected and leave register unchanged.
    for bad in (0x04, 0x81, 0xfc):
        await host.write(EVENT_CFG, [bad])
        assert await b.byte(EVENT_CFG) == 0x00
        assert await b.byte(0x36) & 0x10
        await host.write(0x35, [2])

    # Event mode requires repeat=1, period=0, controller (not target).
    await host.write(EVENT_CFG, [EVT_GPIO])
    assert await b.byte(EVENT_CFG) == EVT_GPIO
    command = bytes.fromhex('0b0e000000000000')
    sample = bytes.fromhex('c0ffee112233')
    for invalid in (
        spi(command, route=2, skip=2),                  # repeat=0
        spi(command, route=2, skip=2, period=4),        # nonzero period
        spi(command, target=True),                      # target mode
    ):
        for addr, data in invalid.writes():
            await host.write(addr, data)
        assert await b.byte(0x30) == 0x00
        assert await b.byte(0x36) & 0x10
        await host.write(0x35, [2])
    assert await b.byte(EVENT_CFG) == EVT_GPIO

    # Valid GPIO-only arm; EVENT_CFG cannot be modified while slot is active.
    await devices.arm(host, spi(command, route=2, skip=2, period=0))
    await host.write(EVENT_CFG, [EVT_ETH])
    assert await b.byte(EVENT_CFG) == EVT_GPIO
    assert await b.byte(0x36) & 0x10
    await host.write(0x35, [2])

    frames, stop = [], [False]
    peer = cocotb.start_soon(devices.spi_device(dut, b.bus, stop, 0, b'\0\0' + sample, frames))

    await host.write(0x35, [1])
    assert await b.byte(EVENT_STATUS) == EVS_ARMED

    # Valid Ethernet RX must NOT trigger while only EVT_GPIO is enabled.
    rx_ignored = b'eth-rx-ignored-in-gpio-mode'
    b.phy_send(mac.rx_body(mac.RX_FLOW, 0, rx_ignored))
    await b.drained(2000)
    assert not frames and not b.tx
    assert b.received(3, mac.RX_FLOW) == rx_ignored

    # Rising edge triggers once; holding ui[4] high must not re-trigger; falling edge ignored.
    b.bus.set(4, 1)
    first = await _responses(b, sample)
    assert frames == [command]
    b.bus.set(4, 0)
    await b.clocks(2000)
    assert len(frames) == 1 and len(b.tx) == first

    # Releasing an active slot aborts and clears EVENT_CFG to legacy 0.
    stop[0] = True
    await peer
    await host.write(0x30, [0])
    assert await host.read(EVENT_CFG, 2) == b'\x00\x00'
    assert await b.byte(0x30) == 0x00

    # OR mask (EVT_ETH | EVT_GPIO): either source triggers one transaction.
    await host.write(EVENT_CFG, [EVT_ETH | EVT_GPIO])
    assert await b.byte(EVENT_CFG) == EVT_ETH | EVT_GPIO
    await devices.arm(host, spi(command, route=2, skip=2, period=0))
    stop = [False]
    peer = cocotb.start_soon(devices.spi_device(dut, b.bus, stop, 0, b'\0\0' + sample, frames))
    await host.write(0x35, [1])
    assert await b.byte(EVENT_STATUS) == EVS_ARMED

    await _pulse_gpio(b.bus, b.clocks)
    second = await _responses(b, sample * 2)
    assert frames == [command] * 2

    rx_or = b'eth-rx-triggers-in-or-mode'
    span = b.phy_send(mac.rx_body(mac.RX_FLOW, 1, rx_or), toggle=True)
    await _responses(b, sample * 3)
    assert frames == [command] * 3 and b.tx[second].start > span.end
    assert b.sent(mac.TX_FLOW) == sample * 3
    assert b.received(3, mac.RX_FLOW) == rx_ignored + rx_or

    await host.write(0x35, [4])
    assert await b.byte(EVENT_STATUS) == 0x00
    assert await b.byte(0xf6) == 3
    stop[0] = True
    await peer
    b.save()
    dut._log.info('Guards + GPIO/OR: 1 GPIO-only + 1 OR-GPIO + 1 OR-ETH -> 3 exact TX replies')


@cocotb.test()
async def failed_i2c_disarms_and_release_aborts(dut):
    """Native I2C uses the same scheduler: NACK disarms and drops queued event; 0x30=0 aborts."""
    bus, host = await devices.init(dut)
    bus.set(4, 0)
    for _ in range(10):
        await FallingEdge(dut.clk)

    async def clocks(n):
        for _ in range(n):
            await FallingEdge(dut.clk)

    reply = bytes.fromhex('1234a5')
    await host.write(EVENT_CFG, [EVT_GPIO])
    await devices.arm(host, i2c(0x48, b'\x05', 3, fast=True, period=0))

    # First trigger: good I2C transaction completes and stays armed.
    stop, observed = [False], []
    peer = cocotb.start_soon(devices.i2c_sensor(dut, stop, observed, reply, nack=False))
    await host.write(0x35, [1])
    assert (await host.read(EVENT_STATUS, 1))[0] == EVS_ARMED

    await _pulse_gpio(bus, clocks)
    for _ in range(50):
        st = (await host.read(0x36, 1))[0]
        if (st & 0x60) == 0x20:
            break
    assert st == 0xa8, hex(st)                          # active, complete, still looping
    assert (await host.read(EVENT_STATUS, 1))[0] == EVS_ARMED
    assert (await host.read(0x37, 1))[0] == 3
    await host.write(0xf7, [0])
    assert await host.read(0xf8, 3) == reply
    assert observed == ['START', 0x90, 'A', 5, 'A', 'START', 0x91, 'A', 18, 'A', 52, 'A', 165, 'N', 'STOP']
    good = observed.copy()
    stop[0] = True
    await peer

    # Clear complete while staying armed so the NACK poll waits for the new transfer.
    await host.write(0x35, [2])
    assert (await host.read(0x36, 1))[0] == 0x88
    assert (await host.read(EVENT_STATUS, 1))[0] == EVS_ARMED

    # Second trigger: NACKing device disarms listener and discards any queued event.
    stop, observed = [False], []
    peer = cocotb.start_soon(devices.i2c_sensor(dut, stop, observed, reply, nack=True))
    await _pulse_gpio(bus, clocks, high=12, low=12)
    await clocks(150)
    await _pulse_gpio(bus, clocks, high=12, low=12)     # arrives while NACKing transfer is running
    for _ in range(50):
        st = (await host.read(0x36, 1))[0]
        if not (st & 0x40) and (st & 0x20):
            break
    assert st == 0xa1, hex(st)                          # active, complete, looping=0, fault=1
    assert (await host.read(EVENT_STATUS, 1))[0] == 0x00
    assert (await host.read(0x37, 1))[0] == 0
    assert observed == ['START', 0x90, 'N', 'STOP']

    # Additional GPIO edge after disarm must not start another transfer.
    await _pulse_gpio(bus, clocks)
    await clocks(1000)
    assert observed == ['START', 0x90, 'N', 'STOP']
    stop[0] = True
    await peer

    # Release and verify 0x30=0 aborts an in-flight event-triggered transfer cleanly.
    await host.write(0x30, [0])
    assert await host.read(EVENT_CFG, 2) == b'\x00\x00'
    await host.write(EVENT_CFG, [EVT_GPIO])
    await devices.arm(host, i2c(0x44, read=1, period=0))
    dut.uio_in.value = 0x40                             # SCL stuck low -> stalls transfer
    await host.write(0x35, [1])
    await _pulse_gpio(bus, clocks)
    assert (await host.read(0x36, 1))[0] & 0x40         # running
    await host.write(0x30, [0])                         # abort
    assert int(dut.uio_oe.value) & 0xc0 == 0
    status = (await host.read(0x36, 1))[0]
    assert not (status & 0xc8)
    assert await host.read(EVENT_CFG, 2) == b'\x00\x00'
    if path := os.getenv('AGG_CAPTURE'):
        Path(path).write_text(json.dumps(dict(host_div=devices.agg.DIV, good=good, nack=observed,
                                             after_abort=status),sort_keys=True)+'\n')
    dut._log.info('I2C event mode: good read stays armed, NACK disarms+drops queue, 0x30=0 aborts')
