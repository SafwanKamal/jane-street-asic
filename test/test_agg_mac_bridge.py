"""Digital peers at the ASIC pads. No external packet assembler or sensor driver."""
import cocotb
import test_agg_mac as mac
import test_agg_transaction as devices
from live.transactions import spi


@cocotb.test()
async def autonomous_sensor_bridge(dut):
    b = await mac.bring_up(dut)
    host = b.host
    await host.write(0x12,[0xc1 | mac.TX_FLOW<<2])  # reserve queue 2 for publication
    await host.write(0x20+mac.TX_FLOW,[32])
    await host.write(0x19,[1<<mac.TX_FLOW])
    await host.write(0x2b,[2])
    command = bytes.fromhex('0b0e000000000000')
    sample = bytes.fromhex('aa11bb22cc33')
    await devices.arm(host,spi(command,route=2,skip=2,period=8))
    frames, stop = [], [False]
    peer = cocotb.start_soon(devices.spi_device(dut,b.bus,stop,0,b'\0\0'+sample,frames))
    await host.write(0x35,[1])
    # No host commands between START and STOP. The digital PHY and SPI
    # device are independent of the scheduler and of each other's timing.
    incoming = bytes((i*59+21)&255 for i in range(120))
    b.phy_send(mac.rx_body(mac.RX_FLOW,0,incoming),toggle=True)
    b.phy_send(mac.rx_body(mac.RX_FLOW,1,b'never publish this'),fcs_xor=0x10000000)
    await b.clocks(30000)
    await host.write(0x35,[4])
    await b.clocks(8000)
    stop[0] = True
    await peer
    assert len(frames)>=8 and all(x==command for x in frames)
    assert await b.byte(0x36)==0xa0 and await b.byte(0xf6)==len(frames)
    assert await host.read(0x80,6)==bytes(6)
    assert b.sent(mac.TX_FLOW)==sample*len(frames)
    assert b.received(3,mac.RX_FLOW)==incoming
    assert await b.counters()==dict(ok=1,sent=len(b.tx),bad=1,ovf=0)
    assert await b.byte(mac.MAC_STATUS)==mac.S_EN|mac.S_FCS
    b.save()
    dut._log.info('Bridge: %d autonomous SPI polls -> %d bytes in %d Ethernet frames; %d RX bytes, one rejected FCS',
                  len(frames),len(frames)*len(sample),len(b.tx),len(incoming))
