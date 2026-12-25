"""A rejected request must not actuate a controller, even when its FCS is good."""
import cocotb
import test_agg as agg
import test_agg_mac as mac
import test_agg_transaction as peer
from live import steps


@cocotb.test()
async def committed_only(dut):
    await agg.start(dut)
    b = mac.Bench(dut)
    h = b.host
    # Leave the receive flow paused to force a real 384-byte SRAM overflow.
    # Only the reserved script result queue (port 2, flow 2) feeds the MAC.
    for addr,data in [(0,[mac.G1]),(0x12,[0xc9]),(0x19,[4]),(0x22,[32]),
                      (0x16,[0xe0]),(0xee,[1])]:
        await h.write(addr,data)
    b.monitor=True
    # Preloaded operation, not data from an incoming packet: emit a sentinel
    # followed by an octet and its complement; strip the first on publication.
    program=steps.program([steps.EMIT,steps.load(6),steps.EMIT,steps.INVERT,
                           steps.EMIT,steps.END,0x5a],3,route=2,period=0,skip=1)
    await peer.arm(h,program)
    await h.write(0x35,[1])
    assert await h.read(0xee,2)==b'\x01\x80'
    # No host traffic in this sequence. A valid request is immediately
    # followed by invalid traffic, another good one and a legal oversubscription.
    b.phy_send(mac.rx_body(0,0,b'\x01'),fcs_xor=1)
    b.phy_send(mac.rx_body(0,1,b'\x02',etype=b'\x08\x00'))
    first=b.phy_send(mac.rx_body(0,2,bytes(range(200))))
    b.phy_send(mac.rx_body(0,3,bytes(range(80))),fcs_xor=1<<15)
    second=b.phy_send(mac.rx_body(0,4,bytes(range(184))),toggle=True)
    b.phy_send(mac.rx_body(0,5,bytes(range(64))))
    await b.drained(2000)
    assert len(b.tx)==2 and b.sent(2)==b'\x5a\xa5'*2
    assert first.end < b.tx[0].start < second.end < b.tx[1].start
    assert await b.counters()==dict(ok=2,sent=2,bad=4,ovf=1)
    assert await b.byte(0xf6)==2 and await b.byte(0xef)==0x80
    assert await b.byte(0x17)==mac.S_EN|mac.S_FCS|mac.S_FORM|mac.S_OVF
    b.save()
    dut._log.info('6 RMII requests: 2 committed, 4 rejected including overflow; 2 exact script replies')
