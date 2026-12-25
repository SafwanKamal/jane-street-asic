"""Independent wired-AND peers for variable-width open-drain programs."""
import cocotb
from cocotb.triggers import FallingEdge
import test_agg_transaction as peer
from live.phases import Phase, transfer


def combined(bits, count, *, fast=True):
    return transfer([Phase('address',8), Phase('write',bits), Phase('address',8),
                     Phase('read',bits,True)], [0x90, 0x05 if bits == 8 else 0xabc, 0x91],
                    framed=True, fast=fast, count=count)


@cocotb.test()
async def standard(dut):
    """Run an unchanged I2C peer including repeated START, SCL stretch, NACK."""
    _,host = await peer.init(dut)
    trace = []
    for fast, nack in [(False,False),(True,False),(True,True)]:
        await peer.arm(host,combined(8,3,fast=fast))
        stop, observed = [False], []
        task = cocotb.start_soon(peer.i2c_sensor(dut,stop,observed,b'\x12\x34\xa5',nack))
        await host.write(0x35,[1])
        got = await peer.result(host, 0 if nack else 3, 1 if nack else 0)
        stop[0] = True
        await task
        want = ['START',144,'N','STOP'] if nack else [
            'START',144,'A',5,'A','START',145,'A',18,'A',52,'A',165,'N','STOP']
        assert observed == want, observed
        assert got == (b'' if nack else b'\x12\x34\xa5'), got
        trace.append(observed)
    peer.record('standard',trace=trace)


async def endpoint(dut, stop, trace, pattern, hold, refuse=-1):
    """pattern entries are per-epoch lists of (width, peer word or None).
    None listens; an integer transmits. No knowledge of DUT registers."""
    old_scl = old_sda = 1
    low = False
    word = bit = val = stretch = 0
    epoch = -1
    started = stretched = False
    while not stop[0]:
        await FallingEdge(dut.clk)
        oe = int(dut.uio_oe.value) >> 6
        assert int(dut.uio_out.value) & 0xc0 == 0, 'not open drain'
        scl = int(not (oe & 2 or stretch))
        sda = int(not (oe & 1 or low))
        if stretch:
            stretch -= 1
        if old_scl and scl and old_sda != sda:
            if sda:
                assert started
                trace.append('STOP')
                started = False
            else:
                epoch += 1
                assert epoch < len(pattern), ('unexpected START',trace)
                started = True
                trace.append('START')
                word = bit = val = 0
        if started and word < len(pattern[epoch]):
            width, reply = pattern[epoch][word]
            if not old_scl and scl:
                if bit == width:
                    if reply is None:
                        assert not (oe & 1), 'master drove peer ACK'
                    trace.append('N' if sda else 'A')
                else:
                    if reply is not None:
                        assert not (oe & 1), 'master drove read data'
                    val = (val << 1) | sda
                    if bit+1 == width:
                        trace.append(val)
                bit += 1
            if old_scl and not scl:
                if bit == width+1:
                    word += 1
                    low = False
                    bit = val = 0
                if word < len(pattern[epoch]):
                    width, reply = pattern[epoch][word]
                    if bit == width:
                        low = reply is None and word != refuse
                    else:
                        low = reply is not None and not (reply >> (width-1-bit) & 1)
                    if not stretched and epoch == 0 and word == 0 and bit == 3:
                        stretch = hold
                        stretched = True
        sda = int(not (oe & 1 or low))
        dut.uio_in.value = (scl << 7) | (sda << 6)
        old_scl, old_sda = scl, sda


@cocotb.test()
async def open_words(dut):
    """Not byte I2C: 12-bit command, repeated START, three 12-bit replies.
    Then reload different sub-byte and wide formats without resetting."""
    _, host = await peer.init(dut)
    trace = []
    for desc, pattern, want, expected in [
        (combined(12,3), [[(8,None),(12,None)],[(8,None),(12,0xf01),(12,0x6ab),(12,0x123)]],
         ['START',144,'A',0xabc,'A','START',145,'A',0xf01,'A',0x6ab,'A',0x123,'N','STOP'],
         '010fab062301'),
        (transfer([Phase('write',5),Phase('continue',16),Phase('read',3)], [0x16], framed=True,fast=True),
         [[(5,None),(16,0xcabd),(3,2)]],['START',0x16,'A',0xcabd,'A',2,'N','STOP'],'bdca02'),
        (transfer([Phase('write',1),Phase('write',16),Phase('read',1)], [1,0x9ba7],framed=True),
         [[(1,None),(16,None),(1,1)]],['START',1,'A',0x9ba7,'A',1,'N','STOP'],'01')]:
        await peer.arm(host,desc)
        stop, obs = [False], []
        task = cocotb.start_soon(endpoint(dut,stop,obs,pattern,500))
        await host.write(0x35,[1])
        got = await peer.result(host,len(expected)//2)
        stop[0] = True
        await task
        assert obs == want, obs
        assert got.hex() == expected, got.hex()
        trace.append((obs,got.hex()))
    peer.record('open_words',trace=trace)


@cocotb.test()
async def open_failures(dut):
    _, host = await peer.init(dut)
    trace = []
    for hold,refuse,code in [(500,1,2),(5000,-1,3)]:
        await peer.arm(host,combined(12,3))
        stop, obs = [False], []
        task = cocotb.start_soon(endpoint(dut,stop,obs,[[(8,None),(12,None)]],hold,refuse))
        await host.write(0x35,[1])
        assert not await peer.result(host,0,code)
        stop[0] = True
        await task
        assert not int(dut.uio_oe.value) & 0xc0
        assert obs == (['START',144,'A',0xabc,'N','STOP'] if code==2 else ['START']), obs
        dut.uio_in.value = 0xc0
        trace.append((code,obs))
    peer.record('open_failures',trace=trace)
