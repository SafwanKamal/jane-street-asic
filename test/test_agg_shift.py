"""Independent SPI peers. Observe launches, not the DUT's internal shifter."""
from random import Random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer


class Peer:
    def __init__(self, dut, seed):
        self.dut = dut
        self.rng = Random(seed)

    async def configure(self, target, mode, lsb, width, count, half=6):
        d = self.dut
        d.rst_n.value = d.enable.value = d.start.value = 0
        d.cs_i.value = 1
        d.target.value = target
        d.cpol.value = d.sck_i.value = self.idle = mode >> 1
        d.cpha.value = self.phase = mode & 1
        d.lsb.value = lsb
        d.i2c.value = d.fast.value = d.tick_mode.value = d.tick_clear.value = 0
        d.profile.value = d.phases.value = 0
        d.poll_gap.value = 0
        d.sda_i.value = 1
        d.rlen.value = 0
        d.rate.value = self.half = half
        d.bits_m1.value = width - 1
        d.wlen.value = count
        d.tx_data.value = d.di.value = 0
        await FallingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst_n.value = d.enable.value = 1
        self.got = bytearray()
        self.tx = self.rng.randbytes(16)
        self.output = []
        self.input = []
        self.expected = bytearray()
        size = (width + 7)//8
        for i in range(count):
            tx = int.from_bytes(self.tx[i*size:(i+1)*size], 'little')
            rx = self.rng.randrange(1<<width)
            self.expected.extend(rx.to_bytes(size, 'little'))
            for j in range(width):
                bit = j if lsb else width - 1 - j
                self.output.append((tx >> bit) & 1)
                self.input.append((rx >> bit) & 1)
        for _ in range(3):
            await self.step()

    async def step(self):
        d = self.dut
        await Timer(1,'ns')
        d.tx_data.value = self.tx[int(d.tx_index.value)]
        await FallingEdge(d.clk)
        if int(d.rx_valid.value):
            assert int(d.rx_index.value) == len(self.got)
            self.got.append(int(d.rx_data.value))
        return int(d.done.value)

    async def controller(self):
        d = self.dut
        d.start.value = 1
        last = self.idle
        edges, since, sampled = 0, 0, []
        # A real target launches at the non-sampling edge (or select for
        # CPHA=0). Include the output and synchronizer latency on return.
        change_at = 3 if not self.phase else None
        for tick in range((2*len(self.input)+5)*self.half):
            if tick == change_at and len(sampled) < len(self.input):
                d.di.value = self.input[len(sampled)]
            done = await self.step()
            d.start.value = 0
            if done:
                assert int(d.cs_o.value) and not int(d.error.value)
                assert since >= self.half - 1
                break
            sck = int(d.sck_o.value)
            if int(d.cs_o.value):
                # A core may wait deselected before asserting done, but
                # must never deassert CS partway through a transfer.
                assert edges in (0, 2*len(self.input)) and sck == self.idle
                continue
            if last != sck:
                assert since == self.half, (since, self.half)
                if (sck != self.idle) != bool(self.phase):
                    sampled.append(int(d.dout.value))
                else:
                    change_at = tick + 3
                edges += 1
                since = 0
            last = sck
            since += 1
        else:
            raise AssertionError('controller stalled')
        assert edges == 2*len(self.input) and sampled == self.output
        assert self.got == self.expected
        assert not await self.step()

    async def peripheral(self, delta=0):
        d = self.dut
        d.cs_i.value = 0
        sampled = []
        for bit in range(len(self.input)+delta):
            for edge in range(2):
                # Change DI at the launch edge, not at a CPHA=1 sample edge.
                if edge == self.phase:
                    d.di.value = self.input[bit] if bit < len(self.input) else 0
                for _ in range(self.half):
                    assert not await self.step()
                if edge == self.phase:
                    assert int(d.dout_oe.value)
                    sampled.append(int(d.dout.value))
                d.sck_i.value = (1-self.idle) if not edge else self.idle
        for _ in range(self.half):
            assert not await self.step()
        d.cs_i.value = 1
        for _ in range(4):
            done = await self.step()
            assert not int(d.dout_oe.value)
            if done:
                break
        assert done and int(d.error.value) == (2 if delta < 0 else 3 if delta else 0)
        if not delta:
            assert self.got == self.expected and sampled == self.output
        assert not await self.step()


@cocotb.test()
async def matrix(dut):
    cocotb.start_soon(Clock(dut.clk,20,unit='ns').start(start_high=False))
    peer = Peer(dut, 188)
    for target in (0,1):
        for mode in range(4):
            for lsb in (0,1):
                for width in range(1,17):
                    count = (16 if width <= 8 else 8) if width in (1,8,9,16) else 3
                    await peer.configure(target,mode,lsb,width,count,5)
                    if target:
                        await peer.peripheral()
                    else:
                        await peer.controller()
    dut._log.info('256/256 role x mode x order x width full-duplex transfers')


@cocotb.test()
async def boundaries(dut):
    cocotb.start_soon(Clock(dut.clk,20,unit='ns').start(start_high=False))
    peer = Peer(dut, 106)
    for mode in range(4):
        for delta in (-1, 1):
            await peer.configure(1, mode, 0, 9, 2)
            await peer.peripheral(delta)
    for width,count in [(8,0),(8,17),(12,9)]:
        await peer.configure(0,1,0,width,count)
        dut.start.value = 1
        assert await peer.step() and int(dut.error.value) == 1 and int(dut.cs_o.value)
    await peer.configure(0,3,1,16,8,255)
    dut.start.value = 1
    await peer.step()
    dut.start.value = 0
    for _ in range(300):
        await peer.step()
    dut.enable.value = 0
    await peer.step()
    assert int(dut.cs_o.value) and not int(dut.busy.value) and not int(dut.dout_oe.value)
    await peer.configure(0,0,0,8,2,255)
    await peer.controller()
