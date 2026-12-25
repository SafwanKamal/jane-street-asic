"""Verification of port_pins against an independent cycle-accurate Python model.

Covers:
- Reset state, readback, RAZ fields, and sticky cfg_reject write-gating
- Aligned-pair gang modes G1 (full-duplex RMII) and G2 (single-PC super-engine
  with partner silencing on both native and extension pins)
- RMII TX-only via extension uo[6] (TXEN) and RMII RX-only via ui[6] (CRS_DV)
- I2C open-drain on native uio[k] and extension uio[6..7], including OD-safe
  transitions from push-pull high
- 4,000-cycle randomized differential check of every pad, sense bit, and config
  register, accounting for 1-clock output latency and 2-clock sync latency
"""
from random import Random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge


class PortPinsModel:
    """Cycle-accurate golden model of src/port_pins.v."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.port_cfg = [0x00] * 6
        self.ext_cfg = [0x07] * 4
        self.cfg_reject = 0
        self.ui_sync1 = 0
        self.ui_sync2 = 0
        self.uio_sync1 = 0
        self.uio_sync2 = 0
        self.uo_out = 0
        self.uio_out = 0
        self.uio_oe = 0

    def _gm(self, g):
        return (self.port_cfg[2 * g] >> 5) & 0x3

    def _partner_silenced(self):
        return [1 if (k % 2 == 1 and self._gm(k // 2) == 2) else 0 for k in range(6)]

    def read_cfg(self, addr):
        if 0 <= addr <= 5:
            return self.port_cfg[addr]
        if 6 <= addr <= 9:
            return self.ext_cfg[addr - 6]
        if addr == 10:
            return self.cfg_reject
        return 0

    def packed_port_cfg(self):
        val = 0
        for k, b in enumerate(self.port_cfg):
            val |= (b & 0xFF) << (8 * k)
        return val

    def packed_ext_cfg(self):
        val = 0
        for e, b in enumerate(self.ext_cfg):
            val |= (b & 0xFF) << (8 * e)
        return val

    def eng_sense(self):
        sil = self._partner_silenced()
        base = [0] * 6
        for g in range(3):
            a, b = 2 * g, 2 * g + 1
            if self._gm(g) in (1, 2):
                s0 = (self.ui_sync2 >> b) & 1
                s1 = (self.uio_sync2 >> a) & 1
                s2 = (self.ui_sync2 >> a) & 1
                base[a] = s0 | (s1 << 1) | (s2 << 2)
                base[b] = 0
            else:
                for k in (a, b):
                    bidir = (self.port_cfg[k] >> 1) & 1
                    ui_k = (self.ui_sync2 >> k) & 1
                    uio_k = (self.uio_sync2 >> k) & 1
                    s0 = uio_k if bidir else ui_k
                    s1 = ui_k if bidir else uio_k
                    base[k] = s0 | (s1 << 1)

        e0_own, e0_role = self.ext_cfg[0] & 7, (self.ext_cfg[0] >> 3) & 3
        e2_own, e2_role = self.ext_cfg[2] & 7, (self.ext_cfg[2] >> 3) & 3
        e3_own, e3_role = self.ext_cfg[3] & 7, (self.ext_cfg[3] >> 3) & 3
        ui6 = (self.ui_sync2 >> 6) & 1
        uio6 = (self.uio_sync2 >> 6) & 1
        uio7 = (self.uio_sync2 >> 7) & 1
        oe6 = (self.uio_oe >> 6) & 1
        oe7 = (self.uio_oe >> 7) & 1

        out = 0
        for k in range(6):
            en = not sil[k]
            e0_hit = [
                en and e0_own == k and e0_role == 0,
                en and e0_own == k and e0_role == 1,
                en and e0_own == k and e0_role == 2,
            ]
            e2_hit = [
                en and e2_own == k and e2_role == 2,
                en and e2_own == k and e2_role in (1, 3),
                en and e2_own == k and e2_role == 0 and not oe6,
            ]
            e3_hit = [
                en and e3_own == k and e3_role == 2,
                en and e3_own == k and e3_role in (1, 3),
                en and e3_own == k and e3_role == 0 and not oe7,
            ]
            sk = 0
            for m in range(3):
                if e3_hit[m]:
                    bit = uio7
                elif e2_hit[m]:
                    bit = uio6
                elif e0_hit[m]:
                    bit = ui6
                else:
                    bit = (base[k] >> m) & 1
                sk |= bit << m
            out |= sk << (3 * k)
        return out

    def _is_write_blocked(self, addr, wdata, eng_busy):
        def owner_busy(own):
            return bool((eng_busy >> own) & 1) if own < 6 else False

        wdata_gm = 0 if ((wdata >> 5) & 3) == 3 else ((wdata >> 5) & 3)
        if addr in (0, 2, 4):
            g = addr // 2
            a, b = addr, addr + 1
            return bool(
                ((eng_busy >> a) & 1)
                or (((self._gm(g) != 0) or (wdata_gm != 0)) and ((eng_busy >> b) & 1))
            )
        if addr in (1, 3, 5):
            g = addr // 2
            a, b = addr - 1, addr
            return bool(((eng_busy >> b) & 1) or ((self._gm(g) != 0) and ((eng_busy >> a) & 1)))
        if 6 <= addr <= 9:
            e = addr - 6
            old_own = self.ext_cfg[e] & 7
            new_own = wdata & 7
            return owner_busy(old_own) or owner_busy(new_own)
        return False

    def step(self, eng_pins, eng_oe, eng_busy, ui_in, uio_in, cfg_we, cfg_addr, cfg_wdata):
        sil = self._partner_silenced()
        ep = [(eng_pins >> (3 * k)) & 7 for k in range(6)]
        eo = [0 if sil[k] else ((eng_oe >> (3 * k)) & 7) for k in range(6)]

        # 1. Combinational next outputs from current config & engine inputs
        uo_next = 0
        uio_out_next = 0
        uio_oe_next = 0

        for g in range(3):
            a, b = 2 * g, 2 * g + 1
            gm = self._gm(g)
            if gm in (1, 2):
                tx_p = ep[b] if gm == 1 else ep[a]
                tx_oe = eo[b] if gm == 1 else eo[a]
                uo_a = ((tx_p >> 2) & 1) if ((tx_oe >> 2) & 1) else 0
                uo_b = (tx_p & 1) if (tx_oe & 1) else 0
                io_out_a, io_oe_a = 0, 0
                io_out_b = ((tx_p >> 1) & 1) if ((tx_oe >> 1) & 1) else 0
                io_oe_b = 1
                uo_next |= (uo_a << a) | (uo_b << b)
                uio_out_next |= (io_out_a << a) | (io_out_b << b)
                uio_oe_next |= (io_oe_a << a) | (io_oe_b << b)
            else:
                for k in (a, b):
                    c = self.port_cfg[k]
                    idle_uo = c & 1
                    bidir = (c >> 1) & 1
                    od = (c >> 2) & 1
                    hold = (c >> 3) & 1
                    idle_io = (c >> 4) & 1
                    raw_uo_p = ((ep[k] >> 1) & 1) if bidir else (ep[k] & 1)
                    raw_uo_oe = ((eo[k] >> 1) & 1) if bidir else (eo[k] & 1)
                    raw_io_p = (ep[k] & 1) if bidir else ((ep[k] >> 1) & 1)
                    raw_io_oe = (eo[k] & 1) if bidir else ((eo[k] >> 1) & 1)

                    uo_k = raw_uo_p if raw_uo_oe else idle_uo
                    if od:
                        io_out_k = 0
                        io_oe_k = 1 if (raw_io_oe and not raw_io_p) else 0
                    else:
                        io_out_k = raw_io_p if raw_io_oe else idle_io
                        io_oe_k = 1 if hold else raw_io_oe
                    uo_next |= uo_k << k
                    uio_out_next |= io_out_k << k
                    uio_oe_next |= io_oe_k << k

        def role_bit(role, vec):
            if role == 0:
                return (vec >> 2) & 1
            if role == 1:
                return (vec >> 1) & 1
            if role == 2:
                return vec & 1
            return 0

        # e=1: uo[6]
        c1 = self.ext_cfg[1]
        e1_own, e1_role, e1_idle = c1 & 7, (c1 >> 3) & 3, (c1 >> 5) & 1
        e1_act = e1_own < 6 and not sil[e1_own] and e1_role != 3
        e1_p = role_bit(e1_role, ep[e1_own]) if e1_act else 0
        e1_oe = role_bit(e1_role, eo[e1_own]) if e1_act else 0
        uo_next |= (e1_p if e1_oe else e1_idle) << 6

        # e=2,3: uio[6], uio[7]
        for e, pad in ((2, 6), (3, 7)):
            ce = self.ext_cfg[e]
            own = ce & 7
            role = (ce >> 3) & 3
            idle = (ce >> 5) & 1
            od = (ce >> 6) & 1
            hold = (ce >> 7) & 1
            act = own < 6 and not sil[own] and role != 3
            rp = role_bit(role, ep[own]) if act else 0
            roe = role_bit(role, eo[own]) if act else 0
            if not act:
                io_out, io_oe = 0, 0
            elif od:
                io_out = 0
                io_oe = 1 if (roe and not rp) else 0
            else:
                io_out = rp if roe else idle
                io_oe = 1 if hold else roe
            uio_out_next |= io_out << pad
            uio_oe_next |= io_oe << pad

        # 2. Current open-drain mask
        cur_od = 0
        for k in range(6):
            if ((self.port_cfg[k] >> 2) & 1) and (self._gm(k // 2) == 0):
                cur_od |= 1 << k
        if (self.ext_cfg[2] >> 6) & 1:
            cur_od |= 1 << 6
        if (self.ext_cfg[3] >> 6) & 1:
            cur_od |= 1 << 7

        # 3. Config write update
        blocked = self._is_write_blocked(cfg_addr, cfg_wdata, eng_busy)
        if cfg_we:
            if blocked:
                self.cfg_reject = 1
            else:
                if cfg_addr in (0, 2, 4):
                    gm_w = 0 if ((cfg_wdata >> 5) & 3) == 3 else ((cfg_wdata >> 5) & 3)
                    self.port_cfg[cfg_addr] = (gm_w << 5) | (cfg_wdata & 0x1F)
                elif cfg_addr in (1, 3, 5):
                    self.port_cfg[cfg_addr] = cfg_wdata & 0x1F
                elif cfg_addr == 6:
                    self.ext_cfg[0] = cfg_wdata & 0x1F
                elif cfg_addr == 7:
                    self.ext_cfg[1] = cfg_wdata & 0x3F
                elif cfg_addr == 8:
                    self.ext_cfg[2] = cfg_wdata & 0xFF
                elif cfg_addr == 9:
                    self.ext_cfg[3] = cfg_wdata & 0xFF
                elif cfg_addr == 10 and (cfg_wdata & 1):
                    self.cfg_reject = 0

        # 4. OD-safe output flops, exactly as the RTL: an accepted write that
        # sets an open-drain bit releases that pad for one clock, even if the
        # pin is already open-drain or the port is entering a gang.
        clear = 0
        if cfg_we and not blocked:
            if cfg_addr in range(6) and (cfg_wdata >> 2) & 1:
                clear |= 1 << cfg_addr
            if cfg_addr in (0, 2, 4) and ((cfg_wdata >> 5) & 3) in (0, 3) and \
                    (self.port_cfg[cfg_addr + 1] >> 2) & 1:
                clear |= 1 << (cfg_addr + 1)
            if cfg_addr == 8 and (cfg_wdata >> 6) & 1:
                clear |= 1 << 6
            if cfg_addr == 9 and (cfg_wdata >> 6) & 1:
                clear |= 1 << 7
        self.uo_out = uo_next & 0x7F
        self.uio_out = uio_out_next & (~clear & 0xFF)
        self.uio_oe = uio_oe_next & (~clear & 0xFF)

        # 5. Two-flop input synchronizer advance
        self.ui_sync2 = self.ui_sync1
        self.ui_sync1 = ui_in & 0x7F
        self.uio_sync2 = self.uio_sync1
        self.uio_sync1 = uio_in & 0xFF


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    for name in ("eng_pins", "eng_oe", "eng_busy", "ui_in", "uio_in",
                 "cfg_we", "cfg_addr", "cfg_wdata"):
        getattr(dut, name).value = 0
    dut.rst_n.value = 0
    await RisingEdge(dut.clk)
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    model = PortPinsModel()
    check_state(dut, model, 0, "post-reset")
    return model


def check_state(dut, model, cfg_addr, ctx=""):
    assert int(dut.uo_out.value) == model.uo_out, f"{ctx}: uo_out {int(dut.uo_out.value):#x} != {model.uo_out:#x}"
    assert int(dut.uio_out.value) == model.uio_out, f"{ctx}: uio_out {int(dut.uio_out.value):#x} != {model.uio_out:#x}"
    assert int(dut.uio_oe.value) == model.uio_oe, f"{ctx}: uio_oe {int(dut.uio_oe.value):#x} != {model.uio_oe:#x}"
    assert int(dut.eng_sense.value) == model.eng_sense(), (
        f"{ctx}: eng_sense {int(dut.eng_sense.value):#x} != {model.eng_sense():#x}"
    )
    assert int(dut.cfg_reject.value) == model.cfg_reject, f"{ctx}: cfg_reject mismatch"
    assert int(dut.cfg_rdata.value) == model.read_cfg(cfg_addr), (
        f"{ctx}: cfg_rdata[{cfg_addr}] {int(dut.cfg_rdata.value):#x} != {model.read_cfg(cfg_addr):#x}"
    )
    assert int(dut.port_cfg.value) == model.packed_port_cfg(), f"{ctx}: port_cfg mismatch"
    assert int(dut.ext_cfg.value) == model.packed_ext_cfg(), f"{ctx}: ext_cfg mismatch"

    # Hardware open-drain safety invariant checked every cycle
    for k in range(6):
        if ((model.port_cfg[k] >> 2) & 1) and (model._gm(k // 2) == 0):
            assert not (((model.uio_oe >> k) & 1) and ((model.uio_out >> k) & 1)), f"{ctx}: OD high on uio[{k}]"
    for e, pad in ((2, 6), (3, 7)):
        if (model.ext_cfg[e] >> 6) & 1:
            assert not (((model.uio_oe >> pad) & 1) and ((model.uio_out >> pad) & 1)), f"{ctx}: OD high on uio[{pad}]"


async def tick(dut, model, *, eng_pins=0, eng_oe=0, eng_busy=0, ui_in=0, uio_in=0,
               cfg_we=0, cfg_addr=0, cfg_wdata=0, ctx=""):
    dut.eng_pins.value = eng_pins
    dut.eng_oe.value = eng_oe
    dut.eng_busy.value = eng_busy
    dut.ui_in.value = ui_in
    dut.uio_in.value = uio_in
    dut.cfg_we.value = cfg_we
    dut.cfg_addr.value = cfg_addr
    dut.cfg_wdata.value = cfg_wdata
    await RisingEdge(dut.clk)
    model.step(eng_pins, eng_oe, eng_busy, ui_in, uio_in, cfg_we, cfg_addr, cfg_wdata)
    await FallingEdge(dut.clk)
    check_state(dut, model, cfg_addr, ctx)


@cocotb.test()
async def test_reset_and_cfg_gating(dut):
    """Reset values, RAZ masking, busy write-gating, and sticky cfg_reject."""
    model = await setup(dut)

    # Check readback of all registers after reset
    for addr in range(12):
        await tick(dut, model, cfg_addr=addr, ctx=f"reset-rd-{addr}")

    # Verify RAZ bits: bit 7 on even port, bits 7:5 on odd port, gang_mode 2'b11 -> 2'b00
    await tick(dut, model, cfg_we=1, cfg_addr=0, cfg_wdata=0xFF, ctx="even-raz-gm11")
    assert model.port_cfg[0] == 0x1F
    await tick(dut, model, cfg_we=1, cfg_addr=1, cfg_wdata=0xFF, ctx="odd-raz")
    assert model.port_cfg[1] == 0x1F
    await tick(dut, model, cfg_we=1, cfg_addr=6, cfg_wdata=0xFF, ctx="ext0-raz")
    assert model.ext_cfg[0] == 0x1F
    await tick(dut, model, cfg_we=1, cfg_addr=7, cfg_wdata=0xFF, ctx="ext1-raz")
    assert model.ext_cfg[1] == 0x3F
    assert model.cfg_reject == 0

    # Rejected write to busy port 2
    await tick(dut, model, eng_busy=1 << 2, cfg_we=1, cfg_addr=2, cfg_wdata=0x09, ctx="reject-port2")
    assert model.port_cfg[2] == 0x00 and model.cfg_reject == 1

    # Sticky across accepted write to idle port 3
    await tick(dut, model, eng_busy=1 << 2, cfg_we=1, cfg_addr=3, cfg_wdata=0x05, ctx="sticky-after-ok")
    assert model.port_cfg[3] == 0x05 and model.cfg_reject == 1

    # W1C clear via addr 10
    await tick(dut, model, cfg_we=1, cfg_addr=10, cfg_wdata=0x01, ctx="clear-reject")
    assert model.cfg_reject == 0

    # Rejected write entering gang when partner (port 3) is busy
    await tick(dut, model, eng_busy=1 << 3, cfg_we=1, cfg_addr=2, cfg_wdata=0x20, ctx="reject-enter-g1")
    assert model.port_cfg[2] == 0x00 and model.cfg_reject == 1
    await tick(dut, model, cfg_we=1, cfg_addr=10, cfg_wdata=0x01, ctx="clear-reject2")

    # Legal enter G1 on pair (2,3) when both idle
    await tick(dut, model, cfg_we=1, cfg_addr=2, cfg_wdata=0x20, ctx="accept-enter-g1")
    assert model.port_cfg[2] == 0x20 and model.cfg_reject == 0

    # Rejected write to odd partner port 3 while master port 2 is busy in gang
    await tick(dut, model, eng_busy=1 << 2, cfg_we=1, cfg_addr=3, cfg_wdata=0x00, ctx="reject-odd-in-gang")
    assert model.port_cfg[3] == 0x05 and model.cfg_reject == 1
    await tick(dut, model, cfg_we=1, cfg_addr=10, cfg_wdata=0x01, ctx="clear-reject3")

    # Extension pin gating: assign uo[6] to port 4, then reject reassign while old (4) or new (5) is busy
    await tick(dut, model, cfg_we=1, cfg_addr=7, cfg_wdata=0x04, ctx="ext1-assign-4")
    assert model.cfg_reject == 0
    await tick(dut, model, eng_busy=1 << 4, cfg_we=1, cfg_addr=7, cfg_wdata=0x05, ctx="ext1-reject-old-busy")
    assert model.ext_cfg[1] == 0x04 and model.cfg_reject == 1
    await tick(dut, model, cfg_we=1, cfg_addr=10, cfg_wdata=0x01, ctx="clear-reject4")
    await tick(dut, model, eng_busy=1 << 5, cfg_we=1, cfg_addr=7, cfg_wdata=0x05, ctx="ext1-reject-new-busy")
    assert model.ext_cfg[1] == 0x04 and model.cfg_reject == 1


@cocotb.test()
async def test_gang_modes_g1_and_g2(dut):
    """Full-duplex RMII (G1) and single-PC super-engine with partner silence (G2)."""
    model = await setup(dut)

    for g in range(3):
        a, b = 2 * g, 2 * g + 1

        # --- Mode G1: eng[a] = RMII RX, eng[b] = RMII TX ---
        await tick(dut, model, cfg_we=1, cfg_addr=a, cfg_wdata=0x20, ctx=f"g1-cfg-{g}")
        # Drive RX pads: CRS_DV=ui[a]=1, RXD0=ui[b]=1, RXD1=uio[a]=0; TX from eng[b]={TXEN=1, TXD1=0, TXD0=1}
        # Also try driving eng[a] outputs (should be ignored in G1)
        ep = (0b111 << (3 * a)) | (0b101 << (3 * b))
        eo = (0b111 << (3 * a)) | (0b111 << (3 * b))
        ui = (1 << a) | (1 << b)
        uio = (0 << a)
        await tick(dut, model, eng_pins=ep, eng_oe=eo, ui_in=ui, uio_in=uio, ctx=f"g1-c1-{g}")
        # After 1 clock: outputs latched at pad boundary; input sync1 latched (sync2 still old)
        assert ((int(dut.uo_out.value) >> a) & 1) == 1   # TXEN = eng[b].p2
        assert ((int(dut.uo_out.value) >> b) & 1) == 1   # TXD0 = eng[b].p0
        assert ((int(dut.uio_out.value) >> b) & 1) == 0  # TXD1 = eng[b].p1
        assert ((int(dut.uio_oe.value) >> b) & 1) == 1   # hold=1
        assert ((int(dut.uio_oe.value) >> a) & 1) == 0   # RXD1 input-only

        # Second clock completes 2-flop sync latency for RX; flip TXD1=1, TXEN=0, TXD0=0
        ep2 = (0b010 << (3 * b))
        eo2 = (0b111 << (3 * b))
        await tick(dut, model, eng_pins=ep2, eng_oe=eo2, ui_in=ui, uio_in=(1 << a), ctx=f"g1-c2-{g}")
        # eng[a].sense now sees c1's pads: {CRS_DV=1, RXD1=0, RXD0=1} = 0b101; eng[b].sense == 0
        assert ((int(dut.eng_sense.value) >> (3 * a)) & 7) == 0b101
        assert ((int(dut.eng_sense.value) >> (3 * b)) & 7) == 0b000
        assert ((int(dut.uo_out.value) >> a) & 1) == 0
        assert ((int(dut.uo_out.value) >> b) & 1) == 0
        assert ((int(dut.uio_out.value) >> b) & 1) == 1
        assert ((int(dut.uio_oe.value) >> b) & 1) == 1

        # Engine b idle (oe=0) -> uo[a]=0, uo[b]=0, uio[b]=0 with uio_oe[b]=1 (hold=1)
        await tick(dut, model, eng_pins=0b111 << (3 * b), eng_oe=0, ui_in=0, uio_in=0, ctx=f"g1-idle-{g}")
        assert ((int(dut.uo_out.value) >> a) & 1) == 0
        assert ((int(dut.uo_out.value) >> b) & 1) == 0
        assert ((int(dut.uio_out.value) >> b) & 1) == 0
        assert ((int(dut.uio_oe.value) >> b) & 1) == 1

        # --- Mode G2: eng[a] owns all 6 pins; partner b silenced even on ext pins ---
        # Point uo[6], uio[6] (hold=1), uio[7] (hold=1), ui[6] at partner b BEFORE entering G2
        await tick(dut, model, cfg_we=1, cfg_addr=6, cfg_wdata=0x00 | b, ctx=f"g2-pre-e0-{g}")
        await tick(dut, model, cfg_we=1, cfg_addr=7, cfg_wdata=0x00 | b, ctx=f"g2-pre-e1-{g}")
        await tick(dut, model, cfg_we=1, cfg_addr=8, cfg_wdata=0xA0 | b, ctx=f"g2-pre-e2-{g}")
        await tick(dut, model, cfg_we=1, cfg_addr=9, cfg_wdata=0xA0 | b, ctx=f"g2-pre-e3-{g}")
        # Enter G2 on pair (a, b)
        await tick(dut, model, cfg_we=1, cfg_addr=a, cfg_wdata=0x40, ctx=f"g2-enter-{g}")

        # Drive eng[a] = {TXEN=1, TXD1=1, TXD0=0} and hostile eng[b] = all 1s, oe = all 1s
        ep_g2 = (0b110 << (3 * a)) | (0b111 << (3 * b))
        eo_g2 = (0b111 << (3 * a)) | (0b111 << (3 * b))
        await tick(dut, model, eng_pins=ep_g2, eng_oe=eo_g2, ui_in=(1 << 6) | (1 << a),
                   uio_in=(1 << 7) | (1 << 6) | (1 << a), ctx=f"g2-drive-{g}")
        await tick(dut, model, eng_pins=ep_g2, eng_oe=eo_g2, ui_in=(1 << 6) | (1 << a),
                   uio_in=(1 << 7) | (1 << 6) | (1 << a), ctx=f"g2-drive2-{g}")
        # eng[a] drives uo[a]=1, uo[b]=0, uio[b]=1 (oe=1); uio[a] oe=0
        assert ((int(dut.uo_out.value) >> a) & 1) == 1
        assert ((int(dut.uo_out.value) >> b) & 1) == 0
        assert ((int(dut.uio_out.value) >> b) & 1) == 1
        assert ((int(dut.uio_oe.value) >> b) & 1) == 1
        assert ((int(dut.uio_oe.value) >> a) & 1) == 0
        # Partner b silenced on ext outputs uo[6], uio[6], uio[7] AND sense[b] == 0
        assert ((int(dut.uo_out.value) >> 6) & 1) == 0
        assert ((int(dut.uio_oe.value) >> 6) & 1) == 0
        assert ((int(dut.uio_oe.value) >> 7) & 1) == 0
        assert ((int(dut.eng_sense.value) >> (3 * b)) & 7) == 0
        # eng[a].sense sees {CRS_DV=ui[a]=1, RXD1=uio[a]=1, RXD0=ui[b]=0} = 0b110
        assert ((int(dut.eng_sense.value) >> (3 * a)) & 7) == 0b110

        # Return pair to independent and unassign ext pins
        await tick(dut, model, cfg_we=1, cfg_addr=a, cfg_wdata=0x00, ctx=f"g2-exit-{g}")
        for ea in (6, 7, 8, 9):
            await tick(dut, model, cfg_we=1, cfg_addr=ea, cfg_wdata=0x07, ctx=f"g2-clr-e{ea}-{g}")


@cocotb.test()
async def test_rmii_tx_only_via_ext_uo6(dut):
    """RMII TX-only on 1 port + uo[6] TXEN (and RX-only via ui[6] CRS_DV)."""
    model = await setup(dut)

    # Port 5: RMII TX-only (uo[5]=TXD0, uio[5]=TXD1 with hold=1 idle=0, uo[6]=TXEN via ext1)
    await tick(dut, model, cfg_we=1, cfg_addr=5, cfg_wdata=0x08, ctx="rmii-tx-port5")
    await tick(dut, model, cfg_we=1, cfg_addr=7, cfg_wdata=0x05, ctx="rmii-tx-ext1-uo6")
    # Port 0: RMII RX-only (ui[0]=RXD0, uio[0]=RXD1, ui[6]=CRS_DV via ext0 role=10)
    await tick(dut, model, cfg_we=1, cfg_addr=0, cfg_wdata=0x00, ctx="rmii-rx-port0")
    await tick(dut, model, cfg_we=1, cfg_addr=6, cfg_wdata=0x10, ctx="rmii-rx-ext0-ui6")

    # Stream RMII preamble/SFD dibits: (TXEN, TXD1, TXD0) = 101, 101, 111, then IFG (oe=0)
    seq = [
        (0b101, 0b111),  # TXEN=1, TXD=01
        (0b110, 0b111),  # TXEN=1, TXD=10
        (0b111, 0b111),  # TXEN=1, TXD=11 (SFD end)
        (0b000, 0b111),  # TXEN=0, TXD=00
        (0b111, 0b000),  # engine releases oe -> idle=0, uio[5] stays held oe=1
    ]
    for idx, (pins5, oe5) in enumerate(seq):
        rx_ui = (1 << 6) | (idx & 1)       # CRS_DV=1 on ui[6], RXD0 on ui[0]
        rx_uio = ((idx >> 1) & 1) << 0     # RXD1 on uio[0]
        await tick(dut, model, eng_pins=pins5 << 15, eng_oe=oe5 << 15,
                   ui_in=rx_ui, uio_in=rx_uio, ctx=f"rmii-step-{idx}")
        exp_txd0 = (pins5 & 1) if (oe5 & 1) else 0
        exp_txd1 = ((pins5 >> 1) & 1) if ((oe5 >> 1) & 1) else 0
        exp_txen = ((pins5 >> 2) & 1) if ((oe5 >> 2) & 1) else 0
        assert ((int(dut.uo_out.value) >> 5) & 1) == exp_txd0
        assert ((int(dut.uio_out.value) >> 5) & 1) == exp_txd1
        assert ((int(dut.uio_oe.value) >> 5) & 1) == 1
        assert ((int(dut.uo_out.value) >> 6) & 1) == exp_txen
        if idx >= 1:
            # 2-clock sync latency: eng[0].sense sees inputs from idx - 1
            prev = idx - 1
            exp_s = (1 << 2) | (((prev >> 1) & 1) << 1) | (prev & 1)
            assert (int(dut.eng_sense.value) & 7) == exp_s


@cocotb.test()
async def test_i2c_open_drain_on_uio(dut):
    """I2C open-drain on native uio[3] (SDA) and extension uio[6] (SCL) + OD-safe transition."""
    model = await setup(dut)

    # First put uio[3] and uio[6] into push-pull hold=1, idle=1 (actively driving logic 1)
    await tick(dut, model, cfg_we=1, cfg_addr=3, cfg_wdata=0x1A, ctx="i2c-pre-pp-p3")  # bidir=1, hold=1, idle_io=1
    await tick(dut, model, cfg_we=1, cfg_addr=8, cfg_wdata=0xAB, ctx="i2c-pre-pp-e2")  # owner=3, role=01, idle=1, hold=1
    await tick(dut, model, ctx="i2c-pp-high")
    assert ((int(dut.uio_oe.value) >> 3) & 1) == 1 and ((int(dut.uio_out.value) >> 3) & 1) == 1
    assert ((int(dut.uio_oe.value) >> 6) & 1) == 1 and ((int(dut.uio_out.value) >> 6) & 1) == 1

    # Switch into open-drain (also keep hold=1 set to verify od overrides hold!)
    await tick(dut, model, cfg_we=1, cfg_addr=3, cfg_wdata=0x1E, ctx="i2c-od-p3")  # bidir=1, od=1, hold=1, idle_io=1
    assert ((int(dut.uio_oe.value) >> 3) & 1) == 0 and ((int(dut.uio_out.value) >> 3) & 1) == 0
    await tick(dut, model, cfg_we=1, cfg_addr=8, cfg_wdata=0xEB, ctx="i2c-od-e2")  # owner=3, role=01, idle=1, od=1, hold=1
    assert ((int(dut.uio_oe.value) >> 6) & 1) == 0 and ((int(dut.uio_out.value) >> 6) & 1) == 0

    # Exhaustively sweep all 64 (pins[2:0], oe[2:0]) combos for port 3
    for p3 in range(8):
        for o3 in range(8):
            sda_pad = (p3 ^ o3) & 1
            scl_pad = ((p3 >> 1) ^ (o3 >> 1)) & 1
            await tick(dut, model, eng_pins=p3 << 9, eng_oe=o3 << 9,
                       uio_in=(sda_pad << 3) | (scl_pad << 6), ctx=f"i2c-sweep-{p3}-{o3}")
            # uio[3] = SDA = pins[0]/oe[0] OD; uio[6] = SCL = pins[1]/oe[1] OD
            assert ((int(dut.uio_out.value) >> 3) & 1) == 0
            assert ((int(dut.uio_oe.value) >> 3) & 1) == (1 if ((o3 & 1) and not (p3 & 1)) else 0)
            assert ((int(dut.uio_out.value) >> 6) & 1) == 0
            assert ((int(dut.uio_oe.value) >> 6) & 1) == (1 if (((o3 >> 1) & 1) and not ((p3 >> 1) & 1)) else 0)


@cocotb.test()
async def test_randomized_model_equivalence(dut):
    """4,000-cycle randomized differential test against PortPinsModel."""
    model = await setup(dut)
    rng = Random(0x5A17_0001)

    for cycle in range(4000):
        # Mix busy patterns so both legal writes and rejected writes occur frequently
        if rng.random() < 0.35:
            eng_busy = 0
        else:
            eng_busy = rng.getrandbits(6)
        eng_pins = rng.getrandbits(18)
        eng_oe = rng.getrandbits(18)
        ui_in = rng.getrandbits(7)
        uio_in = rng.getrandbits(8)
        cfg_we = 1 if rng.random() < 0.45 else 0
        cfg_addr = rng.randrange(12)  # 0..5 port, 6..9 ext, 10 status/W1C, 11 unused
        if cfg_addr == 10:
            cfg_wdata = 1 if rng.random() < 0.2 else 0
        else:
            cfg_wdata = rng.getrandbits(8)

        await tick(dut, model, eng_pins=eng_pins, eng_oe=eng_oe, eng_busy=eng_busy,
                   ui_in=ui_in, uio_in=uio_in, cfg_we=cfg_we, cfg_addr=cfg_addr,
                   cfg_wdata=cfg_wdata, ctx=f"rand-{cycle}")

    dut._log.info("4000 randomized cycles matched PortPinsModel bit-for-bit across all pads & regs")
