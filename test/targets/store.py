"""Test target `store`. Called by test/run.py with its helpers."""


def run(simulate, RTL, BUILD, subprocess, *, sram=None):
    if not sram:
        simulate(["src/port_store.v"], "port-store", ["test_port_store"], top="port_store")
        return
    # Exercise the ASIC-only driver wiring with the actual macro and cell models.
    ref = sram / "libs.ref"
    std = ref / "sg13cmos5l_stdcell/verilog"
    ram = ref / "sg13cmos5l_sram/verilog"
    sources = [*std.glob("sg13cmos5l_udp.v"), std / "sg13cmos5l_stdcell.v",
               ram / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
               ram / "RM_IHPSG13_1P_256x16_c2_bm_bist.v", "src/port_store.v"]
    simulate(sources, "port-store-ihp", ["test_port_store"], top="port_store", waves=False,
             defines=dict(FUNCTIONAL=1, FABRIC_IHP_SRAM=1, AGG_IHP_BUFFERS=1, AGG_LOCAL_SRAM=1))
