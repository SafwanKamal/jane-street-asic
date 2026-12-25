"""Test target `agg`: the whole aggregator top level, pins only.

Set AGG_HOST_DIV=50 to run the RTL at the silicon host baud, as tools/agg_gates.py does.
"""
import os


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, "agg", "test_agg")


def run_agg(simulate, name, module):
    div = int(os.environ.get("AGG_HOST_DIV", "8"))
    sources = ["src/agg_top.v", "src/agg_mac.v", "src/agg_link.v", "src/agg_steps.v", "src/agg_transaction.v",
               "src/port_ctl.v", "src/wire_engine.v", "src/port_store.v",
               "src/dispatch.v", "src/host_port.v", "src/port_pins.v", "src/wide_out.v"]
    simulate(sources, name if div == 8 else f"{name}-div{div}", [module], top="tt_um_safwankamal_agg",
             env={"AGG_HOST_DIV": str(div)},
             defines={"FABRIC_LONG": 1, "FABRIC_STREAM_RX": 1, "FABRIC_SHARED_STORE": 1,
                      "FABRIC_BANKS": 1, "AGG_HOST_DIV": div},
             waves=False)
