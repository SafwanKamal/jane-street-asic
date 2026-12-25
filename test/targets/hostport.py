"""Test target `hostport`. Called by test/run.py with its helpers."""


def run(simulate, RTL, BUILD, subprocess):
    simulate(["src/host_port.v", "test/host_port_tb.v"], "hostport",
             ["test_host_port"], top="host_port_tb")
