"""Autonomous sensor-to-Ethernet bridge and concurrent RX path."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_mac_bridge', 'test_agg_mac_bridge')
