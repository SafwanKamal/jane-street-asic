"""Fixed-function RMII Ethernet MAC on ports 0/1, verified through pins only (not in `all`)."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, "agg_mac", "test_agg_mac")
