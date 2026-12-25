"""End-to-end tests through the UART register bus and resolved external pads."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_transaction', 'test_agg_transaction')
