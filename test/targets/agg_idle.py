"""Simulation-only resource profiles for the six-port aggregator."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_idle', 'test_agg_idle')
