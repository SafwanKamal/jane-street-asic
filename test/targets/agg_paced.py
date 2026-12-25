"""Paced source control, not an automatic hardware backpressure feature."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_paced', 'test_agg_paced')
