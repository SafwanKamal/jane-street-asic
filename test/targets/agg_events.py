"""Event-driven transaction controller with RMII MAC and external digital peers."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_events', 'test_agg_events')
