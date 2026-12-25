"""Real-register, external single-wire pulse-width sensor peer."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_humidity', 'test_agg_humidity')
