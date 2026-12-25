"""Open-drain profile tests at the UART and external pins."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_framed_phases', 'test_agg_framed_phases')
