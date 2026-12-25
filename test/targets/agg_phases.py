"""External peers using the actual host UART and production pin mux."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_phases', 'test_agg_phases')
