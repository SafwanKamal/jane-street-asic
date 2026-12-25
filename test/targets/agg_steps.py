"""Runtime bytecode, verified through external pins only."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_steps', 'test_agg_steps')
