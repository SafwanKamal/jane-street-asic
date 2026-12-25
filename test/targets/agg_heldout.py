"""Post-freeze protocol draw; independent of the original ten gate tests."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_heldout', 'test_agg_heldout')
