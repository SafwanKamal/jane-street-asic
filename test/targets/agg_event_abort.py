"""Full-chip event result queue rollback and wraparound."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_event_abort', 'test_agg_event_abort')
