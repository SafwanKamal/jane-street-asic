"""Cross-protocol live bank swap regression on agg10 (not in `all`).

Set AGG_HOST_DIV=50 for the silicon host baud and AGG_CAPTURE=<file.json> to
export the pin observations.
"""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, "agg_change", "test_agg_change")
