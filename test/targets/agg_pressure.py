"""Mixed-rate congestion and overload qualification for agg10 (not in `all`).

Set AGG_HOST_DIV=50 for the silicon host baud, AGG_POLICY to a comma list of
0 (DRR), 1 (urgency) and 2 (AUTO) to compare a subset, and AGG_CAPTURE=<file.json>
to export the pin observations.
"""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, "agg_pressure", "test_agg_pressure")
