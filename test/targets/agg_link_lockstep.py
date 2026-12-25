"""Native behavior check for candidate RTL independent of source-text mutants.

Use agg_link_compare for the additional revision-specific mutation campaign.
"""
from targets.agg_link_compare import compare


def run(simulate, RTL, BUILD, subprocess):
    compare(simulate, BUILD, subprocess, ())
