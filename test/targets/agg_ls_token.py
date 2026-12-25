"""Digital low-speed USB token playback only; no electrical interface."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_ls_token', 'test_agg_ls_token')
