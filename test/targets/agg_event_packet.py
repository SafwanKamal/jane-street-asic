"""Packet acceptance, autonomous script execution and overflow rejection."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate,'agg_event_packet','test_agg_event_packet')
