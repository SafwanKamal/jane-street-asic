"""Validated RMII ingress to I2C register reads and Ethernet egress."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_event_i2c', 'test_agg_event_i2c')
