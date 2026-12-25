"""Event-driven SPI, I2C, phase and instruction profiles to the ASIC MAC."""
from targets.agg import run_agg


def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_event_profiles', 'test_agg_event_profiles')
