"""SPI full-duplex mode, length, order and abort matrix with digital peers."""

def run(simulate, RTL, BUILD, subprocess):
    simulate(['src/agg_link.v'], 'agg_shift', ['test_agg_shift'], top='agg_link', waves=False)
