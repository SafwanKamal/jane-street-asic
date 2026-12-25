from targets.agg import run_agg

def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_stop_rx', 'test_agg_stop_rx')
