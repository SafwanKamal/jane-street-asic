from targets.agg import run_agg

def run(simulate, RTL, BUILD, subprocess):
    run_agg(simulate, 'agg_mixed_reverse', 'test_agg_mixed_reverse')
