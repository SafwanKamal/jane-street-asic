"""Fast external oracle with a registered pad and synchronized peer inputs."""
from targets.agg_link_compare import tool


def run(simulate, RTL, BUILD, subprocess):
    folder = BUILD / 'agg_phase_matrix'
    folder.mkdir(parents=True,exist_ok=True)
    image = folder / 'matrix.vvp'
    subprocess.run([tool('iverilog'), '-g2005', '-Wall', '-Wno-timescale', '-s',
                    'agg_phase_matrix_tb', '-o', str(image), 'test/agg_phase_matrix_tb.v',
                    'src/agg_link.v'], check=True)
    proc = subprocess.run([tool('vvp'), '-n', str(image)], capture_output=True,
                          text=True, check=True, timeout=120)
    print(proc.stdout,end='')
    if 'FAIL' in proc.stdout or 'PASS trials=1538 ' not in proc.stdout:
        raise SystemExit('profile matrix incomplete')
