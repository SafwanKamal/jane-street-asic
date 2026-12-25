"""Rerun full GDS DRC through manufacturability on an immutable agg checkpoint.

Run in the WSL IHP environment, e.g. python3 tools/agg_magic_replay.py
~/jane-street-asic/agg9b ~/agg9-work/signoff-pdk. Only Magic's GDS import
patterns change. No marker filtering, rule edits or abstract macro views.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import subprocess

from competition_sram import sram_magic_patterns


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def reference(run, dst, pdk, image, patterns):
    """Run the same Magic script directly on one untouched vendor macro."""
    step, = run.glob('*-magic-drc')
    cell = 'RM_IHPSG13_1P_256x16_c2_bm_bist'
    source = pdk / f'libs.ref/sg13cmos5l_sram/gds/{cell}.gds'
    args = shlex.split((step / 'COMMANDS').read_text())
    scripts = Path(args[-1]).parent.parent
    env = (step / '_env.tcl').read_text().replace(str(step), str(dst))
    for name, value in [('CURRENT_GDS', source), ('DESIGN_NAME', cell)]:
        env, count = re.subn(rf'(?m)^set ::env\({name}\).*$', f'set ::env({name}) {{{value}}}', env)
        if count != 1:
            raise ValueError(f'Expected a single {name} setting')
    env += '\nset ::env(MAGIC_GDS_FLATGLOB) {' + ' '.join(patterns) + '}\n'
    (dst / 'reports').mkdir()
    (dst / '_env.tcl').write_text(env)
    print(f'PDK SRAM SHA-256: {digest(source)}', flush=True)
    subprocess.run(['podman', 'run', '--rm', '--network=none', '-v', f'{pdk.parent}:{pdk.parent}:ro',
                    '-v', f'{dst}:{dst}', '-w', str(dst), '-e', f'SCRIPTS_DIR={scripts}',
                    '-e', f'_MAGIC_SCRIPT={scripts}/magic/drc.tcl', '-e', f'STEP_DIR={dst}',
                    '-e', f'_TCL_ENV_IN={dst}/_env.tcl', '-e', f'PDK={pdk.name}',
                    '-e', f'PDK_ROOT={pdk.parent}', image, *args], check=True)
    report = (dst / 'reports/drc.magic.rpt').read_text()
    if not report.startswith(cell + '\n') or '[INFO] COUNT:' not in report:
        raise ValueError('Missing SRAM reference result')
    print('Reference collected; this is not a signoff pass.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--reference', action='store_true', help='collect a standalone SRAM control report')
    args = parser.parse_args()
    src, dst = args.build.resolve(), args.destination.resolve()
    if dst.is_relative_to(src):
        parser.error('use a fresh output directory outside the original snapshot')
    run = src / 'runs/wokwi'
    resolved = json.loads((run / 'resolved.json').read_text())
    if resolved['DESIGN_NAME'] != 'tt_um_safwankamal_agg' or resolved['PDK'] != 'ihp-sg13cmos5l':
        parser.error('not an IHP CMOS5L aggregator build')
    pdk_root = Path(resolved['PDK_ROOT'])
    pdk = pdk_root / resolved['PDK']
    patterns = sram_magic_patterns(pdk)
    checkpoint, = run.glob('*-odb-checkdesignantennaproperties/state_out.json')
    state = json.loads(checkpoint.read_text())
    views = {key: digest(Path(state[key])) for key in ('gds', 'lef', 'nl', 'odb', 'def', 'pnl')}
    for key, value in views.items():
        if digest(run / 'final' / key / Path(state[key]).name) != value:
            parser.error(f'{key} differs from original final view')
    subprocess.run(['sha256sum', '--quiet', '-c', 'inputs.sha256'], cwd=src, check=True)
    image = re.search(r'export image=(\S+)', Path(__file__).with_name('ihp.sh').read_text())[1]
    dst.mkdir()
    if args.reference:
        reference(run, dst, pdk, image, patterns)
        return
    for name in ('src', 'tt'):
        shutil.copytree(src / name, dst / name)
    for pattern in ('*.py', '*.tcl', '*.abc', '*.lef', '*.vh', 'info.yaml'):
        for path in src.glob(pattern):
            shutil.copy2(path, dst / path.name)
    config = dst / 'src/config_merged.json'
    data = json.loads(config.read_text())
    data['MAGIC_GDS_FLATGLOB'] = patterns
    config.write_text(json.dumps(data, indent=2) + '\n')
    out = dst / 'runs/wokwi'
    out.mkdir(parents=True)
    provenance = dict(views=views, checkpoint_sha256=digest(checkpoint), image=image,
                      recipe_sha256=digest(pdk / 'libs.tech/magic/read_sram_gds.tcl'),
                      patterns=patterns, config_sha256=digest(config))
    (dst / 'provenance.json').write_text(json.dumps(provenance, indent=2) + '\n')
    command = ['podman', 'run', '--rm', '--network=none', '-v', f'{src}:{src}:ro',
               '-v', f'{dst}:{dst}', '-v', f'{pdk_root}:{pdk_root}:ro', '-w', str(dst),
               '-e', f'PDK_ROOT={pdk_root}', '-e', 'PDK=ihp-sg13cmos5l', image,
               'python3', '-m', 'librelane', '--manual-pdk', '--pdk-root', str(pdk_root),
               '--pdk', 'ihp-sg13cmos5l', '--run-tag', 'wokwi', '--force-run-dir', 'runs/wokwi',
               '--hide-progress-bar', '-j', '3', '--from', 'Magic.DRC',
               '--with-initial-state', str(checkpoint), 'src/config_merged.json']
    result = subprocess.run(command, cwd=dst)
    if not (out / 'final').is_dir():
        result.check_returncode()
    for key, value in views.items():
        if digest(out / 'final' / key / Path(state[key]).name) != value:
            raise ValueError(f'{key} changed during signoff')
    print('Physical views are byte-identical to the original run.', flush=True)
    result.check_returncode()
    print('Signoff replay passed.')


if __name__ == '__main__':
    main()
