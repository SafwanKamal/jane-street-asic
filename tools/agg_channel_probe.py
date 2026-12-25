"""Read-only snapshot replay for the aggregator's wiring bottleneck.

In the project's Linux IHP environment, from a trusted local run:
  python3 tools/agg_channel_probe.py ~/jane-street-asic/agg5 keep reset
  python3 tools/agg_channel_probe.py ~/jane-street-asic/agg5 keep reset --late
  python3 tools/agg_channel_probe.py ~/jane-street-asic/agg6 keep --post-grt --wire-length 480 --adjustment 0.12
  python3 tools/agg_channel_probe.py ~/jane-street-asic/agg7 keep --sta grt
  python3 tools/agg_channel_probe.py ~/jane-street-asic/agg8 keep --sta rcx
  python3 tools/agg_channel_probe.py ~/jane-street-asic/agg14a reset resetdata resetbus --placement-only

Replay the reference placement repair, then a short global route. 'reset'
removes only non-inverting buffers rooted on rst_n before ordinary repair;
'resetdata' adds write data, 'resetbus' also adds host address/control.
'resetdecode' additionally selects large pure-address decode trees and
'resetwide' instead selects large ordinary signal trees. 'all' uses the
normal remove_buffers option on older, non-project runs only. The optional late replay uses the step 45 placement,
not step 29. --post-grt instead replays step 42 from step 40, using four
congestion iterations per route and re-estimating routed parasitics.
--sta checks the saved ODB after CTS, global routing or detailed routing,
using all three corners. rcx also reads the extracted nominal SPEF and
reports alternate launch groups hidden by worst-path-per-endpoint STA.
No mode reruns CTS, timing optimization or detailed routing. Compare variants
at the SAME stage. Never use these estimates as signoff.
"""
import argparse
from pathlib import Path
from collections import Counter
import re
import subprocess
import tempfile

from agg_routing import read_layout, net_tracer, span_stats


def buffer_names(placement, mode):
    if mode not in ('reset','resetdata','resetbus','resetdecode','resetwide'):
        raise ValueError('unknown buffer group')
    _, _, kinds, _, drivers, inputs, clocks, _ = read_layout(placement)
    root, family, cone = net_tracer(kinds, drivers, inputs, clocks)
    groups = {'io:rst_n'}
    if mode != 'reset':
        groups.add('bus_wdata')
    if mode not in ('reset', 'resetdata'):
        groups.update(('a', 'bus_valid'))
    # Limit reconstruction to inserted non-inverting gates, never named
    # isolation cells, SRAM interfaces, clock buffers or logic gates.
    ordinary = {net:i for net,i in drivers.items() if kinds[i].startswith('buf_')
                and re.fullmatch(r'_\d+_',i) and net not in clocks}
    size = Counter(root(net) for net in ordinary)
    def selected(net):
        if family(net) in groups:
            return True
        if mode == 'resetdecode':
            return size[root(net)] >= 4 and cone(net) == frozenset({'a'})
        if mode == 'resetwide':
            return size[root(net)] >= 6 and not family(net).startswith(('port.store.', 'io:'))
        return False
    names = sorted(i for net,i in ordinary.items() if selected(net))
    if not names or not all(re.fullmatch(r'[a-zA-Z0-9_]+', i) for i in names):
        raise ValueError('no selected buffers or unexpected names')
    return names


def selective_hook(placement, mode, local_sram=None):
    if mode in ('keep', 'all'):
        return '', None
    names = buffer_names(placement, mode)
    # The stock step calls remove_buffers without arguments after reading the
    # ODB. Intercept only in this private process. Preserve inverters.
    setup = f'source {{{local_sram}}}\n' if local_sram else ''
    fix = 'agg_local_sram [ord::get_db_block]; ' if local_sram else ''
    return (setup + 'rename remove_buffers remove_selected\nproc remove_buffers {} {' + fix +
            'remove_selected ' + ' '.join(names) + '}\n'), len(names)


def launch_groups(placement):
    # Use the pre-DRT DEF to identify flops; detailed routing adds diodes,
    # not registers. Only use simple, unambiguous mapped instance names.
    _, _, _, registers, drivers, _, _, _ = read_layout(placement)
    patterns = {f'head{i}': rf'^port\[{i}\]\.store\.oc\[' for i in range(6)}
    patterns.update(controller=r'^port\[.\]\.(ctl\.|busy|bank_)', wide=r'^wide',
                    host=r'^(host\.|bus_|a\[)', scheduler=r'^(sched\.|eligible|alloc_|o_flow)',
                    other_flops=r'^(?!port\[.\]\.store\.oc\[)')
    for group, pattern in patterns.items():
        names = sorted(drivers[n] for n in registers if re.search(pattern, n))
        if not names or not all(re.fullmatch(r'_\d+_', name) for name in names):
            raise ValueError(f'missing or unexpected mapped register names in {group}')
        yield group, names


def probe(design, dest, mode, late, *, post_grt=False, wire_length=None, adjustment=None, sta=None,
          placement_only=False, staged=None):
    pdk = design.parent / 'pdk'
    repo = Path(__file__).resolve().parents[1]
    image = re.search(r'export image=(\S+)', (repo/'tools/ihp.sh').read_text())[1]
    flow = design/'runs/wokwi'
    timing_step = '45-project-aggdrivepostgrt' if (flow/'45-project-aggdrivepostgrt').is_dir() else '45-openroad-resizertimingpostgrt'
    if sta:
        src, = flow.glob('38-openroad-resizertimingpostcts' if sta == 'cts' else timing_step)
        placement = src
    elif post_grt:
        src, = flow.glob('42-openroad-repairdesignpostgrt')
        placement, = flow.glob('40-openroad-globalrouting')
    else:
        src, = flow.glob('33-*-repair*postgpl')
        placement, = flow.glob(timing_step if late else '29-openroad-globalplacement')
    odb, = flow.glob('47-openroad-detailedrouting/*.odb') if sta == 'rcx' else placement.glob('*.odb')
    local = design/'agg_local_sram.tcl' if src.name.endswith('-project-repairresetpostgpl') else None
    if local and (late or mode in ('keep', 'all') or not local.is_file()):
        raise ValueError('Project repair needs an explicit reset variant on the initial placement')
    if staged is not None:
        if not local or not placement_only or mode != 'reset':
            raise ValueError('staged hook replay needs reset --placement-only on a project run')
        hook, expected = '', None
    else:
        hook, expected = selective_hook(placement, mode, local)
    dest.mkdir()
    env = (src/'_env.tcl').read_text().replace(str(src), str(dest))
    overrides = {'CURRENT_ODB': odb}
    if post_grt:
        overrides['GRT_OVERFLOW_ITERS'] = 4
        if adjustment is not None:
            overrides['GRT_ADJUSTMENT'] = adjustment
    elif not sta:
        overrides['DESIGN_REPAIR_REMOVE_BUFFERS'] = int(mode != 'keep')
    if late:
        overrides.update(DESIGN_REPAIR_MAX_WIRE_LENGTH=180, DESIGN_REPAIR_MAX_SLEW_PCT=45,
                         DESIGN_REPAIR_MAX_CAP_PCT=10, DESIGN_REPAIR_BUFFER_INPUT_PORTS=0,
                         DESIGN_REPAIR_TIE_FANOUT=0)
    if wire_length is not None:
        prefix = 'GRT_' if post_grt else ''
        overrides[prefix + 'DESIGN_REPAIR_MAX_WIRE_LENGTH'] = wire_length
    for key, value in overrides.items():
        env, n = re.subn(rf'(?m)^set ::env\({key}\) .*$', f'set ::env({key}) {value}', env)
        if n != 1:
            raise ValueError(f'expected one {key} in _env.tcl')
    original = (src / (src.name.split('-', 1)[1] + '.log')).read_text()
    corners = {}
    for corner, path in re.findall(r'^\+ read_liberty -corner (\S+) (\S+)', original, re.M):
        corners.setdefault(corner, []).append(path)
    if len(corners) != 3:
        raise ValueError('expected three timing corners')
    for i, (corner, libs) in enumerate(corners.items()):
        env += f'\nset ::env(_LIB_CORNER_{i}) "{corner} {" ".join(libs)}"\n'
    excl = (pdk/'ihp-sg13cmos5l/libs.tech/librelane/sg13cmos5l_stdcell/pnr_exclude.cells').read_text().split()
    env += 'set ::env(_SDC_IN) $::env(FALLBACK_SDC)\nset ::env(_PNR_EXCLUDED_CELLS) {'+' '.join(excl)+'}\n'
    (dest/'_env.tcl').write_text(env)
    args = (src/'COMMANDS').read_text().strip().replace(str(src), str(dest)).split()
    args[args.index('-threads')+1] = '4'
    # A project step's entry script sits beside the frozen sources, not in
    # LibreLane. Use the same image's stock script directory in that case.
    scripts = Path(args[-1]).parent.parent
    if '-project-' in src.name:
        stock, = flow.glob('29-openroad-globalplacement/COMMANDS')
        scripts = Path(stock.read_text().strip().split()[-1]).parent.parent
    if staged is not None:
        # Replay the exact staged hook, not the DEF-based screening model.
        for name in ('agg_reset.tcl', 'agg_local_sram.tcl'):
            (dest/name).write_bytes((staged/name).read_bytes())
        args[-1] = str(dest/'agg_reset.tcl')
    elif local:
        args[-1] = str(scripts/'openroad/repair_design.tcl')
    if sta:
        script = '''source $::env(SCRIPTS_DIR)/openroad/common/io.tcl
read_current_odb
set_propagated_clock [all_clocks]
source $::env(SCRIPTS_DIR)/openroad/common/set_rc.tcl
'''
        if sta == 'rcx':
            spef, = flow.glob('57-openroad-rcx/nom/*.spef')
            for corner in corners:
                script += f'read_spef -corner {corner} {{{spef}}}\n'
            for group, names in launch_groups(placement):
                script += 'report_checks -from [get_cells {' + ' '.join(names) + '}] ' + \
                          f'-path_delay max -group_path_count 3 -digits 4 > group_{group}.rpt\n'
        else:
            script += 'estimate_parasitics -placement\n' if sta == 'cts' else 'estimate_parasitics -global_routing\n'
    else:
        script = hook + 'source ' + args[-1] + '\n'
        if post_grt:
            script += 'estimate_parasitics -global_routing\n'
    script += '''report_worst_slack -max
report_worst_slack -min
report_tns -max
report_checks -path_delay max -group_path_count 5 > worst.rpt
report_checks -path_delay max -from [get_cells *store.macro] -group_path_count 2 > memory.rpt
report_check_types -max_slew -max_capacitance -violators > electrical.rpt
'''
    if not post_grt and not sta and not placement_only:
        script += '''set_routing_layers -signal Metal2-Metal4 -clock Metal2-Metal4
set_macro_extension 0
set_global_routing_layer_adjustment * 0.3
global_route -congestion_iterations 3 -verbose -allow_congestion
write_guides early.guide
'''
    (dest/'channels.tcl').write_text(script)
    args[-1] = str(dest/'channels.tcl')
    memory = 1850 if sta == 'rcx' else 1440 if post_grt else 1050
    cmd = ['podman', 'run', '--rm', '--network=none', f'--memory={memory}m',
           '--cpu-shares=128',
           '-v', f'{pdk}:{pdk}:ro', '-v', f'{design}:{design}:ro', '-v', f'{dest}:{dest}',
           '-w', str(dest), '-e', f'SCRIPTS_DIR={scripts}', '-e', f'STEP_DIR={dest}',
           '-e', f'_TCL_ENV_IN={dest}/_env.tcl', '-e', 'PDK=ihp-sg13cmos5l', '-e', f'PDK_ROOT={pdk}', image, *args]
    with (dest/'probe.log').open('w') as out:
        subprocess.run(cmd, stdout=out, stderr=subprocess.STDOUT, check=True)
    log = (dest/'probe.log').read_text()
    if expected is not None and f'Removed {expected} buffers.' not in log:
        raise ValueError('unexpected buffer removal count; see ' + str(dest))
    _, _, kinds, _, drivers, inputs, clocks, endpoints = read_layout(placement if sta else dest)
    root, family, _ = net_tracer(kinds, drivers, inputs, clocks)
    spans = span_stats(endpoints, family, root)
    print(mode, 'center spans:', spans['center_spans'], 'reset:', spans['reset_spans'])
    print('Slew/cap violations:', (dest/'electrical.rpt').read_text().count('(VIOLATED)'))
    for report in sorted(dest.glob('group_*.rpt')):
        text = report.read_text()
        start = re.search(r'^Startpoint: (\S+)', text, re.M)
        slack = re.search(r'(-?[\d.]+) +slack \(', text)
        if not start or not slack:
            raise ValueError(f'no timing path in {report}')
        print(report.stem, start[1], slack[1], 'ns')
    for line in log.splitlines():
        if line.startswith(('Total ', 'worst slack', 'tns max', 'legalized HPWL', '[INFO GRT-0018]')):
            print(line, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('design', type=Path)
    parser.add_argument('modes', nargs='+', choices=('keep', 'reset', 'resetdata', 'resetbus',
                                                   'resetdecode', 'resetwide', 'all'))
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument('--placement-only', action='store_true', help='stop after repair; no routing')
    stage.add_argument('--late', action='store_true')
    stage.add_argument('--post-grt', action='store_true')
    stage.add_argument('--sta', choices=('cts', 'grt', 'rcx'), help='check timing only, with no new repairs')
    parser.add_argument('--staged', type=Path, help='trusted prepared design with the exact project hooks')
    parser.add_argument('--wire-length', type=int, help='repair target in micrometres')
    parser.add_argument('--adjustment', type=float, help='global routing reserve (post-GRT only)')
    opts = parser.parse_args()
    if opts.sta and (opts.modes != ['keep'] or opts.wire_length is not None):
        parser.error('--sta needs mode keep without a wire-length override')
    if opts.post_grt and opts.modes != ['keep']:
        parser.error('--post-grt replays stock repair; use mode keep')
    if opts.wire_length is not None and opts.wire_length <= 0:
        parser.error('--wire-length must be positive')
    if opts.adjustment is not None and (not opts.post_grt or not 0 <= opts.adjustment < 1):
        parser.error('--adjustment needs --post-grt and a value in [0, 1)')
    outdir = Path(tempfile.mkdtemp(prefix='agg-channel-', dir=Path.home()))
    print(outdir, flush=True)
    for variant in opts.modes:
        probe(opts.design.resolve(), outdir/variant, variant, opts.late,
              post_grt=opts.post_grt, wire_length=opts.wire_length, adjustment=opts.adjustment, sta=opts.sta,
              placement_only=opts.placement_only, staged=opts.staged)
