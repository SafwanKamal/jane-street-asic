"""Validate agg14a vs agg14-wide6 at exactly the first post-CTS global route.

Usage: python3 tools/agg_grt_report.py ~/jane-street-asic [--host-replay REPLAY_DIR --prepared PREPARED_BUILD]
Not a signoff tool. Both netlists must be identical before physical repair.
"""
import argparse
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import re

from competition_sram import screen_grid


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, why):
    if not condition:
        raise ValueError(why)


def config(design):
    path=design/'src/config_merged.json'
    return json.loads(path.read_text().replace(str(design),'<BUILD>'))


def evidence(design):
    flow=design/'runs/wokwi'
    step=flow/'40-openroad-globalrouting'
    mapped,=flow.glob('06-yosys-synthesis/*.nl.v')
    state,=flow.glob('39-*/state_out.json')
    timing=json.loads(state.read_text())['metrics']
    routed=json.loads((step/'state_out.json').read_text())
    odb,=step.glob('*.odb')
    require(Path(routed['odb'])==odb, 'wrong global routing ODB')
    report=step/'openroad-globalrouting.log'
    text=report.read_text()
    for line in ('Global adjustment: 12%', 'Macros: 6', 'Min routing layer: Metal2',
                 'Max routing layer: Metal4', 'global_route -congestion_iterations 50'):
        require(line in text, f'wrong routing settings in {report}: {line}')
    layers={}
    final=text.split('Final congestion report:')
    require(len(final)==2, 'expected one final routing report')
    for layer,res,used,total in re.findall(r'^(Metal[234]|Total)\s+(\d+)\s+(\d+)\s+[\d.]+%\s+\d+\s+/\s+\d+\s+/\s+(\d+)',final[1],re.M):
        layers[layer]=dict(capacity=int(res),demand=int(used),overflow=int(total))
    require(set(layers)=={'Metal2','Metal3','Metal4','Total'}, 'missing routing layers')
    for field in ('capacity','demand','overflow'):
        require(layers['Total'][field]==sum(layers[i][field] for i in ('Metal2','Metal3','Metal4')),field)
    length,=re.findall(r'Total wirelength: (\d+) um',final[1])
    return dict(netlist_sha256=sha(mapped),report_sha256=sha(report),odb_sha256=sha(odb),
                extra_iterations=text.count('Start extra iteration '),
                clock_ndr_disabled=re.findall(r'GRT-0273.*for net: (\S+)',text),
                wire_um=int(length),layers=layers,post_cts_typical_only=dict(
                    setup_ns=timing['timing__setup__ws'],hold_ns=timing['timing__hold__ws'],
                    cell_area_um2=timing['design__instance__area__stdcell']))


def run(base):
    old,new=base/'agg14a',base/'agg14-wide6'
    a,b=config(old),config(new)
    cell='RM_IHPSG13_1P_256x16_c2_bm_bist'
    moves={}
    for i,x in ((2,475.44),(3,1014.96)):
        key=f'port[{i}].store.macro'
        loc=a['MACROS'][cell]['instances'][key]['location']
        require(abs(abs(loc[0]-x)-89.92)<1e-6,'wrong reference site')
        moves[key]=[loc[0],x]
        loc[0]=x
    require(a==b,'config differs in more than two SRAM x coordinates')
    before,after=evidence(old),evidence(new)
    require(before['netlist_sha256']==after['netlist_sha256'], 'different logic')
    for path in ('agg_reset.tcl','agg_drive.tcl','agg_local_sram.tcl','agg_repair.tcl',
                 'agg_area.abc','competition_pdn.tcl','sram-power.lef','odb_stripes.py'):
        require(sha(old/path)==sha(new/path),f'different {path}')
    power=new/'grid.log'
    for rail in ('VPWR','VGND'):
        require(f'All shapes on net {rail} are connected.' in power.read_text(),f'missing {rail} check')
    columns=io.StringIO()
    with redirect_stdout(columns):
        screen_grid(new/'grid.lef')
    return dict(scope='Step 40 initial global routing only. No detailed routing, extracted STA, DRC or signoff verdict.',
                moves_x_um=moves,agg14a=before,wide6=after,
                wire_saving_percent=round(100*(1-after['wire_um']/before['wire_um']),3),
                grid_check=dict(connected=['VPWR','VGND'],columns=columns.getvalue().splitlines(),
                                log_sha256=sha(power),lef_sha256=sha(new/'grid.lef')))


def with_host(base, replay, prepared):
    from agg_buffer_audit import audit
    baseline=run(base)
    screen=base/'agg14-w6bus'
    placed,=(screen/'runs/wokwi').glob('33-project-repairresetpostgpl')
    wide,=(base/'agg14-wide6/runs/wokwi').glob('33-project-repairresetpostgpl')
    replay_def,=replay.glob('*.def')
    trial_def,=placed.glob('*.def')
    require(sha(replay_def)==sha(trial_def), 'staged host hook did not reproduce screened DEF')
    selected=(replay/'reset_buffers.txt').read_text().splitlines()
    require(len(set(selected))==len(selected)==514 and
            selected==(placed/'reset_buffers.txt').read_text().splitlines(), 'different buffer selection')
    require(config(screen)==config(prepared), 'staged recipe differs from screen')
    for file in ('agg_reset.tcl','agg_local_sram.tcl'):
        require(sha(replay/file)==sha(prepared/file), 'different staged hook: '+file)
    delta=audit(wide,placed)
    require(not delta['same_family_resizes'], 'unexpected non-buffer resizing')
    candidate=evidence(screen)
    require(candidate['netlist_sha256']==baseline['agg14a']['netlist_sha256'], 'different mapped logic')
    for rail in ('VPWR','VGND'):
        require(f'All shapes on net {rail} are connected.' in (screen/'grid.log').read_text(), 'grid failure')
    columns=io.StringIO()
    with redirect_stdout(columns):
        screen_grid(screen/'grid.lef')
    return dict(scope='First global route of host-bus screen. Staged development recipe matched through placement repair only. Not signoff.',
                screen=candidate, matched_def_sha256=sha(replay_def), staged_hook_sha256=sha(replay/'agg_reset.tcl'),
                selected_buffers=len(selected), contracted_signal_nets=delta['contracted_signal_nets'],
                buffer_count_delta_vs_wide6=sum(delta['buffers_after'].values())-sum(delta['buffers_before'].values()),
                wire_saving_percent={key:round(100*(1-candidate['wire_um']/baseline[key]['wire_um']),3)
                                     for key in ('agg14a','wide6')},grid_columns=columns.getvalue().splitlines())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base',type=Path)
    parser.add_argument('--host-replay',type=Path)
    parser.add_argument('--prepared',type=Path)
    args=parser.parse_args()
    if bool(args.host_replay) != bool(args.prepared):
        parser.error('--host-replay and --prepared must be used together')
    base=args.base.resolve()
    result=with_host(base,args.host_replay,args.prepared.resolve()) if args.host_replay else run(base)
    print(json.dumps(result,indent=2))
