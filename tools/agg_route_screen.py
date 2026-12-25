"""Create a separate physical-only screen from a trusted agg14a snapshot.

Example (WSL): python3 tools/agg_route_screen.py ~/src-agg14a ~/jane-street-asic/agg14a NEW_FOLDER --tree resetdecode --wire-coef 0.20
Then from NEW_FOLDER use `IHP_JOBS=2 bash tools/ihp.sh probe NEW_BUILD_NAME`.
In the generated copy only, probe stops after initial global routing. A full
build still requires `build` with a separate unused name. No timing, layer,
power, DRC, fanout or routing resource limits are changed.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

from agg_channel_probe import buffer_names


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f'expected a single {old!r} in the frozen recipe')
    return text.replace(old,new)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build(source, design, dest, tree, spread, coef):
    stage = design/'runs/wokwi'
    placed, = stage.glob('29-openroad-globalplacement')
    mapped, = stage.glob('06-yosys-synthesis/*.nl.v')
    if sha(mapped) != '23a4cf2b85947159cfdf59f93993eaaef100c1fbaa4bba3629109b657d4d38eb':
        raise ValueError('not the measured agg14a map')
    for file in ['agg_reset.tcl','agg_local_sram.tcl','agg_drive.tcl','agg_repair.tcl']:
        if sha(source/'tools'/file) != sha(design/file):
            raise ValueError(f'wrong {file} in source snapshot')
    names = buffer_names(placed, tree)
    original = set(buffer_names(placed, 'reset'))
    if len(original)!=327 or not original.issubset(names):
        raise ValueError('unexpected baseline reset tree')
    if dest.resolve().is_relative_to(source.resolve()):
        raise ValueError('destination must be outside the snapshot')
    dest.mkdir()
    for name in ('src','tools','docs','test','live','formal','examples'):
        shutil.copytree(source/name, dest/name, ignore=shutil.ignore_patterns('__pycache__'))
    for name in ('programs.py','info.yaml'):
        shutil.copy2(source/name,dest/name)
    recipe = dest/'tools/competition_sram.py'
    config = recipe.read_text()
    # The SRAM origins must move by complete power pitches, not fractions.
    coords = (round(745.2-44.96*spread,2), round(745.2+44.96*spread,2))
    config = replace_once(config, '(565.36, 925.04)', str(coords))
    config = replace_once(config, 'data.update(CTS_SINK_CLUSTERING_SIZE=7)',
                          f'data.update(CTS_SINK_CLUSTERING_SIZE=7, PL_WIRE_LENGTH_COEF={coef})')
    recipe.write_text(config)
    shell = dest/'tools/ihp.sh'
    flow = replace_once(shell.read_text(), 'build --to OpenROAD.STAPrePNR',
                        'build --to OpenROAD.GlobalRouting')
    command = '    podman run --rm --network=none -v "$design:$design" -v "$PDK_ROOT:$PDK_ROOT:ro"'
    flow = replace_once(flow, command, command.replace('--network=none', '--network=none --cpu-shares=256'))
    shell.write_text(flow)
    hook = dest/'tools/agg_reset.tcl'
    # Re-use the existing local-driver placement, reset traversal, stock
    # legalization, checks and resizer. Never generalize numeric IDs to a
    # different mapping. Refuse even a single unexpected cell or driver.
    if tree != 'reset':
        guard = '''
    set dir [file dirname $::env(STEP_DIR)]
    set nl [glob -directory $dir 06-yosys-synthesis/*.nl.v]
    if {[llength $nl] != 1 || [lindex [exec sha256sum [lindex $nl 0]] 0] ne "@DIGEST@"} {
        error "Wrong synthesis netlist for this buffer list"
    }
    if {[lsort $names] ne [lsort {@RESET@}]} { error "Unexpected reset tree" }
    set names {@ALL@}
    foreach id $names {
        set obj [$block findInst $id]
        if {$obj eq "NULL" || [$obj isFixed] || [$obj isDoNotTouch] ||
            ![regexp {^sg13cmos5l_buf_[1248]$} [[$obj getMaster] getName]]} {
            error "Unverified buffer candidate $id"
        }
    }
'''.replace('@DIGEST@',sha(mapped)).replace('@RESET@',' '.join(sorted(original))).replace('@ALL@',' '.join(names))
        key='    set names [agg_reset_buffers $block]\n'
        hook.write_text(replace_once(hook.read_text(),key,key+guard))
    meta = dict(tree=tree,buffers_selected=len(names),spread=spread,centers=coords,wire_coef=coef,
                synthesis_sha256=sha(mapped), reference=str(design),
                recipe_sha256={p.name:sha(p) for p in (recipe,shell,hook)})
    (dest/'screen.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(json.dumps(meta))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('design',type=Path)
    p.add_argument('dest',type=Path)
    p.add_argument('--tree',choices=('reset','resetdata','resetbus','resetdecode','resetwide'),default='reset')
    p.add_argument('--spread',type=int,choices=(3,4,5,6),default=4)
    p.add_argument('--wire-coef',type=float,choices=(0.15,0.20,0.25,0.30,0.35,0.40),default=0.25)
    a=p.parse_args()
    build(a.source,a.design,a.dest,a.tree,a.spread,a.wire_coef)
