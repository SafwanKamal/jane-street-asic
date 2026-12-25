#!/usr/bin/env bash
# Re-enter the stock full detailed route, extraction and signoff. Never reuse a run.
set -euo pipefail
base=$HOME/jane-street-asic
ref=$base/agg17-stop1-route
name=${1:?prepared build name};[[ $name =~ ^agg17-eco[a-z0-9-]+$ ]]
dst=$base/$name
state=$ref/runs/wokwi/47-openroad-detailedrouting/state_in.json
export PDK_ROOT=$base/pdk PDK=ihp-sg13cmos5l
image=$(awk -F= '/^export image=/{print $2}' tools/ihp.sh)
sha256sum --quiet -c rtl.sha256
cd "$dst"
sha256sum --quiet -c inputs.sha256
mkdir -p runs;mkdir runs/wokwi
python3 - "$state" <<'PY'
import json,sys
from pathlib import Path
state=json.loads(Path(sys.argv[1]).read_text())
for name in ('odb','def'):
    view=Path.cwd()/'local'/('local.'+name)
    if view.stat().st_size<1000000:raise SystemExit('incomplete local '+name)
    state[name]=str(view)
# DetailedRouting reads the ODB and writes both netlists; do not export an old netlist as an ECO view.
Path('local/state.json').write_text(json.dumps(state,indent=2)+'\n')
PY
sha256sum "$state" local/{local.odb,local.def,local.tcl,branches.tcl,plan.json,state.json} >eco.sha256
while [ "$(grep MemAvailable /proc/meminfo|tr -dc 0-9)" -lt 7600000 ];do sleep 20;done
rc=0
podman run --rm --network=none -v "$ref:$ref:ro" -v "$dst:$dst" -v "$PDK_ROOT:$PDK_ROOT:ro" -w "$dst" -e PDK -e PDK_ROOT "$image" python3 -m librelane --manual-pdk --pdk-root "$PDK_ROOT" --pdk "$PDK" --run-tag wokwi --force-run-dir runs/wokwi --hide-progress-bar -j 3 --from OpenROAD.DetailedRouting --with-initial-state "$dst/local/state.json" src/config_merged.json >hardening.log 2>&1 || rc=$?
sha256sum --quiet -c inputs.sha256 eco.sha256
printf '%s\n' "$rc" >flow.exit
exit "$rc"
