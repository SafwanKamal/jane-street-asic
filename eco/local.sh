#!/usr/bin/env bash
# Run from the frozen STOP_RX source directory after `tools/ihp.sh prepare`.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
base=$HOME/jane-street-asic
ref=$base/agg17-stop1-route
name=${1:?prepared build name};[[ $name =~ ^agg17-eco[a-z0-9-]+$ ]]
dst=$base/$name
state=$ref/runs/wokwi/47-openroad-detailedrouting/state_in.json
export ORIGINAL_ODB=$ref/runs/wokwi/47-openroad-detailedrouting/tt_um_safwankamal_agg.odb
export PDK_ROOT=$base/pdk PDK=ihp-sg13cmos5l
image=$(awk -F= '/^export image=/{print $2}' tools/ihp.sh)
sha256sum --quiet -c rtl.sha256
(cd "$ref";sha256sum --quiet -c inputs.sha256)
cd "$dst"
sha256sum --quiet -c inputs.sha256
test ! -e runs/wokwi
printf '%s  %s\n' 27ffb427b0db6eedc757c13762def849b222456b73bbb49f5407ff1c21efe40e "$state" b0308240cb6de8c0270549dce95d1c0687177edadb04867361d65998e5e94066 "$ORIGINAL_ODB" | sha256sum -c -
mkdir local
cd local
cp "$here/local.tcl" .
python3 "$here/route_plan.py" "$base" agg17-stop1-route >plan.json
python3 - "$ref" <<'PY'
from pathlib import Path
import json,sys
ref=Path(sys.argv[1]); dst=Path.cwd().parent
for f in [*(p.relative_to(dst) for p in (dst/'src').glob('*.v')), 'info.yaml','src/config_merged.json','agg_drive.tcl','sram-power.lef','agg_reset.tcl','agg_local_sram.tcl','competition_pdn.tcl','agg_repair.tcl']:
 if (ref/f).read_bytes().replace(str(ref).encode(),str(dst).encode()) != (dst/f).read_bytes():raise SystemExit('control mismatch: '+str(f))
PY
cp "$here/branches.tcl" .
printf '%s  %s\n' 04ceee75cd192e45321cb35bbdfbab1f3eee4e5823c63005393d690aa81532e7 plan.json b6032ea977a3cac5c4608136b51dd77dc711c48dc44d518be9950ed439e30edd branches.tcl | sha256sum -c -
while [ "$(grep MemAvailable /proc/meminfo|tr -dc 0-9)" -lt 4900000 ];do sleep 20;done
podman run --rm --network=none -v "$ref:$ref:ro" -v "$dst:$dst" -v "$PDK_ROOT:$PDK_ROOT:ro" -w "$PWD" -e ORIGINAL_ODB -e PDK -e PDK_ROOT "$image" openroad -no_init -no_splash -threads 3 -exit local.tcl >local.log 2>&1 || { tail -25 local.log;exit 1; }
tail -12 local.log
