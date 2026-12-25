#!/usr/bin/env bash
# Run from the project on Linux / WSL. No hardware, no network.
set -euo pipefail
cd "$(dirname "$0")/.."
work=$(mktemp -d "${IHP_HOME:-$HOME/jane-street-asic}/stream-XXXXXX")
echo "Continuous pin test: $work"
image=$(grep '^export image=' tools/ihp.sh | cut -d= -f2-)
cp src/{agg_top,agg_mac,agg_link,agg_steps,agg_transaction,port_ctl,wire_engine,port_store,dispatch,host_port,port_pins,wide_out}.v "$work/"
python3 bench/stream.py prepare "$work/long" "$@"
cp bench/stream.cpp "$work/long/"
podman run --rm -i --network=none --pull=never -v "$work:/runbench" -w /runbench "$image" sh -s <<'SH'
set -eu
export PATH=$(dirname "$(ls /nix/store/*gcc-wrapper-*/bin/g++ | head -n1)"):$PATH
root=$(echo /nix/store/*-verilator-*/share/verilator)
verilator --version
verilator --cc --prefix Vdut --top-module tt_um_safwankamal_agg -DFABRIC_LONG -DFABRIC_BANKS \
    -DFABRIC_STREAM_RX -DFABRIC_SHARED_STORE -Wno-fatal *.v >compile.log 2>&1
g++ -std=c++20 -O2 -pthread -I"$root/include" -I"$root/include/vltstd" -c obj_dir/*.cpp \
    "$root/include/verilated.cpp" "$root/include/verilated_threads.cpp" >cxx.log 2>&1
g++ -std=c++20 -O2 -pthread -Iobj_dir -I"$root/include" -I"$root/include/vltstd" long/stream.cpp *.o -o long/stream
cd long
./stream >progress.log 2>&1
SH
python3 bench/stream.py verify "$work/long" "$@" | tee "$work/result.json"
