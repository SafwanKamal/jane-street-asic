#!/usr/bin/env bash
# Local CMOS5L builds in an isolated Linux directory, including from Windows via WSL.
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
base=${IHP_HOME:-"$HOME/jane-street-asic"}
export PATH="$HOME/.local/bin:$PATH"
export PDK=ihp-sg13cmos5l PDK_ROOT="$base/pdk"
tt_rev=a329b99ef7e38e8c7953c06e2a02fb94bf67dbdd
pdk_rev=e73adb4045731ddec21634146d536380057f6a26
# LibreLane 3.1.0rc1 on amd64, as selected by the ttihp27a GDS action.
export image=ghcr.io/librelane/librelane@sha256:d90af780ed57005a767946aeb1f354a19c93097cfa09f31c09140146cf096701

setup() {
    mkdir -p "$base"
    cd "$base"
    if [[ ! -d tt ]]; then
        git clone --no-checkout https://github.com/TinyTapeout/tt-support-tools.git tt
        git -C tt checkout --detach "$tt_rev"
    fi
    [[ $(git -C tt rev-parse HEAD) == "$tt_rev" ]] || {
        echo "Unexpected tt-support-tools revision. Choose a new IHP_HOME." >&2
        exit 1
    }
    for env in venv checks gl; do
        [[ -x $env/bin/python ]] || uv venv --python 3.12 "$env"
    done
    uv pip install --python venv/bin/python -r tt/requirements.txt librelane==3.1.0rc1
    uv pip install --python checks/bin/python -r tt/precheck/requirements.txt
    uv pip install --python gl/bin/python -r "$repo/test/requirements.txt"
    # Icarus 12 cannot drive the delayed inputs in the IHP cell models.
    # Extract the shuttle action's exact simulator without replacing system tools.
    if [[ ! -f icarus13.deb ]]; then
        curl -fsSL https://github.com/TinyTapeout/iverilog/releases/download/v13.0/iverilog_13.0-1_amd64.deb -o icarus13.deb
    fi
    echo '888bca6b06289ea8b55368d43db38dc88932938319ab40d45a763ce5114e8505  icarus13.deb' | sha256sum -c -
    dpkg-deb -x icarus13.deb icarus13
    venv/bin/ciel enable --pdk-root "$PDK_ROOT" --pdk "$PDK" "$pdk_rev"
    podman image exists "$image" || podman pull "$image"
}

verify_sram() {
    cd "$design"
    sha256sum --quiet -c inputs.sha256
    cmp src/config.json "$repo/src/config.json"
    cmp info.yaml "$repo/info.yaml"
}

build() {
    mkdir "$design"
    cd "$design"
    cp -r "$repo"/{src,docs,programs.py} .
    cp "$repo/info.yaml" info.yaml
    local file
    for file in src/agg_top.v src/agg_mac.v src/agg_link.v src/agg_steps.v src/agg_transaction.v \
                src/port_ctl.v src/wire_engine.v src/port_store.v \
                src/dispatch.v src/host_port.v src/port_pins.v src/wide_out.v; do
        { printf '`define %s\n' FABRIC_IHP_SRAM FABRIC_LONG FABRIC_STREAM_RX FABRIC_SHARED_STORE FABRIC_BANKS; \
          cat "$repo/$file"; } > "$file"
    done
    mkdir test
    cp "$repo"/test/{*.py,requirements.txt} test/
    cp -r "$base/tt" tt
    sha256sum info.yaml src/* programs.py test/* > inputs.sha256
    "$base/venv/bin/python" tt/tt_tool.py --pdk "$PDK" --create-user-config
    if [[ $action == *-sram ]]; then
        "$base/checks/bin/python" "$repo/tools/competition_sram.py"
        sha256sum competition_pdn.tcl librelane_plugin_sram_pdn.py odb_stripes.py sram.vh sram-power.lef src/config_merged.json >> inputs.sha256
        if [[ ${IHP_AGG:-0} == 1 && ${IHP_AGG_TIMING:-0} == 1 ]]; then
            sha256sum agg_area.abc >> inputs.sha256
            if [[ ${IHP_AGG_LOCAL_SRAM:-0} == 1 ]]; then
                sha256sum agg_local_sram.tcl >> inputs.sha256
                if [[ ${IHP_AGG_DRIVE:-0} == 1 ]]; then
                    sha256sum librelane_plugin_agg_drive.py agg_drive.tcl agg_repair.tcl >> inputs.sha256
                fi
            fi
        fi
        if [[ ${IHP_AGG:-0} == 1 && ${IHP_AGG_RESET_REBUILD:-0} == 1 ]]; then
            sha256sum librelane_plugin_agg_reset.py agg_reset.tcl >> inputs.sha256
        fi
    fi
    if [[ $action == prepare-sram ]]; then
        verify_sram
        return
    fi
    mkdir -p runs/wokwi
    # No networking or home directory mounts. Keep absolute paths valid in reports.
    podman run --rm --network=none -v "$design:$design" -v "$PDK_ROOT:$PDK_ROOT:ro" \
        -w "$design" -e PDK_ROOT -e PDK "$image" python3 -m librelane \
        --manual-pdk --pdk-root "$PDK_ROOT" --pdk "$PDK" --run-tag wokwi \
        --force-run-dir runs/wokwi --hide-progress-bar -j "${IHP_JOBS:-8}" \
        "$@" src/config_merged.json >hardening.log 2>&1 || {
        flow_rc=$?
        tail -40 hardening.log
        # A deferred Magic error can leave complete final views. Collect the
        # independent checks, but never convert a failed flow into a pass.
        if [[ $action != build-sram || ${IHP_AGG:-0} != 1 || ! -s runs/wokwi/final/metrics.json ]]; then
            return "$flow_rc"
        fi
        echo "LibreLane failed ($flow_rc); checking the exported views separately." >&2
    }
}

check_grid() {
    cd "$design"
    cp "$repo/tools/competition_grid.tcl" .
    podman run --rm --network=none -v "$design:$design" -w "$design" "$image" \
        openroad -no_splash -threads 8 -exit competition_grid.tcl | tee grid.log
    for net in VPWR VGND; do
        grep -Fq "All shapes on net $net are connected." grid.log
    done
    python3 "$repo/tools/competition_sram.py" --grid grid.lef
}

agg_gates() {
    local args=()
    if [[ $action != replay-sram && ! -e $design/agg-gates ]]; then
        args=(--out "$design/agg-gates")
    fi
    "$base/gl/bin/python" "$repo/tools/agg_gates.py" "$design" --base "$base" \
        --jobs "${IHP_GATE_JOBS:-1}" "${args[@]}"
}

check() {
    cd "$design"
    local top final
    top=$("$base/venv/bin/python" tt/tt_tool.py --pdk "$PDK" --print-top-module)
    final="$design/runs/wokwi/final"
    mkdir -p layout bin
    cp "$final/gds/$top.gds" "$final/lef/$top.lef" layout/
    cp "$final/nl/$top.nl.v" "layout/$top.v"
    cp "layout/$top.v" test/gate_level_netlist.v

    # Use the image's Magic and KLayout, and the upstream precheck Python environment.
    for tool in magic klayout; do
        cat >"bin/$tool" <<'WRAPPER'
#!/usr/bin/env bash
exec podman run --rm --network=none -v "$design:$design" -v "$PDK_ROOT:$PDK_ROOT:ro" \
    -w "$PWD" -e PDK -e PDK_ROOT "$image" "$(basename "$0")" "$@"
WRAPPER
        chmod +x "bin/$tool"
    done
    local rc=0
    (cd tt/precheck && PATH="$design/bin:$base/checks/bin:$PATH" \
        python precheck.py --gds "$design/layout/$top.gds" --tech "$PDK") \
        >precheck.log 2>&1 || { tail -25 precheck.log; rc=1; }
    # The physical precheck is independent of the UART gate simulations.
    if [[ $action != precheck-sram ]]; then
        agg_gates || rc=1
    fi
    cat tt/precheck/reports/results.md
    return "$rc"
}

# Parse the entire flow before starting the long-running build so editing
# this script mid-run cannot change the checks used by that snapshot.
main() {
    if [[ ${1:-} == setup ]]; then
        setup
        return
    fi
    if [[ ! ${1:-} =~ ^(prepare|build|route|probe|grid|precheck|check|replay)$ || ! ${2:-} =~ ^[a-zA-Z0-9][a-zA-Z0-9_-]*$ ]]; then
        echo 'Usage: bash tools/ihp.sh setup | {prepare|build|route|probe} NEW_NAME | {grid|precheck|check|replay} NAME' >&2
        exit 2
    fi
    export design="$base/$2"
    local action=$1-sram flow_rc=0
    export IHP_AGG_SPREAD="${IHP_AGG_SPREAD:-6}" IHP_AGG_HOST_REBUILD="${IHP_AGG_HOST_REBUILD:-1}"
    export IHP_AGG=1 IHP_AGG_STAGGER=1 IHP_AGG_RESET_REBUILD=1
    export IHP_AGG_TIMING=1 IHP_AGG_LOCAL_SRAM=1 IHP_AGG_DRIVE=1
    unset IHP_AGG_SYNTH_STRATEGY
    export PATH="$base/venv/bin:$PATH"
    [[ $(git -C "$base/tt" rev-parse HEAD) == "$tt_rev" ]]
    grep -q "$pdk_rev" "$PDK_ROOT/$PDK/SOURCES"
    echo "IHP run: $design"
    case $action in
        prepare-sram) build; return ;;
        probe-sram) build --to OpenROAD.STAPrePNR; verify_sram; return ;;
        route-sram) build --to OpenROAD.IRDropReport; verify_sram; check_grid
            grep 'Overall' runs/wokwi/*-openroad-stapostpnr/summary.rpt; return ;;
        build-sram) build; verify_sram; check_grid ;;
        grid-sram) verify_sram; check_grid; return ;;
        replay-sram) verify_sram; agg_gates; return ;;
        check-sram|precheck-sram) verify_sram ;;
    esac
    check
    return "$flow_rc"
}
{ main "$@"; exit "$?"; }
