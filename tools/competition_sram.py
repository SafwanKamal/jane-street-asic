"""Configure the isolated LibreLane snapshot for six private IHP program stores."""
import argparse
import json
import os
from pathlib import Path
import re


def power_abstract(directory, cell, output):
    """Open only the empty M4 corridors between paired VDD and array pins."""
    import klayout.db as k

    layout = k.Layout()
    layout.read(str(directory / f"gds/{cell}.gds"))
    top = layout.top_cell()
    if top.name != cell or layout.dbu != 0.001:
        raise ValueError("unexpected GDS cell or units")
    metal = k.Region(top.begin_shapes_rec(layout.layer(50, 0)))
    text = (directory / f"lef/{cell}.lef").read_text()
    header, obs = text.split("    LAYER Metal4 SPACING 0.21 ;")
    rect = r"      RECT ([\d.]+) 39.085 ([\d.]+) 45.205 ;\n"
    gaps = re.findall(rect, obs)
    if len(gaps) != 16:
        raise ValueError("unexpected power column count")
    for lo, hi in gaps:
        # Each horizontal obstruction overlaps two permanent vertical
        # obstructions. Their edges define the actual opening.
        a, = re.findall(rf"RECT {re.escape(lo)} 0 ([\d.]+) 118.78 ;", obs)
        b, = re.findall(rf"RECT ([\d.]+) 0 {re.escape(hi)} 118.78 ;", obs)
        x, y = [round(float(v)*1000) for v in (a, b)]
        gap = k.Region(k.Box(x, 39085, y, 45205))
        if y-x != 3330 or not (metal & gap.sized(210)).is_empty():
            raise ValueError(f"unsafe M4 window at {a}")
        for pin, bottom, end in (("VDD!", 0, 38825), ("VDDARRAY!", 45465, 118780)):
            rail = k.Box(x+260, bottom, y-260, end)
            pin_text = header.split(f"  PIN {pin}\n")[1].split(f"  END {pin}")[0]
            coords = " ".join(f"{v/1000:g}" for v in (rail.left, bottom, rail.right, end))
            if f"RECT {coords} ;" not in pin_text or not (k.Region(rail) - metal).is_empty():
                raise ValueError(f"missing {pin} at {a}")
    output.write_text(header + "    LAYER Metal4 SPACING 0.21 ;" + re.sub(rect, "", obs))


def screen_grid(path):
    """Screen only the two supply pin geometries in the exported 8x4 abstract."""
    text = path.read_text()
    if not re.search(r"SIZE\s+1724\.16 BY 710\.64 ", text):
        raise ValueError("wrong outline")
    for net in ("VPWR", "VGND"):
        body = text.split(f"  PIN {net}\n")[1].split(f"  END {net}")[0]
        if body.count("PORT") != 1 or re.findall(r"LAYER (\w+)", body) != ["Metal4"]:
            raise ValueError(f"unexpected layer or port for {net}")
        columns = []
        for row in re.findall(r"RECT\s+([\d. ]+);", body):
            x, lo, end, hi = [round(float(v)*1000) for v in row.split()]
            if end-x < 2100 or not 0 <= lo <= 10000 or not 700640 <= hi <= 710640:
                raise ValueError(f"invalid power strap on {net} at {row}")
            columns.append(x)
        if not columns or len(set(columns)) != len(columns) or len(columns) != body.count("RECT "):
            raise ValueError(f"missing or split {net} columns")
        print(f"{net} has {len(columns)} continuous Metal4 columns")


def sram_magic_patterns(pdk):
    """Read the PDK's SRAM import recipe; do not alter geometry or DRC rules."""
    recipe = pdk / 'libs.tech/magic/read_sram_gds.tcl'
    patterns = []
    for line in recipe.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        command = re.fullmatch(r'gds\s+flatglob\s+([a-zA-Z0-9_*]+)', line)
        if not command or command[1] == '*':
            raise ValueError(f'Unexpected SRAM import directive in {recipe}: {line}')
        patterns.append(command[1])
    if not patterns:
        raise ValueError(f'No SRAM flattening patterns in {recipe}')
    return patterns


def configure():
    directory = Path(os.environ["PDK_ROOT"]) / os.environ["PDK"] / "libs.ref/sg13cmos5l_sram"
    cell = "RM_IHPSG13_1P_256x16_c2_bm_bist"
    config = Path("src/config_merged.json")
    data = json.loads(config.read_text())
    instances = {}
    aggregator = os.environ.get("IHP_AGG") == "1"
    stagger = aggregator and os.environ.get("IHP_AGG_STAGGER") == "1"
    reset_rebuild = aggregator and os.environ.get("IHP_AGG_RESET_REBUILD") == "1"
    # agg14b moves only the middle pair two extra complete VPWR pitches
    # outward. Keep older snapshots reproducible; never silently change sites.
    spread = os.environ.get("IHP_AGG_SPREAD", "4")
    if spread not in ('4','6') or (spread == '6' and not stagger):
        raise ValueError('IHP_AGG_SPREAD=6 requires the staggered aggregator')
    middle = (475.44, 1014.96) if spread == '6' else (565.36, 925.04)
    # Freeze any requested mapping strategy in the hashed build config.
    if aggregator and os.environ.get("IHP_AGG_SYNTH_STRATEGY"):
        data["SYNTH_STRATEGY"] = os.environ["IHP_AGG_SYNTH_STRATEGY"]
    for route, x in zip(("primary_route", "second_route", "third_route"), (160.72, 745.20, 1318.44)):
        for lane, y, orient in ((0, 505, "N"), (1, 86, "FS")):
            prefix = "core." if os.environ.get("IHP_GIGABIT") == "1" else ""
            name = f"{prefix}{route}.lane{lane}.program_store"
            if aggregator:
                # Port k = 2*column + row in the aggregator.
                name = f"port[{2 * ('primary_route', 'second_route', 'third_route').index(route) + lane}].store.macro"
            # The y coordinates and pin-face orientations never change.
            site_x = middle[lane] if stagger and route == "second_route" else x
            instances[name] = dict(location=[site_x, y], orientation=orient)
    if not (aggregator and spread == '6' and os.environ.get('IHP_AGG_HOST_REBUILD') == '1'):
        raise ValueError('unexpected AGG17 screen settings')
    for port, old_x, new_x in zip((3,4,5), (1014960,1318440,1318440), (835120, 1093640, 1363400)):
        location = instances[f'port[{port}].store.macro']['location']
        if round(location[0]*1000) != old_x:
            raise ValueError('unexpected SRAM origin')
        location[0] = new_x/1000
    libs = {}
    for speed in ("slow", "typ", "fast"):
        lib, = (directory / "lib").glob(f"{cell}_{speed}_*.lib")
        libs[f"nom_{speed}_*"] = [str(lib)]
    interface = (directory / f"verilog/{cell}.v").read_text().split("// ---- Simulation-only")[0]
    if "input [15:0] A_BIST_BM;" not in interface or "endmodule" in interface:
        raise ValueError("unexpected SRAM model header")
    header = Path("sram.vh").resolve()
    header.write_text(interface + "\nendmodule\n")
    abstract = Path("sram-power.lef").resolve()
    power_abstract(directory, cell, abstract)
    macro = dict(instances=instances, lib=libs, vh=[str(header)], gds=[str(directory / f"gds/{cell}.gds")],
                 lef=[str(abstract)])
    pdn = Path("competition_pdn.tcl").resolve()
    vendor = Path(__file__).with_name("tt_sram")
    pdn.write_bytes((vendor / "pdn_cfg.tcl").read_bytes())
    for name in ("librelane_plugin_sram_pdn.py", "odb_stripes.py"):
        Path(name).write_bytes((vendor / name).read_bytes())
    # Limit the load on SRAM address/data drivers before and after routing.
    # Keep the standard signoff limits and the template clock unchanged.
    data.update(MACROS={cell: macro}, PDN_CFG=str(pdn),
                meta={"flow": "Classic", "substituting_steps": {
                    "+OpenROAD.GeneratePDN": "Project.ExtendPowerStripes"}},
                PDN_VPITCH=44.96, PDN_VWIDTH=2.1, PDN_VSPACING=3.52, PDN_VOFFSET=6.15,
                EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER=True,
                # The macro connections are made by the next step. Check
                # both supplies again on the resulting physical database.
                ERROR_ON_PDN_VIOLATIONS=False,
                # Leave margin for SRAM data detours around the macro edges.
                # Aggregator: reduce long-wire buffer insertion without changing
                # slew, hold or setup constraints. Other designs keep 120 um.
                DESIGN_REPAIR_MAX_WIRE_LENGTH=240 if aggregator else 120,
                DESIGN_REPAIR_MAX_SLEW_PCT=40,
                RUN_POST_GRT_DESIGN_REPAIR=True, GRT_DESIGN_REPAIR_MAX_SLEW_PCT=45,
                GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH=180 if aggregator else 120,
                # Keep the same timing contract. Repair short paths again
                # after global routing with the routed load estimates.
                PL_RESIZER_HOLD_SLACK_MARGIN=0.10,
                RUN_POST_GRT_RESIZER_TIMING=True,
                GRT_RESIZER_HOLD_SLACK_MARGIN=0.17,
                GRT_RESIZER_SETUP_SLACK_MARGIN=4.5,
                # The aggregator routes more logic between the macros. Keep
                # a channel clear of cells next to each macro edge so detailed
                # routing does not have to cross the macro's Metal3/Metal4 pins.
                # GRT_MACRO_EXTENSION crashed detailed routing in agg2 (DRT-0218).
                **({"FP_MACRO_HORIZONTAL_HALO": 10, "FP_MACRO_VERTICAL_HALO": 10,
                    "PL_TARGET_DENSITY_PCT": 55}
                   if aggregator else {}),
                PDN_MACRO_CONNECTIONS=[f"{'.*store.macro' if aggregator else '.*program_store'} VPWR VGND VDD! VSS!",
                                       f"{'.*store.macro' if aggregator else '.*program_store'} VPWR VGND VDDARRAY! VSS!"])
    timing = aggregator and os.environ.get("IHP_AGG_TIMING") == "1"
    local_sram = aggregator and os.environ.get("IHP_AGG_LOCAL_SRAM") == "1"
    if local_sram and not (timing and reset_rebuild and stagger):
        raise ValueError("Local SRAM placement needs the stagger, timing and reset rebuild options")
    if timing:
        # Preserve the two pin-mux boundaries per engine during ABC mapping.
        # Use longer repeater targets so repair doesn't repeatedly split nets
        # forced around a 236.8 um macro. Keep slew/cap and STA checks intact.
        data["VERILOG_DEFINES"] = [*(data.get("VERILOG_DEFINES") or []), "AGG_IHP_BUFFERS"]
        # AREA 3 mapping without pre-placement wire-load estimates. The
        # 30k-to-50k model discontinuity otherwise adds thousands of buffers.
        strategy = Path("agg_area.abc").resolve()
        script = Path(__file__).with_name(strategy.name).read_text()
        if local_sram:
            # Reserve two loads for diodes without changing the signoff limit.
            if script.count("buffer -N 8") != 1:
                raise ValueError("Unexpected aggregator ABC buffer command")
            script = script.replace("buffer -N 8", "buffer -N 6")
        strategy.write_text(script)
        data["SYNTH_ABC_STRATEGY_SCRIPT"] = str(strategy)
        # TT supplies the pads outside this block. Don't let ABC upsize an
        # internal buffer to an IOPadOut cell from the separate pad library.
        data.update(PAD_LIBS={}, DESIGN_REPAIR_MAX_WIRE_LENGTH=720,
                    GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH=480, GRT_ADJUSTMENT=0.12)
    if local_sram:
        data["VERILOG_DEFINES"].append("AGG_LOCAL_SRAM")
        hook = Path("agg_local_sram.tcl")
        hook.write_bytes(Path(__file__).with_name(hook.name).read_bytes())
        # agg13: extra *repair* margin for post-route skew and slow detours.
        # These targets do not alter any liberty, SDC or signoff limits.
        data.update(GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH=340,
                    GRT_RESIZER_HOLD_SLACK_MARGIN=0.20,
                    GRT_DESIGN_REPAIR_MAX_SLEW_PCT=60, GRT_DESIGN_REPAIR_MAX_CAP_PCT=25,
                    DRT_ANTENNA_REPAIR_ITERS=6)
    if aggregator:
        # Magic needs the vendor import settings to interpret hierarchical
        # SRAM contacts, well corners and resistors. Keep full GDS DRC on.
        data["MAGIC_GDS_FLATGLOB"] = sram_magic_patterns(directory.parents[1])
    if aggregator and os.environ.get("IHP_AGG_DRIVE") == "1":
        if not local_sram:
            raise ValueError("Drive repair requires the local SRAM profile")
        # The default cluster of eight can acquire a ninth load when a
        # clock antenna diode is inserted. Leave headroom on the leaves.
        data.update(CTS_SINK_CLUSTERING_SIZE=7)
        for name in ("librelane_plugin_agg_drive.py", "agg_drive.tcl", "agg_repair.tcl"):
            Path(name).write_bytes(Path(__file__).with_name(name).read_bytes())
        data["meta"]["substituting_steps"]["OpenROAD.ResizerTimingPostGRT"] = "Project.AggDrivePostGRT"
    host_rebuild = os.environ.get('IHP_AGG_HOST_REBUILD', '0')
    if host_rebuild not in ('0', '1') or (host_rebuild == '1' and not local_sram):
        raise ValueError('Host tree rebuilding requires the local SRAM profile')
    if host_rebuild == '1':
        # Match the measured host-bus screen explicitly, even if the
        # placement tool changes its current 0.25 default in the future.
        data['PL_WIRE_LENGTH_COEF'] = 0.25
    if reset_rebuild:
        for name in ("librelane_plugin_agg_reset.py", "agg_reset.tcl"):
            payload = Path(__file__).with_name(name).read_bytes()
            if name == 'agg_reset.tcl' and host_rebuild == '1':
                # Freeze the mode in the hashed hook, not the OpenROAD shell.
                payload = b'set ::agg_rebuild_host 1\n' + payload
            Path(name).write_bytes(payload)
        data["meta"]["substituting_steps"]["OpenROAD.RepairDesignPostGPL"] = "Project.RepairResetPostGPL"
    config.write_text(json.dumps(data, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--grid", type=Path)
    args = parser.parse_args()
    if args.grid:
        screen_grid(args.grid)
    else:
        configure()
