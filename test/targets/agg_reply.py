"""Test target `agg_reply`: exhaustive 256-byte standalone check of reply() on agg_steps.

Verifies that live/steps.py::reply() still produces the exact expected 16-byte
script image and runs the standalone Icarus Verilog bench test/agg_reply_tb.v
against src/agg_steps.v with no agg_transaction wrapper.
"""
from pathlib import Path
import shutil
import subprocess as _subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
TB = "test/agg_reply_tb.v"
DUT = "src/agg_steps.v"
EXPECTED_CODE = bytes.fromhex("545034608005065450073a108700")
EXPECTED_IMAGE = EXPECTED_CODE + b"\x01\x01"


def _tool(name):
    path = shutil.which(name)
    if path:
        return path
    raise SystemExit(f"{name} is not on PATH")


def _check_reply_program():
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from live.steps import reply

    tx = reply()
    if tx.data != EXPECTED_IMAGE:
        raise SystemExit(f"reply() image changed: got {tx.data.hex()}, expected {EXPECTED_IMAGE.hex()}")
    if not (tx.control & 0x20):
        raise SystemExit(f"reply() must enable open_drain (control=0x{tx.control:02x})")
    if tx.descriptor != bytes((0x70, 10, 0, 0)):
        raise SystemExit(f"reply() descriptor changed: {tx.descriptor.hex()}")
    if tx.result_size != 1:
        raise SystemExit(f"reply() result_size changed: {tx.result_size}")


def run(simulate, RTL, BUILD, subprocess):
    _check_reply_program()
    folder = BUILD / "reply"
    folder.mkdir(parents=True, exist_ok=True)
    image = folder / "bench.vvp"
    subprocess.run(
        [_tool("iverilog"), "-g2005", "-Wall", "-Wno-timescale", "-s", "agg_reply_tb",
         "-o", str(image), TB, DUT],
        check=True,
    )
    result = subprocess.run(
        [_tool("vvp"), "-n", str(image)],
        capture_output=True, text=True, timeout=120,
    )
    if result.returncode != 0 or "FAIL " in result.stdout or "PASS bytes=256 " not in result.stdout:
        raise SystemExit(f"agg_reply failed (rc={result.returncode}):\n{result.stdout}{result.stderr}")
    print(result.stdout.strip())


if __name__ == "__main__":
    import os
    os.chdir(ROOT)
    run(None, None, ROOT / "sim_build", _subprocess)
