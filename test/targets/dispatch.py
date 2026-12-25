"""Test target `dispatch`. Called by test/run.py with its helpers."""


def run(simulate, RTL, BUILD, subprocess):
    # Aggregator chunk scheduler + read crossbar: cocotb + SAT induction.
    simulate(["src/dispatch.v"], "dispatch", ["test_dispatch"], top="dispatch")
    subprocess.run(["yowasp-yosys", "-q", "-l", "sim_build/dispatch-proof.log",
                    "formal/dispatch.ys"], check=True)
    log = (BUILD / "dispatch-proof.log").read_text()
    if "Import proof for assert:" not in log or "Induction step proven: SUCCESS!" not in log:
        raise SystemExit("dispatch assertions missing or induction incomplete")
