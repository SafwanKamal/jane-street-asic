"""Test target `pins`. Called by test/run.py with its helpers."""


def run(simulate, RTL, BUILD, subprocess):
    # Six-port pin router, extension crossbar, gang modes, and formal proof.
    simulate(["src/port_pins.v"], "port-pins", ["test_port_pins"], top="port_pins")
    subprocess.run(["yowasp-yosys", "-q", "-l", "sim_build/port_pins_formal.log",
                    "formal/port_pins.ys"], check=True)
    log = (BUILD / "port_pins_formal.log").read_text()
    if "Import proof for assert:" not in log or "Induction step proven: SUCCESS!" not in log:
        raise SystemExit("port_pins assertions missing or induction incomplete")
