"""Use the stock post-placement repair with selective buffer reconstruction."""
from pathlib import Path

from librelane.steps import Step
from librelane.steps.openroad import RepairDesignPostGPL


@Step.factory.register()
class RepairResetPostGPL(RepairDesignPostGPL):
    id = "Project.RepairResetPostGPL"
    name = "Repair Design and Rebuild Selected Trees (Post-Global Placement)"

    def get_script_path(self):
        return str(Path(__file__).with_name("agg_reset.tcl"))

    def prepare_env(self, env, state):
        env = super().prepare_env(env, state)
        # Only this process has the selective remove_buffers wrapper. Do not
        # enable blanket removal in the shared config or any other step.
        env["DESIGN_REPAIR_REMOVE_BUFFERS"] = "1"
        return env
