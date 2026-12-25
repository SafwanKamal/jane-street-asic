"""Selectively upsize long paths before post-GRT legalization and rerouting."""
from pathlib import Path

from librelane.steps import Step
from librelane.steps.openroad import ResizerTimingPostGRT


@Step.factory.register()
class AggDrivePostGRT(ResizerTimingPostGRT):
    id = "Project.AggDrivePostGRT"
    name = "Repair Timing and Strengthen Long Data Paths (Post-Global Routing)"

    def get_script_path(self):
        return str(Path(__file__).with_name("agg_repair.tcl"))
