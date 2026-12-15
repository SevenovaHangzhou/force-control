"""Render the dedicated dual executor and two bridges from the installed profiles."""
from copy import deepcopy
import json
from pathlib import Path
import sys

import yaml


def render(deployment, output, return_policy=None, arm="both"):
    sides = ("left", "right") if arm == "both" else (arm,)
    if arm not in ("left", "right", "both") or (arm != "both" and not return_policy):
        raise ValueError("INVALID_RETURN_ARM")
    active = deployment / "active-model"
    output.mkdir(parents=True, exist_ok=True)
    existing = yaml.safe_load((active / "stream-r2-20.yaml").read_text())
    motion = existing["cartesian_motion"]["ros__parameters"]
    paired = json.loads((active / "pipeline-r2-20.json").read_text())
    paired["model_path"] = str(active / "current-model.urdf")
    paired["auto_start_from_input_switch"] = False
    paired["execution"].update({key: motion[key] for key in ("arm_config", "jog_config", "joint_state_topic")})
    paired["stream"]["max_pair_skew_s"] = 0.025
    if return_policy:
        from admittance_pipeline.return_path import ReturnLimits
        policy = json.loads(Path(return_policy).read_text())
        ReturnLimits(**policy)
        paired["return_to_p"] = policy
    for section in ("arms", "inputs", "suggestion_topics"):
        paired[section] = {}
    for side in sides:
        tag = "-left" if side == "left" else ""
        bridge = json.loads((active / f"pipeline-r2{tag}-20.json").read_text())
        bridge["model_path"] = paired["model_path"]
        bridge["execution"]["enabled"] = False
        bridge["auto_start_from_input_switch"] = False
        bridge["input_switch"]["state_topic"] = f"/rpz_dual_{side}_adapter/input_state"
        for section in ("arms", "inputs"):
            paired[section][side] = deepcopy(bridge[section][side])
        paired["suggestion_topics"][side] = f"/rpz_dual_{side}_adapter/{side}/suggestion"
        (output / f"{side}-bridge.json").write_text(json.dumps(bridge, indent=2))
    (output / "dual-execution.json").write_text(json.dumps(paired, indent=2))


if __name__ == "__main__":
    render(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), *sys.argv[3:])
