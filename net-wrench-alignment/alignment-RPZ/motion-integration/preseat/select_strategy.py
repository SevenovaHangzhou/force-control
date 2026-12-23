"""Offline observer only. No actuator fields, commands or ROS dependencies."""
from dataclasses import dataclass
import json
from pathlib import Path


@dataclass(frozen=True)
class Decision:
    name: str
    label: str
    source: str


def select(request, recipe=None, cfg=None):
    if cfg is None:
        cfg = json.loads(Path(__file__).with_name("policy.json").read_text("utf-8-sig"))
    if cfg != {"schema": "rpz-suction-v3", "default": "OBSERVE_ONLY",
               "strategies": {"OBSERVE_ONLY": {"label": "只读观察"}}}:
        raise ValueError("unsupported or modified policy")
    source = "default"
    for layer, name in (({} if recipe is None else recipe, "recipe"), (request, "request")):
        if not isinstance(layer, dict):
            raise ValueError("expected a mapping")
        if {"pump", "valve", "pump_policy", "valve_trigger"} & layer.keys():
            raise ValueError("actuation fields not supported")
        if "suction_strategy" in layer:
            if layer["suction_strategy"] != "OBSERVE_ONLY":
                raise ValueError("only OBSERVE_ONLY is supported")
            source = name
    return Decision("OBSERVE_ONLY", "只读观察", source)


if __name__ == "__main__":
    print(select({}))
