#!/usr/bin/env python3
"""Read-only matching of a current pose to an offline RPZ approach template.

The matcher selects a previously collision-checked template. It never sends a
trajectory, changes a lease, enables a bridge, or overrides a runtime scene
check. A non-zero exit means the caller must perform a full online collision
check or stop.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path,
                        default=Path(__file__).with_name("approach_templates.json"))
    parser.add_argument("--side", required=True, choices=("left", "right"))
    parser.add_argument("--suction-mode", required=True, choices=("top", "side"))
    parser.add_argument("--tool-version", required=True)
    parser.add_argument("--suction-cups", required=True, type=int)
    parser.add_argument("--model-sha256", required=True)
    parser.add_argument("--q", required=True, nargs=7, type=float,
                        metavar=("J1", "J2", "J3", "J4", "J5", "J6", "J7"))
    return parser.parse_args()


def match(args: argparse.Namespace, manifest: dict) -> dict:
    if manifest.get("schema") != "la77.rpz.approach_templates.v1":
        return {"matched": False, "reason": "UNSUPPORTED_MANIFEST"}
    candidates = []
    for item in manifest.get("templates", []):
        if item.get("side") != args.side or item.get("suction_mode") != args.suction_mode:
            continue
        if item.get("tool_version") != args.tool_version:
            continue
        if int(item.get("suction_cups", -1)) != args.suction_cups:
            continue
        if item.get("model_sha256") != args.model_sha256:
            continue
        if not item.get("collision_verified", False):
            continue
        q0 = item.get("start_q_rad")
        if not isinstance(q0, list) or len(q0) != 7:
            continue
        tol = float(item.get("start_tolerance_rad", 0.0))
        distance = max(abs(float(a) - float(b)) for a, b in zip(args.q, q0))
        if distance <= tol:
            candidates.append((distance, item))
    if not candidates:
        return {
            "matched": False,
            "reason": "NO_VERIFIED_TEMPLATE",
            "action": "FULL_ONLINE_COLLISION_CHECK_REQUIRED",
        }
    distance, item = min(candidates, key=lambda x: x[0])
    return {
        "matched": True,
        "template_id": item["id"],
        "profile": item["profile"],
        "pose_distance_rad": distance,
        "collision_verified": True,
        "runtime_scene_check_required": bool(item.get("runtime_scene_check_required", True)),
        "verification": item.get("verification", {}),
        "action": "RUN_RUNTIME_SCENE_CHECK_THEN_REUSE_TEMPLATE",
    }


def main() -> int:
    args = parse_args()
    try:
        manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        print(json.dumps({"matched": False, "reason": "MANIFEST_ERROR", "detail": str(exc)}))
        return 2
    result = match(args, manifest)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result.get("matched") else 2


if __name__ == "__main__":
    raise SystemExit(main())
