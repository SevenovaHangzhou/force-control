#!/usr/bin/env python3
"""Archive exactly three fresh, traceable left-LA77 startup-bias records."""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path


def load_candidate(path: Path) -> dict | None:
    try:
        record = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        return None
    required = {
        "kind", "accepted", "checks", "sensor_name", "sensor_frame",
        "generation", "first_stamp_ns", "last_stamp_ns", "samples", "bias", "std",
        "gravity_force_at_capture", "arm_positions",
    }
    if not required.issubset(record) or record["kind"] != "startup_bias" or not record["accepted"]:
        return None
    if len(record["bias"]) != 6 or len(record["std"]) != 6:
        return None
    return record


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--records-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--minimum-samples", type=int, default=50)
    parser.add_argument("--minimum-window-s", type=float, default=0.2)
    args = parser.parse_args()

    accepted: list[tuple[Path, dict]] = []
    for path in args.records_dir.rglob("*.json"):
        record = load_candidate(path)
        if record is None:
            continue
        duration = (int(record["last_stamp_ns"]) - int(record["first_stamp_ns"])) * 1e-9
        checks = record["checks"]
        all_checks = all(checks.get(name) is True for name in
                         ("no_contact", "no_payload", "assembly_unchanged", "preheated"))
        if int(record["samples"]) >= args.minimum_samples and duration >= args.minimum_window_s and all_checks:
            accepted.append((path, record))

    accepted.sort(key=lambda item: int(item[1]["last_stamp_ns"]), reverse=True)
    selected: list[tuple[Path, dict]] = []
    seen_stamps: set[int] = set()
    for item in accepted:
        stamp = int(item[1]["last_stamp_ns"])
        if stamp not in seen_stamps:
            selected.append(item)
            seen_stamps.add(stamp)
        if len(selected) == 3:
            break
    if len(selected) != 3:
        raise SystemExit(f"need three distinct accepted fresh records; found {len(selected)}")
    selected.reverse()

    args.output.mkdir(parents=True, exist_ok=False)
    manifest = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "source_directory_recorded": False,
        "records": [],
    }
    for index, (source, record) in enumerate(selected, start=1):
        destination = args.output / f"left_startup_bias_run{index}.json"
        shutil.copyfile(source, destination)
        manifest["records"].append({
            "file": destination.name,
            "sha256": sha256(destination),
            "generation": record["generation"],
            "samples": record["samples"],
            "first_stamp_ns": record["first_stamp_ns"],
            "last_stamp_ns": record["last_stamp_ns"],
            "window_s": (int(record["last_stamp_ns"]) - int(record["first_stamp_ns"])) * 1e-9,
        })
    (args.output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"archived": 3, "output": str(args.output)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
