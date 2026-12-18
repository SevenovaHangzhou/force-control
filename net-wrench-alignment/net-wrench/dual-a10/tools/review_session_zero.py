"""Read-only A10 zero estimate and independent holdout. Never installs a calibration."""

import argparse
import json
import os
import tempfile
from pathlib import Path

import numpy as np
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.source import WristSource
from la77_net_wrench.startup_zero import collect, summarize, require


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("profile", type=Path)
    parser.add_argument("runtime_model", type=Path)
    parser.add_argument("output_parent", type=Path)
    parser.add_argument("--confirmed-unloaded-stationary-warm", required=True, action="store_true")
    args = parser.parse_args()
    domain = int(os.environ["ROS_DOMAIN_ID"])
    profile = args.profile
    model = Compensator(
        profile / "compensation.json", profile / "model.urdf", args.runtime_model, backend="numpy"
    )
    require(
        set(model.bundle["sides"]) == {"left", "right"}
        and all(s["model"]["kind"] == "physical" for s in model.bundle["sides"].values()),
        "Dual A10 required",
    )
    source = WristSource(model, domain=domain, directory="/dev/shm")
    try:
        stamps, data = collect(source)
        summary = {
            "review_only": True,
            "source": source.reader.path.name,
            "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "model_sha256": model.runtime_model_sha256,
            "first_ns": int(stamps[0]),
            "last_ns": int(stamps[-1]),
            "domain": domain,
            "ring_gaps": source.gaps,
            "sides": {s: summarize(model, source, stamps, data, s) for s in ("left", "right")},
        }
        output = Path(tempfile.mkdtemp(prefix="zero-review-", dir=args.output_parent))
        np.savez(output / "raw.npz", columns=np.array(source.required), stamp_ns=stamps, values=data)
        (output / "review.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
        print(output, json.dumps(summary, allow_nan=False))
    finally:
        source.close()


if __name__ == "__main__":
    main()
