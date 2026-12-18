"""Replay an existing review, with no ROS graph, live reads or profile writes."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.coverage import TrainingSupport
from la77_net_wrench.startup_zero import initialize


def replay(profile, review):
    bundle = profile / "compensation.json"
    xml = profile / "model.urdf"
    model = Compensator(bundle, xml, xml, backend="numpy")
    TrainingSupport(profile / "coverage.json", model, bundle)
    record = json.loads((review / "review.json").read_text())
    assert record["review_only"] and not record["ring_gaps"]
    assert record["model_sha256"] == model.runtime_model_sha256
    path = review / "raw.npz"
    with np.load(path, allow_pickle=False) as raw:
        stamps, data = raw["stamp_ns"], raw["values"]
        columns = list(raw["columns"])
    assert stamps[0] == record["first_ns"] and stamps[-1] == record["last_ns"]
    assert np.all(np.diff(stamps) > 0) and np.isfinite(data).all()
    # Stub only the transport. Column order, times, and all six channels come from disk.
    with patch("la77_net_wrench.startup_zero.WristSource") as wrist, \
         patch("la77_net_wrench.startup_zero.collect", return_value=(stamps, data)):
        s = wrist.return_value
        s.age_s = 0.2
        s.reader.path, s.reader.inode, s.reader.writer_state = path, path.stat().st_ino, "active"
        s.index = {name: i for i, name in enumerate(columns)}
        s.joint_columns, s.position_columns, s.raw_columns, s.wrist_columns = {}, {}, {}, {}
        for arm, b in model.bundle["sides"].items():
            prefix = b["sensor_name"] + "/"
            s.joint_columns[arm] = [s.index[j+"/position"] for j in b["joint_names"]]
            s.position_columns[arm] = {j: s.index[j+"/position"] for j in model.gravity[arm].names}
            s.wrist_columns[arm] = [s.index[prefix+"sample_counter_raw"]]
            s.raw_columns[arm] = [s.index[prefix+f"channel_{i}_raw"] for i in range(1, 7)]
        initialize(model, bundle, {})
    for arm, expected in record["sides"].items():
        np.testing.assert_allclose(model.models[arm]["bias"], expected["candidate_bias_N_Nm"],
                                   rtol=0., atol=1.e-10)
    print("Both startup biases match independent review")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("profile", type=Path)
    parser.add_argument("review", type=Path)
    args = parser.parse_args()
    replay(args.profile, args.review)
