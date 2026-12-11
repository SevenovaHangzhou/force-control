from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
FIELD_TOOLS = ROOT / "field_tools"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(FIELD_TOOLS))

from block_reference import BLOCK_SIZE, Cycle, make_block  # noqa: E402
from verify_static_capture import verify  # noqa: E402


def cycle(index: int) -> Cycle:
    torque = [math.nan] * 14
    torque[9:13] = [index + 1.0, 2 * index + 1.0, 3 * index + 1.0, 4 * index + 1.0]
    if index == 3:
        torque[10] = math.nan
    return Cycle(
        stamp_ns=1_000_000 * (index + 1),
        position_rad=tuple(index + joint / 100.0 for joint in range(14)),
        torque_raw=tuple(torque),
        wrench=(tuple(float(index + axis) for axis in range(6)), tuple(float(2 * index + axis) for axis in range(6))),
        temperature_c=tuple(20.0 + joint for joint in range(14)),
    )


def test_block_mean_counts_position_and_stamp():
    rows = [cycle(index) for index in range(BLOCK_SIZE)]
    block = make_block(rows)
    assert block["stamp"] == rows[-1].stamp_ns
    assert block["position_rad"] == list(rows[-1].position_rad)
    assert block["valid_samples"][9:13] == [20, 19, 20, 20]
    assert block["torque_raw_mean"][9] == 10.5
    expected_j4 = np.mean([2 * index + 1 for index in range(20) if index != 3])
    assert math.isclose(block["torque_raw_mean"][10], expected_j4)
    assert block["wrench_valid_samples"] == [20, 20]


def test_block_rejects_non_monotonic_stamp():
    rows = [cycle(index) for index in range(BLOCK_SIZE)]
    rows[5] = Cycle(rows[4].stamp_ns, rows[5].position_rad, rows[5].torque_raw,
                    rows[5].wrench, rows[5].temperature_c)
    try:
        make_block(rows)
    except ValueError as error:
        assert "strictly monotonic" in str(error)
    else:
        raise AssertionError("non-monotonic timestamps accepted")


def test_synthetic_generation_validation_and_analysis(tmp_path: Path):
    env = None
    subprocess.run([sys.executable, str(TOOLS / "generate_synthetic_capture.py"),
                    "--output", str(tmp_path), "--seconds", "4"], check=True, env=env)
    checked = subprocess.run([sys.executable, str(TOOLS / "validate_blocks.py"),
                              str(tmp_path / "synthetic_raw.csv"), str(tmp_path / "synthetic_blocks.jsonl")],
                             check=True, capture_output=True, text=True)
    assert json.loads(checked.stdout)["passed"] is True
    output = tmp_path / "analysis"
    subprocess.run([sys.executable, str(TOOLS / "analyze_static_capture.py"),
                    str(tmp_path / "synthetic_raw.csv"), "--output", str(output),
                    "--sync-csv", str(tmp_path / "synthetic_sync.csv")], check=True)
    report = json.loads((output / "analysis.json").read_text(encoding="utf-8"))
    assert 999.9 < report["runs"][0]["sampling_rate_hz"] < 1000.1
    assert set(report["s0_block_average_pass_by_torque_channel"]) == {
        f"left_j{joint}_torque_raw" for joint in range(3, 7)}
    assert (output / "channel_metrics.csv").is_file()
    assert (output / "torque_trace_and_psd.png").stat().st_size > 1000
    assert report["torque_wrench_timestamp_sync"]["pass_le_2ms"] is True


def test_left_startup_script_defaults_to_live_capture_and_requires_confirmation():
    text = (ROOT / "step2_left_bias_patch" / "patched" / "start-left-net.sh").read_text(encoding="utf-8")
    assert 'mode="${1:---capture-live}"' in text
    assert 'LA77_NO_CONTACT_CONFIRMED' in text
    assert 'retain_bias_on_stream_reset:=false' in text
    assert '--use-recorded-bias' in text
    live_section, fallback = text.split('--use-recorded-bias)', 1)
    assert 'left_bias_record:=""' in live_section
    assert 'left-a10-startup-bias.json' in fallback


def test_message_contract_contains_required_fields():
    text = (ROOT / "rt_patch" / "joint_torque_block_interfaces" / "msg" / "JointTorqueBlock.msg").read_text()
    for field in ("stamp", "producer_instance_id", "joint_names", "position_rad", "torque_raw_mean",
                  "valid_samples", "samples_per_block", "wrench_mean", "wrench_valid_samples", "temperature_c"):
        assert field in text


def test_bias_patch_extends_window_and_diagnostics():
    backend = (ROOT / "step2_left_bias_patch" / "patched" / "src" / "integ_wrench_compensation" /
               "src" / "backend.cpp").read_text(encoding="utf-8")
    assert "kStartupQuickCaptureNs = 200000000LL" in backend
    assert "kStartupQuickMinSamples = 50" in backend
    for key in ("bias_source", "bias_capture_stamp_ns", "bias_capture_generation",
                "bias_capture_samples", "bias_capture_std_N_Nm"):
        assert key in backend


def test_archive_bias_triplicate_requires_traceable_fresh_records(tmp_path: Path):
    records = tmp_path / "records"
    records.mkdir()
    for index in range(3):
        first = 1_000_000_000 + index * 1_000_000_000
        record = {
            "kind": "startup_bias",
            "accepted": True,
            "checks": {"no_contact": True, "no_payload": True,
                       "assembly_unchanged": True, "preheated": True},
            "sensor_name": "left_wrist_force_sensor",
            "sensor_frame": "left_ft_sensor_link",
            "generation": index + 1,
            "first_stamp_ns": first,
            "last_stamp_ns": first + 200_000_000,
            "samples": 201,
            "bias": [float(index)] * 6,
            "std": [0.01] * 6,
            "gravity_force_at_capture": [0.0, 0.0, 0.0],
            "arm_positions": [0.0] * 7,
        }
        (records / f"record-{index}.json").write_text(json.dumps(record), encoding="utf-8")
    output = tmp_path / "archive"
    subprocess.run([sys.executable, str(FIELD_TOOLS / "archive_bias_triplicate.py"),
                    "--records-dir", str(records), "--output", str(output)], check=True)
    manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
    assert len(manifest["records"]) == 3
    assert all(row["samples"] == 201 for row in manifest["records"])
    assert all(len(row["sha256"]) == 64 for row in manifest["records"])


def test_static_capture_integrity_fails_closed_on_partial_file(tmp_path: Path):
    path = tmp_path / "partial.csv"
    fields = ["stamp_ns", *(f"left_j{joint}_position_count" for joint in range(3, 7)),
              *(f"left_j{joint}_torque_raw" for joint in range(3, 7)),
              *(f"left_la77_{axis}_raw" for axis in ("fx", "fy", "fz", "tx", "ty", "tz"))]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerow({name: (1_000_000 if name == "stamp_ns" else 0.0) for name in fields})
    report = verify(path)
    assert report["passed"] is False
    assert report["checks"]["rows_exactly_120000"] is False
