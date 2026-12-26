"""Offline IPC acceptance test. Only ROS 2 localhost domain 199; never writes a Motion service."""

import argparse
import hashlib
import json
import mmap
import os
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.contact import RUNNING
from la77_net_wrench.shm_reader import HEADER, MAGIC, SLOT_HEAD, U64, VERSION
from la77_wrench_interfaces.msg import ContactStatus
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))
from motion_contact_receiver import MotionContactReceiver

SIDES = ("left", "right")


class Writer:
    def __init__(self, path, spec):
        self.fields = {
            "ethercat_master/link_up": 1.0,
            "ethercat_master/slaves_responding": 27.0,
            "ethercat_domain/process_data_age_ms": 0.0,
            "updown/position": 0.0,
        }
        for binding in spec["sides"].values():
            for joint in binding["joint_names"]:
                self.fields[joint + "/position"] = self.fields[joint + "/velocity"] = 0.0
            self.fields[f"ethercat_slave_{binding['ring_position']}/al_state"] = 8.0
            prefix = binding["sensor_name"] + "/"
            for i in range(6):
                self.fields[prefix + f"channel_{i + 1}_raw"] = 10.0
            self.fields[prefix + "status_code_raw"] = self.fields[prefix + "sample_counter_raw"] = 0.0
        self.pack = struct.Struct(f"<{len(self.fields)}d")
        self.header = 320 + 64 * len(self.fields)
        self.stride = SLOT_HEAD.size + self.pack.size
        with path.open("w+b") as f:
            f.truncate(self.header + 256 * self.stride)
            self.buf = mmap.mmap(f.fileno(), 0)
        HEADER.pack_into(
            self.buf,
            0,
            MAGIC,
            VERSION,
            self.header,
            256,
            self.stride,
            len(self.fields),
            1,
            os.getpid(),
            0,
            0,
        )
        struct.pack_into("<128s", self.buf, 192, b"ROS_DOMAIN_ID=199")
        for i, key in enumerate(self.fields):
            struct.pack_into("<56sIB", self.buf, 320 + i * 64, key.encode(), 24 + i * 8, 1)
        self.seq = 0

    def emit(self, stamp, freeze):
        for s in SIDES:
            if s == freeze:
                continue
            self.fields[s + "_wrist_force_sensor/sample_counter_raw"] = self.seq // 2 * 2
        self.commit(stamp)

    def commit(self, stamp):
        self.seq += 1
        off = self.header + self.seq % 256 * self.stride
        U64.pack_into(self.buf, off, 2**64 - 1)
        self.pack.pack_into(self.buf, off + 24, *self.fields.values())
        SLOT_HEAD.pack_into(self.buf, off, self.seq, stamp, 1000000)
        U64.pack_into(self.buf, 64, self.seq)


def review_data(path, profile, tmp, writer):
    """Use only the withheld time window. Never write a site profile."""
    summary = json.loads((path / "review.json").read_text())
    source = profile / "compensation.json"
    spec = json.loads(source.read_text())
    support = json.loads((profile / "coverage.json").read_text())
    assert summary["review_only"] and summary["ring_gaps"] == 0
    assert spec["model_sha256"] == summary["model_sha256"] == support["model_sha256"]
    assert support["bundle_sha256"] == hashlib.sha256(source.read_bytes()).hexdigest()
    for side in SIDES:
        bias = summary["sides"][side]["candidate_bias_N_Nm"]
        assert len(bias) == 6 and np.isfinite(bias).all()
        spec["sides"][side]["model"]["physical"]["bias"] = bias
    spec["assembly_id"] = "offline-review-only"
    spec.pop("session_zero", None)
    bundle = tmp / "offline.json"
    bundle.write_text(json.dumps(spec, allow_nan=False))
    support["bundle_sha256"] = hashlib.sha256(bundle.read_bytes()).hexdigest()
    coverage = tmp / "offline-coverage.json"
    coverage.write_text(json.dumps(support, allow_nan=False))
    with np.load(path / "raw.npz", allow_pickle=False) as raw:
        names = list(raw["columns"])
        stamp = raw["stamp_ns"]
        assert stamp[0] == summary["first_ns"] and stamp[-1] == summary["last_ns"]
        assert np.all(np.diff(stamp) > 0)
        delta = stamp - stamp[0]
        # 0.5 s of post-fit recording for lease startup, then 3 s of holdout.
        mask = (delta >= 4_500_000_000) & (delta < 8_000_000_000)
        rows = raw["values"][mask][:, [names.index(key) for key in writer.fields]]
        assert len(rows) > 5400 and np.isfinite(rows).all()
    return bundle, coverage, rows, int(np.count_nonzero(delta[mask] < 5_000_000_000))


def run(root, profile, binary, tmp, review=None):
    # Historical profile is used solely to synthesize raw counts for this file.
    contact = yaml.safe_load((root / "contact.yaml").read_text())
    cfg = contact["/la77_contact_detector"]["ros__parameters"]
    assert cfg["side_threshold_n"] == cfg["top_threshold_n"] == 10.0
    assert cfg["arm"] == "both" and cfg["mode"] == "auto" and cfg["direction_check"]
    assert (
        cfg["motion_node"] == "/alfa_curobo_motion" and cfg["status_topic"] == "/motion/contact/status"
    )
    (tmp / "contact.yaml").write_text(yaml.safe_dump(contact))
    bundle, xml = profile / "compensation.json", profile / "model.urdf"
    model = Compensator(bundle, xml, xml, backend="numpy")
    ring = tmp / "runtime-log.sim.runtime_log_recorder"
    writer = Writer(ring, model.bundle)
    coverage = profile / "coverage.json"
    if review is not None:
        bundle, coverage, rows, warmup = review_data(review, profile, tmp, writer)

    def force(side, x, z):
        chain = model.gravity[side]
        pos = {k: np.zeros(1) for k in chain.names}
        load = model.predict(side, chain.gravity(pos), np.zeros((1, 7)))[0]
        # Synthetic force in each local wrist frame.
        raw = np.rint((load + np.array([x, 0., z, 0., 0., 0.])) * 10000)
        for i, count in enumerate(raw, 1):
            writer.fields[f"{side}_wrist_force_sensor/channel_{i}_raw"] = count

    motion = rclpy.create_node("alfa_curobo_motion", use_global_arguments=False)
    if motion.context.get_domain_id() != 199:
        raise RuntimeError("Isolated domain only")
    motion.declare_parameter(RUNNING, False)
    receiver = MotionContactReceiver(motion, timeout_s=0.15)  # Test only
    statuses, diag = [], []
    motion.create_subscription(DiagnosticArray, "/la77_net_wrench/diagnostics", diag.append, 4)

    # Only the local mock changes its own parameter. No SetParameters client.
    def gate(value):
        result = motion.set_parameters_atomically([Parameter(RUNNING, value=value)])
        assert result.successful
        receiver.set_running(value)
        if not value:
            assert receiver.read() == (None, None)

    children = []
    freeze = None

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            for proc in children:
                if proc.poll() is not None:
                    raise RuntimeError("Premature exit " + str(proc.args[0]))
            rclpy.spin_once(motion, timeout_sec=0.002)

    def state(msg):
        return tuple(
            getattr(msg, s + "_success") if getattr(msg, s + "_valid") else None for s in SIDES
        )

    def check(expected):
        assert statuses and state(statuses[-1][1]) == expected, (expected, statuses[-1:])
        seen = receiver.read()
        assert seen == expected and seen.both == all(expected), (seen, expected)
        last = statuses[-1][1]
        for s, value in zip(SIDES, expected):
            assert (getattr(last, s + "_stamp_ns") > 0) == (value is not None)

    def leases():
        return [
            int({v.key: v.value for v in entry.values}["active_leases"]) for entry in diag[-1].status
        ]

    paths = {
        "bundle_path": bundle,
        "model_path": xml,
        "runtime_urdf_path": xml,
        "coverage_path": coverage,
        "shm_segment": ring,
        "shm_directory": tmp,
        "source_domain": 199,
        "lease_ttl_ms": 600,
        "stream_config": tmp / "stream.json",
        "poll_period_s": 0.002,
    }
    (tmp / "stream.json").write_text('{"strategy":"profile"}')
    args = [binary / "net_wrench", "--ros-args"]
    for key, value in paths.items():
        args.extend(["-p", key + ":=" + str(value)])
    try:
        force("left", 0, 9)
        force("right", 0, -11)
        timer = motion.create_timer(0.001, lambda: writer.emit(time.time_ns(), freeze))
        spin(0.3)
        if motion.count_publishers(cfg["status_topic"]) or motion.count_publishers(
            "/la77_net_wrench/diagnostics"
        ):
            raise RuntimeError("Test domain is busy")
        probe = Path(__file__).resolve().parents[1] / "tools/check_contact_graph.py"
        with (
            tempfile.TemporaryFile() as log,
            subprocess.Popen(
                [sys.executable, "-B", probe, "--samples", "1"], stdout=log, stderr=subprocess.STDOUT
            ) as proc,
        ):
            deadline = time.monotonic() + 6
            while proc.poll() is None and time.monotonic() < deadline:
                spin(0.02)
            if proc.poll() is None:
                proc.kill()
                raise RuntimeError("Graph probe did not return")
            log.seek(0)
            audit = log.read().decode()
            assert proc.returncode == 0 and RUNNING + " False" in audit, audit
            assert "/motion/contact/status publishers 0 subscribers 1" in audit, audit
            assert "sub /alfa_curobo_motion la77_wrench_interfaces/msg/ContactStatus" in audit, audit
            print("Idle graph probe detected the permanent subscriber with no publisher OK")
        motion.create_subscription(
            ContactStatus, cfg["status_topic"], lambda m: statuses.append((time.monotonic(), m)), 1
        )
        children.append(subprocess.Popen(args))
        children.append(
            subprocess.Popen(
                [binary / "contact_detector", "--ros-args", "--params-file", tmp / "contact.yaml"]
            )
        )
        spin(2.0)
        assert not statuses and diag and leases() == [0, 0]
        if review is not None:
            timer.cancel()
            forces = {s: [] for s in SIDES}
            for side in SIDES:
                motion.create_subscription(
                    Vector3Stamped,
                    "/la77_net_wrench/" + side + "/force_base",
                    lambda m, s=side: forces[s].append((m.vector.x, m.vector.y, m.vector.z)),
                    qos_profile_sensor_data,
                )
            index = 0

            def tick():
                nonlocal index
                if index < len(rows):
                    writer.fields.update(zip(writer.fields, rows[index], strict=True))
                    writer.commit(time.time_ns())
                    index += 1

            motion.create_timer(0.001, tick)
            gate(True)
            deadline = time.monotonic() + 8
            while index < warmup and time.monotonic() < deadline:
                rclpy.spin_once(motion, timeout_sec=0.003)
            check((False, False))
            assert index == warmup, index
            start = len(statuses)
            for values in forces.values():
                values.clear()
            while index < len(rows) and time.monotonic() < deadline:
                rclpy.spin_once(motion, timeout_sec=0.003)
            assert index == len(rows)
            check((False, False))
            frames = statuses[start:]
            invalid = sum(None in state(s) for t, s in frames)
            successes = sum(any(state(s)) for t, s in frames)
            print(
                "Holdout replay: rows",
                index - warmup,
                "status frames",
                len(frames),
                "invalid",
                invalid,
                "contact",
                successes,
            )
            assert frames and not invalid and not successes and leases() == [1, 1]
            for side, values in forces.items():
                norms = np.linalg.norm(values, axis=1)
                print(
                    side,
                    len(values),
                    "force_base RMS N",
                    round(float(np.sqrt(np.mean(norms**2))), 4),
                    "peak N",
                    round(float(norms.max()), 4),
                )
            gate(False)
            spin(1.2)
            check((None, None))
            assert leases() == [0, 0]
            print("Holdout replay PASS")
            return
        start = time.monotonic()
        gate(True)
        spin(0.65)
        check((False, True))
        first = next(t for t, s in statuses if state(s) == (False, True))
        print("IDLE -> ON: first valid ms", round(1000 * (first - start), 2))
        force("left", 0, -11)
        force("right", 14, -2)
        spin(0.23)
        check((True, False))
        force("right", 0, -11)
        spin(0.22)
        check((True, True))
        count = len(statuses)
        steady = time.monotonic()
        spin(1.1)
        reports = statuses[count:]
        assert len(reports) > 2 and leases() == [1, 1]
        assert all(state(s) == (True, True) for _, s in reports), "Unexpected invalid steady frame"
        check((True, True))
        print(
            "steady Hz",
            round(len(reports) / (time.monotonic() - steady), 2),
            "active leases",
            leases(),
            "frames",
            len(reports),
            "invalid",
            sum(state(s) != (True, True) for t, s in reports),
        )
        freeze = "left"
        spin(0.13)
        check((None, True))
        freeze = None
        force("left", 0, 0)
        force("right", 0, 0)
        spin(0.22)
        check((False, False))
        print("all 4 results, sensor timeout on left and recovery OK")
        stop = time.monotonic()
        gate(False)
        spin(0.16)
        check((None, None))
        size = len(statuses)
        delay = 1000 * (statuses[-1][0] - stop)
        spin(1.1)
        assert len(statuses) == size and leases() == [0, 0]
        print("OFF: clear ms", round(delay, 2), "idle leases", leases(), "silence OK")
        force("left", 0, -11)
        gate(True)
        spin(0.5)
        check((True, False))
        # No callbacks: an expired observation must never remain successful.
        time.sleep(0.18)
        assert receiver.read() == (None, None)
        spin(0.5)
        check((True, False))
        print("Motion receiver timeout, recovery and gate reset OK")
        gate(False)
        spin(0.22)
        check((None, None))
        print("re-arm OK, IPC loopback PASS")
    finally:
        for p in reversed(children):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
        motion.destroy_node()
        writer.buf.close()


if __name__ == "__main__":
    if (
        os.environ.get("ROS_DOMAIN_ID") != "199"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or not __debug__
    ):
        raise SystemExit("Requires localhost domain 199 with assertions enabled")
    p = argparse.ArgumentParser()
    p.add_argument("profile", type=Path)
    p.add_argument(
        "--review", type=Path, help="Optional review_session_zero directory for offline replay"
    )
    p.add_argument("--root", type=Path, default=Path.cwd())
    arg = p.parse_args()
    binary = Path(os.environ["LA77_BUILD_ROOT"]) / "install/la77_net_wrench/lib/la77_net_wrench"
    with tempfile.TemporaryDirectory() as folder:
        os.environ["ROS_LOG_DIR"] = str(Path(folder) / "log")
        rclpy.init(args=[])
        try:
            run(arg.root, arg.profile, binary, Path(folder), arg.review)
        finally:
            rclpy.shutdown()
