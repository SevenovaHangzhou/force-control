"""Local-only integration check for the monitor's --node path with auxiliary topics off."""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

import rclpy
from ipc_contact_loopback import Writer
from la77_net_wrench.shm_reader import ShmReader

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from view_wrench import Wrist, monitor


def test_pairing():
    wrist = Wrist("left")
    now = time.time_ns()
    wrist.valid = time.monotonic()
    wrist.raw.append((now - 1, (0.0,) * 6))
    wrist.net.append((now, (1.0,) * 6))
    assert wrist.pair(now)[2] is None
    wrist.raw.append((now, (0.0,) * 6))
    assert wrist.pair(now)[2] == (1.0,) * 6
    assert wrist.pair(now + 300_000_000) == (0, None, None)
    wrist.validity(SimpleNamespace(data=False))
    assert wrist.pair(now)[2] is None


def smoke(folder, profile):
    binary = (
        Path(os.environ["LA77_BUILD_ROOT"]) / "install/la77_net_wrench/lib/la77_net_wrench/net_wrench"
    )
    xml = profile / "model.urdf"
    bundle = profile / "compensation.json"
    ring = folder / "test.ring"
    writer = Writer(ring, json.loads(bundle.read_text()))
    source = ShmReader(ring)
    config = folder / "stream.json"
    config.write_text('{"strategy":"profile"}')
    args = [binary, "--ros-args"]
    for key, value in {
        "model_path": xml,
        "runtime_urdf_path": xml,
        "bundle_path": bundle,
        "coverage_path": profile / "coverage.json",
        "stream_config": config,
        "shm_segment": ring,
        "source_domain": 199,
        "lease_ttl_ms": 750,
        "publish_rate_hz": 50.0,
    }.items():
        args += ["-p", f"{key}:={value}"]
    node = rclpy.create_node("view_wrench_test")
    node.create_timer(0.001, lambda: writer.emit(time.time_ns(), None))
    try:
        time.sleep(0.3)
        assert node.count_publishers("/la77_net_wrench/diagnostics") == 0
        with subprocess.Popen(args) as server:
            try:
                opts = SimpleNamespace(node=True, once=False, seconds=1.1, hz=2)
                assert monitor(opts, node, source, "/la77_net_wrench", None, None) == 0
            finally:
                server.terminate()
    finally:
        node.destroy_node()
        source.close()
        writer.buf.close()


if __name__ == "__main__":
    if (
        not __debug__
        or os.environ.get("ROS_DOMAIN_ID") != "199"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
    ):
        raise SystemExit("Only for isolated domain 199 with assertions enabled")
    parser = argparse.ArgumentParser()
    parser.add_argument("profile", type=Path)
    test_pairing()
    with tempfile.TemporaryDirectory() as tmp:
        os.environ["ROS_LOG_DIR"] = tmp
        rclpy.init(args=[])
        try:
            smoke(Path(tmp), parser.parse_args().profile)
        finally:
            rclpy.shutdown()
