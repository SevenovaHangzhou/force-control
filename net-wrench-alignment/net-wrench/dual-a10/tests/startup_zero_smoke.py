"""Installed-node test, only synthetic Runtime-LOG and ROS 2 localhost domain 199."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import qos_profile_sensor_data
from la77_wrench_interfaces.srv import AcquireStream, StreamLease
from ipc_contact_loopback import Writer, SIDES


def run(root, profile, backend):
    for name in ("compensation.json", "coverage.json", "model.urdf"):
        shutil.copyfile(profile / name, root / name)
    spec = json.loads((root / "compensation.json").read_text())
    ring = root / "runtime-log.synthetic"
    writer = Writer(ring, spec)
    for side in SIDES:
        b = spec["sides"][side]
        # Synthetic fixtures may only carry the physical model and training support.
        (root / (side+"-calibration.json")).write_text(json.dumps(dict(
            tool_version="A10", sensor_serial=b["sensor_serial"], sensor_frame=b["sensor_frame"],
            runtime_urdf_sha256=spec["model_sha256"], limits=dict(force_N=5., torque_Nm=1.))))
        for i in range(1, 7):
            writer.fields[f"{side}_wrist_force_sensor/channel_{i}_raw"] = (i+15)*10000.

    peer = rclpy.create_node("startup_zero_test")
    base = "/la77_net_wrench/"
    acquire = peer.create_client(AcquireStream, base+"acquire")
    release = peer.create_client(StreamLease, base+"release")
    data = {s: [] for s in SIDES}
    diagnostics = []
    peer.create_subscription(DiagnosticArray, base+"diagnostics", diagnostics.append, 10)
    def state():
        if not diagnostics:
            return {}
        return {v.key:v.value for v in diagnostics[-1].status[0].values}
    for side in SIDES:
        peer.create_subscription(WrenchStamped, base+side+"/external_wrench",
                                 lambda m, s=side: data[s].append(m.wrench), qos_profile_sensor_data)
    exe = "net_wrench" if backend == "native" else "net_wrench_python"
    binary = Path(os.environ["LA77_BUILD_ROOT"]) / "install/la77_net_wrench/lib/la77_net_wrench" / exe
    args = [str(binary), "--ros-args"]
    params = dict(bundle_path=root/"compensation.json", model_path=root/"model.urdf",
                  runtime_urdf_path=root/"model.urdf", coverage_path=root/"coverage.json",
                  source_domain=199, shm_directory=root, shm_segment=root/"previous-boot",
                  startup_zero="true", compute_backend=backend)
    for k, v in params.items():
        args += ["-p", f"{k}:={v}"]
    assert not acquire.service_is_ready()
    ring.rename(root/"offline")
    # Creation may be observed before the writer has finished the header.
    ring.write_bytes(b"RTLOGSHM")
    proc = subprocess.Popen(args)
    tick = time.time_ns()

    def pump(seconds, until=lambda: False, writing=True):
        nonlocal tick
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert proc.poll() is None
            now = time.time_ns()
            if not writing:
                tick = now
            while writing and tick <= now:
                writer.emit(tick, None)
                tick += 1_000_000
            rclpy.spin_once(peer, timeout_sec=.001)
            if until():
                return

    def call(service, req):
        f = service.call_async(req)
        pump(2., f.done)
        assert f.done()
        return f.result()

    req = AcquireStream.Request(client_id="fixture", side="both")
    try:
        pump(3., lambda: state().get('startup_state') == 'WAIT_RUNTIME_LOG')
        assert state().get('startup_state') == 'WAIT_RUNTIME_LOG', state()
        assert not acquire.service_is_ready() and not any(data.values())
        (root/"offline").rename(ring)
        print(backend, 'waiting for late writer PASS')
        # The production startup-zero window is 8 seconds. Keep the first
        # assertion inside that window, then wait for the remaining margin.
        pump(5., acquire.service_is_ready)
        assert not acquire.service_is_ready() and not any(data.values())
        pump(6., acquire.service_is_ready)
        assert acquire.service_is_ready()
        if backend == "native":
            pump(.35)
            assert all(data.values()), "resident stream did not start"
        else:
            assert not any(data.values())
        for i in range(2):
            lease = call(acquire, req)
            assert lease.accepted, lease.reason
            pump(.35)
            for side in SIDES:
                assert data[side]
                w = data[side][-1]
                z = -9. if i and side == "right" else 0.
                assert abs(w.force.z-z) < 1.e-7, w
                assert max(abs(v) for v in (w.force.x, w.force.y, w.torque.x,
                                            w.torque.y, w.torque.z)) < 1.e-7
            assert call(release, StreamLease.Request(lease_id=lease.lease_id)).accepted
            writer.fields["right_wrist_force_sensor/channel_3_raw"] -= 90000.
        old = call(acquire, req)
        assert old.accepted
        pump(.2)
        pump(1.5, writing=False)
        assert not acquire.service_is_ready()
        last = len(data["right"])
        pump(2., acquire.service_is_ready)
        assert acquire.service_is_ready()
        if backend == "native":
            pump(.2)
            assert len(data["right"]) > last
        else:
            assert len(data["right"]) == last
        assert not call(release, StreamLease.Request(lease_id=old.lease_id)).accepted
        old = call(acquire, req)
        assert old.accepted
        pump(.4)
        assert abs(data["right"][-1].force.z + 18.) < 1.e-7
        print(backend, 'same writer recovered with original bias, old lease invalid PASS')
        writer.buf.close()
        ring.rename(root/"old-ring")
        writer = Writer(ring, spec)
        pump(2., lambda: state().get('startup_state')=='ZEROING')
        assert not acquire.service_is_ready() and state().get('startup_state')=='ZEROING', state()
        assert not call(release, StreamLease.Request(lease_id=old.lease_id)).accepted
        last = len(data['right'])
        pump(5., acquire.service_is_ready)
        assert not acquire.service_is_ready() and len(data['right']) == last
        pump(6., acquire.service_is_ready)
        assert acquire.service_is_ready()
        if backend == "native":
            pump(.2)
            assert len(data["right"]) > last
        else:
            assert len(data["right"]) == last
        assert call(acquire, req).accepted
        pump(1.2)
        assert state()['zero_sessions']=='2' and len(data['right']) > last
        assert abs(data['right'][-1].force.z) < 1.e-7
        print(backend, 'writer replaced, fresh dual zero, service restored PASS')
    finally:
        proc.terminate()
        proc.wait(timeout=3)
        peer.destroy_node()
        writer.buf.close()


if __name__ == "__main__":
    if not __debug__ or os.getenv("ROS_DOMAIN_ID") != "199" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Requires localhost domain 199 and assertions")
    parser = argparse.ArgumentParser()
    parser.add_argument("profile", type=Path)
    parser.add_argument("--backend", choices=("native", "numpy"), default="native")
    opt = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        os.environ["ROS_LOG_DIR"] = tmp
        rclpy.init(args=[])
        try:
            run(Path(tmp), opt.profile, opt.backend)
        finally:
            rclpy.try_shutdown()
