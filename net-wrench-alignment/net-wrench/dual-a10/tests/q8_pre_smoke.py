"""Synthetic startup, gated Q8 and ROS publishing, on a local test domain only."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import qos_profile_sensor_data
from rt_control_interfaces.msg import PlcIoState
from std_msgs.msg import Bool
from la77_wrench_interfaces.srv import AcquireStream, StreamLease
from ipc_contact_loopback import Writer, SIDES


def test_local(work, fixture):
    profile = fixture / "a10"
    writer = Writer(work / "runtime-log.synthetic",
                    json.loads((profile / "compensation.json").read_text()))
    peer = rclpy.create_node("q8_precomp_smoke")
    base = "/la77_net_wrench/"
    acq = peer.create_client(AcquireStream, base+"acquire")
    release = peer.create_client(StreamLease, base+"release")
    plc = peer.create_publisher(PlcIoState, "/q8_test/feedback", qos_profile_sensor_data)
    seen = {s: [] for s in SIDES}
    flags = {s: [] for s in SIDES}
    for side in SIDES:
        peer.create_subscription(WrenchStamped,base+side+"/external_wrench",
                                 lambda m, s=side: seen[s].append(m.wrench.force.z),
                                 qos_profile_sensor_data)
        peer.create_subscription(Bool,base+side+"/source_valid",
                                 lambda m,s=side: flags[s].append(m.data),1)
    assert not acq.service_is_ready()
    exe = Path(os.environ['LA77_BUILD_ROOT'])/'install/la77_net_wrench/lib/la77_net_wrench/net_wrench'
    params = dict(bundle_path=profile/'compensation.json', model_path=profile/'model.urdf',
                  runtime_urdf_path=fixture/'robot_description.xml', coverage_path=profile/'coverage.json',
                  source_domain=199,shm_directory=work,startup_zero='true',q8_precompensate='true',
                  stream_config=fixture/'stream.json')
    args = [str(exe),'--ros-args','-r','/plc/io_state:=/q8_test/feedback']
    for k,v in params.items():
        args.extend(['-p',f'{k}:={v}'])
    proc = subprocess.Popen(args)
    tick = time.time_ns()
    feedback = 0
    def spin(duration,mode=None,until=lambda:False):
        nonlocal tick,feedback
        end = time.monotonic()+duration
        while time.monotonic()<end:
            assert proc.poll() is None
            t = time.time_ns()
            while tick <= t:
                for side in SIDES:
                    f = 0. if mode is None else 9. + math.sin(2*math.pi*40*(writer.seq % 1000)/1000)
                    writer.fields[side+'_wrist_force_sensor/channel_3_raw'] = 10.+1e4*f
                writer.emit(tick,None)
                tick += 1000000
            if mode is not None and t>=feedback:
                msg = PlcIoState()
                msg.header.stamp = peer.get_clock().now().to_msg()
                msg.connected = msg.data_fresh = msg.pump_output_valid = True
                msg.left_valve_output_valid = msg.right_valve_output_valid = True
                msg.vacuum_pump_on = bool(mode)
                plc.publish(msg)
                feedback = t+50000000
            rclpy.spin_once(peer,timeout_sec=.00045)
            if until():
                return
    try:
        spin(16,until=acq.service_is_ready)
        assert acq.service_is_ready()
        req = acq.call_async(AcquireStream.Request(client_id='test_q8',side='both'))
        spin(1,until=req.done)
        assert req.done() and req.result().accepted
        spin(.3)
        assert not any(seen.values())
        spin(1.,0)
        assert all(len(seen[s])>250 for s in SIDES), (flags, [len(seen[s]) for s in SIDES])
        off = {s: np.std(seen[s][-250:]) for s in SIDES}
        assert all(off[s]>.6 for s in SIDES)
        spin(2.,1)
        for s in SIDES:
            x = seen[s][-250:]
            assert np.std(x)<.15 and abs(np.mean(x)-9.)<.04 and flags[s][-1]
            print(s,"off/on std",off[s],np.std(x),"mean",np.mean(x))
        spin(.85)
        lengths = [len(seen[s]) for s in SIDES]
        spin(.15)
        assert lengths==[len(seen[s]) for s in SIDES] and not any(flags[s][-1] for s in SIDES)
        spin(.4,0)
        assert all(len(seen[s])>lengths[i]+60 and flags[s][-1] for i,s in enumerate(SIDES))
        done=release.call_async(StreamLease.Request(lease_id=req.result().lease_id))
        spin(.5,0,done.done)
        assert done.done() and done.result().accepted
        after = [len(seen[s]) for s in SIDES]
        spin(.4,0)
        assert all(len(seen[s])>after[i]+60 for i,s in enumerate(SIDES))
        print("PASS resident after release, lease, no PLC, bypass, prefilter, stale PLC, recovery and release")
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        peer.destroy_node()
        writer.buf.close()


if __name__ == '__main__':
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='199':
        raise SystemExit("Requires isolated ROS localhost domain 199")
    fixture_path = Path(sys.argv[1]).resolve()
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory() as tmp:
            test_local(Path(tmp),fixture_path)
    finally:
        rclpy.shutdown()
