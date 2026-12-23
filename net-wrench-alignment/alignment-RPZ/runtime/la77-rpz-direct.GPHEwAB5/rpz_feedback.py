"""RPZ session-owned feedback bridge. No net-wrench lease or actuator client."""
from pathlib import Path
import json
import math
import os
import signal
import sys
import tempfile
import time

TOPIC = '/la77_dual/retest/rt_feedback_1khz'
KIND = 'control_msgs/msg/DynamicJointState'
WRITER = 'la77_dual_recorder_1khz'


def inputs(cfg):
    if cfg['feedback_topic'] != TOPIC:
        raise ValueError('Unexpected RPZ feedback topic')
    for side in ('left', 'right'):
        arm = cfg['arms'][side]
        if (arm['joint_names'] != [side+'_joint'+str(i) for i in range(1, 8)]
                or cfg['inputs'][side]['net_wrench'] != '/la77_net_wrench/'+side+'/external_wrench'
                or cfg['inputs'][side]['diagnostics'] != '/la77_net_wrench/diagnostics'
                or cfg['inputs'][side]['sensor_name'] != side+'_wrist_force_sensor'):
            raise ValueError('Unexpected dual A10 binding')


def valid_feedback(m, now):
    t = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
    if not 0 < t <= now or now-t > 30_000_000:
        return False
    rows = {k:dict(zip(v.interface_names, v.values, strict=True))
            for k,v in zip(m.joint_names, m.interface_values, strict=True)}
    if len(rows) != len(m.joint_names) or any(
            len(rows[k]) != len(v.values) for k,v in zip(m.joint_names,m.interface_values)):
        return False
    for side, ring in [('left',18), ('right',26)]:
        w = rows[side+'_wrist_force_sensor']
        c = w['sample_counter_raw']
        if (not 0 <= c <= 4294967295 or c != int(c) or w['status_code_raw'] != 0
                or rows['ethercat_slave_'+str(ring)]['al_state'] != 8):
            return False
        for j in range(1,8):
            if not all(math.isfinite(rows[side+'_joint'+str(j)][k]) for k in ('position','velocity')):
                return False
    return rows['ethercat_master']['link_up']==1 and 0<=rows['ethercat_domain']['process_data_age_ms']<=30


def main():
    import rclpy
    from control_msgs.msg import DynamicJointState
    from rclpy.qos import qos_profile_sensor_data
    op, path = sys.argv[1:]
    cfg = json.loads(Path(path).read_text())
    inputs(cfg)
    if os.sched_getaffinity(0) != {27} or 'la77admittance.slice' not in Path('/proc/self/cgroup').read_text():
        raise RuntimeError('CPU27_REQUIRED')
    if op == 'start':
        here = Path(__file__).resolve().parent
        bridge = here/'bridge_la77_feedback.py'
        if not bridge.exists():
            bridge = here.parents[2]/'net-wrench/integ_wrench_compensation/tools/bridge_la77_feedback.py'
        if not bridge.is_file():
            raise RuntimeError('Install the companion feedback bridge beside this script')
        with tempfile.TemporaryDirectory() as folder:
            args = [str(bridge), '--dual']
            for side in ('left','right'):
                fn = Path(folder)/(side+'.json')
                fn.write_text(json.dumps(dict(joint_names=cfg['arms'][side]['joint_names'],
                                              acceleration_source='velocity_backward_3point')))
                args.extend(['--'+side+'-dynamics',str(fn)])
            import subprocess
            child = subprocess.Popen([sys.executable,'-B',*args])
            def finish(*_):
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
            signal.signal(signal.SIGTERM,finish)
            signal.signal(signal.SIGINT,finish)
            try:
                return child.wait()
            finally:
                finish()
    if op not in ('inspect','ready'):
        raise ValueError('Expected inspect, start or ready')
    rclpy.init()
    n = rclpy.create_node('rpz_feedback_check',enable_rosout=False,start_parameter_services=False)
    stamps = []
    def receive(m):
        if not valid_feedback(m,time.time_ns()):
            stamps.clear()
            return
        t = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
        if stamps and not 0 < t-stamps[-1] <= 30_000_000:
            stamps.clear()
        stamps.append(t)
    try:
        n.create_subscription(DynamicJointState, TOPIC, receive, qos_profile_sensor_data)
        end = time.monotonic() + (2 if op=='inspect' else 5)
        while time.monotonic() < end:
            rclpy.spin_once(n,timeout_sec=.05)
        writers = n.get_publishers_info_by_topic(TOPIC)
        if op=='inspect' and not writers:
            if n.count_subscribers(TOPIC)>1:
                raise RuntimeError('Orphan feedback subscribers')
            print('start')
        elif (len(writers)==1 and writers[0].node_name==WRITER and writers[0].node_namespace=='/'
              and writers[0].topic_type==KIND and len(stamps)>=20
              and 0 <= time.time_ns()-stamps[-1]<=30_000_000):
            print('reuse')
        else:
            raise RuntimeError('Stale, missing, incompatible or ambiguous feedback')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
