"""ROS 2 observer. Only private shadow topics, no motor or trajectory clients."""
from collections import deque
from functools import partial
from pathlib import Path
import json
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import WrenchStamped, TransformStamped
from .core import Channel, ARMS, LINEAR, RETURN_LINEAR
from .model import check_model, quaternion


def check_cpu():
    if '/la77admittance.slice/' not in Path('/proc/self/cgroup').read_text():
        raise RuntimeError('CPU27 slice required')
    for task in Path('/proc/self/task').iterdir():
        try:
            if os.sched_getaffinity(int(task.name)) != {27}:
                raise RuntimeError('Wrong CPU affinity on thread '+task.name)
        except ProcessLookupError:
            continue


class Shadow(Node):
    def __init__(self):
        super().__init__('la77_cartesian_shadow')
        self.profile = os.getenv('LA77_SHADOW_PROFILE', 'baseline')
        linear = {'baseline': LINEAR, 'return_100': RETURN_LINEAR}[self.profile]
        self.channels = {s:Channel(s, linear=linear) for s in ARMS}
        self.output = {}
        self.messages = {}
        self.count = dict.fromkeys(ARMS, 0)
        self.received = self.count.copy()
        # Normally 100 observations per 200 ms. Bound storage on a late timer.
        self.age = {s:deque(maxlen=512) for s in ARMS}
        self.age_drops = self.count.copy()
        self.cpu_start = time.process_time_ns()
        self.interval_start = time.monotonic_ns()
        self.health = self.create_publisher(String, '~/status', 2)
        self.create_subscription(DiagnosticArray, '/la77_net_wrench/diagnostics', self.diag, 2)
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        for s, ch in self.channels.items():
            prefix = '/la77_net_wrench/'+s+'/'
            self.output[s] = self.create_publisher(TransformStamped, '~/'+s+'/predicted_delta', qos)
            out = self.messages[s] = TransformStamped()
            out.header.frame_id = s+'_tool0'
            out.child_frame_id = s+'_shadow_target'
            self.create_subscription(WrenchStamped, prefix+'external_wrench', partial(self.wrench, ch), qos)
            for key in ['source_valid', 'coverage_supported']:
                self.create_subscription(Bool, prefix+key, partial(self.flag, ch, key), 1)
            for action in ['activate','freeze','exit','reset']:
                self.create_service(Trigger, '~/'+s+'/'+action, partial(self.change,ch,action))
        self.create_timer(.01, self.watch)
        self.create_timer(.2, self.report)
        self.create_timer(2., check_cpu)
        check_cpu()

    def watch(self):
        for ch in self.channels.values():
            ch.healthy(time.monotonic())

    def diag(self, msg):
        wall = time.time_ns()
        age = wall-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec
        for ch in self.channels.values():
            items = [a for a in msg.status if a.name=='/la77_net_wrench/'+ch.side]
            if len(items)!=1 or not -2000000 <= age <= 2000000000:
                ch.mark('r6', False, time.monotonic())
                continue
            a = items[0]
            ch.diagnostics(a.hardware_id, {kv.key:kv.value for kv in a.values},time.monotonic(),wall)

    def flag(self, ch, key, msg):
        ch.mark(key, msg.data, time.monotonic())

    def change(self, ch, action, req, reply):
        reply.success = ch.command(action, time.monotonic())
        reply.message = 'shadow only '+ch.state+' '+ch.reason
        return reply

    def wrench(self, ch, msg):
        s = ch.side
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        f, m = msg.wrench.force, msg.wrench.torque
        wall = time.time_ns()
        ages = self.age[s]
        if len(ages) == ages.maxlen:
            self.age_drops[s] += 1
        ages.append(wall-stamp)
        self.received[s] += 1
        delta = ch.sample(stamp,wall,time.monotonic(),msg.header.frame_id,(f.x,f.y,f.z,m.x,m.y,m.z))
        if delta is None:
            return
        # Default mutually exclusive callback group; publish converts synchronously.
        out = self.messages[s]
        out.header.stamp = msg.header.stamp
        t, q = out.transform.translation, out.transform.rotation
        t.x,t.y,t.z = delta[:3]
        q.x,q.y,q.z,q.w = quaternion(*delta[3:])
        self.output[s].publish(out)
        self.count[s] += 1

    def report(self):
        now, cpu = time.monotonic_ns(), time.process_time_ns()
        cpu_pct = 100. * (cpu-self.cpu_start) / max(1, now-self.interval_start)
        self.interval_start, self.cpu_start = now, cpu
        data = {}
        for s,ch in self.channels.items():
            ages = sorted(self.age[s])
            self.age[s].clear()
            data[s] = dict(state=ch.state, reason=ch.reason, received=self.received[s],
                           emitted=self.count[s], input_age_p99_ms=ages[int(len(ages)*.99)]*1.e-6 if ages else None,
                           age_window_evictions=self.age_drops[s],
                           flags={k:v[0] for k,v in ch.status.items()}, delta_m_rad=ch.x,
                           ready=ch.ready_since is not None and ch.state=='STANDBY'
                           and time.monotonic()-ch.ready_since>=1. and ch.healthy(time.monotonic()))
        self.health.publish(String(data=json.dumps(dict(shadow_only=True, arms=data, profile=self.profile,
                                                       process_cpu_pct=cpu_pct))))


def main():
    check_cpu()
    check_model(Path.home()/'Robot_sev/runtime/generated/advantech_full-real/robot_description.xml')
    rclpy.init()
    node = Shadow()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
