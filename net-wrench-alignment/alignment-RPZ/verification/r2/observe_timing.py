"""Bounded, read-only CPU27 timing capture. No service or command clients."""
import argparse
from collections import deque
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String


class Summary:
    def __init__(self):
        self.samples = {}
        self.high = {}
        self.sessions = {}
        self.resets = set()
        self.errors = 0
        self.live = set()

    def sample(self, name, value):
        if value is None:
            return
        x = float(value)
        if math.isfinite(x):
            if name not in self.samples:
                self.samples[name] = deque(maxlen=16384)
            self.samples[name].append(x)

    def counter(self, name, value):
        if value is None:
            return
        x = int(value)
        if name in self.high:
            start, prev = self.high[name]
            if x < prev:
                self.resets.add(name)
            self.high[name] = start, x
        else:
            self.high[name] = x, x

    def diag(self, prefix, msg):
        for row in msg.status:
            data = {v.key: v.value for v in row.values}
            if prefix == 'net':
                if row.name not in ('/la77_net_wrench/left', '/la77_net_wrench/right'):
                    continue
                label = 'net.' + row.name.rsplit('/', 1)[1]
                for key in ('max_net_age_ms', 'max_poll_us', 'max_poll_gap_us', 'process_cpu_pct'):
                    self.sample(label+'.'+key, data.get(key))
                for key in ('poll_overruns', 'missed_poll_periods', 'ring_gaps', 'published'):
                    self.counter(label+'.'+key, data.get(key))
            else:
                if data.get('phase') in ('SEARCHING','ALIGNING','ALIGNED_CANDIDATE'):
                    self.live.add(prefix)
                    for key in ('tick_gap_us', 'last_tick_work_us'):
                        self.sample(prefix+'.'+key, data.get(key))
                    if int(data.get('source_stamp_ns', 0)) > 0:
                        stamp = msg.header.stamp
                        self.sample(prefix+'.source_age_ms',
                                    (stamp.sec*10**9 + stamp.nanosec - int(data['source_stamp_ns']))/1e6)
                for key in ('tick_overruns', 'tick_missed_periods'):
                    self.counter(prefix+'.'+key, data.get(key))

    def state(self, prefix, msg):
        data = json.loads(msg.data)
        for side, stats in data.get('publish_timing', {}).items():
            if side not in ('left', 'right'):
                continue
            name = prefix+'.'+side
            self.counter(name+'.computed', data['computed'][side])
            self.counter(name+'.expired', stats['expired'])
            for key in ('max_age_ms', 'max_compute_ms'):
                self.sample(name+'.'+key, stats[key])
        if not (data.get('task_id') or data.get('active_arm')):
            return
        for stage, entry in data.get('timing', {}).items():
            if stage in ('approach', 'return') and entry.get('cycles', 0):
                # These are cumulative per-task gauges. Do not sum repeated status frames.
                self.sessions[prefix+'.'+stage] = dict(entry, task_id=data.get('task_id'))

    def result(self):
        summary = {}
        for name, points in self.samples.items():
            ordered = sorted(points)
            summary[name] = dict(samples=len(ordered), p99=ordered[math.ceil(.99*len(ordered))-1],
                                 maximum=ordered[-1])
        counters = {name: (None if name in self.resets else last-first)
                    for name, (first, last) in self.high.items()}
        observed = set(self.live)
        for side in ('left', 'right'):
            if (counters.get('net.'+side+'.published') or 0) > 0:
                observed.add('net.'+side)
            if any(k.endswith('.'+side+'.computed') and (v or 0)>0 for k,v in counters.items()):
                observed.add('bridge.'+side)
        observed.update(key.rsplit('.', 1)[1] for key in self.sessions)
        return dict(observed=sorted(observed), unobserved=sorted(self.expected-observed),
                    stats=summary, counter_deltas=counters, counter_resets=sorted(self.resets),
                    latest_stream=self.sessions, invalid_messages=self.errors)

    expected = {'net.left','net.right','rpz.left','rpz.right','bridge.left','bridge.right',
                'approach','return'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, required=True)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300:
        parser.error('seconds must be 1..300')
    report = Summary()
    rclpy.init(args=[])
    node = rclpy.create_node('rpz_timing_observer')

    def subscribe(kind, topic, label):
        def receive(msg):
            try:
                if kind is DiagnosticArray:
                    report.diag(label, msg)
                else:
                    report.state(label, msg)
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
                report.errors += 1
        node.create_subscription(kind, topic, receive, qos_profile_sensor_data)

    try:
        subscribe(DiagnosticArray, '/la77_net_wrench/diagnostics', 'net')
        for s in ('left', 'right'):
            subscribe(DiagnosticArray, '/rpz_direct/'+s+'/alignment/status', 'rpz.'+s)
            subscribe(String, '/rpz_dual_'+s+'_adapter/status', 'dual_bridge')
        subscribe(String, '/rpz_stream_adapter/status', 'single_bridge')
        subscribe(String, '/motion/rpz/status', 'dual')
        subscribe(String, '/motion/rpz/result', 'dual')
        subscribe(String, '/cartesian_admittance_stream/status', 'single')
        end = time.monotonic()+args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(report.result(), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
