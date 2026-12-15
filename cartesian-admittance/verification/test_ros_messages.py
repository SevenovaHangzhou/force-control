"""Offline Humble serialization check. No ROS graph or hardware access."""
import json
from collections import deque
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped, WrenchStamped
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String

from la77_cartesian_shadow.core import ARMS, Channel
from la77_cartesian_shadow.node import Shadow
from la77_net_wrench.node import NetWrenchNode


class Wire:
    def __init__(self):
        self.serialized = []

    def publish(self, message):
        self.serialized.append(serialize_message(message))

    def messages(self, kind):
        return [deserialize_message(packet, kind) for packet in self.serialized]


class MessageTest(unittest.TestCase):
    def test_double_publish_preserves_prior_stamps_frames_and_directions(self):
        now = time.monotonic()
        channels = {side: Channel(side) for side in ARMS}
        observer = SimpleNamespace(channels=channels, messages={}, output={}, health=Wire(),
            age={s: deque(maxlen=1) for s in ARMS}, age_drops=dict.fromkeys(ARMS, 0),
            received=dict.fromkeys(ARMS, 0), count=dict.fromkeys(ARMS, 0),
            interval_start=time.monotonic_ns(), cpu_start=time.process_time_ns())
        net = SimpleNamespace(wrench_messages={}, pubs={})
        for side, ch in channels.items():
            observer.output[side] = Wire()
            msg = observer.messages[side] = TransformStamped()
            msg.header.frame_id, msg.child_frame_id = side+'_tool0', side+'_shadow_target'
            raw = WrenchStamped()
            raw.header.frame_id = ch.frame
            net.wrench_messages[side] = {'external_wrench': raw}
            net.pubs[side] = {'external_wrench': Wire()}
            for flag in ('source_valid', 'coverage_supported', 'r6'):
                ch.mark(flag, True, now)
            ch.receipt = now
            ch.ready_since = now-2
            self.assertTrue(ch.command('activate', now))
        stamps = []
        epoch = time.time_ns()
        for i in range(3):
            stamp = epoch + i*2_000_000
            stamps.append(stamp)
            for side, ch in channels.items():
                force = 25. if side == 'left' else -25.
                NetWrenchNode.publish_wrench(net, side, 'external_wrench', stamp, [0.,0.,force,0.,0.,0.])
                received = net.pubs[side]['external_wrench'].messages(WrenchStamped)[-1]
                # ROS type loading can exceed the receive timeout on a cold host.
                with patch('la77_cartesian_shadow.node.time') as clock:
                    clock.time_ns.return_value = stamp
                    clock.monotonic.return_value = now + i*.002
                    Shadow.wrench(observer, ch, received)
        Shadow.report(observer)
        status = json.loads(observer.health.messages(String)[0].data)
        self.assertGreaterEqual(status['process_cpu_pct'], 0)
        for side in ARMS:
            outputs = observer.output[side].messages(TransformStamped)
            self.assertEqual([m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in outputs], stamps)
            self.assertTrue(all(m.header.frame_id == side+'_tool0' for m in outputs))
            self.assertEqual(outputs[0].transform.translation.z, 0.)
            self.assertGreater(outputs[-1].transform.translation.z * (1 if side == 'left' else -1), 0.)
            self.assertEqual(status['arms'][side]['age_window_evictions'], 2)
            self.assertEqual(status['arms'][side]['emitted'], 3)


if __name__ == '__main__':
    unittest.main()
