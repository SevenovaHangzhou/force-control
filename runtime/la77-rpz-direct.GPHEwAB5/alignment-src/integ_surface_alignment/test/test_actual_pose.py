"""Exercise the TF adapter with ROS messages and original measurement timestamps."""
from importlib.machinery import SourceFileLoader
from pathlib import Path
import time
import unittest

from geometry_msgs.msg import PoseStamped, TransformStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


MODULE = SourceFileLoader('actual_pose', str(
    Path(__file__).resolve().parents[1] / 'scripts' / 'actual_cup_pose')).load_module()


class ActualPoseTest(unittest.TestCase):
    def test_source_stamp_geometry_and_missing_stale_future_tf(self):
        rclpy.init(args=['--ros-args', '-p', 'reference_frame:=test_base',
                         '-p', 'cup_frame:=test_cup', '-p', 'pose_topic:=/test_actual_pose',
                         '-p', 'input_timeout_ms:=250.0'])
        adapter = MODULE.ActualCupPose()
        probe = rclpy.create_node('actual_pose_probe')
        received = []
        probe.create_subscription(PoseStamped, '/test_actual_pose', received.append,
                                  qos_profile_sensor_data)
        broadcaster = TransformBroadcaster(probe)
        executor = SingleThreadedExecutor()
        executor.add_node(adapter)
        executor.add_node(probe)

        def spin(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.005)

        def transform(stamp):
            message = TransformStamped()
            message.header.stamp = Time(nanoseconds=stamp).to_msg()
            message.header.frame_id = 'test_base'
            message.child_frame_id = 'test_cup'
            message.transform.translation.x = 0.25
            message.transform.translation.y = -0.1
            message.transform.translation.z = 0.5
            message.transform.rotation.z = 0.6
            message.transform.rotation.w = 0.8
            return message

        try:
            # No transform must never become an identity pose with a new stamp.
            spin(0.2)
            self.assertEqual(received, [])
            stale_stamp = probe.get_clock().now().nanoseconds - 2_000_000_000
            broadcaster.sendTransform(transform(stale_stamp))
            spin(0.15)
            self.assertEqual(received, [])
            source_stamp = probe.get_clock().now().nanoseconds
            broadcaster.sendTransform(transform(source_stamp))
            spin(0.15)
            self.assertEqual(len(received), 1)
            actual = received[0]
            self.assertEqual(Time.from_msg(actual.header.stamp).nanoseconds, source_stamp)
            self.assertEqual(actual.header.frame_id, 'test_base')
            self.assertAlmostEqual(actual.pose.position.x, 0.25)
            self.assertAlmostEqual(actual.pose.position.y, -0.1)
            self.assertAlmostEqual(actual.pose.position.z, 0.5)
            self.assertAlmostEqual(actual.pose.orientation.z, 0.6)
            self.assertAlmostEqual(actual.pose.orientation.w, 0.8)
            broadcaster.sendTransform(transform(source_stamp))
            spin(0.35)
            self.assertEqual(len(received), 1, 'Duplicate/stale TF was retimestamped')
            next_stamp = probe.get_clock().now().nanoseconds
            broadcaster.sendTransform(transform(next_stamp))
            spin(0.15)
            self.assertEqual(len(received), 2)
            self.assertEqual(Time.from_msg(received[-1].header.stamp).nanoseconds, next_stamp)
            broadcaster.sendTransform(transform(probe.get_clock().now().nanoseconds + 5_000_000_000))
            spin(0.15)
            self.assertEqual(len(received), 2, 'Future TF must not produce an actual pose')
        finally:
            executor.shutdown()
            adapter.destroy_node()
            probe.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
