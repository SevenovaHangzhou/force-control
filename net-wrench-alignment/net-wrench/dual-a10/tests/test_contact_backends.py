"""Same wrist compression, upward reaction on the left, horizontal on the right."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Bool

from bench_pipeline import ARMS, Fixture
from la77_net_wrench.contact import RUNNING
from la77_net_wrench.contact_node import ContactDetector
from test_ros_stream import fixture_files


class RotatedWrist(unittest.TestCase):
    def trial(self, binary):
        self.assertEqual(os.environ['ROS_LOCALHOST_ONLY'], '1')
        self.assertEqual(os.environ['ROS_DOMAIN_ID'], '199')
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        d = Path(temp.name)
        ring = Fixture(d, domain=199)
        self.addCleanup(ring.close)
        model = d/'synthetic.urdf'
        model.write_text(model.read_text().replace('axis xyz="0 0 1"', 'axis xyz="0 1 0"'))
        bundle = d/'synthetic.json'
        spec = json.loads(bundle.read_text())
        spec['model_sha256'] = hashlib.sha256(model.read_bytes()).hexdigest()
        bundle.write_text(json.dumps(spec))
        fixture_files(d)
        args = [Path(os.environ['LA77_BUILD_ROOT'])/'install/la77_net_wrench/lib/la77_net_wrench'/binary,
                '--ros-args']
        for k, path in dict(model_path=model, runtime_urdf_path=model, bundle_path=bundle,
                            coverage_path=d/'coverage.json', shm_segment=d/'synthetic.ring').items():
            args.extend(['-p', k+':='+str(path)])
        if binary == 'net_wrench_python':
            args.extend(['-p', 'compute_backend:=numpy'])
        server = subprocess.Popen(args)
        self.addCleanup(server.wait, timeout=5)
        self.addCleanup(server.terminate)
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        motion = rclpy.create_node('motion_fixture')
        self.addCleanup(motion.destroy_node)
        motion.declare_parameter(RUNNING, True)
        detector = ContactDetector(parameter_overrides=[
            Parameter('motion_node', value='/motion_fixture'), Parameter('side_threshold_n', value=4.),
            Parameter('top_threshold_n', value=8.)])
        self.addCleanup(detector.destroy_node)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        self.addCleanup(detector.close, executor)
        executor.add_node(motion)
        executor.add_node(detector)
        reports = {s: [] for s in ARMS}
        for s, results in reports.items():
            motion.create_subscription(Bool, '/motion/contact/'+s+'/seated', results.append, 10)
            for i in range(1, 8):
                ring.fields[f'{s}_joint{i}/position'] = 0.
        ring.fields['left_joint1/position'] = math.pi
        ring.fields['right_joint1/position'] = math.pi/2
        ring.fields['left_wrist/channel_3_raw'] = (-5. + ARMS['left'][1]*9.80665)*10000
        ring.fields['right_wrist/channel_1_raw'] = ARMS['right'][1]*9.80665*10000
        ring.fields['right_wrist/channel_3_raw'] = -5.*10000

        def write():
            ring.stamp = time.time_ns()-1000000
            ring.write(**{s+'_wrist/sample_counter_raw': ring.seq for s in ARMS})

        motion.create_timer(.004, write)
        end = time.monotonic()+5
        while time.monotonic() < end and (len(reports['right']) < 5 or
                                          detector.observed['left'].force_n is None):
            self.assertIsNone(server.poll())
            executor.spin_once(timeout_sec=.01)
        self.assertGreaterEqual(len(reports['right']), 5)
        self.assertTrue(reports['right'][-1].data)
        self.assertFalse(reports['left'])
        for s, mode in [('left', 'top'), ('right', 'side')]:
            self.assertEqual(detector.observed[s].mode, mode)
            self.assertAlmostEqual(detector.observed[s].force_n, 5.)

    def test_cpp(self):
        self.trial('net_wrench')

    def test_numpy(self):
        self.trial('net_wrench_python')


if __name__ == '__main__':
    unittest.main()
