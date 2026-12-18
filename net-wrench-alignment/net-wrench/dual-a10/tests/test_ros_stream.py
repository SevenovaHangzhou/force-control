"""ROS 2 localhost graph with a synthetic Runtime-LOG writer. Never use production topics."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
import uuid

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Bool

from bench_pipeline import Fixture
from la77_net_wrench.node import NetWrenchNode
from la77_wrench_interfaces.srv import AcquireStream, ConfirmUnloaded, StreamLease
from test_stream import SHORT, BANK


def fixture_files(folder):
    bundle = folder/'synthetic.json'
    spec = json.loads(bundle.read_text())
    anchors = [[0.]*17, [1.]*17]
    coverage = dict(schema='la77-empirical-coverage-v1', model_sha256=spec['model_sha256'],
                    force_error_guaranteed=False, sides={})
    for side in spec['sides']:
        spec['sides'][side]['model']['training_anchors'] = anchors
        coverage['sides'][side] = dict(anchors_17d=anchors,joint_anchors_rad=[[0.]*7,[1.]*7],
                                       feature_distance_limit=17**.5,joint_max_distance_limit_rad=1.)
    bundle.write_text(json.dumps(spec))
    coverage['bundle_sha256'] = hashlib.sha256(bundle.read_bytes()).hexdigest()
    (folder/'coverage.json').write_text(json.dumps(coverage))


class GraphTest(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.environ['ROS_LOCALHOST_ONLY'],'1')
        self.assertEqual(os.environ['ROS_DOMAIN_ID'],'199')
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        self.ring = Fixture(folder,domain=199)
        self.addCleanup(self.ring.close)
        fixture_files(folder)
        args = ['--ros-args']
        if self._testMethodName=='test_short':
            profile = folder/'stream.json'
            profile.write_text(json.dumps(dict(SHORT,notch=dict(BANK,frequencies_hz={
                'left':[45,90],'right':[45,90]},pump_topic='/test_pump',pump_timeout_s=.5))))
            args += ['-p','stream_config:='+str(profile)]
        for key, name in [('model_path','synthetic.urdf'),('runtime_urdf_path','synthetic.urdf'),
                          ('bundle_path','synthetic.json'),('coverage_path','coverage.json'),
                          ('shm_segment','synthetic.ring')]:
            args += ['-p',key+':='+str(folder/name)]
        rclpy.init(args=args+['-p','lease_ttl_ms:=650'])
        self.addCleanup(rclpy.shutdown)
        self.server = NetWrenchNode()
        self.addCleanup(self.server.destroy_node)
        self.peer = rclpy.create_node('synthetic_observer',use_global_arguments=False)
        self.addCleanup(self.peer.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.addCleanup(self.executor.shutdown)
        for n in [self.server,self.peer]:
            self.executor.add_node(n)
        self.services = {}
        for name, kind in [('acquire',AcquireStream),('renew',StreamLease),('release',StreamLease),
                           ('confirm_unloaded',ConfirmUnloaded)]:
            c = self.peer.create_client(kind,'/la77_net_wrench/'+name)
            self.assertTrue(c.wait_for_service(timeout_sec=3.))
            self.services[name] = c
        self.pump = self.peer.create_publisher(Bool,'/test_pump',1)
        self.samples = {s:[] for s in ('left','right')}
        for side, output in self.samples.items():
            self.peer.create_subscription(WrenchStamped,'/la77_net_wrench/'+side+'/external_wrench',
                                          output.append,QoSProfile(depth=32,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.spin(.1)

    def spin(self, seconds):
        until = time.monotonic()+seconds
        while time.monotonic()<until:
            self.executor.spin_once(timeout_sec=.002)

    def call(self, name, **kw):
        client = self.services[name]
        future = client.call_async(client.srv_type.Request(**kw))
        self.executor.spin_until_future_complete(future,timeout_sec=1.)
        self.assertTrue(future.done())
        return future.result()

    def get(self, side='right'):
        result = self.call('acquire',client_id=uuid.uuid4().hex,side=side)
        self.assertTrue(result.accepted,result.reason)
        return result.lease_id

    def write(self, count=10, q=0., force=10000.):
        self.ring.stamp = time.time_ns()-count*1000000
        for i in range(count):
            self.ring.write(**{'right_wrist/sample_counter_raw':(self.ring.seq+1)//2,
                               'left_wrist/sample_counter_raw':(self.ring.seq+1)//2,
                               'right_wrist/channel_1_raw':force,'right_joint1/position':q})
        self.spin(.025)
        self.assertFalse(self.server.faulted,self.server.last_error)

    def test_stream(self):
        self.assertIsNone(self.server.source)
        self.write()
        self.assertFalse(self.samples['right'])
        a = self.get()
        first = self.server.source
        b = self.get('both')
        self.assertIs(first,self.server.source)
        self.spin(.02)
        self.assertFalse(self.samples['right'])
        self.write()
        self.assertTrue(self.samples['left'])
        self.assertEqual(len(self.samples['right']),self.server.count['right'])
        self.assertTrue(self.call('renew',lease_id=a).accepted)
        self.assertTrue(self.call('release',lease_id=b).accepted)
        self.assertFalse(self.call('renew',lease_id=b).accepted)
        self.assertEqual(self.server.active,{'right'})
        self.spin(.025)
        count = len(self.samples['right'])
        self.assertTrue(self.server.set_parameters([Parameter('publish_rate_hz',value=100.)])[0].successful)
        self.write(20)
        self.assertEqual(len(self.samples['right'])-count,2)
        self.assertTrue(self.call('release',lease_id=a).accepted)
        self.assertIsNone(self.server.source)
        self.assertTrue(self.server.poll_timer.is_canceled())
        c = self.get()
        self.assertIsNot(self.server.source,first)
        self.spin(.72)
        self.assertFalse(self.call('renew',lease_id=c).accepted)
        self.assertIsNone(self.server.source)
        self.assertFalse(self.server.valid['right'])

    def test_source_fault_closes_every_lease(self):
        key = self.get('both')
        self.ring.stamp = time.time_ns()-1000000
        self.ring.write(**{'left_wrist/status_code_raw':1.})
        self.spin(.04)
        self.assertTrue(self.server.faulted)
        self.assertIsNone(self.server.source)
        self.assertFalse(self.server.leases.entries)
        self.assertFalse(self.call('renew',lease_id=key).accepted)
        self.assertFalse(self.call('acquire',client_id='retry',side='both').accepted)

    def test_short(self):
        key=self.get()
        self.pump.publish(Bool(data=True))
        self.spin(.04)
        self.write()
        self.assertFalse(self.samples['right'])
        req=dict(lease_id=key,side='right')
        self.assertFalse(self.call('confirm_unloaded',**req,unloaded_and_static=False).accepted)
        result=self.call('confirm_unloaded',**req,unloaded_and_static=True)
        self.assertTrue(result.accepted,result.reason)
        self.spin(.018)
        self.write(12)
        self.assertTrue(self.samples['right'])
        self.assertAlmostEqual(self.samples['right'][-1].wrench.force.x,0.)
        self.assertAlmostEqual(self.samples['right'][-1].wrench.force.z,0.)
        pipe=self.server.pipelines['right']
        self.assertEqual(pipe.bank.status,'ACTIVE')
        before=len(self.samples['right'])
        self.write(q=.2)
        self.assertFalse(self.server.valid['right'])
        self.assertEqual(len(self.samples['right']),before)
        self.assertEqual(pipe.strategy.status,'OUTSIDE_ZERO_POSE')
        self.assertTrue(self.call('release',lease_id=key).accepted)


if __name__ == '__main__':
    unittest.main()
