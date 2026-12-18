"""Isolated ROS service switching check using a synthetic source and the original URDF."""
import sys, tempfile, os, hashlib, time, json
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import WrenchStamped
from test_ros_stream import fixture_files
from bench_pipeline import fixture_model
from la77_net_wrench.node import NetWrenchNode
from la77_wrench_interfaces.srv import AcquireStream, StreamLease, ConfirmUnloaded

class Synthetic:
    def __init__(self, model, **kw):
        self.model=model
        self.total_cycles = self.gaps = 0
        self.reader=SimpleNamespace(writer_pid=os.getpid())
    def read(self):
        self.total_cycles+=1
        now=time.time_ns()
        rows={}
        for s in ('left','right'):
            rows[s]=dict(valid=True,stamp_ns=np.array([now]),counters=np.array([self.total_cycles*2]),
                        raw_counts=np.zeros((1,6)),positions={n:np.zeros(1) for n in self.model.gravity[s].names},
                        joints=np.zeros((1,7)),velocities=np.zeros((1,7)))
        return SimpleNamespace(seqs=[self.total_cycles]),rows
    def close(self):
        pass

def run(method):
    with tempfile.TemporaryDirectory() as tmp:
        d=Path(tmp)
        fixture_model(d)
        urdf=(Path(sys.argv[1])/'inputs/runtime-model.urdf').read_bytes()
        (d/'synthetic.urdf').write_bytes(urdf)
        spec=json.loads((d/'synthetic.json').read_text())
        spec['model_sha256']=hashlib.sha256(urdf).hexdigest()
        for side, binding in spec['sides'].items():
            binding['sensor_name']=side+'_wrist_force_sensor'
        (d/'synthetic.json').write_text(json.dumps(spec))
        fixture_files(d)
        args=['--ros-args']
        for param,name in [('runtime_urdf_path','synthetic.urdf'),('model_path','synthetic.urdf'),('bundle_path','synthetic.json'),('coverage_path','coverage.json'),('stream_config','stream.json')]:
            args+=['-p',param+':='+str(d/name)]
        cfg=json.loads(Path('stream.json').read_text())
        cfg['strategy']=method
        cfg['abcd']['archive']=str(Path(cfg['abcd']['archive']).resolve())
        (d/'stream.json').write_text(json.dumps(cfg))
        rclpy.init(args=args)
        server=NetWrenchNode()
        client=rclpy.create_node('abcd_ros_demo',use_global_arguments=False)
        exe=SingleThreadedExecutor()
        exe.add_node(client)
        exe.add_node(server)
        def call(kind,svc,**kw):
            cli=client.create_client(kind,'/la77_net_wrench/'+svc)
            assert cli.wait_for_service(timeout_sec=1.)
            future=cli.call_async(kind.Request(**kw))
            exe.spin_until_future_complete(future,timeout_sec=2.)
            assert future.result().accepted, future.result().reason
            return future.result()
        def wait(s):
            t=time.monotonic()+s
            while time.monotonic()<t:
                exe.spin_once(timeout_sec=.004)
        found=[]
        sub=client.create_subscription(WrenchStamped,'/la77_net_wrench/right/external_wrench',found.append,qos_profile_sensor_data)
        with patch('la77_net_wrench.service.WristSource',Synthetic):
            try:
                wait(.06)
                session=call(AcquireStream,'acquire',side='right',client_id='abc')
                assert session.strategy==method
                (d/'stream.json').write_text('{"strategy":"profile"}')
                wait(.07)
                assert server.pipelines['right'].strategy.name==method
                if method!='A':
                    assert not found
                    call(ConfirmUnloaded,'confirm_unloaded',side='right',lease_id=session.lease_id,unloaded_and_static=True)
                    wait(2.1)
                assert found and server.valid['right']
                assert not server.coverage_status['right']['coverage_supported']
                call(StreamLease,'release',lease_id=session.lease_id)
                assert server.source is None
                print(method,'OK',len(found),flush=True)
            finally:
                exe.shutdown()
                server.destroy_node()
                client.destroy_node()
                rclpy.shutdown()

if __name__=='__main__':
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='199'
    for method in 'ABCD':
        run(method)
