"""Loopback-only graph. Synthetic ring, no actuator, no Rolling owner."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import WrenchStamped
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from admittance_trial_interfaces.msg import CartesianSuggestion
from compare import fixture, ROOT, load
import yaml
from admittance_pipeline.contracts import from_message, validate
from admittance_pipeline.net_input import qualify
sys.path[:0]=[str(ROOT.parent/'cartesian-admittance'/part) for part in ('','verification')]
from bench_pipeline import Fixture


def run(folder, exe):
    model,_,_=fixture(folder)
    # Ring and calibration generators each own their own temporary directory.
    data=folder/'data'
    data.mkdir()
    ring=Fixture(data,model,domain=229)
    path=ring.source.reader.path.rename(data/'runtime-log.offline')
    params=dict(shm_segment=str(path),shm_directory=str(data),source_domain=229)
    (folder/'node.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    sides=['left','right']
    cores={s:load(folder/'active'/('pipeline-r2'+('-left' if s=='left' else '')+'-20.json'))[1][s] for s in sides}
    rows={}
    for s in sides:
        q=np.array([.2,-.5,.3,-.4,.6,-.2,.3])
        positions={name:q[i:i+1] for i,name in enumerate(cores[s].chain.names)}
        gravity=model.gravity[s].gravity(positions)
        raw=np.rint(model.predict(s,gravity,q[None,:])[0]*1e4)
        for i,x in enumerate(raw): rows[f'{s}_wrist/channel_{i+1}_raw']=float(x)
        for i,x in enumerate(q): rows[f'{s}_joint{i+1}/position']=float(x)
    proc=subprocess.Popen([sys.executable,'-B',ROOT/'native'/'prepare.py',folder,
                           folder/'model.urdf',folder/'active',exe,'--arm','both'])
    n=rclpy.create_node('synthetic_force_loop')
    status,net,received,diagnostics={},{},{},[]
    def diag(msg):
        diagnostics.append(msg)
    try:
        pub=n.create_publisher(String,'/robot_description',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        pub.publish(String(data=(folder/'model.urdf').read_text()))
        n.create_subscription(DiagnosticArray,'/la77_net_wrench/diagnostics',diag,4)
        for s in sides:
            n.create_subscription(WrenchStamped,f'/la77_net_wrench/{s}/external_wrench',
                lambda x,side=s:net.__setitem__(side,x),qos_profile_sensor_data)
            n.create_subscription(DiagnosticArray,f'/rpz_direct/{s}/alignment/status',
                lambda x,side=s:status.__setitem__(side,{e.key:e.value for e in x.status[0].values}),1)
            n.create_subscription(CartesianSuggestion,f'/rpz_dual_{s}_adapter/{s}/suggestion',
                lambda x,side=s:received.__setitem__(side,x),1)
        def write():
            ring.stamp=time.time_ns()-1_100_000
            for s in sides: rows[s+'_wrist/sample_counter_raw']=ring.seq//2
            ring.write(**rows)
        n.create_timer(.001,write)
        def wait(done,why):
            until=time.monotonic()+8
            while not done():
                if proc.poll() is not None or time.monotonic()>until:
                    raise RuntimeError((why,proc.poll(),[(s,x.get('phase'),x.get('reason')) for s,x in status.items()],
                        [(r.message,dict((v.key,v.value) for v in r.values).get('bridge_reason')) for r in diagnostics[-1].status] if diagnostics else []))
                rclpy.spin_once(n,timeout_sec=.01)
        def service(kind,name,req):
            client=n.create_client(kind,name)
            wait(client.service_is_ready,name)
            future=client.call_async(req)
            wait(future.done,name)
            response=future.result()
            if not response.success: raise RuntimeError((name,str(response)))
            n.destroy_client(client)
        wait(lambda:len(net)==2 and diagnostics and all(r.level==DiagnosticStatus.OK for r in diagnostics[-1].status),'net')
        for s in sides:
            qualify(s,diagnostics[-1],time.time_ns(),cores[s].model_id,cores[s].cfg['calibration_id'])
            assert np.linalg.norm([getattr(net[s].wrench.force,k) for k in 'xyz']) < .0001
            for transition in [1,3]:
                req=ChangeState.Request()
                req.transition.id=transition
                service(ChangeState,f'/rpz_direct/{s}/alignment/change_state',req)
        wait(lambda: all(status.get(s,{}).get('pose_synchronized')=='true' for s in sides),'paired')
        for s in sides: service(Trigger,f'/rpz_direct/{s}/alignment/start',Trigger.Request())
        wait(lambda: all(status[s].get('phase')=='SEARCHING' and status[s].get('output_valid')=='true' for s in sides),'search')
        for s in sides:
            service(SetBool,f'/rpz_dual_{s}_adapter/set_input_enabled',SetBool.Request(data=True))
        wait(lambda:all(s in received and received[s].valid for s in sides),'suggestions')
        for s in sides:
            target=validate(from_message(received[s]),cores[s],time.time_ns())
            assert target.requested_twist[0]>0
        print('PASS dual r6, activation, synchronized cup pose, search and Python consumer')
        start=time.monotonic()
        first={s:received[s].sequence for s in sides}
        wait(lambda:time.monotonic()-start>2.2, 'continuous operation')
        for s in sides:
            assert received[s].valid and received[s].sequence-first[s]>80, (s,received[s].reason)
        for s in sides:
            service(SetBool,f'/rpz_dual_{s}_adapter/set_input_enabled',SetBool.Request(data=False))
        wait(lambda:all(not received[s].valid for s in sides),'explicit close')
        floor=time.time_ns()
        wait(lambda:all(int(status[s]['source_stamp_ns'])>floor and status[s]['output_valid']=='true'
                        for s in sides),'fresh RPZ sample after close')
        for s in sides:
            service(SetBool,f'/rpz_dual_{s}_adapter/set_input_enabled',SetBool.Request(data=True))
        wait(lambda:all(received[s].valid for s in sides),'reopen')
        print('PASS sustained feedback, close and re-arm')
        rows['right_wrist/status_code_raw']=1.
        wait(lambda:all(not received[s].valid for s in sides),'fault')
        wait(lambda:all(r.level==DiagnosticStatus.ERROR for r in diagnostics[-1].status),'fault diagnostic')
        print('PASS invalid wrist closes both outputs')
    finally:
        proc.terminate()
        try: proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise
        n.destroy_node()
        ring.close()


if __name__=='__main__':
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='229':
        raise SystemExit('Use isolated localhost domain 229')
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory() as folder:
            run(Path(folder),sys.argv[1])
    finally:
        rclpy.try_shutdown()
