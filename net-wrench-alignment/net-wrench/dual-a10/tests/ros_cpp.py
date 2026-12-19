"""Live local rclcpp process, synthetic 1 kHz ring and two 500 Hz sensors."""
import json
import mmap
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Bool
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from la77_net_wrench.shm_reader import MAGIC, VERSION, HEADER, SLOT_HEAD, U64
from la77_wrench_interfaces.srv import AcquireStream, ConfirmUnloaded, StreamLease
from replay_cpp import SIDES, config, fixture


class Writer:
    def __init__(self, path, spec):
        self.fields = {'ethercat_master/link_up':1., 'ethercat_master/slaves_responding':27.,
                       'ethercat_domain/process_data_age_ms':0., 'updown/position':0.}
        for binding in spec['sides'].values():
            for joint in binding['joint_names']:
                self.fields[joint+'/position'] = self.fields[joint+'/velocity'] = 0.
            self.fields[f'ethercat_slave_{binding["ring_position"]}/al_state'] = 8.
            prefix = binding['sensor_name']+'/'
            for i in range(6):
                self.fields[prefix+f'channel_{i+1}_raw'] = 10.
            self.fields[prefix+'status_code_raw'] = self.fields[prefix+'sample_counter_raw'] = 0.
        self.pack = struct.Struct('<%dd'%len(self.fields))
        self.header = 320+64*len(self.fields)
        self.stride = SLOT_HEAD.size+self.pack.size
        with path.open('w+b') as f:
            f.truncate(self.header+256*self.stride)
            self.buf = mmap.mmap(f.fileno(),0)
        HEADER.pack_into(self.buf,0,MAGIC,VERSION,self.header,256,self.stride,len(self.fields),1,os.getpid(),0,0)
        struct.pack_into('<128s',self.buf,192,b'ROS_DOMAIN_ID=199')
        for i,key in enumerate(self.fields):
            struct.pack_into('<56sIB',self.buf,320+i*64,key.encode(),24+i*8,1)
        self.seq = 0

    def emit(self, stamp):
        for s in SIDES:
            self.fields[s+'_wrist_force_sensor/sample_counter_raw'] = self.seq//2*2
        self.seq += 1
        off = self.header+self.seq%256*self.stride
        U64.pack_into(self.buf,off,2**64-1)
        self.pack.pack_into(self.buf,off+24,*self.fields.values())
        SLOT_HEAD.pack_into(self.buf,off,self.seq,stamp,1000000)
        U64.pack_into(self.buf,64,self.seq)


def trial(d, scan):
    files = fixture(d,scan)
    files[-1].write_text(json.dumps(config('D',True)))
    ring = d/'test.ring'
    writer = Writer(ring,json.loads(files[0].read_text()))
    binary = Path(os.environ['LA77_BUILD_ROOT'])/'install/la77_net_wrench/lib/la77_net_wrench/net_wrench'
    args = [binary,'--ros-args']
    for k,v in zip(['bundle_path','model_path','runtime_urdf_path','coverage_path','stream_config','shm_segment'],
                   (*files,ring)):
        args += ['-p',k+':='+str(v)]
    node = rclpy.create_node('cpp_stream_test')
    base = '/la77_net_wrench/'
    clients = {s:node.create_client(k,base+s) for s,k in
               [('acquire',AcquireStream),('renew',StreamLease),('release',StreamLease),
                ('confirm_unloaded',ConfirmUnloaded),('set_parameters',SetParameters)]}
    diag = []
    node.create_subscription(DiagnosticArray,base+'diagnostics',diag.append,10)
    pump = node.create_publisher(Bool,'/synthetic_pump',1)
    samples = {s:[] for s in SIDES}

    def receive(side, msg):
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        samples[side].append((stamp,time.time_ns()-stamp))

    for s in SIDES:
        node.create_subscription(WrenchStamped,base+s+'/external_wrench',
                                 lambda msg,side=s:receive(side,msg),qos_profile_sensor_data)

    def call(name, **kwargs):
        c = clients[name]
        assert c.wait_for_service(timeout_sec=5.),name
        f = c.call_async(c.srv_type.Request(**kwargs))
        rclpy.spin_until_future_complete(node,f,timeout_sec=2.)
        assert f.done(), name
        return f.result()

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.0005)

    proc = subprocess.Popen(args)
    try:
        assert clients['acquire'].wait_for_service(timeout_sec=6.)
        spin(.25)
        assert pump.get_subscription_count()==1
        for _ in range(5):
            pump.publish(Bool(data=True))
            spin(.02)
        session = call('acquire',client_id='test',side='both')
        assert session.accepted and session.strategy=='D',session
        key = session.lease_id
        assert key==call('acquire',client_id='test',side='both').lease_id
        assert not call('acquire',client_id='test',side='left').accepted
        assert call('renew',lease_id=key).accepted
        for s in SIDES:
            assert call('confirm_unloaded',lease_id=key,side=s,unloaded_and_static=True).accepted
        first = time.time_ns()+1000000
        for i in range(4500):
            stamp = first+i*1000000
            while time.time_ns()<stamp:
                rclpy.spin_once(node,timeout_sec=.0004)
            writer.emit(stamp)
            if i%80==0:
                pump.publish(Bool(data=True))
            if i==1950:
                assert not any(samples.values()),'Published during first reference'
            if i==4050:
                # A failed refresh must not destroy the previous reference.
                assert call('confirm_unloaded',lease_id=key,side='right',unloaded_and_static=True).accepted
                writer.fields['right_joint1/velocity'] = 1.
            if i==4090:
                writer.fields['right_joint1/velocity'] = 0.
            if i==4200:
                p = Parameter('publish_rate_hz',value=100.).to_parameter_msg()
                assert call('set_parameters',parameters=[p]).results[0].successful
        spin(.02)
        assert diag
        for entry in diag[-1].status:
            info = {v.key:v.value for v in entry.values}
            assert info['backend']=='rclcpp' and info['notch_state']=='ACTIVE',info
            assert info['observation_only']=='True' and info['coverage_supported']=='False'
            assert int(info['notch_gaps'])==0
            print('CPU %',info['process_cpu_pct'],'max poll us',info['max_poll_us'])
        for s in SIDES:
            stamp,age = np.asarray(samples[s],dtype='i8').T
            t = stamp-first
            selected = (t>=2200000000)&(t<4000000000)
            print(s,'received',selected.sum(),'/ 900, local age ms p50/p99',
                  np.percentile(age[selected],[50,99])/1e6,flush=True)
            assert (np.diff(t)>0).all() and (t%2000000==0).all()
            assert selected.sum()>=890
            assert 26<=np.sum(t>=4210000000)<=30
        # A bad status on a duplicate row also latches the stream fault.
        writer.emit(first+4500000000)
        writer.fields['right_wrist_force_sensor/status_code_raw'] = 1.
        writer.emit(first+4501000000)
        spin(.06)
        denied = call('acquire',client_id='bad',side='both')
        assert not denied.accepted and 'Invalid right wrist' in denied.reason,denied
        assert not call('renew',lease_id=key).accepted
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=4)
        node.destroy_node()
        writer.buf.close()
    assert proc.returncode==0


if __name__=='__main__':
    assert os.environ['ROS_DOMAIN_ID']=='199' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory() as tmp:
            trial(Path(tmp),Path(sys.argv[1]))
    finally:
        rclpy.shutdown()
