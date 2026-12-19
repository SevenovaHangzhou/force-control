"""Loopback-only test. A synthetic ring is the only input."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.parameter import Parameter
from ros_cpp import Writer
from la77_net_wrench.contact import RUNNING

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from cartesian_raw import Recording, open_source


def test_independent_counters():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        binding = {s:dict(joint_names=[],sensor_name=s+'_wrist_force_sensor',ring_position=r)
                   for s,r in [('left',18),('right',26)]}
        writer = Writer(d/'runtime-log.test.runtime_log_recorder',dict(sides=binding))
        t = time.time_ns()-50_000_000
        try:
            for i in range(12):
                writer.emit(t+i*1_000_000)
                # Right wrist changes on a different cycle and at a different rate.
                field = list(writer.fields).index('right_wrist_force_sensor/sample_counter_raw')
                offset = writer.header+(writer.seq%256)*writer.stride + 24 + 8*field
                import struct
                struct.pack_into('<d', writer.buf, offset, (i+1)//3)
            reader = open_source(d, 199)
            run = Recording(d, reader, t+3_000_000, 'parameter_event','/test',199,.35)
            run.read()
            result = run.finish(t+9_000_000, 'parameter_event')
            assert result['history_covers_start']
            assert result['sides']['left']['samples']==3
            assert result['sides']['right']['samples']==2
            for s,expected in [('left',[4,6,8]),('right',[5,8])]:
                with (run.path/(s+'.csv')).open() as f:
                    assert [int(v['source_time_ns']) for v in csv.DictReader(f)] == [
                        t+i*1_000_000 for i in expected]
        finally:
            writer.buf.close()


def test_record():
    if os.getenv('ROS_DOMAIN_ID') != '199' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Only run on ROS localhost domain 199')
    rclpy.init(args=[])
    motion = rclpy.create_node('alfa_curobo_motion')
    motion.declare_parameter(RUNNING, False)
    script = Path(__file__).resolve().parents[1]/'tools/record_cartesian_raw.py'
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        binding = {s:dict(joint_names=[],sensor_name=s+'_wrist_force_sensor',ring_position=r)
                   for s,r in [('left',18),('right',26)]}
        writer = Writer(d/'runtime-log.test.runtime_log_recorder',dict(sides=binding))
        writer.fields['left_wrist_force_sensor/channel_1_raw'] = -12345.
        writer.fields['right_wrist_force_sensor/channel_6_raw'] = 23456.
        task = subprocess.Popen([sys.executable,str(script),'--shm-dir',tmp,'--output',str(d/'out')])
        def spin(seconds):
            end = time.monotonic()+seconds
            while time.monotonic()<end:
                assert task.poll() is None
                writer.emit(time.time_ns())
                rclpy.spin_once(motion,timeout_sec=.001)
        def gate(value):
            assert motion.set_parameters([Parameter(RUNNING,value=value)])[0].successful
        try:
            spin(.85)
            assert not list(d.glob('out/cartesian-*'))
            for n,duration in enumerate([.65,.15],1):
                gate(True)
                spin(duration)
                gate(False)
                spin(.2)
                runs=sorted(d.glob('out/cartesian-*'))
                assert len(runs)==n, runs
                meta=json.loads((runs[-1]/'summary.json').read_text())
                assert meta['ring_gaps']==0 and not meta['late_stop']
                for s,key,expected in [('left','Fx_N',-1.2345),('right','Tz_Nm',2.3456)]:
                    with (runs[-1]/(s+'.csv')).open() as f:
                        data=list(csv.DictReader(f))
                    assert len(data)==meta['sides'][s]['samples']>10
                    assert len({v['sample_counter_raw'] for v in data})==len(data)
                    assert all(meta['start_ns']<=int(v['source_time_ns'])<meta['end_ns']
                               and float(v[key])==expected for v in data)
                print(n,meta['start_origin'],meta['end_reason'],len(data))
        finally:
            task.terminate()
            task.wait(timeout=3)
            motion.destroy_node()
            rclpy.shutdown()
            writer.buf.close()
        assert task.returncode==0


if __name__=='__main__':
    test_independent_counters()
    test_record()
