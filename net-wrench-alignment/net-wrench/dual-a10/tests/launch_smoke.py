import os, subprocess, tempfile, sys, time, signal
from pathlib import Path
from test_ros_stream import Fixture, fixture_files
assert os.environ['ROS_DOMAIN_ID']=='199' and os.environ['ROS_LOCALHOST_ONLY']=='1'
with tempfile.TemporaryDirectory() as t:
    d=Path(t)
    r=Fixture(d,domain=199)
    fixture_files(d)
    (d/'node.yaml').write_text('/**:\n  ros__parameters:\n    lease_ttl_ms: 900\n    shm_segment: '+str(d/'synthetic.ring')+'\n')
    cmd=['ros2','launch','la77_net_wrench','dual.launch.py']
    for name,filename in [('params_file','node.yaml'),('model','synthetic.urdf'),('runtime_urdf','synthetic.urdf'),('bundle','synthetic.json'),('coverage','coverage.json')]:
        cmd.append(name+':='+str(d/filename))
    s=subprocess.Popen(cmd,start_new_session=True)
    try:
        time.sleep(1.5)
        assert s.poll() is None
        c=subprocess.Popen(['ros2','run','la77_net_wrench','wrench_client','--side','right','--seconds','1.8'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        until=time.monotonic()+7
        while c.poll() is None and time.monotonic()<until:
            r.stamp=time.time_ns()-1000000
            r.write(**{'right_wrist/sample_counter_raw':r.seq,'left_wrist/sample_counter_raw':r.seq})
            time.sleep(.002)
        out=c.communicate(timeout=1)[0]
        print(out[:790])
        assert c.returncode==0 and 'Wrench(' in out and 'RELEASED' in out
    finally:
        if s.poll() is None: os.killpg(s.pid,signal.SIGINT)
        assert s.wait(timeout=6) == 0
        r.close()
