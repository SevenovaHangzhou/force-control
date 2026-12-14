"""Integrated CPU27 shadow receiver and bounded binary evidence capture."""
import sys, time, struct, json, os, mmap, tempfile
from pathlib import Path
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent))
from la77_cartesian_shadow.node import Shadow,check_cpu,check_model,rclpy
from la77_cartesian_shadow.core import ARMS
ROW=struct.Struct('<qqqq6dBBB')
N=70000
class Measured(Shadow):
    def __init__(self):
        super().__init__()
        self.folder=Path(tempfile.mkdtemp(prefix='rx-',dir=root))
        self.maps={}
        self.index=dict.fromkeys(ARMS,0)
        for s in ARMS:
            with (self.folder/(s+'.bin')).open('w+b') as f:
                f.truncate(N*ROW.size)
                m=mmap.mmap(f.fileno(),0)
                m[:]=bytes(len(m))
                self.maps[s]=m
        self.begin=time.monotonic()+4
        self.end=self.begin+120
        self.saved=False
        self.create_timer(.25,self.progress)
        print('READY',self.folder,flush=True)
    def wrench(self,ch,msg):
        wall=time.time_ns()
        mono=time.monotonic_ns()
        super().wrench(ch,msg)
        done=time.time_ns()
        if not self.begin<=mono/1e9<self.end:return
        s=ch.side
        i=self.index[s]
        if i>=N:return
        a,b=msg.wrench.force,msg.wrench.torque
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        ROW.pack_into(self.maps[s],ROW.size*i,stamp,wall,done,mono,a.x,a.y,a.z,b.x,b.y,b.z,
                      *(bool(ch.status.get(k,(False,))[0]) for k in ('source_valid','coverage_supported','r6')))
        self.index[s]=i+1
    def progress(self):
        if not self.saved and time.monotonic()>self.end:
            self.saved=True
            for m in self.maps.values(): m.close()
            (self.folder/'done.json').write_text(json.dumps(self.index))
            print('DONE',self.index,flush=True)

check_cpu()
check_model(Path.home()/'Robot_sev/runtime/generated/advantech_full-real/robot_description.xml')
rclpy.init()
node=Measured()
try:rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
