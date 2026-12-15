"""Observe the deployed net-wrench topics; never publish a robot command."""
import argparse
import csv
import json
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Bool
from diagnostic_msgs.msg import DiagnosticArray

p=argparse.ArgumentParser()
p.add_argument('--output',required=True)
p.add_argument('--seconds',type=float,default=10)
args=p.parse_args()
assert 1 <= args.seconds <= 120
output=Path(args.output)
output.mkdir(parents=True,exist_ok=False)
rclpy.init()
node=Node('la77_net_wrench_field_observer')
rows={s:[] for s in ('left','right')}
valid={s:[] for s in rows}
diagnostics=[]
subscriptions=[]
qos=QoSProfile(depth=256,reliability=ReliabilityPolicy.BEST_EFFORT)

def wrench(message,side):
    stamp=message.header.stamp.sec*10**9+message.header.stamp.nanosec
    w=message.wrench
    rows[side].append([time.time_ns(),stamp,message.header.frame_id,w.force.x,w.force.y,w.force.z,w.torque.x,w.torque.y,w.torque.z])

def diagnostic(message):
    diagnostics.append([{'name':s.name,'level':int.from_bytes(s.level,'little') if isinstance(s.level,bytes) else int(s.level),'message':s.message,'values':{v.key:v.value for v in s.values}} for s in message.status])

for side in rows:
    subscriptions.append(node.create_subscription(WrenchStamped,f'/la77_net_wrench/{side}/external_wrench',lambda m,s=side:wrench(m,s),qos))
    subscriptions.append(node.create_subscription(Bool,f'/la77_net_wrench/{side}/valid',lambda m,s=side:valid[s].append([time.monotonic(),m.data]),10))
subscriptions.append(node.create_subscription(DiagnosticArray,'/la77_net_wrench/diagnostics',diagnostic,10))
start=time.monotonic()
first_both=None
try:
    while time.monotonic()-start < args.seconds+10:
        rclpy.spin_once(node,timeout_sec=.01)
        if first_both is None and all(rows.values()): first_both=time.monotonic()
        if first_both is not None and time.monotonic()-first_both >= args.seconds: break
finally:
    node.destroy_node()
    rclpy.shutdown()
result={'real_hardware_data':True,'duration_requested_s':args.seconds,'automatic_tare':False,'sides':{},'diagnostics':diagnostics}
for side,data in rows.items():
    with (output/(side+'.csv')).open('w') as stream:
        writer=csv.writer(stream)
        writer.writerow(['receive_wall_ns','source_wall_ns','frame_id','Fx_N','Fy_N','Fz_N','Tx_Nm','Ty_Nm','Tz_Nm'])
        writer.writerows(data)
    if not data:
        result['sides'][side]={'received':0,'stream_pass':False,'error':'No wrench messages'}
        continue
    stamps=np.array([r[1] for r in data],dtype=np.int64)
    array=np.array([r[3:] for r in data])
    force=np.linalg.norm(array[:,:3],axis=1)
    intervals=np.diff(stamps)/1e9
    current_valid=bool(valid[side] and valid[side][-1][1] and time.monotonic()-valid[side][-1][0]<.5)
    report=dict(received=len(data),frequency_hz=float((len(data)-1)/((stamps[-1]-stamps[0])/1e9)) if len(data)>1 and stamps[-1]>stamps[0] else None,
        strict_timestamp_order=bool(np.all(intervals>0)),largest_interval_s=float(intervals.max()) if len(intervals) else None,
        valid=current_valid,force_rms_N=float(np.sqrt(np.mean(force**2))),force_peak_N=float(force.max()),
        mean_wrench=array.mean(axis=0).tolist(),std_wrench=array.std(axis=0).tolist(),frames=sorted({r[2] for r in data}))
    report['stream_pass']=bool(len(data)>100 and report['strict_timestamp_order'] and current_valid and np.isfinite(array).all())
    report['force_within_10N']=bool(report['force_rms_N']<=10 and report['force_peak_N']<=10)
    result['sides'][side]=report
(output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
print(json.dumps(result,ensure_ascii=False,indent=2))
raise SystemExit(0 if all(v['stream_pass'] for v in result['sides'].values()) else 2)
