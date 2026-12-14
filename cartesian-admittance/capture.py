"""Collect r6 and shadow in one process. Write to disk only after capture."""
import csv
import json
import time
import tempfile
from pathlib import Path
from functools import partial
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import WrenchStamped, TransformStamped
from std_msgs.msg import String
from la77_cartesian_shadow.node import check_cpu
from la77_cartesian_shadow.core import ARMS

check_cpu()
rclpy.init()
node = Node('la77_shadow_observe')
rows = {s:[] for s in ARMS}
delta = {s:[] for s in ARMS}
status = []
qos = QoSProfile(depth=64,reliability=ReliabilityPolicy.BEST_EFFORT)


def collect(side, m):
    now = time.time_ns()
    h = m.header
    common = [now, h.stamp.sec*10**9+h.stamp.nanosec, h.frame_id]
    if isinstance(m,WrenchStamped):
        f,t = m.wrench.force,m.wrench.torque
        rows[side].append(common+[f.x,f.y,f.z,t.x,t.y,t.z])
    else:
        t,q = m.transform.translation,m.transform.rotation
        delta[side].append(common+[t.x,t.y,t.z,q.x,q.y,q.z,q.w])


for s in ARMS:
    node.create_subscription(WrenchStamped,'/la77_net_wrench/'+s+'/external_wrench',partial(collect,s),qos)
    node.create_subscription(TransformStamped,'/la77_cartesian_shadow/'+s+'/predicted_delta',partial(collect,s),qos)
node.create_subscription(String,'/la77_cartesian_shadow/status',
                         lambda m: status.append([time.time_ns(),json.loads(m.data)]),10)
until = time.monotonic()+30.
try:
    while time.monotonic()<until:
        rclpy.spin_once(node,timeout_sec=.1)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
    folder = Path(tempfile.mkdtemp(prefix='record-',dir='.'))
    for s in ARMS:
        for name,data,tail in [(s,rows[s],'Fx_N Fy_N Fz_N Tx_Nm Ty_Nm Tz_Nm'),
                               (s+'_delta',delta[s],'dx_m dy_m dz_m qx qy qz qw')]:
            with (folder/(name+'.csv')).open('w',newline='') as out:
                writer = csv.writer(out)
                writer.writerow(['receive_wall_ns','source_wall_ns','frame_id']+tail.split())
                writer.writerows(data)
        print(s,'wrench',len(rows[s]),'shadow',len(delta[s]))
    (folder/'status.json').write_text(json.dumps(status))
    print(folder.resolve())
if not status or not all(rows.values()):
    raise SystemExit('Incomplete input or missing shadow status')
