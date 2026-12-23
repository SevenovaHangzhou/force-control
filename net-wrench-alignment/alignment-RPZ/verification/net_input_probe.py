"""Read-only RPZ input check. No command, valve, service call or lease."""
from pathlib import Path
import sys,time,json,math,statistics
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos, QoSProfile, DurabilityPolicy
from control_msgs.msg import DynamicJointState
from geometry_msgs.msg import WrenchStamped
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String
from hashlib import sha256
slot=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(slot/'python-overlay'))
from admittance_pipeline.net_input import ROOT, DIAG, check_graph, check_wrench, qualify
cfg=json.loads((slot/'runtime/la77-rpz-direct.GPHEwAB5/config/dual-execution.json').read_text())
rclpy.init()
n=rclpy.create_node('rpz_input_check',enable_rosout=False,start_parameter_services=False)
sides=('left','right')
seen={s:{} for s in sides}
feedback={}
diags=[]
models=set()
bad=[]
def wr(s,m):
    now=time.time_ns()
    try:
        t=check_wrench(s,m,now)
        if t in seen[s]:raise ValueError('duplicate')
        seen[s][t]=now
    except ValueError as e:bad.append(str(e))
def raw(m):
    t=m.header.stamp.sec*10**9+m.header.stamp.nanosec
    now=time.time_ns()
    if t<=0 or not 0<=now-t<=30_000_000 or (feedback and t<=next(reversed(feedback))):bad.append('feedback clock');return
    try:
        rows={k:dict(zip(v.interface_names,v.values,strict=True)) for k,v in zip(m.joint_names,m.interface_values,strict=True)}
        if len(rows)!=len(m.joint_names) or any(len(rows[k])!=len(v.values) for k,v in zip(m.joint_names,m.interface_values)):raise ValueError()
        if rows['ethercat_master']['link_up']!=1 or not 0<=rows['ethercat_domain']['process_data_age_ms']<=30:raise ValueError()
        counters=[]
        for s in sides:
            if rows['ethercat_slave_'+('18' if s=='left' else '26')]['al_state']!=8:raise ValueError()
            r=rows[cfg['inputs'][s]['sensor_name']]
            c=r['sample_counter_raw']
            if r['status_code_raw']!=0 or not c.is_integer() or not 0<=c<=4294967295:raise ValueError()
            counters.append(int(c))
            for j in cfg['arms'][s]['joint_names']:
                if not all(math.isfinite(rows[j][k]) for k in ('position','velocity')):raise ValueError()
        feedback[t]=(now,counters)
    except (ValueError,KeyError): bad.append('feedback schema')
for s in sides:
    n.create_subscription(WrenchStamped,cfg['inputs'][s]['net_wrench'],lambda m,s=s:wr(s,m),qos)
n.create_subscription(DynamicJointState,cfg['feedback_topic'],raw,qos)
n.create_subscription(DiagnosticArray,DIAG,diags.append,4)
n.create_subscription(String,cfg['model_topic'],lambda m:models.add(sha256(m.data.strip().encode()).hexdigest()),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
# Allow all three independent DDS readers to discover their publishers.
warmup=time.monotonic()+5
while time.monotonic()<warmup and not (diags and feedback and models and all(seen.values())):
    rclpy.spin_once(n,timeout_sec=.03)
if not (diags and feedback and models and all(seen.values())):
    raise SystemExit("Discovery incomplete")
feedback.clear()
bad.clear()
for side in sides:seen[side].clear()
start=time.monotonic()
while time.monotonic()-start<8:rclpy.spin_once(n,timeout_sec=.03)
now=time.time_ns()
print('feedback',len(feedback),'bad',len(bad),bad[:2],'models',models)
print('publishers',[(p.node_name,p.topic_type) for p in n.get_publishers_info_by_topic(cfg['feedback_topic'])])
for i,s in enumerate(sides):
    check_graph(n,s)
    model=cfg['arms'][s]['model_sha256']
    print(s,'model',models=={model})
    try:qualify(s,diags[-1],now,model,cfg['arms'][s]['calibration_id'])
    except (KeyError,ValueError,IndexError) as e:print('closed loop rejected',e)
    else:print('diagnostics qualified only')
    keys=sorted(seen[s].keys() & feedback.keys())
    print('net',len(seen[s]),'exact joins',len(keys))
    if len(keys)>3:
        age=[(max(seen[s][t],feedback[t][0])-t)*1e-6 for t in keys]
        print('join age p99/max ms',statistics.quantiles(age,n=100)[98],max(age),'max gap ms',max(b-a for a,b in zip(keys,keys[1:]))/1e6,'counter not increasing',sum(feedback[b][1][i]<=feedback[a][1][i] for a,b in zip(keys,keys[1:])))
pubs=n.get_publishers_info_by_topic(cfg['feedback_topic'])
blocked=[]
if len(pubs)!=1 or (pubs[0].node_name,pubs[0].node_namespace,pubs[0].topic_type)!=('la77_dual_recorder_1khz','/','control_msgs/msg/DynamicJointState'):
    blocked.append('feedback_writer')
if bad:blocked.append('invalid_samples')
if not diags:raise SystemExit('No net diagnostics')
for i,s in enumerate(sides):
    row,=[r for r in diags[-1].status if r.name==ROOT+'/'+s]
    d={v.key:v.value for v in row.values}
    model=cfg['arms'][s]['model_sha256']
    stamp=diags[-1].header.stamp.sec*10**9+diags[-1].header.stamp.nanosec
    print(s,'status',{k:d.get(k) for k in ('net_valid','zero_valid','data_fresh','tool_model_matched','pose_verified','algorithm_qualified','closed_loop_eligible')})
    if (len(d)!=len(row.values) or d['contract_version']!='la77.net.v1'
            or row.hardware_id!=('2640142','2640145')[i] or d['tool_version']!='A10'
            or models!={model} or d['runtime_model_sha256']!=model or d['calibration_id']!=cfg['arms'][s]['calibration_id']
            or d['startup_state']!='READY' or int(d['writer_pid'])<=0
            or not 0<=now-stamp<=1500000000 or not 0<=stamp-int(d['source_stamp_ns'])<=30000000
            or not 0<int(d['session_zero'])<=stamp or now-int(d['session_zero'])>=5400000000000
            or not all(d[k]=='True' for k in ('net_valid','source_valid','zero_valid','data_fresh','tool_model_matched'))):
        blocked.append(s+'/diagnostics')
    keys=sorted(seen[s].keys() & feedback.keys())
    if (len(keys)<4 or keys[-1]-keys[0]<7_000_000_000 or not 0<=now-keys[-1]<=30_000_000 or
            any(not 0<b-a<=30_000_000 or feedback[b][1][i]<=feedback[a][1][i] for a,b in zip(keys,keys[1:]))):
        blocked.append(s+'/continuity')
print('INPUT_ONLY',blocked or 'PASS','NO MOTION AUTHORITY')
n.destroy_node()
rclpy.shutdown()
if blocked:raise SystemExit(2)
