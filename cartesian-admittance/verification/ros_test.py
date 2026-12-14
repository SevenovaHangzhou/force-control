import os,sys,time,json
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID='65',ROS_LOCALHOST_ONLY='1')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from la77_cartesian_shadow.node import Shadow,check_model,check_cpu
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import WrenchStamped, TransformStamped
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from std_msgs.msg import Bool
check_cpu()
check_model(Path.home()/'Robot_sev/runtime/generated/advantech_full-real/robot_description.xml')
assert os.environ['ROS_DOMAIN_ID']=='65'
rclpy.init()
n=Shadow()
p=rclpy.create_node('synthetic_wrist_test')
ex=SingleThreadedExecutor()
ex.add_node(n)
ex.add_node(p)
sides=['left','right']
pub={}
client={}
values={s:[] for s in sides}
diag=p.create_publisher(DiagnosticArray,'/la77_net_wrench/diagnostics',1)
for s in sides:
    a='/la77_net_wrench/'+s+'/'
    b='/la77_cartesian_shadow/'+s+'/'
    pub[s]=[p.create_publisher(WrenchStamped,a+'external_wrench',qos_profile_sensor_data),
            p.create_publisher(Bool,a+'source_valid',1),p.create_publisher(Bool,a+'coverage_supported',1)]
    p.create_subscription(TransformStamped,b+'predicted_delta',lambda m,s=s:values[s].append(m.transform.translation.z),qos_profile_sensor_data)
    for name in ('activate','freeze','exit','reset'):
        client[s,name]=p.create_client(Trigger,b+name)
zero=time.time_ns()
load=0.
send=True
def status():
    d=DiagnosticArray()
    d.header.stamp=p.get_clock().now().to_msg()
    for s,serial,mass in [('left','2640142',3.008849596),('right','2640145',2.98820780)]:
        a=DiagnosticStatus(name='/la77_net_wrench/'+s,hardware_id=serial)
        fields=dict(writer_pid='1',calibration_id='synthetic',session_zero=zero,model_kind='physical',
                    tool_version='A10',source_valid='True',mass_kg=mass)
        a.values=[KeyValue(key=k,value=str(v)) for k,v in fields.items()]
        d.status.append(a)
        for flag in pub[s][1:]:
            flag.publish(Bool(data=True))
    diag.publish(d)
def sample():
    if not send:
        return
    for s in sides:
        w=WrenchStamped()
        w.header.frame_id=s+'_ft_sensor_link'
        w.header.stamp=p.get_clock().now().to_msg()
        w.wrench.force.z=load if s=='left' else -load
        pub[s][0].publish(w)
p.create_timer(.08,status)
p.create_timer(.005,sample)
def spin(t):
    end=time.monotonic()+t
    while time.monotonic()<end:
        ex.spin_once(timeout_sec=.003)
def command(s,name):
    f=client[s,name].call_async(Trigger.Request())
    ex.spin_until_future_complete(f,timeout_sec=1.)
    print(s,name,f.result(),flush=True)
    assert f.result().success
try:
    spin(2.)
    for s in sides:command(s,'activate')
    load=12.
    spin(.8)
    print('mm',[(s,len(values[s]),values[s][-1]*1000) for s in sides])
    assert values['left'][-1]>.008 and values['right'][-1]<-.008
    command('left','freeze')
    spin(.05)
    held=values['left'][-1]
    load=0.
    spin(1.5)
    assert values['left'][-1]==held and abs(values['right'][-1])<.001
    command('left','exit')
    command('left','reset')
    send=False
    spin(.12)
    count=len(values['right'])
    send=True
    spin(.2)
    assert len(values['right'])==count and n.channels['right'].state=='FAULT'
    print('PASS isolated ROS 2, release, freeze, exit, reset, timeout',n.channels['right'].reason)
finally:
    ex.shutdown()
    n.destroy_node()
    p.destroy_node()
    rclpy.shutdown()
