import json, subprocess, sys, time
from argparse import ArgumentParser
from pathlib import Path
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from robot_rt_control_interfaces.msg import RollingJointControlState
from robot_motion_interfaces.msg import RollingJointTargetBatch
parser=ArgumentParser()
parser.add_argument("--hold-timeout",action="store_true")
args=parser.parse_args()
rclpy.init()
node=rclpy.create_node('r2_fake_backend')
rpz='/rpz_direct/right/alignment'
bus='/motion/rpz/right'
stamp=lambda: node.get_clock().now().nanoseconds
phase='IDLE'
enabled=False
generation=0
notified=False
search_started=None
results=[]
roll=node.create_publisher(RollingJointControlState,'/rt/arms/rolling/state',10)
target=node.create_publisher(RollingJointTargetBatch,'/rt/arms/rolling/target_batch',10)
diag=node.create_publisher(DiagnosticArray,rpz+'/status',10)
flow=node.create_publisher(String,'/cartesian_admittance_stream/status',10)
ready=node.create_publisher(String,bus+'/precontact_reached',10)
end=node.create_publisher(String,'/motion/rpz/suction_confirmed',10)
node.create_subscription(String,bus+'/result',lambda msg:results.append(json.loads(msg.data)),10)
def tick():
 global phase,notified
 if enabled and time.monotonic()-search_started>.1:
  phase='ALIGNING'
  notified=True
 msg=DiagnosticArray()
 msg.header.stamp=node.get_clock().now().to_msg()
 values=dict(phase=phase,reason='',session='1',tare_ready='true',pose_synchronized='true',
   contact_reported=str(phase=='ALIGNING').lower(),valve_notified='false',output_valid=str(phase in ('SEARCHING','ALIGNING')).lower(),source_stamp_ns=str(stamp()))
 msg.status=[DiagnosticStatus(values=[KeyValue(key=k,value=v) for k,v in values.items()])]
 diag.publish(msg)
 roll.publish(RollingJointControlState(state=1 if enabled else (2 if args.hold_timeout and generation>=2 else 0)))
 flow.publish(String(data=json.dumps(dict(active_arm='right' if enabled else None,
     input_enabled=enabled,input_generation=generation,input_error=''))))
def start(req,res):
 global phase
 phase='SEARCHING'
 res.success=True
 return res
def stop(req,res):
 global phase
 phase='IDLE'
 res.success=True
 return res
def switch(req,res):
 global enabled,generation,search_started
 enabled=req.data
 generation+=1
 search_started=time.monotonic()
 res.success=True
 return res
node.create_service(Trigger,rpz+'/start',start)
node.create_service(Trigger,rpz+'/stop',stop)
node.create_service(SetBool,'/rpz_stream_adapter/set_input_enabled',switch)
node.create_timer(.02,tick)
root=Path('runtime/la77-rpz-direct.GPHEwAB5')
proc=subprocess.Popen([sys.executable,str(root/'right-rpz-r2.py'),'--topic-control'])
try:
 deadline=time.monotonic()+10
 while proc.poll() is None and time.monotonic()<deadline:
  rclpy.spin_once(node,timeout_sec=.03)
  if phase=='IDLE' and generation==0 and ready.get_subscription_count():
   ready.publish(String(data=json.dumps(dict(task_id='isolated-1',stamp_ns=stamp(),right_ready=True))))
  if phase=='ALIGNING' and enabled:
   end.publish(String(data=json.dumps(dict(task_id='isolated-1',stamp_ns=stamp(),side='right'))))
 for _ in range(5):rclpy.spin_once(node,timeout_sec=.02)
 assert (proc.poll()!=0 if args.hold_timeout else proc.poll()==0) and not enabled, (proc.poll(),results)
 assert [(r['status'],r['reason']) for r in results]==[
   ('STOP_PENDING','ENDED_BY_SUCTION'),
   ('FAILED','ROLLING_HOLD_TIMEOUT') if args.hold_timeout else ('SUCCEEDED','ENDED_BY_SUCTION')],results
 print('PASS: precontact topic, matching vacuum-confirmed end, bridge closed, fresh HOLDING and SUCCEEDED')
finally:
 if proc.poll() is None:proc.terminate()
 proc.wait(timeout=4)
 node.destroy_node()
 rclpy.shutdown()
