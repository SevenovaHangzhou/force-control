import json,time,sys
side=sys.argv[1] if len(sys.argv)>1 else "right"
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped,WrenchStamped
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
rclpy.init()
node=rclpy.create_node('rpz_r2_synthetic')
p=node.create_publisher(PoseStamped,f'/rpz/{side}/actual_cup_pose',10)
w=node.create_publisher(WrenchStamped,f'/la77_rpz_direct/{side}/channels/{side}/external_wrench',qos_profile_sensor_data)
states={}
marks={}
t0=time.monotonic()
x=0.
velocity=0.
def status(msg):
 states.clear()
 states.update({v.key:v.value for v in msg.status[0].values})
 phase=states.get('phase')
 if phase in ('TARE','SEARCHING','ALIGNING','ALIGNED_CANDIDATE','FAULT'):
  marks.setdefault(phase,time.monotonic())
node.create_subscription(DiagnosticArray,f'/rpz_direct/{side}/alignment/status',status,10)
def tick():
 global x,velocity
 now=node.get_clock().now().to_msg()
 pose=PoseStamped()
 pose.header.stamp=now
 pose.header.frame_id='arm_carriage'
 pose.pose.orientation.w=1.
 pose.pose.position.x=x
 sample=WrenchStamped()
 sample.header.stamp=now
 sample.header.frame_id=f'{side}_ft_sensor_link'
 sample.wrench.force.z=-min(30.,max(0.,(x-.036)*750))
 p.publish(pose)
 w.publish(sample)
 if states.get('output_valid')=='true':
  velocity=float(states.get('forward_velocity_mps','0'))
 else:
  velocity=0.
 x+=velocity*.004
node.create_timer(.004,tick)
def spin_until(predicate,seconds):
 end=time.monotonic()+seconds
 while not predicate() and time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=.01)
 if not predicate():
  raise RuntimeError(str(states))
def call(client,req):
 assert client.wait_for_service(timeout_sec=4)
 future=client.call_async(req)
 spin_until(future.done,4)
 answer=future.result()
 assert answer.success,answer
life=node.create_client(ChangeState,f'/rpz_direct/{side}/alignment/change_state')
for transition in (1,3):
 req=ChangeState.Request()
 req.transition.id=transition
 call(life,req)
spin_until(lambda:states.get('phase')=='IDLE' and states.get('reason')=='',5)
ready_at=time.monotonic()+.3
spin_until(lambda: time.monotonic()>=ready_at,1)
t0=time.monotonic()
call(node.create_client(Trigger,f'/rpz_direct/{side}/alignment/start'),Trigger.Request())
spin_until(lambda:states.get('phase') in ('ALIGNED_CANDIDATE','FAULT'),12)
print(json.dumps(dict(total_s=round(time.monotonic()-t0,3), stages={k:round(v-t0,3) for k,v in marks.items()},
       tare_source=states.get("tare_source"),tare_latency_ms=states.get("tare_latency_ms"),force_n=states.get('seat_mean_force_n'),reason=states.get('reason')),ensure_ascii=False))
assert states.get('phase')=='ALIGNED_CANDIDATE'
node.destroy_node()
rclpy.shutdown()
