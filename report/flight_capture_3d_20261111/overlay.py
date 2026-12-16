from pathlib import Path
import json,time,math,threading,os
import numpy as np
import rclpy
from rclpy.node import Node as RosNode
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import String,Float64MultiArray
from nav_msgs.msg import Odometry
from gz.transport13 import Node as GzNode
from gz.msgs10.marker_pb2 import Marker
from gz.msgs10.marker_v_pb2 import Marker_V
from gz.msgs10.boolean_pb2 import Boolean
D=Path(__file__).parent
rclpy.init();rn=RosNode('report_3d_path_observer');gn=GzNode();lock=threading.Lock()
state={'phase':'UNKNOWN','mode':-1};route=[];trail=[];revision=0;lastlog=0
try:
 for line in (D/'state_frames.jsonl').read_text().splitlines()[-6000:]:
  q=json.loads(line).get('world')
  if q and (not trail or math.dist(q,trail[-1])>=.5):trail.append(q)
except FileNotFoundError:pass
log=(D/'state_frames.jsonl').open('a',buffering=1)
def plan(m):
 global route,revision
 try:
  p=json.loads(m.data)
  if p.get('state')!='CONFIGURED':return
  points=[list(map(float,q['world'])) for q in p['route']]
  with lock:route=points;revision+=1
  (D/'mission_plan.json').write_text(json.dumps(p,indent=2));print('PLAN',len(points),flush=True)
 except Exception as e:print('PLAN_ERROR',str(e),flush=True)
def raw(m):
 if len(m.data)<27:return
 a=m.data
 with lock:state.update(sim_time=a[0],ned=list(a[1:4]),velocity_ned=list(a[7:10]),airspeed=a[12],roll_deg=math.degrees(a[13]),pitch_deg=math.degrees(a[14]),yaw_rad=a[15],mode=int(a[24]),received=time.monotonic())
def status(m):
 try:
  s=json.loads(m.data)
  with lock:state['phase']=s.get('phase','UNKNOWN')
 except Exception:pass
def odom(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation;xyz=[p.x,p.y,p.z];t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 with lock:
  state.update(world=xyz,world_quaternion=[q.x,q.y,q.z,q.w],odom_sim_time=t)
  if not trail or math.dist(xyz,trail[-1])>=.5:trail.append(xyz)
  data=dict(state)
 log.write(json.dumps({'wall_monotonic':time.monotonic(),**data})+'\n')
rn.create_subscription(String,'/tiltrotor/mission/plan',plan,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
rn.create_subscription(Float64MultiArray,'/tiltrotor/telemetry_to_missionComputer',raw,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
rn.create_subscription(String,'/tiltrotor/mission/supervisor_status',status,10)
rn.create_subscription(Odometry,'/tiltrotor/odom',odom,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
threading.Thread(target=lambda:rclpy.spin(rn),daemon=True).start()
def marker(idx,color,points,dashed=False):
 m=Marker();m.ns='report_flight_paths';m.id=idx;m.action=Marker.ADD_MODIFY;m.type=Marker.TRIANGLE_LIST;m.visibility=Marker.GUI;m.pose.orientation.w=1;m.scale.x=m.scale.y=m.scale.z=1
 for c in [m.material.ambient,m.material.diffuse,m.material.emissive]:c.r,c.g,c.b,c.a=color
 # Thin hexagonal tubes: pure GUI geometry, no collision or physical forces.
 def tube(a,b):
  a=np.array(a);b=np.array(b);v=b-a;l=np.linalg.norm(v)
  if l<1e-6:return
  v/=l;u=np.cross(v,[0,0,1] if abs(v[2])<.95 else [1,0,0]);u/=np.linalg.norm(u);w=np.cross(v,u)
  ring=[.025*(math.cos(k*math.pi/3)*u+math.sin(k*math.pi/3)*w) for k in range(6)]
  for k in range(6):
   j=(k+1)%6
   for t in [a+ring[k],b+ring[j],b+ring[k],a+ring[k],a+ring[j],b+ring[j]]:
    p=m.point.add();p.x,p.y,p.z=map(float,t)
 for a,b in zip(points,points[1:]):
  if dashed:
   d=math.dist(a,b)
   for start in np.arange(0,d,5.):
    end=min(start+3,d);tube(np.array(a)+(np.array(b)-a)*start/d,np.array(a)+(np.array(b)-a)*end/d)
  else:tube(a,b)
 return m
sent=-1
try:
 while True:
  with lock:s=dict(state);r=list(route);rev=revision;tr=list(trail[-700:])
  arr=Marker_V()
  if rev!=sent and len(r)>1:arr.marker.add().CopyFrom(marker(1,(1,.8,0,1),r,True))
  if len(tr)>1:arr.marker.add().CopyFrom(marker(2,(0,1,1,1),tr))
  if arr.marker:
   ok,res=gn.request('/marker_array',arr,Marker_V,Boolean,1000)
   s['marker_ok']=bool(ok and res.data)
   if s['marker_ok']:sent=rev
  s['route_points']=len(r);s['trail_points']=len(tr);s['observer_wall']=time.monotonic()
  (D/'overlay_status.json').write_text(json.dumps(s))
  if time.monotonic()-lastlog>10:print(json.dumps(s),flush=True);lastlog=time.monotonic()
  time.sleep(.25)
finally:
 log.close();rclpy.shutdown()
