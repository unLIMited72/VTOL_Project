from pathlib import Path
import time,threading,json,math,subprocess
import numpy as np
import cv2,rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from std_msgs.msg import String,Float64MultiArray
from PIL import ImageGrab,Image
D=Path(__file__).parent
rclpy.init();node=Node('report_turn_camera_observer')
state={'phase':'UNKNOWN','mode':-1,'roll':0,'yaw':0,'received':0};lock=threading.Lock()
def status(m):
 try:
  q=json.loads(m.data)
  with lock:state['phase']=q.get('phase','UNKNOWN')
 except Exception:pass
def raw(m):
 if len(m.data)<27:return
 a=m.data
 with lock:state.update(mode=int(a[24]),roll=math.degrees(a[13]),pitch=math.degrees(a[14]),yaw=a[15],sim_time=a[0],airspeed=a[12],received=time.monotonic())
node.create_subscription(String,'/tiltrotor/mission/supervisor_status',status,10)
node.create_subscription(Float64MultiArray,'/tiltrotor/telemetry_to_missionComputer',raw,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
threading.Thread(target=lambda:rclpy.spin(node),daemon=True).start()
def snap():
 with lock:s=dict(state)
 try:s['overlay']=json.loads((D/'overlay_status.json').read_text())
 except Exception:pass
 return s
def turning(s):return s['mode']==4 and abs(s['roll'])>=6 and time.monotonic()-s['received']<1 and s['phase'] in ('SURVEY','FW_ENTRY')
start=time.monotonic();lastlog=0;shots=[]
angles=[('rear_oblique',(-2.5,-4,1.8)),('side',(4,-1,1.2)),('high_oblique',(-1,-1,5.5))]
try:
 index=0
 while index<len(angles):
  label,offset=angles[index]
  good=0
  while True:
   t=time.monotonic();s=snap()
   if t-start>1500:raise RuntimeError('No eligible SURVEY turn before observer timeout')
   if t-lastlog>15:
    print(json.dumps({'waiting_angle':label,**s}),flush=True);lastlog=t
    (D/'observer_status.json').write_text(json.dumps(s))
   good=good+1 if turning(s) else 0
   if good>=10:break
   time.sleep(.1)
  x,y,z=offset
  req=f'track_mode: FOLLOW_LOOK_AT follow_target: {{name: "tiltrotor"}} track_target: {{name: "tiltrotor"}} follow_offset: {{x: {x} y: {y} z: {z}}} follow_pgain: 1.0 track_pgain: 1.0'
  subprocess.run(['gz','topic','-t','/gui/track','-m','gz.msgs.CameraTrack','-p',req],check=True,timeout=12)
  time.sleep(2)
  # 6-second capture, retain telemetry associated with each screen frame.
  frames=[];observations=[];t0=time.monotonic()
  for i in range(90):
   im=ImageGrab.grab(bbox=(490,890,1450,1430)).convert('RGB');frames.append(im);observations.append(snap())
   time.sleep(max(0,t0+(i+1)/15-time.monotonic()))
  writer=cv2.VideoWriter(str(D/f'turn_{index+1}_{label}.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),15,(960,540))
  assert writer.isOpened()
  for im in frames:writer.write(cv2.cvtColor(np.asarray(im),cv2.COLOR_RGB2BGR))
  writer.release()
  # Choose 50 contiguous frames with most FW banked frames; 3x50 frames = 10 s at 15 fps.
  scores=[sum(o['mode']==4 and abs(o['roll'])>=6 for o in observations[k:k+50]) for k in range(41)]
  k=max(range(41),key=lambda k:scores[k]);selected=frames[k:k+50]
  if scores[k]<40:
   print('SHORT_TURN_RETRY '+label,flush=True)
   time.sleep(3)
   continue
  selected[25].save(D/f'turn_{index+1}_preview.png')
  (D/f'turn_{index+1}_telemetry.json').write_text(json.dumps({'view':label,'offset':offset,'selected_start_frame':k,'turn_frames':scores[k],'observations':observations},indent=2))
  shots.extend(selected)
  index+=1
  print(json.dumps({'captured':label,'turn_frames':scores[k],'selected_start':k}),flush=True)
 # Shared palette from evenly sampled thumbnails, no artificial frames.
 thumbs=[im.resize((240,135)) for im in shots[::10]]
 sheet=Image.new('RGB',(240,135*len(thumbs)))
 for i,im in enumerate(thumbs):sheet.paste(im,(0,135*i))
 palette=sheet.quantize(colors=256)
 out=[im.quantize(palette=palette,dither=0) for im in shots]
 durations=[70 if i%3 else 60 for i in range(150)]
 out[0].save(D/'fw_turn_multiangle_10s.gif',save_all=True,append_images=out[1:],duration=durations,loop=0,optimize=False,disposal=2)
 with Image.open(D/'fw_turn_multiangle_10s.gif') as im:
  n=im.n_frames;duration=0
  for i in range(n):im.seek(i);duration+=im.info.get('duration',0)
 assert n==150 and duration==10000,(n,duration)
 (D/'gif_result.json').write_text(json.dumps({'frames':n,'duration_ms':duration,'views':3,'path':str(D/'fw_turn_multiangle_10s.gif')}))
 print('GIF_COMPLETE',flush=True)
finally:
 rclpy.shutdown()
