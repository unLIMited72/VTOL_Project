from pathlib import Path
import time,json,signal,os
import numpy as np
import cv2
from PIL import ImageGrab
D=Path(__file__).parent
bbox=(800,850,1760,1390); fps=15.;duration=1800
stop=False
signal.signal(signal.SIGINT,lambda *args:globals().__setitem__('stop',True))
signal.signal(signal.SIGTERM,lambda *args:globals().__setitem__('stop',True))
(D/'recorder.pid').write_text(str(os.getpid()))
start=time.monotonic();segment=0;total=0
while not stop and time.monotonic()-start<duration:
 name=D/f'capture_{segment:03}.mp4'
 if name.exists():raise RuntimeError('Recording already exists')
 w=cv2.VideoWriter(str(name),cv2.VideoWriter_fourcc(*'mp4v'),fps,(960,540))
 if not w.isOpened():raise RuntimeError('Cannot open MP4 encoder')
 t0=time.monotonic();frames=0;last=None
 try:
  while not stop and time.monotonic()-t0<30:
   im=ImageGrab.grab(bbox=bbox);last=cv2.cvtColor(np.array(im),cv2.COLOR_RGB2BGR)
   w.write(last);frames+=1;total+=1
   if frames==1:
    im.save(D/'recording_preview.png')
    print(json.dumps({'recording':str(name),'bbox':bbox,'fps':fps}),flush=True)
   due=t0+frames/fps;time.sleep(max(0,due-time.monotonic()))
 finally:w.release()
 elapsed=time.monotonic()-t0
 cap=cv2.VideoCapture(str(name));ok,frame=cap.read();count=cap.get(cv2.CAP_PROP_FRAME_COUNT);cap.release()
 status={'segment':segment,'frames':frames,'decoded':bool(ok),'file_frames':count,'wall_seconds':elapsed,'effective_capture_fps':frames/elapsed,'total_frames':total,'elapsed_seconds':time.monotonic()-start}
 with (D/'recording_status.jsonl').open('a') as f:f.write(json.dumps(status)+'\n')
 print(json.dumps(status),flush=True)
 if not ok:raise RuntimeError('Recorded clip cannot be decoded')
 segment+=1
print('RECORDING_STOPPED',flush=True)
