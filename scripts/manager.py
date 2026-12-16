#!/usr/bin/env python3
"""Workspace-owned process supervisor. Never adopts or stops external processes."""
import os,sys,time,json,signal,subprocess,pathlib,fcntl,select
ROOT=pathlib.Path(__file__).resolve().parents[1]
STATE=ROOT/'.runtime/processes.json'
BOOT=pathlib.Path('/proc/sys/kernel/random/boot_id').read_text().strip()
ROOT.joinpath('.runtime').mkdir(exist_ok=True)

def proc(pid):
 try:
  raw=pathlib.Path(f'/proc/{pid}/stat').read_text(); fields=raw[raw.rfind(')')+2:].split()
  return dict(start=fields[19],pgid=int(fields[2]),state=fields[0],cmd=pathlib.Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace'))
 except (OSError,ValueError):return None

def owned(row):
 p=proc(row['pid'])
 return row.get('boot')==BOOT and p and p['state']!='Z' and p['start']==row['start'] and p['pgid']==row['pid'] and p['cmd']==row['cmd']

def load():
 return json.loads(STATE.read_text()) if STATE.exists() else {'processes':[]}

def save(state):
 temp=STATE.with_suffix('.tmp');temp.write_text(json.dumps(state,indent=2));temp.replace(STATE)

def stop():
 state=load()
 for sig in (signal.SIGINT,signal.SIGTERM):
  for row in reversed(state['processes']):
   if owned(row):
    print('Stopping',row['name'],row['pid'],sig.name)
    try:os.killpg(row['pid'],sig)
    except ProcessLookupError:pass
  time.sleep(2)
 for row in state['processes']:
  if owned(row):print('STILL_RUNNING; no forced kill:',row['name'],row['pid'])

def query(args,timeout=5):
 try:return subprocess.run(args,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=timeout).stdout
 except subprocess.TimeoutExpired:return 'TIMEOUT'

def status():
 st=load();print('Run:',st.get('log','none'))
 for row in st['processes']:print(row['name'], 'RUNNING' if owned(row) else 'STOPPED_OR_IDENTITY_CHANGED',row['pid'])
 print(query(['ros2','topic','list','--no-daemon'],8))
 if any(owned(x) for x in st['processes']):
  print('IMU receive probe:',query(['ros2','topic','echo','/tiltrotor/imu','sensor_msgs/msg/Imu','--once','--field','header'],5))
 print('MATLAB/Simulink: externally managed; gateway health indicates telemetry availability.')
 if st.get('schema')=='v7':print(query(['ros2','topic','echo','/tiltrotor/v7/gateway_health','std_msgs/msg/String','--once'],6))

def external():
 matches=[]
 for p in pathlib.Path('/proc').iterdir():
  if not p.name.isdigit():continue
  v=proc(int(p.name))
  if not v:continue
  c=v['cmd']
  patterns=('/lib/ros_gz_bridge/parameter_bridge','/lib/vtol_airspeed_bridge/','/lib/vtol_gimbal_control/','/lib/vtol_mission_interface/','/lib/vtol_mission/','/lib/test_gcs/','/lib/tiltrotor_mission_computer_py/','/lib/tiltrotor_telemetry_receiver/','gz sim','gzserver','gz_sim.launch.py')
  if any(x in c for x in patterns) and not any(x in c for x in ('/bin/bash -lc','manager.py','exec_command')):matches.append((p.name,c))
 return matches

def run(profile):
 lock=open(ROOT/'.runtime/launcher.lock','w')
 try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError:raise RuntimeError('Workspace launcher already running')
 if any(owned(x) for x in load()['processes']):raise RuntimeError('Owned processes already running; use status/stop')
 conflicts=external()
 if conflicts:raise RuntimeError('Existing stack must be stopped normally first: '+repr(conflicts))
 schema='v7'
 if os.environ.get('ENABLE_GMS')=='1' and os.environ.get('GMS_HOST') not in ('127.0.0.1','localhost',os.environ.get('APPROVED_GMS_HOST','')):raise RuntimeError('Set APPROVED_GMS_HOST to the reviewed destination before enabling GMS')
 if os.environ.get('ENABLE_JETSON')=='1' and os.environ.get('APPROVED_JETSON_HOST')!='192.168.137.100':raise RuntimeError('Jetson destination approval required: 192.168.137.100')
 log=ROOT/'logs'/time.strftime('%Y%m%d_%H%M%S');log.mkdir(parents=True,exist_ok=True)
 os.environ['RUN_LOG_DIR']=str(log);os.environ['ROS_LOG_DIR']=str(log/'ros')
 st={'log':str(log),'terrain_profile':os.environ.get('VTOL_TERRAIN_PROFILE','mountain'),'schema':schema,'profile':profile,'supervisor':dict(pid=os.getpid(),boot=BOOT,**proc(os.getpid())),'processes':[]};save(st)
 children=[]
 def launch(name,args):
  out=open(log/(name+'.log'),'w')
  p=subprocess.Popen(args,cwd=ROOT,stdout=out,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);out.close()
  # Capture after exec; record the command actually running, not a guessed wrapper.
  time.sleep(.6)
  v=proc(p.pid)
  if not v or p.poll() is not None:raise RuntimeError(f'{name} exited; see {log}/{name}.log')
  st['processes'].append(dict(name=name,pid=p.pid,boot=BOOT,**v));save(st);print('STARTED',name,p.pid,flush=True)
 def ros(name,pkg,exe,*args):launch(name,['ros2','run',pkg,exe,*args])
 def wait_topic(topic,gz=False,required=True):
  deadline=time.monotonic()+int(os.environ.get('WAIT_TIMEOUT_S','120'))
  while time.monotonic()<deadline:
   text=query(['gz','topic','-l'] if gz else ['ros2','topic','list','--no-daemon'],6)
   if topic in text.splitlines():return True
   if children and children[0].poll() is not None:raise RuntimeError('Gazebo exited')
   time.sleep(1)
  if required:raise RuntimeError('Topic timeout: '+topic)
  return False
 def interrupt(*_):raise KeyboardInterrupt
 signal.signal(signal.SIGTERM,interrupt);signal.signal(signal.SIGINT,interrupt)
 try:
  launch('gazebo',['ros2','launch','ros_gz_sim','gz_sim.launch.py','gz_args:=-r '+os.environ['VTOL_WORLD_FILE']])
  air='/world/tiltrotor_test/model/tiltrotor/link/airspeed_link/sensor/air_speed/air_speed'
  wait_topic(air,True);wait_topic('/model/tiltrotor/odometry',True)
  ros('ros_gz_bridge','ros_gz_bridge','parameter_bridge','--ros-args','-p','config_file:='+str(ROOT/'config'/'tiltrotor_e2e_bridges.yaml'))
  ros('sensor_bridge','ros_gz_bridge','parameter_bridge','/rgb_camera@sensor_msgs/msg/Image@gz.msgs.Image','/thermal_camera@sensor_msgs/msg/Image@gz.msgs.Image','/range@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan')
  ros('gimbal_cmd_bridge','ros_gz_bridge','parameter_bridge','/cmd_yaw@std_msgs/msg/Float64@gz.msgs.Double','/cmd_pitch@std_msgs/msg/Float64@gz.msgs.Double','/cmd_roll@std_msgs/msg/Float64]gz.msgs.Double')
  ros('airspeed_bridge','vtol_airspeed_bridge','vtol_airspeed_bridge_node','--ros-args','-p','gz_topic:='+air,'-p','ros_diff_pressure_topic:=/tiltrotor/air_speed/diff_pressure','-p','ros_temperature_topic:=/tiltrotor/air_speed/temperature','-p','publish_rate_hz:=50.0')
  ros('motor_cmd_bridge','vtol_airspeed_bridge','vtol_motor_cmd_bridge_node','--ros-args','-p','input_topic:=/simulink/motor_speed_raw','-p','output_topic:=/tiltrotor/motor_speed_cmd','-p','mode:=velocity','-p','num_channels:=4','-p','normalize_joint_states:='+('true' if profile=='e2e' else 'false'))
  ros('joy_node','joy','game_controller_node')
  if profile in ('full','e2e'):
   ros('mission_telemetry_gateway','vtol_mission_interface','telemetry_gateway_node','--ros-args','-p','input_topic:=/tiltrotor/telemetry_to_missionComputer','-p','print_debug:=false','-p','debug_print_hz:=1.0')
   if os.environ.get('ENABLE_GMS')=='1':ros('telemetry_udp_bridge','tiltrotor_telemetry_receiver','telemetry_udp_bridge','--ros-args','-p','topic_name:=/tiltrotor/telemetry_to_gms','-p','drone_id:=1','-p','udp_host:='+os.environ['GMS_HOST'],'-p','udp_port:='+os.environ['GMS_PORT'],'-p','send_hz:=20.0','-p','print_debug:=false')
   else:print('GMS DISABLED: enable after destination review')
  print('ROS/Gazebo stack started. MATLAB/Simulink is managed manually by the user. status/health/quit available. Gimbal starts after local_pose_ned appears.',flush=True)
  if profile in ('full','e2e'):
   args=[]
   if profile=='e2e':
    from ament_index_python.packages import get_package_share_directory
    configs=pathlib.Path(get_package_share_directory('vtol_mission'))/'config'
    ros('mission_command_interface','vtol_mission_interface','mission_command_interface_node')
    ros('mission_supervisor','vtol_mission','mission_supervisor_node','--ros-args',
        '--params-file',str(configs/'mission_defaults.yaml'),'--params-file',str(configs/'recon_live.yaml'),
        '--params-file',str(configs/'fixed_scan_live.yaml'),
        '-p','recon.project_root:='+str(ROOT),
        '-p','stage23.live.flight_authorized:=true','-p','stage23.live.corridor_reviewed:=true',
        '-p','stage23.live.airspeed_timing_reviewed:=true')
    args=[] # Alpine GUI reads scene placement; do not inject old Mountain poses.
   ros('gcs_2d_map','test_gcs','gcs_2d_map_node',*args)
  gimbal=False;last=0
  while True:
   if profile in ('full','e2e') and not gimbal and time.monotonic()-last>10:
    last=time.monotonic(); topics=query(['ros2','topic','list','--no-daemon'],6)
    if all(t in topics.splitlines() for t in ['/rgb_camera','/thermal_camera','/range','/tiltrotor/joint_states','/tiltrotor/local_pose_ned']):
     if os.environ.get('ENABLE_JETSON')=='1':ros('send_to_board_no_gimbal','vtol_gimbal_control','send_to_board_no_gimbal')
     ros('gimbal_udp_joint_monitor','vtol_gimbal_control','gimbal_udp_joint_monitor','--ros-args','-p','udp_bind_ip:='+('0.0.0.0' if os.environ.get('ENABLE_JETSON')=='1' else '127.0.0.1'))
     if os.environ.get('ENABLE_GIMBAL_TRACKING')=='1':ros('gimbal_tracking_controller','vtol_gimbal_control','gimbal_tracking_controller')
     gimbal=True
   # Child wrappers may exec. Refresh only while original start identity is intact.
   for row in st['processes']:
    p=proc(row['pid'])
    if p and p['start']==row['start'] and p['pgid']==row['pid']:row['cmd']=p['cmd']
   save(st)
   if any(p.poll() is not None for p in children):raise RuntimeError('A managed process exited; inspect logs')
   if sys.stdin.isatty() and select.select([sys.stdin],[],[],1)[0]:
    cmd=sys.stdin.readline().strip()
    if cmd in ('quit','q','exit'):break
    if cmd in ('status','health','list'):status()
   else:time.sleep(1)
 except KeyboardInterrupt:pass
 finally:
  # Refresh own children to account for legitimate exec transitions before shutdown.
  for row in st['processes']:
   p=proc(row['pid'])
   if p and p['start']==row['start'] and p['pgid']==row['pid']:row['cmd']=p['cmd']
  save(st);stop()

if __name__=='__main__':
 try:
  action=sys.argv[1] if len(sys.argv)>1 else 'status'
  if action=='stop':
   supervisor=load().get('supervisor',{})
   current=proc(supervisor.get('pid',-1))
   if current and supervisor.get('boot')==BOOT and current['start']==supervisor.get('start') and current['cmd']==supervisor.get('cmd'):
    os.kill(supervisor['pid'],signal.SIGTERM)
    print('Shutdown requested from verified supervisor',supervisor['pid'])
   else:stop()
  elif action in ('status','monitor'):status()
  elif action=='run':
   profile=sys.argv[2] if len(sys.argv)>2 else 'e2e'
   if profile=='monitor':status()
   elif profile=='e2e':run(profile)
   else:raise ValueError('profile must be e2e or monitor')
  else:raise ValueError('unknown action')
 except Exception as e:print('ERROR:',e,file=sys.stderr);sys.exit(1)
