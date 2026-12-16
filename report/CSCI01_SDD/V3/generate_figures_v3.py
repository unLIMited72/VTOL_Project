"""Document-only SVG authoring; reads source pictures and writes exclusively to V3."""
from pathlib import Path
from html import escape
import math,re,base64,shutil,json
from PIL import Image
V=Path(__file__).resolve().parent;F=V/'figures';P=Path('/home/lab/VTOL_Project_Fianl/picture')
N={1:'system_cscis',2:'csci01_architecture',3:'mission_sequence',4:'external_interfaces',5:'topics_services_buses',6:'mc_controller',7:'fw_controller',8:'vtol_stateflow',9:'forward_transition',10:'back_transition',11:'actuator_mixing',12:'path_generation',13:'route_cursor',14:'mc_home_approach',15:'l1_guidance',16:'mission_flight_modes',17:'control_authority',18:'ros2_graph',19:'telemetry_flow',20:'e2e_evidence'}
T={1:'전체 시스템 운용 및 4개 CSCI 책임 구성도',2:'CSCI-01의 9개 CSC 및 실행환경 구조도',3:'ROI 계산에서 START와 착륙 완료까지의 시퀀스',4:'외부 센서·구동기·GMS·Payload 연동도',5:'CSCI-01 내부 Topic·Service·Bus 연결도',6:'MC 위치·속도·자세·각속도 제어 신호 흐름',7:'FW Va·고도·L1 입력에서 추력·자세까지의 구조',8:'실제 비행모드 Stateflow 전이도',9:'MC→FW 정천이 실행 과정',10:'FW→MC 역천이 및 MC 안정화 과정',11:'Actuator Allocation & Mixing',12:'직사각형 입력과 후보 경로 생성 구조',13:'RoutePoint·Lane·Segment Cursor와 경로 갱신',14:'MC Home 접근 및 복귀 유도',15:'FW L1·Eta의 기하와 고도·속도 Profile',16:'Mission FSM과 실제 Flight Mode 관계',17:'자동·수동 제어권 전환',18:'ROS2 노드·Topic·Service 구성',19:'Telemetry 데이터 흐름',20:'Gazebo E2E 통합 검증 및 근거 연결'}
class D:
 def __init__(self,n,w=1400,h=1000):
  self.n=n;self.w=w;self.h=h;self.a=[f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="{w}" height="{h}" viewBox="0 0 {w} {h}" role="img"><title>{escape(T[n])}</title><rect width="100%" height="100%" fill="white"/><g font-family="Noto Sans CJK KR, NanumGothic, DejaVu Sans, sans-serif" fill="#172b4d">'];self.text(35,45,f'그림 {n}. {T[n]}',26,bold=True)
 def text(self,x,y,t,size=22,bold=False,anchor='start',color='#172b4d'):
  for i,line in enumerate(t.split('\n')):self.a.append(f'<text x="{x}" y="{y+i*(size+7)}" font-size="{size}" font-weight="{"bold" if bold else "normal"}" text-anchor="{anchor}" fill="{color}">{escape(line)}</text>')
 def box(self,x,y,w,h,t,c='#edf4fa',size=22):
  self.a.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="{c}" stroke="#526b84" stroke-width="1.8"/>');self.text(x+w/2,y+30,t,size,anchor='middle')
 def arrow(self,points,dash=False,color='#34495e',head=True):
  self.a.append('<polyline points="'+' '.join(f'{x},{y}' for x,y in points)+f'" fill="none" stroke="{color}" stroke-width="2.2"'+(' stroke-dasharray="8 5"' if dash else '')+'/>')
  if head:
   a,b=points[-2:];dx=b[0]-a[0];dy=b[1]-a[1];l=math.hypot(dx,dy);u=(dx/l,dy/l);c=(b[0]-12*u[0]+5*u[1],b[1]-12*u[1]-5*u[0]);e=(b[0]-12*u[0]-5*u[1],b[1]-12*u[1]+5*u[0]);self.a.append(f'<path d="M{c[0]},{c[1]} L{b[0]},{b[1]} L{e[0]},{e[1]}" fill="none" stroke="{color}" stroke-width="2.2"/>')
 def path(self,d,color='#25738c',dash=False):self.a.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="3"'+(' stroke-dasharray="6 5"' if dash else '')+'/>')
 def dot(self,x,y):self.a.append(f'<circle cx="{x}" cy="{y}" r="6" fill="#172b4d"/>')
 def save(self,source):
  self.text(35,self.h-30,source,17,color='#526070');self.a.append('</g></svg>');(F/f'fig_{self.n:02}_{N[self.n]}.svg').write_text('\n'.join(self.a))
# Existing figure 1: necessary re-layout to put four CSCI peers on one level.
d=D(1,1500,940);d.box(470,100,560,80,'산불 대응 VTOL 무인항공기 통합 시스템\n4개 CSCI: 동일 계층의 책임 분류','#e8edf3')
for x,txt,c in [(25,'CSCI-01\n비행제어·자율비행\nMission Computer','#e4f0fa'),(400,'CSCI-02\n임무장비 제어\n짐벌·카메라','#e8f4ec'),(775,'CSCI-03\n지상 모니터링\nGMS','#f5efdf'),(1150,'CSCI-04\n화재확산 예측\n강화학습 기반 모델','#f3eef8')]:
 d.box(x,270,325,125,txt,c);d.arrow([(750,180),(750,220),(x+162,220),(x+162,270)],head=False)
d.text(40,450,'위 연결선: 구성 소속 / 아래 화살표: 실제 운용 데이터 흐름',21)
d.box(25,540,325,110,'기체·Gazebo\n센서 / 구동기\n시뮬레이션 환경','#f0f1f3')
d.arrow([(90,395),(90,540)]);d.text(30,510,'제어출력',19);d.arrow([(275,540),(275,395)],dash=True);d.text(280,510,'상태',19)
d.arrow([(350,350),(400,350)]);d.text(350,330,'상태',17)
d.arrow([(350,385),(370,385),(370,700),(935,700),(935,395)]);d.text(470,680,'Telemetry → UDP → GMS',23)
d.text(1150,475,'직접 비행명령 연결 없음\n상세 내용: CSCI-04 문서',19)
d.text(40,780,'test_gcs의 임무 입력 어댑터: CSCI-01 책임 / 모니터링 화면: 별도 논리 역할\n하나의 실행 프로그램에 기능이 함께 있어도 Mission Computer와 GMS는 구분한다.',22)
d.save('근거: scripts/manager.py, mission_node.cpp, telemetry_udp_bridge_node.py / CSCI 책임 경계')
# Sequence: internal library calls distinguished from network transactions.
d=D(3,1680,1490);xs=[90,300,510,720,930,1140,1350,1560];labels=['사용자','GCS / GUI','MissionNode','Path Planner','Supervisor','ROS2 Relay','Simulink','Gazebo']
for x,label in zip(xs,labels):d.box(x-78,90,156,65,label,size=18);d.arrow([(x,155),(x,1370)],dash=True,head=False)
events=[(0,1,'ROI 설정'),(1,2,'경로 계산 / configure'),(2,3,'후보 계산 (라이브러리)'),(3,2,'최종 경로·설정'),(2,1,'plan / Preview'),(1,2,'APPLY · 임무 고정'),(0,1,'START'),(1,2,'start 서비스'),(2,4,'준비 · 임무 실행'),(2,6,'자동 제어권 획득 (SetBool)'),(4,2,'ENGINE_START 요청'),(2,5,'command10'),(5,6,'검증된 명령 전달'),(6,7,'MC 이륙 → 정천이 → FW 비행'),(7,6,'센서·기체 상태'),(6,2,'raw27 / 실제 모드'),(2,4,'상태에 따른 다음 단계'),(6,7,'역천이 → MC Home 접근 → 착륙'),(0,1,'지면 접촉 확인'),(1,2,'confirm_touchdown 서비스'),(2,5,'FLIGHT_STOP → ENGINE_STOP'),(5,6,'명령 전달'),(6,2,'EngineOff 관측'),(2,1,'COMPLETE')]
for i,(a,b,t) in enumerate(events):
 y=205+i*48;d.arrow([(xs[a],y),(xs[b],y)],dash=b<a);d.text((xs[a]+xs[b])/2,y-8,t,17,anchor='middle')
d.text(35,1415,'모드 요청·구동기·피드백 루프를 단계 묶음으로 표시. Planner·Supervisor는 별도 ROS2 노드가 아닌 내부 구현체.',19)
d.save('근거: recon_interface.cpp, live_sequence.cpp, supervisor_flight.cpp, command_interface_node.py')
# External interfaces
d=D(4,1400,1010);d.box(480,330,440,160,'CSCI-01\nROS2 Mission Computer\nSimulink 비행제어·명령 처리','#e4f0fa')
d.box(35,100,350,125,'Gazebo 센서·기체 상태\nodom / IMU / GNSS\nairspeed / joint_states','#f0f1f3');d.box(35,330,350,100,'ROS/Gazebo Bridge\n메시지·좌표 변환');d.arrow([(210,225),(210,330)]);d.arrow([(385,380),(480,380)])
d.box(1030,100,330,100,'Joystick\n수동 명령 입력');d.arrow([(1195,200),(1195,270),(800,270),(800,330)])
d.box(1030,590,330,120,'CSCI-02 임무장비\nlocal_pose_ned\nattitude_euler','#e8f4ec');d.arrow([(920,440),(975,440),(975,650),(1030,650)])
d.box(480,710,440,110,'CSCI-03 GMS\ntelemetry_to_gms → UDP\n192.168.0.13:14550','#f5efdf');d.arrow([(700,490),(700,710)]);d.text(720,590,'GMS 전용 상태 배열',19)
d.box(35,590,350,120,'구동기 Bridge\n모터 속도 / 틸트각\n제어면 각도');d.arrow([(480,455),(430,455),(430,650),(385,650)])
d.box(35,805,350,90,'Gazebo 구동기\n로터·틸트·제어면','#f0f1f3');d.arrow([(210,710),(210,805)])
d.text(480,910,'CSCI-02/03은 외부 경계만 표시하며 내부 알고리즘은 포함하지 않는다.',19)
d.save('근거: bridge YAML, manager.py, main.slx Vehicle State & Telemetry Interface, UDP bridge')
# Internal topics / service / bus
pre='/tiltrotor/'
d=D(5,1500,1180);d.text(40,95,'실선: Topic / 점선: Service / 녹색: 모델 Bus',21)
d.box(40,150,380,95,'MissionNode / Supervisor\nCSC-06·07·09');d.box(550,150,360,95,'Command Interface\nRelay · CSC-09');d.box(1050,150,410,95,'MissionCommandDecoder\n모델 명령 처리 · CSC-08')
d.arrow([(420,195),(550,195)]);d.arrow([(910,195),(1050,195)])
d.text(40,290,'Topic: /tiltrotor/mission/command_input → Relay → /tiltrotor/mission/command',22)
d.text(40,325,'command10: [ID, op, N, E, D, yaw, Va, h, L1, Eta] · Float64MultiArray',22)
d.box(1050,390,410,100,'MissionSetpointAdapter\nMCCommandBus / FWCommandBus');d.arrow([(1255,245),(1255,390)])
d.box(570,390,350,100,'MC / FW Controller\nCSC-01 / CSC-02','#e8f4ec');d.arrow([(1050,440),(920,440)],color='#27764c')
d.box(40,390,390,100,'ControlAuthorityManager\nCSC-08 / モ델의 source 선택'.replace('モ델','모델'),'#f8f1df')
d.arrow([(230,245),(230,390)],dash=True);d.text(40,550,'Service: request_source (MissionNode Wrapper) → select_source (Simulink)',21)
d.text(40,585,'전체 접두사 /tiltrotor/control/ · SetBool: false=Manual / true=Mission',21)
d.box(570,650,350,100,'Allocation / Mixer\nCSC-04','#e8f4ec');d.arrow([(745,490),(745,650)],color='#27764c')
d.box(1050,650,410,100,'Actuator Interface\nActuatorCommandBus','#e8f4ec');d.arrow([(920,700),(1050,700)],color='#27764c')
d.box(40,800,390,110,'MissionNode / Gateway\nCSC-07·09\n기체 상태·모드 수신');d.box(1030,900,430,100,'MissionComputerTelemetryBuilder\nraw27 생성 · CSC-09');d.arrow([(1030,950),(230,950),(230,910)],color='#7d568b')
d.text(460,925,'/tiltrotor/telemetry_to_missionComputer',21)
d.text(40,1050,'Mode Request → CSC-03 Guard·모드 관리 → 제어기 / Mixer 정책\nService 성공과 raw27의 실제 모드 피드백은 서로 다른 확인이다.',22)
d.save('근거: mission_node.cpp, command_protocol.py, main.slx chart_597/626/648/477 및 Bus 정의')
# Forward transition
for n,steps,notes,source in [
(9,['ROS2 전방 천이 준비 / REQUEST_FW','ForwardTransitionEntryGuard\nmode_to_fw_cmd + fw_transition_entry_ready','FWTransition / AccelHold\n틸트 목표 20° · 가속','TiltSweep\ntilt_sweep_ready → 틸트 목표 90°','Complete\nfw_complete_condition → fw_transition_complete','실제 FWMode 관측 → ROS2 FW 안정화'],['주요 완료 조건: Va ≥ 15 m/s, 틸트 ≥ 88°\n양 틸트 차이 및 확인 시간 조건 적용','ControllerPolicy / AirspeedPolicy / MotorPolicy\nTiltPolicy / SurfacePolicy를 단계별로 생성','AbortReturn은 AccelHold 또는 TiltSweep에서 진입\nfw_transition_abort_detected → 틸트 MC 복귀\ntilt_mc_ready → AbortComplete → MCMode','예약 거리 450 m + runout 200 m는 계획값\n실제 완료는 Guard와 상태 피드백으로 판단'],'chart_196/257/309/324, Transition policy 함수, supervisor_flight.cpp'),
(10,['ROS2 FW_RETURN / 역천이 준비\n말단 직선에서 Va 20 m/s 회복','BackTransitionEntryGuard\nmode_to_mc_cmd + mc_transition_entry_ready','MCTransition / DecelHold\n틸트 90° 유지 · Va 목표 15 m/s','TiltSweep → MotorBlend\n평균 틸트 ≤ 10° → MC 모터 혼합','Complete → 실제 MCMode\n평균 틸트 ≤ 2° → mc_transition_complete','ROS2 MC_STABILIZE_AFTER_BACK\n안정화 확인 → MC_HOME_APPROACH'],['입구 Guard: Va ≥ 18 m/s, 수직속도·자세·틸트 조건\n확인 시간 조건은 현행 모델 설정 사용','decel_complete: Va ≤ 16 m/s\nTiltSweep: 틸트 목표 0°, Va 목표 8 m/s','위 단계는 Simulink 내부 Phase\n마지막 안정화는 ROS2 Mission Phase\n두 상태 계층을 혼합하지 않는다.','복귀 예약: 역천이 200 m + 감속 50 m + 여유 50 m\n300 m 계획 공간을 사용'],'chart_209/286, system_param.transition.back, supervisor_flight.cpp')]:
 d=D(n,1500,1120)
 for i,st in enumerate(steps):
  y=115+i*145;d.box(40,y,800,100,st,size=23)
  if i<5:d.arrow([(440,y+100),(440,y+145)])
 for i,note in enumerate(notes):d.box(900,130+i*220,550,160,note,c='#f8f4e9',size=20)
 if n==9:
  d.arrow([(840,450),(875,450),(875,640),(900,640)],dash=True);d.text(40,1040,'reset은 내부 Phase를 Idle로 복귀시킨다. 상위 비행모드와는 별도 계층이다.',20)
 else:d.text(40,1040,'역천이 Abort 상태를 추가하지 않는다. MC 안정화 후 현재 위치에서 Home 접근을 시작한다.',20)
 d.save('근거: '+source)
# Actuator
d=D(11,1500,1120);d.box(40,130,470,110,'MC Control Allocation\n총 추력·모멘트 → ω_MC\n비대칭 arm / thrust_alpha');d.box(990,130,470,110,'FW Control Allocation\n추력·모멘트 → ω_FW / 제어면\n차동 추력·공력 효율·Trim')
d.box(520,350,460,120,'MotorCommandMixer\n전방 1·3: MC/FW 속도 혼합\n후방 2·4: MC 속도 × rear weight');d.arrow([(275,240),(275,410),(520,410)]);d.arrow([(1225,240),(1225,410),(980,410)])
d.box(40,550,440,100,'TiltCommandMixer\n좌·우 전방 틸트 목표');d.box(530,550,440,100,'ActuatorMixing 정책\n모드·천이 Phase / spool');d.box(1020,550,440,100,'SurfaceCommandMixer\nFW 제어면 enable / 선택')
d.arrow([(750,550),(750,470)],dash=True);d.arrow([(530,600),(480,600)],dash=True);d.arrow([(970,600),(1020,600)],dash=True)
d.box(460,770,580,100,'Actuator Interface → ROS2 Bridge\n모터 속도 / 틸트각 / 제어면각 → Gazebo');d.arrow([(260,650),(260,820),(460,820)]);d.arrow([(1240,650),(1240,820),(1040,820)]);d.arrow([(750,470),(750,500),(495,500),(495,740),(750,740),(750,770)])
d.text(40,945,'배열 1-based → Gazebo motorNumber(0-based) / 기체 앞쪽 +X, 왼쪽 +Y',22)
d.text(40,990,'1 → rotor_0 전방 오른쪽   |   2 → rotor_1 후방 왼쪽   |   3 → rotor_2 전방 왼쪽   |   4 → rotor_3 후방 오른쪽',20)
d.text(40,1030,'혼합 대상은 추력 N이 아닌 모터 각속도 rad/s이다. 실제 Bridge의 채널 순서를 유지한다.',21)
d.save('근거: main.slx chart_401/410/417/438, vtol_motor_cmd_bridge.cpp, model.sdf rotor pose/motorNumber')
# Cursor
d=D(13,1400,1020);d.text(40,105,'상태 기반 순차 진행: 현재 Segment를 먼저 평가하고 통과 조건을 만족하면 다음 Segment로 이동',21)
d.path('M 140 320 L 1090 320 A 100 100 0 0 1 1090 520 L 140 520 A 100 100 0 0 0 140 720 L 1090 720')
for x in [180,440,700,960,1090]:d.dot(x,320)
d.text(120,280,'Lane 0',23);d.text(120,480,'Lane 1',23);d.text(120,680,'Lane 2',23)
d.arrow([(440,320),(700,320)],color='#b55c22');d.text(420,230,'현재 Cursor: Segment a → b',24);d.text(420,365,'a',22);d.text(690,365,'b',22)
d.dot(530,410);d.text(550,440,'기체 p',22);d.arrow([(530,410),(530,320)],dash=True,head=False);d.text(520,295,'p⊥',23)
d.dot(845,320);d.text(790,285,'목표 q',22);d.arrow([(530,410),(845,320)],dash=True);d.arrow([(700,320),(960,320)]);d.text(760,375,'다음 Segment',21)
d.text(40,825,'RoutePoint: World 위치 / Heading / scan flag / lane 정보\n끝점 통과 + 진행 방향 + 횡오차 조건 → Cursor 증가 → 경로상 Lookahead 목표 계산\n근처의 평행 Lane으로 Cursor를 임의로 다시 선택하지 않는다.',23)
d.save('근거: coverage.hpp, coverage.cpp route_guidance, supervisor_recon.cpp / 식 (24), (27)')
# MC approach
d=D(14,1400,1050);d.text(40,110,'(a) 평면: 현재 상태 포착 → 수평 목표 이동',23,bold=True);d.dot(160,270);d.dot(1150,270);d.arrow([(160,270),(1150,270)]);d.text(85,230,'현재 위치 p',23);d.text(1080,230,'Home',23);d.dot(520,270);d.text(420,320,'목표 p_sp (한 번에 제한된 거리만 이동)',21)
d.box(130,390,1120,105,'MC 명령: NED X / Y / Z + 절대 Yaw\nWorld 목표 → N = Y−oY, E = X−oX, D = oZ−Z · 현재 Yaw 포착',size=23)
d.text(40,565,'(b) 측면: 수평 접근과 하강을 함께 수행',23,bold=True)
d.path('M 100 865 L 300 840 L 430 820 L 600 850 L 820 865 L 1180 865',color='#697d5b')
d.path('M 120 660 L 350 700 L 650 760 L 1050 790 L 1180 790 L 1180 850')
d.path('M 120 790 L 300 765 L 430 745 L 600 775 L 820 790 L 1180 790',color='#a07c37',dash=True)
d.text(140,625,'현재 기체 고도',21);d.text(470,680,'수평 ≤ 2 m/s · 하강 ≤ 0.3 m/s',22);d.text(550,830,'지형 Corridor + 이격 하한',21);d.text(1080,910,'Home 고정 하강',20)
d.text(40,960,'지형 하한·추종오차 Gate 적용 → Home 안정화 → 착륙 → 사용자 접촉 확인 → 정지',21)
d.save('근거: supervisor_recon.cpp, supervisor_flight.cpp, recon.cpp mc_home_corridor_floor / 식 (23)')
# Dual layer mapping exact grouped phases
d=D(16,1500,1170);d.text(45,100,'상위 임무 단계는 진행 목적, 하위 Flight Mode는 실제 제어기 상태를 나타낸다.',22)
phase=[('START / 명령 준비','EngineOff → Idle'),('MC_TAKEOFF / 방향 정렬','MCMode (2)'),('전방 요청 / FW_STABILIZE','FWTransition (3) → FWMode (4)'),('FW_ENTRY / SURVEY / FW_RETURN','FWMode (4)'),('BACK_TRANSITION_PREPARE / 역천이','FWMode (4) → MCTransition (5)'),('MC_STABILIZE_AFTER_BACK / MC_HOME_APPROACH','MCMode (2)'),('MC_LANDING / TOUCHDOWN_CONFIRM','MCMode (2)'),('FLIGHT_STOP / ENGINE_STOP / COMPLETE','MCMode → Idle → EngineOff')]
for i,(a,b) in enumerate(phase):
 y=170+i*105;d.box(35,y,790,70,a,size=21);d.box(970,y,490,70,b,c='#e8f4ec',size=21);d.arrow([(825,y+25),(970,y+25)]);d.arrow([(970,y+55),(825,y+55)],dash=True)
 if i<7:d.arrow([(430,y+70),(430,y+105)])
d.text(35,1080,'실선: 단계별 목표·모드 요청 관계 / 점선: 실제 모드 관측 → 다음 임무 단계 진행',22)
d.save('근거: Supervisor MissionPhase 분기, live_sequence.cpp, main.slx chart_158 / CSC-07 ↔ CSC-03')
# Authority
d=D(17,1500,1060);d.box(40,130,430,100,'Joystick → ManualController\n수동 MC / FW 목표');d.box(1020,130,440,100,'Mission Computer → command10\nMissionCommandDecoder')
d.box(1020,330,440,100,'MissionSetpointAdapter\n자동 MC / FW 목표');d.arrow([(1240,230),(1240,330)])
d.box(510,330,450,120,'ControlAuthorityManager\n초기 source = Manual (0)\nMission 준비 + 천이 잠금 검사','#f8f1df')
d.box(510,130,450,100,'Source Request (SetBool)\nrequest_source → select_source');d.arrow([(735,230),(735,330)],dash=True)
d.box(510,610,450,110,'자동·수동 목표 선택\n모델 내부 source 상태 사용\nMC / FW Controller 입력');d.arrow([(735,450),(735,610)],dash=True);d.arrow([(255,230),(255,665),(510,665)]);d.arrow([(1240,430),(1240,665),(960,665)])
d.text(40,820,'수동 개입: MANUAL_PAUSED / 진행률 보존\n자동 복귀 선택: 현재 상태에서 RTH 경로 준비 → Mission 제어권 요청 → 복귀\nraw27에는 active_source 필드를 추가하지 않는다. Source 응답과 실제 모드 관측을 구분한다.',23)
d.save('근거: main.slx chart_597/626/648, mission_node.cpp, supervisor_recon.cpp / CSC-08·07·09')
# ROS graph labels actual runtime
d=D(18,1600,1150);d.box(40,140,440,100,'gcs_2d_map_node\nGUI 임무 입력 / 상태 표시');d.box(620,140,510,100,'mission_supervisor_node\nMissionNode + Planner + Supervisor');d.arrow([(480,170),(620,170)]);d.arrow([(620,220),(480,220)],dash=True)
d.text(40,295,'GCS → Mission: /tiltrotor/mission/configure (String JSON), start / return_to_base (Trigger)',21);d.text(40,335,'Mission → GCS: /tiltrotor/mission/plan, /tiltrotor/mission/supervisor_status',21)
d.box(620,410,510,100,'mission_command_interface_node\ncommand10 검증 Relay');d.arrow([(875,240),(875,410)]);d.text(930,375,'command_input',20)
d.box(620,700,510,100,'Simulink ROS2 Interface\n명령·제어권 수신 / 상태 송신');d.arrow([(875,510),(875,700)]);d.text(900,615,'/tiltrotor/mission/command',20)
d.box(40,700,440,100,'telemetry_gateway\nraw27 → GUI 표시 상태');d.arrow([(620,750),(480,750)],dash=True);d.arrow([(260,700),(260,380),(70,380),(70,240)],dash=True);d.text(45,650,'/tiltrotor/state/*',20)
d.arrow([(1130,730),(1500,730),(1500,190),(1130,190)],dash=True);d.text(1160,450,'raw27\n/tiltrotor/\ntelemetry_to_\nmissionComputer',20)
d.box(620,940,510,100,'ROS/Gazebo Bridge 群\n센서 → 상태 / 제어출력 → 구동기'.replace('群','노드'));d.arrow([(805,800),(805,940)]);d.arrow([(945,940),(945,800)],dash=True)
d.text(40,885,'Source Service (SetBool): /tiltrotor/control/request_source → /tiltrotor/control/select_source',21)
d.text(40,1090,'실선: 명령 흐름 / 점선: 상태 흐름. Service는 별도 요청·응답 계약이며 Topic과 구분한다.',21)
d.save('근거: mission_node.cpp, command_interface_node.py, telemetry_gateway_node.py, manager.py')
# Telemetry exact separate builders
d=D(19,1500,1050);d.box(420,115,660,90,'Simulink 기체 상태 / 모드 / 전·역천이 Phase','#e8f4ec')
d.box(45,320,650,110,'MissionComputerTelemetryBuilder\n유효 길이 27 → raw27\n/tiltrotor/telemetry_to_missionComputer');d.box(805,320,650,110,'TelemetryPacketBuilder (GMS용)\n유효 길이 12 · 별도 배열\n/tiltrotor/telemetry_to_gms');d.arrow([(600,205),(600,260),(370,260),(370,320)]);d.arrow([(900,205),(900,260),(1130,260),(1130,320)])
d.box(45,565,300,110,'Mission Supervisor\n항법 상태·모드 관측\n임무 진행');d.box(395,565,300,110,'Telemetry Gateway\nlegacy 표시 배열\nraw27 복제');d.arrow([(230,430),(230,565)]);d.arrow([(550,430),(550,565)])
d.box(805,565,650,110,'telemetry_udp_bridge_node\nGMS 배열 해석 → compact JSON / UTF-8');d.arrow([(1130,430),(1130,565)])
d.box(395,820,300,85,'GUI 상태·계기');d.arrow([(550,675),(550,820)])
d.box(805,820,650,85,'외부 GMS · UDP 192.168.0.13:14550','#f5efdf');d.arrow([(1130,675),(1130,820)])
d.text(40,965,'raw27과 GMS용 배열은 서로 다른 계약이다. data128 내부 버퍼 길이를 전송 길이로 사용하지 않는다.',21)
d.save('근거: main.slx MissionComputerTelemetryBuilder / TelemetryPacketBuilder, telemetry_gateway_node.py, UDP bridge')
# E2E proof not invented screenshot
d=D(20,1500,1080);d.box(40,150,410,110,'Gazebo 실행환경\n기체 / 지형 / 센서·구동기','#f0f1f3');d.box(545,150,410,110,'Simulink Controller\nMC/FW / 천이 / Mixer','#e8f4ec');d.box(1050,150,410,110,'ROS2 Mission Computer\n경로 / 유도 / 임무 순서')
d.arrow([(450,185),(545,185)]);d.arrow([(545,235),(450,235)]);d.arrow([(955,185),(1050,185)]);d.arrow([(1050,235),(955,235)])
d.text(40,330,'시나리오: 자동 E2E / 비행 중 RTH / 수동 개입 후 자동 RTH',24)
d.box(40,440,680,220,'EV-TEST · 기존 수행 시점의 기록\n001: rectangle E2E → COMPLETE / mode 0\n002: 자동 RTH → COMPLETE / mode 0\n003: 수동 RTH 기록의 마지막 상태\nMC_HOME_APPROACH / mode 2',size=21)
d.box(800,440,660,220,'EV-OWNER · 프로젝트 담당자 확인\n003: 최종 Gazebo E2E 완료\n004: 자동·수동 제어권 완료\n005: 수동 후 자동 RTH 완료\n014: 기능적 운용 동등성 수용','#f8f1df',21)
d.box(300,800,900,105,'설계·요구사항 추적\n구현 파일 ↔ 35개 설계식별자 ↔ 29개 요구사항');d.arrow([(380,660),(380,800)]);d.arrow([(1130,660),(1130,800)])
d.text(40,970,'기존 로그를 변경하거나 새 시험을 수행하지 않았다. 실제 Gazebo 시험 스크린샷을 생성한 그림이 아니다.',20)
d.save('근거: EV-TEST-001~004 원기록, EV-OWNER-003/004/005/014 / 표 25·26·37')
# Add immutable source screen copies as embedded implementation panels (no fabricated image).
usage={6:[35],7:[27],8:[13],9:[23],10:[24],11:[25],17:[9],19:[17,18]}
for n,nums in usage.items():
 path=F/f'fig_{n:02}_{N[n]}.svg';svg=path.read_text();oldh=float(re.search(r'height="([0-9.]+)"',svg)[1]);w=float(re.search(r'width="([0-9.]+)"',svg)[1]);y=oldh+45;extra=[]
 for j,num in enumerate(nums):
  pic=next(P.glob(f'{num:02}_*.png'));dest=F/'assets'/pic.name;shutil.copy2(pic,dest);im=Image.open(pic);ih=(w-80)*im.height/im.width
  label=f'({chr(98+j)}) 실제 저장 화면 · {pic.stem}';extra.append(f'<text x="35" y="{y}" font-family="Noto Sans CJK KR, sans-serif" font-size="22" fill="#172b4d">{escape(label)}</text>')
  data=base64.b64encode(pic.read_bytes()).decode();extra.append(f'<image x="40" y="{y+25}" width="{w-80}" height="{ih}" xlink:href="data:image/png;base64,{data}"/>');y+=ih+80
 extra.append(f'<text x="35" y="{y}" font-family="Noto Sans CJK KR, sans-serif" font-size="19" fill="#526070">구조 비교용 원본 화면. 작은 블록 문자는 별도 assets 원본에서 확대한다. 신규 시험 화면이 아니다.</text>');newh=y+35
 if 'xmlns:xlink' not in svg:svg=svg.replace('<svg ','<svg xmlns:xlink="http://www.w3.org/1999/xlink" ' ,1)
 svg=re.sub(r'height="[0-9.]+"',f'height="{newh}"',svg,count=1);svg=re.sub(r'viewBox="[^"]+"',f'viewBox="0 0 {w} {newh}"',svg,count=1);svg=svg.replace('</svg>','\n'.join(extra)+'</svg>');path.write_text(svg)
(V/'figure_metadata.json').write_text(json.dumps({'names':N,'titles':T,'image_usage':usage},ensure_ascii=False,indent=2))
print('20 SVG figures available; 9 source images embedded across 8 figures')
