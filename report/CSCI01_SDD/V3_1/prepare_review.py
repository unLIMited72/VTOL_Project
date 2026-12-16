from pathlib import Path
import re,json,shutil,difflib
V=Path(__file__).resolve().parent;B=V.parent/'V3';original=(B/'SDD_CSCI01_DRAFT_V3.md').read_text();s=original;edits=[]
shutil.copytree(B/'figures',V/'figures',dirs_exist_ok=True)
for i in range(1,4):shutil.copy2(Path('/home/lab/VTOL_Project_Fianl/picture')/f'gazebo{i}.png',V/'figures/assets'/f'gazebo{i}.png')
def para(prefix,new,cat='문장 교열'):
 global s
 pat=r'(?m)^'+re.escape(prefix)+r'[^\n]*$';m=re.search(pat,s)
 assert m,prefix
 edits.append({'category':cat,'before':m.group(),'after':new});s=s[:m.start()]+new+s[m.end():]
P={
'CSC-03은 상위 6 상태':'CSC-03은 상위 6개 상태를 갖는 `VTOL Flight Mode Manager`와 하위 `Transition Manager`로 구성된다. Guard 생성, 내부 Phase 전이, 정책 생성 및 Reset 관리가 협력한다. ROS2의 REQUEST_FW/MC는 VTOLModeCommandBus로 변환되며 천이 완료 플래그를 직접 설정하지 않는다. 관련 요구사항은 R-VTOL-SFR-008~010이다.',
'ForwardTransitionEntryGuard는':'ForwardTransitionEntryGuard는 수직속도, Roll·Pitch, 양쪽 틸트의 평균·차이 및 조건 유지 시간을 사용한다. 저장 기준값은 |Vz|≤0.4 m/s, Roll·Pitch 15°, 틸트 평균 8°, 틸트 차이 5° 및 확인 시간 0.25 s이다. 비교 연산의 경계는 해당 함수에 따른다. 정천이 AccelHold의 틸트 목표는 20°이다. Sweep 준비에는 Va 최소 14 m/s, 틸트 오차 4°·차이 6°, 하강 2 m/s·상승 3 m/s, 고도 손실 6 m 및 확인 시간 0.5 s 조건을 사용한다.',
'TiltSweep 목표 90°':'TiltSweep의 틸트 목표는 90°이며 상승 방향 변화율은 0.15 rad/s이다. 완료 조건에는 틸트 최소 88°, 양쪽 틸트 차이 8°, Va 최소 15 m/s 및 조건 유지 시간 0.5 s를 사용한다. 모델의 정천이 완료와 ROS2의 FW_STABILIZE 완료는 구별한다. 경로계획의 천이 예약 거리 450 m와 Runout 200 m는 Guard 조건을 대체하지 않는다.',
'BackTransitionEntryGuard는':'BackTransitionEntryGuard는 Va 최소 18 m/s, |Vz|≤0.5 m/s, Roll 8°, Yaw Rate 5°/s, 틸트 최소 88°·차이 10° 및 확인 시간 0.3 s 조건을 사용한다. 따라서 선회 속도 16 m/s에서 곧바로 역천이를 요청하지 않고 복귀 말단 직선에서 목표 Va를 20 m/s로 회복한다.',
'Idle 진입 Guard는':'Idle 진입 Guard는 MC 틸트 정합, 정지속도 0.2 m/s 및 확인 시간 0.5 s를 사용한다. Engine Start에는 system_ready와 상충하는 Engine Stop 명령의 부재가 필요하다. Flight Start에는 mc_idle_entry_ready와 Stop 명령의 부재가 필요하다. 모델의 Pending 제한은 5 s이며 ROS2 요청 Timeout 4 s와 별도로 관리한다. Source Service가 성공하더라도 Mode Guard가 false이면 실제 비행모드는 전환되지 않는다.',
'Transition Tilt/Airspeed':'Transition의 Tilt/Airspeed/Surface/Controller/Motor Policy와 ControlFlagsManager가 제어출력 선택을 담당한다. 전방 천이에서는 전방 모터의 MC/FW 출력을 혼합하고 후방 모터 출력을 점차 줄인다. 역천이에서는 Phase별 FW 추력 해제와 MC 출력 혼합을 수행한다. Enable/Reset은 적분 상태와 목표 초기화에도 작용하므로 모터 작동 여부만으로 제어기 내부 상태를 판단하지 않는다.',
'전방 abort 검출은':'전방 Abort 검출에는 하강 4 m/s, 상승 6 m/s, Roll 45°, Pitch 50°, 틸트 차이 17°, 틸트 범위 −10~105° 등의 기준과 확인 시간 0.1 s를 사용한다. Abort 이후 MC 틸트 복귀 조건을 확인하여 MCMode로 돌아간다. 역천이에는 별도의 Abort Chart를 정의하지 않는다. ROS2 Timeout은 임무 실패 처리이며 모델 내부 Phase를 강제로 완료시키지 않는다.',
'CSC-04는 MC/FWcontrol':'CSC-04는 MC/FW Control Allocation, VTOL Actuator Mixer 및 VTOL Actuator Interface로 구성된다. CSC-03이 모드·천이 정책을 결정하고 CSC-04가 후단 구동기 출력을 혼합한다. 모터는 4개이며 모델의 1-based Index에서 1·3번은 전방, 2·4번은 후방이다. 틸트 출력은 Front-Right와 Front-Left의 2개 채널이다.',
'MCallocator는':'MC Control Allocation은 총 추력 Tcol과 Roll·Pitch·Yaw 모멘트에 전·후방의 비대칭 Arm 길이 및 thrust_alpha를 적용한다. 따라서 식 (12)의 배분계수를 단순 대칭 Quad Mixer 계수로 대체하지 않는다.',
'TiltCommandMixer는':'TiltCommandMixer는 TiltPolicy.candidate_rad를 [FR, FL]의 동일한 목표값으로 확장한다. Phase는 상위 정책에서 결정하며 이 함수가 모드를 다시 판정하지 않는다. 틸트 변화율 제한은 정천이 ±0.15 rad/s, 역천이 ±0.3 rad/s이다. Joint 순서와 메시지 배열 순서는 Actuator Interface 및 Bridge의 연결을 따른다.',
'입력모터 속도':'식 (14)의 입력은 모터 각속도[rad/s]와 무차원 정책 가중치이며 출력은 혼합된 모터 각속도[rad/s]이다. chart_401에 구현된 혼합은 추력이 아닌 각속도 공간의 선형 혼합이다. FWMode에서는 전방 FW 출력을 선택하고 후방 출력은 0으로 설정한다. MC Spool은 Idle 추력 [1.28, 1.23, 1.28, 1.23] N과 상승·하강 각각 2 s 설정을 사용한다. 모든 Phase에서 혼합 가중치의 합이 항상 1이라고 가정하지 않는다.',
'입력은 GUI2 꼭짓점':'경로계획 입력은 GUI에서 지정한 두 꼭짓점으로 구성한 직사각형의 네 모서리, 관측된 Home·원점, 지형 Profile 및 기본 임무 설정이다. 최종 GUI는 영역 지정·경로 계산·시작·수동비행·RTH를 제공하며 이득·속도·반경을 직접 입력받지 않는다. 기본 파일의 World 영역은 ±800 m, 즉 1.6×1.6 km이며 전체 지형 2×2 km와 구별한다. APPLY 경로에는 polygon_wgs84와 World 변환이 필요하므로 JSON을 함수에 직접 전달하는 절차와 실제 운용 경로를 혼동하지 않는다.',
'Float64MultiArray의 variablelength':'수신한 Float64MultiArray는 유효 길이를 검사한 뒤 모델의 고정 Bus로 변환한다. Telemetry Builder 내부의 data128 버퍼와 실제 raw27 전송 길이 27을 구분한다. raw27의 틸트 입력은 일부 신호명에 deg가 포함되어 있으나 실제 Joint 위치 단위는 rad이며 Gateway에서 deg로 변환한다. Source 값은 raw27에 포함되지 않는다.',
'Python/C++는 0-based':'Python/C++는 0-based, MATLAB은 1-based Index를 사용한다. 표 31의 Index는 0-based이며 각 원소는 Float64 8 byte, 유효 데이터는 총 80 byte이다. DDS Envelope와 MultiArrayLayout 메타데이터의 크기는 별도이다. 경로의 실행 가능성 검사와 Relay의 메시지 형식 검증은 서로 다른 처리이다.',
'다음 27 개 원소의':'표 32의 27개 원소는 총 216 byte의 유효 데이터를 구성한다. Builder 내부의 임시 data128을 전송 길이로 해석하지 않는다. Source, ACK 및 Request ID는 이 배열에 없으며 실제 비행모드와 전·역천이 Phase는 각각의 정수 열거값으로 전달한다.',
'`telemetry_udp_bridge_node.py`는':'`telemetry_udp_bridge_node.py`는 `/tiltrotor/telemetry_to_gms` 배열에서 최소 12개 필드를 읽고 Compact JSON을 UTF-8 UDP로 전송한다. 입력은 raw27과 별도의 배열이다. JSON에는 simtime, drone_id, lla, relative_altitude, va, heading, battery(soc, voltage) 및 vehicle_status가 포함된다. relative_altitude는 입력 Index 4의 부호를 반전한다. arm_flags와 flight_enable을 읽지만 독립적인 JSON 필드로 전송하지 않는다. 설정된 20 Hz 송신은 마지막 데이터를 재전송하므로 송신 주기를 새로운 측정값의 갱신 주기로 해석하지 않는다.',
'최종 mission.json 의설정값은':'표 33은 최종 mission.json의 기본 설정을 기록한다. 사용자에게 고급 파라미터 입력을 요구하는 UI가 아니라 배포 설정의 형상 자료이다. World/NED 원점과 Home은 실행 시 관측값에 맞춰 정합한다.',
'함수는 실제 이름과입출력을':'표 35·36은 실제 함수명과 입출력을 기록한다. 모델 함수의 Chart 번호는 SLX의 ZIP 내부 식별자이다. 표는 CSC별 상세설계를 보완하며 독립 실행파일을 추가로 가정하지 않는다. C++ 공통 구현에서 발생한 예외는 호출자가 처리하여 준비 거부 또는 실패 사유로 전달한다.',
'모델의각제어수식은':'모델의 제어 수식은 제5장의 함수·시스템 경로와 모델 분석자료의 SID·Line에 연결한다. SLDD 값은 최종 데이터 사전의 저장값이다. 소스에 남아 있으나 기본 운용에 사용하지 않는 Contour, Continue Scan, diagnostic16 및 시험 Sequence는 활성 운용과 구분한다. CSCI/CSC/CSU는 논리적 기능 분류이며 별도의 파일이나 실행 모듈과 일대일 대응하지 않을 수 있다.',
'기존 SOURCE_INVENTORY.md와':'[소스 인벤토리](../SOURCE_INVENTORY.md)와 [읽기 전용 모델 분석](../MODEL_READONLY_ANALYSIS.md)은 파일 형상 및 모델·데이터 사전의 분석 근거이다. [V3 근거 연결표](../V3/EVIDENCE_MATRIX_V3.md)는 구현 근거와 담당자 확인 결과를 구분하여 연결한다.'}
for a,b in P.items():para(a,b)
# Consolidate exactly five adjacent caption pairs while retaining distinct technical points.
combined={1:'그림 1은 동일 계층의 네 CSCI가 분담하는 책임과 실제 상태 전달 경계를 나타낸다. Mission Computer는 CSCI-01 내부의 자율비행 기능이며 외부 GMS와 구별된다. CSCI-04에는 확인되지 않은 직접 비행명령 연결을 추가하지 않았다.',2:'그림 2는 9개 CSC의 논리적 책임과 실행환경을 나타낸다. 하나의 MissionNode·Supervisor 또는 Simulink 모델이 여러 CSC 기능을 구현할 수 있다. ROS2는 경로와 모드 요청을 생성하고 Simulink는 실제 모드 전환과 구동기 출력을 수행한다. command10과 raw27은 방향이 다른 인터페이스이며 Source Service는 별도의 요청·응답 계약이다.',7:'그림 7은 Va 기반 추력, 고도·상승률 기반 Pitch 목표 및 L1/Eta 기반 Roll 목표의 경로를 구분한다. 횡유도는 지상속도 Vg를, Coordinated-turn 참조는 대기속도 Va를 사용한다. 자세·각속도 제어 출력은 Control Allocation과 모드별 Mixing으로 전달된다.',8:'그림 8은 상위 여섯 Flight Mode와 내부 Transition Phase를 구분한다. 도식 내 번호는 화살표와 전이 조건을 연결하며 표 16과 대응한다. AbortReturn은 정천이 내부 Phase이다. ROS2 요청 수신이나 서비스 응답만으로 실제 모드 전환 완료를 판단하지 않는다.',12:'그림 12는 반경 후보 100/95/90/85/81 m와 진입·복귀 조건을 평가하여 가능한 후보 중 예상 임무시간이 가장 짧은 경로를 선택하는 구조이다. 후보의 최소 반경은 81 m이며 80 m 고정값이 아니다. Scan Lane은 ROI 안쪽 U-turn으로 연결하고 진입·복귀 경로는 별도로 생성한다. 전역 최적해나 완전 촬영 Coverage를 보장하는 절차로 해석하지 않는다.'}
for i,new in combined.items():
 pat=r'(?m)^그림 '+str(i)+r'의 설계 의미는 다음과 같다\.[^\n]*\n\n그림 '+str(i)+r'[^\n]*';m=re.search(pat,s);assert m,i
 edits.append({'category':'중복 설명 통합','before':m.group(),'after':new});s=s[:m.start()]+new+s[m.end():]
# Explicit phrase-level copy-edit; identifiers and math are protected below.
fix={
'다음단계판정':'다음 단계 판정','적용된임무와명시START':'적용된 임무와 명시적 START','현재hold목표·Mission소스':'현재 Hold 목표·Mission 제어원','prepare/서비스결과와유효stream':'Prepare 결과·서비스 응답·유효 명령 스트림','실제Idle관측':'실제 Idle 관측','실제MCMode관측':'실제 MCMode 관측','N/Ehold,D감소,yaw정렬':'N/E 유지, D 감소, Yaw 정렬','위치·속도·자세안정hold':'위치·속도·자세 안정 Hold','MC 고도유지,출발heading':'MC 고도 유지·출발 Heading','전방준비조건':'전방 준비 조건','실제FWTransition→FWMode':'실제 FWTransition → FWMode','Va/h안정':'Va/h 안정','안정조건':'안정 조건','routeguidance':'경로 유도','scanflag/segment 진행':'Scan 플래그·Segment 진행','현재또는정규returnroute':'현재 상태 기반 또는 정규 복귀 경로','실제route완료':'실제 경로 완료','Va20,op6':'Va 20 m/s, op 6','Guard와실제MCMode':'Guard 및 실제 MCMode','현재 위치감속hold':'현재 위치 감속 Hold','수평/수직/자세안정':'수평·수직속도 및 자세 안정','대각선접근':'대각선 접근','Home오차·안정':'Home 오차·안정','HomeXY,하강':'Home XY 유지·하강','접촉후보조건':'접촉 후보 조건','사용자확인service':'사용자 확인 Service','완료보고':'완료 보고','진행동결':'진행 동결','사용자자동RTH요청및검증':'사용자의 자동 RTH 요청 및 검증',
'모델허용현재mode':'모델이 허용하는 현재 모드','완료관측':'완료 관측','지속목표':'지속 목표','이벤트없음':'이벤트 없음','Idle1':'Idle (1)','EngineOff0':'EngineOff (0)','MC2':'MCMode (2)','Idle1,Guard필요':'Idle (1), Guard 필요','FWTransition3 이후FW4':'FWTransition (3) 이후 FWMode (4)','MCTransition5 이후MC2':'MCTransition (5) 이후 MCMode (2)','pending해제,엔진정지아님':'Pending 해제, 엔진 정지 아님',
'또는명시문맥의3성분':'또는 명시된 문맥의 3성분','WorldXY, +X에서CCW rad':'World XY, +X 기준 반시계 방향 [rad]','경로위치,접선,스캔여부,라인ID(-1비Scan)':'경로 위치·접선·스캔 여부·Lane ID(-1: 비Scan)','계획과기하평가':'계획 및 기하 평가','APPLY후공유읽기전용임무':'APPLY 후 공유되는 읽기 전용 임무','준비결과와GUI표시계약':'준비 결과 및 GUI 표시 계약',
'10Hz live,20Hz 일반tick':'Live 10 Hz, 일반 Tick 20 Hz','callback/health1Hz':'Callback / Health 1 Hz','GUI timer; 실제 노드명은 소스참조':'GUI Timer; 실제 노드명은 소스 참조','command·joint normalize':'명령 전달·Joint 정규화','false수동/trueMission':'false: 수동 / true: Mission','uint32 범위를 담은double':'uint32 범위를 담은 double','NONE0/그외양수':'NONE: 0 / 그 외: 양수','NED course 대비각':'NED Course 대비 각','기체→유도점 수평거리':'기체→유도점 수평거리','별도 로':'별도로','모델/ROS별':'모델/ROS별',
'Ts≤0이면이전목표유지':'Ts≤0이면 이전 목표 유지','최대norm제한;vmax≤0출력0':'최대 Norm 제한; vmax≤0이면 출력 0','축별가속도출력':'축별 가속도 출력','bodyZ정규화→yaw기준외적':'Body Z 정규화→Yaw 기준 외적','작은norm/역전예외':'작은 Norm/역전 예외','tilt제한→벡터재구성':'틸트 제한→벡터 재구성','quaternion음수이면전체부호반전':'Quaternion 스칼라가 음수이면 전체 부호 반전','Vg/L1하한→eta가속도→roll포화→slew':'Vg/L1 하한→Eta 기반 가속도→Roll 포화→변화율 제한','mode/자세/속도/tilt→확인시간Guard':'모드·자세·속도·틸트→확인 시간 Guard','FW 상태/Va18/tilt/속도조건→역천이Guard':'FW 상태·Va 18 m/s·틸트·속도 조건→역천이 Guard','전방천이이상조건→시간확인':'전방 천이 이상 조건→시간 확인','고도손실/수직속도':'고도 손실/수직속도','조건의hold':'조건 유지','weight포화→모터속도혼합':'가중치 포화→모터 속도 혼합','tilt를FR/FL벡터로복제':'틸트 목표를 FR/FL 벡터로 복제','정책에따른':'정책에 따른','출력선택':'출력 선택','MC/Idle상태와spool시간→회전속도명령':'MC/Idle 상태와 Spool 시간→각속도 명령','초기Manual→transitionlock검사':'초기 Manual→천이 잠금 검사','길이10/finite/ID/enum검사→last_cmd갱신':'길이 10·유한성·ID·열거값 검사→last_cmd 갱신','pendingtimeout→증가ID':'Pending Timeout→증가 ID','유효last_cmd':'유효 last_cmd','reserved입력은선택에미사용':'예약 입력은 선택에 미사용','frame_ok→counter0;실패tick증가→recent<50':'frame_ok→Counter 0; 실패 Tick 증가→recent<50','모델상태→MissionTelemetrybuilder;유효길이와data128구분':'모델 상태→Mission Telemetry Builder; 유효 길이와 data128 구분',
'불가능예외':'불가능 시 예외','영역/반경검사':'영역·반경 검사','부적합throw':'부적합 시 예외 발생','CSC곡선후보':'곡선-직선-곡선 후보','CCC미포함':'CCC 미포함','역방향상승 floor→정방향하강 floor':'역방향 상승 하한→정방향 하강 하한','순차끝면':'순차 종단 평면 검사','불량상태throw':'부적합 상태 시 예외 발생','곡률16/직선20→선행감속→전후envelope':'곡률 구간 16 m/s·직선 20 m/s→선행 감속→전후 Envelope','corridor샘플':'Corridor 표본','현재Z를floor로사용안함':'현재 Z를 지형 하한으로 사용하지 않음','dt검사':'dt 검사','encode검증→ID관리;동일ID다른op예외':'Encode 검증→ID 관리; 동일 ID·다른 op이면 예외','clamp하지않고ValueError':'값을 잘라내지 않고 ValueError 발생','27values':'27 values','LLA검사→단위변환/NaN필드':'LLA 검사→단위 변환/NaN 필드','10float':'10 float','allocator로전달':'Allocation에 전달','단순제어기':'단순 제어기','목표초기화':'목표 초기화'}
# Longer replacements first; equations, inline literals, link destinations and code tokens remain intact.
protected=r'(`[^`\n]+`|\$\$.*?\$\$|\$[^$\n]+\$|\]\([^\n]+?\)|\b[A-Za-z][A-Za-z0-9]*[_.][A-Za-z0-9_./]+\b|/\w[^\s|<>]*)'
parts=re.split(protected,s,flags=re.S)
for j in range(0,len(parts),2):
 t=parts[j]
 for a,b in sorted(fix.items(),key=lambda ab:-len(ab[0])):t=t.replace(a,b)
 # Units in prose/table values only. Does not alter math or stored field paths.
 t=re.sub(r'(?<=\d)(Hz|byte|kg|Pa|m/s²|m/s|rad/s²|rad/s|km|rad|deg)(?=$|[\s가-힣,;|/])',r' \1',t)
 t=re.sub(r'(?<=\d)(m|s)(?=[\s가-힣,;|]|$)',r' \1',t)
 t=t.replace('profile 에서','Profile에서').replace('source service','Source Service').replace('world 위치','World 위치').replace('ground velocity','지상 속도').replace('별도 로','별도로')
 parts[j]=t
s=''.join(parts)
# Specific reference correction; links to V3 auxiliaries retain their provenance.
for filename in ['SOURCE_INVENTORY.md','MODEL_READONLY_ANALYSIS.md','NUMBERING_REGISTER.md','UNVERIFIED_ITEMS.md']:
 target='../'+filename
 s=re.sub(r'(?<![\w/\[(`])'+re.escape(filename)+r'(?![\w\])])',lambda m:f'[{filename}]({target})',s)
for filename in ['EVIDENCE_MATRIX_V3.md','PARAMETER_MAPPING_V3.md','FIGURE_PLAN_V3.md','NUMBERING_REGISTER_V3.md','V3_CHANGELOG.md','VISUAL_QA_V3.md','V3_REVIEW.md','IMAGE_ASSET_INVENTORY_V3.md','IMAGE_TO_FIGURE_MAPPING_V3.md']:
 s=s.replace(']('+filename+')','](../V3/'+filename+')')
 s=re.sub(r'(?<![\w/\[(`])'+re.escape(filename)+r'(?![\w\])])',lambda m:f'[{filename}](../V3/{filename})',s)
s=s.replace('버전: **Ver.0.3 —','버전: **Ver.0.3.1 —')
s=s.replace('V3에서도 [V2_DECISION_LOG.md]','본 교열본에서도 [V2_DECISION_LOG.md]')
# Rebuild ToC indentation from numbering depth, including C.4.
start=s.index('## 목차');end=s.index('## 표 목차',start);toc=s[start:end]
def indent(m):
 label=m.group(1);depth=label.count('.') if label[0].isdigit() else label.count('.')
 return '  '*depth+'- '+m.group(0).split('- ',1)[1]
toc=re.sub(r'(?m)^\s*- ((?:\d+(?:\.\d+)*|[ABC]\.\d+)\.?)[^\n]*',indent,toc)
s=s[:start]+toc+s[end:]
# Replace artifact table, preserve number 2.
pat=r'\*\*표 2\.[^\n]*\*\*\n+(?:\|[^\n]*\n)+'
files=['SDD_CSCI01_REVIEWED.md','PROOFREAD_CHANGELOG.md','A4_LAYOUT_PLAN.md','FIGURE_PLACEMENT_PLAN.md','TABLE_LAYOUT_PLAN.md','DOCUMENT_LINK_QA.md','FINAL_REVIEW_CHECKLIST.md']
pur=['전체 교열본','문장·참조 변경이력','전체 A4 조판 지침','그림 20개 배치 지침','표 37개 분할·폭 지침','링크·번호 검사','최종 검토 결과']
tab='**표 2. 본 교열본 산출물**\n\n| 파일 | 목적 | 관리 상태 |\n|---|---|---|\n'+''.join(f'| [{f}]({f}) | {d} | Ver.0.3.1 |\n' for f,d in zip(files,pur))+'| [V3 파라미터 대응표](../V3/PARAMETER_MAPPING_V3.md) | 전체 142개 필드 원본 참조 | 변경 없음 |\n'
s=re.sub(pat,lambda m:tab,s);s=s.replace('- 표 2. 본 개정 초안 산출물','- 표 2. 본 교열본 산출물')
row='| 2026-11-09 | 0.3.1 | 최종 문장 교열, 참조 정정, 중복 설명 통합 및 A4 조판 준비 | PROOFREAD_CHANGELOG.md |'
m=re.search(r'(?m)^\| 2026-11-09 \| 0.3 \|[^\n]*',s);assert m;s=s[:m.end()]+'\n'+row+s[m.end():]
# Include unmodified real screenshots as existing figure 20 panels; no new figure number or diagram.
marker='### 6.2.3 검증 상태 및 미완료 검증 항목'
addition='''그림 20(a)는 위의 기존 검증 근거 도식이다. 아래 (b)~(d)는 담당자가 제공한 실제 Gazebo·임무 GUI 실행 화면이며 원본을 수정하지 않았다. 화면의 표시 상태만 설명하며 특정 EV-TEST 로그·촬영 시각과의 대응이나 착륙 완료를 이 이미지로 새롭게 판정하지 않는다.

![그림 20(b). Gazebo와 임무 GUI의 준비 상태](figures/assets/gazebo1.png)

그림 20(b)는 패드 위 기체와 GUI의 READY / Mode 0 표시를 보여준다. 관심영역과 운용 화면의 배치를 확인할 수 있다.

![그림 20(c). MC 이륙과 계산된 경로 표시](figures/assets/gazebo2.png)

그림 20(c)는 기체가 패드 위로 이륙한 장면과 MC_TAKEOFF / Mode 2 표시를 보여준다. 지도에는 직사각형 관심영역, 왕복 Scan Lane 및 연결 경로가 표시되어 있다.

![그림 20(d). 전방 천이 중 실행 화면](figures/assets/gazebo3.png)

그림 20(d)는 패드에서 이동한 기체와 FORWARD_TRANSITION / Mode 3 표시를 보여준다. 화면에 나타난 풋프린트는 시각화 자료이며 별도의 촬영 성능 검증 결과로 취급하지 않는다.

'''
s=s.replace(marker,addition+marker)
s=s.replace('기존 UNVERIFIED_ITEMS.md','기존 UNVERIFIED_ITEMS.md')
(V/'SDD_CSCI01_REVIEWED.md').write_text(s)
# Record original changed sentences, separated from table cells/metadata.
a=original.splitlines();b=s.splitlines();changed=[];table_rows=0
for tag,i,j,k,l in difflib.SequenceMatcher(None,a,b,autojunk=False).get_opcodes():
 if tag=='equal':continue
 table_rows+=sum(x.startswith('|') for x in a[i:j])
 old=[x for x in a[i:j] if x and not x.startswith(('|','#','-',' ','!','*','$','\\')) and '다.' in x]
 new='\n'.join(b[k:l])
 for line in old:
  for sentence in re.split(r'(?<=[.!?])\s+',line):
   if sentence.endswith(('다.','다!','다?')) and sentence not in new:changed.append(sentence)
# Sentence count is occurrences of original modified/deleted Korean declarative sentences; additions excluded.
metrics={'modified_original_sentences':len(changed),'duplicate_pairs_consolidated':5,'changed_original_table_rows':table_rows,'original_chars':len(original),'reviewed_chars':len(s)}
(V/'qa/edit_metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2))
(V/'qa/explicit_edits.json').write_text(json.dumps(edits,ensure_ascii=False,indent=2))
(V/'qa/proofread.diff').write_text(''.join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile='V3/SDD_CSCI01_DRAFT_V3.md',tofile='V3_1/SDD_CSCI01_REVIEWED.md')))
(V/'qa/changed_sentences.json').write_text(json.dumps(changed,ensure_ascii=False,indent=2))
print(json.dumps(metrics,ensure_ascii=False))
