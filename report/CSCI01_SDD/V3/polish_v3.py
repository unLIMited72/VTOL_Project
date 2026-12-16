from pathlib import Path
import re,json
V=Path(__file__).resolve().parent;p=V/'SDD_CSCI01_DRAFT_V3.md';s=p.read_text()
P={
'route cursor는':'Route Cursor는 현재 진행 구간을 중심으로 평가하여 인접한 평행 Lane으로 건너뛰는 것을 방지한다. 지형 처리 실패 시 FW Hold 분기에는 Eta=0과 현재 고도 목표를 유지하는 처리가 구현되어 있다. 본 절은 소스에 존재하는 분기만 설명한다.',
'직사각형의 짧은 변≥':'입력 직사각형은 짧은 변 600 m 이상, 긴 변 800 m 이상, 두 변 모두 2,000 m 이하인지 검사한다. 이어 지형 범위, 최소 직선 길이 300 m, Lane 수 2~100개 및 단일 U-turn의 기하 조건을 평가한다. 크기 조건을 만족하더라도 경로 조건을 충족하지 못하면 후보를 채택하지 않는다. 일반 Polygon/Contour 전략은 소스에 남아 있으나 현재 배포 설정은 직사각형 경로계획을 사용한다.',
'xe는 직선끝':'xe는 직선 끝의 x 좌표, yc는 인접 Lane 사이의 y 좌표이며 d와 v는 ±1의 방향 부호이다. 좌표 단위는 m, 각 t의 단위는 rad이다. 식 (16)은 Lane 간 한 번의 180° U-turn을 생성하며 coverage.cpp에 대응한다. Lane 간격을 2Rt로 정하므로 추가 소원형 선회 없이 연결한다. ROI 여유 60 m는 경로계획 여유이며 진입·복귀 Corridor는 Scan ROI 밖에 위치할 수 있다.',
'진입/복귀연결은':'진입·복귀 연결은 curvature_connector의 LSL/RSR/LSR/RSL 형상을 사용하며, CCC 형상까지 포함한 모든 Dubins 후보를 평가하는 구현은 아니다. 외부 후보 평가는 5개 반경 × 3개 진입 조건 × 3개 복귀 조건의 45개 조합이다. 내부에서는 경로 방향, Lane 순서 및 출발 방향을 비교한다. Corridor 대안은 지형 경계에서 250 m 안쪽에 두며, 현재 2 km 지형에서는 대략 ±750 m에 해당한다.',
'거리 ds[m]':'식 (18)의 ds는 거리[m], v는 속도[m/s], 각 T와 상수 시간은 s 단위이다. recon_config.cpp의 route_duration_s를 근거로 실행 가능한 후보 중 예상 시간이 가장 짧은 경로를 선택한다. 전·역천이 시간은 현행 시뮬레이션 계획값이다. MC 시간은 상승 1 m/s, 수평 접근 2 m/s, 하강 0.3 m/s의 계획 조건으로 계산한다. 이 비교 결과는 평가한 후보 집합 내 선택이다.',
'z는 World[m]':'식 (19)의 z는 World 고도[m], ds는 수평거리[m], k는 기울기[m/m]이다. 현재 계획은 상승률 1 m/s와 속도 20 m/s에 대응하는 기울기 0.05를 사용한다. recon.cpp의 altitude_profile은 미래 지형 높이에 맞춰 미리 상승하고 하강 가능 거리도 확보하도록 지형 하한을 전후방으로 전파한다. 지형 하한을 임의 높이로 잘라내지 않는다.',
's, S는 경로진행':'식 (20)의 s와 S는 각각 경로 진행거리와 총 수평거리[m], z는 World 고도[m]이다. recon_config.cpp의 순항 Profile은 MC 운용시간을 줄이도록 FW 상승·하강 구간을 배치한다. 최종 고도는 이 의도값에 지형 하한과 식 (19)의 Envelope를 함께 적용한 결과이다. 마지막 100 m는 높이 안정 구간이며 종단 높이 +0.5 m 조건과 단계 사이의 연결 가능성을 검사한다. 현재 allow_climb_circles=false 설정에서는 연결이 불가능한 후보를 거부하고 별도의 상승 원형선회를 생성하지 않는다.',
'route는 5m':'경로는 5 m 간격의 기하 표본으로 생성하며 중간 지형은 1 m 간격으로 검사한다. 전·역천이 Corridor는 별도로 검사한다. normalize_route는 위치뿐 아니라 고도, Heading 및 Scan 의미가 같은 중복점만 제거한다. 수직으로만 변하는 FW 종단 Segment는 거부하며, scan=false인 연결 구간은 촬영 진행 구간과 구별한다.',
'Coverage 라이브러리는':'Coverage 라이브러리는 Polygon 내부의 지형 Cell과 Camera FOV, 차폐 Ray 교차를 평가하여 촬영된 Cell의 합집합을 계산한다. 중복 Cell은 한 번만 계수한다. 이는 기하학적 표본 계산이며 실제 획득 영상의 평가가 아니다. 최종 설정은 evaluate_geometric_coverage=false, minimum_geometric_coverage=0이므로 완전 촬영을 후보 선택 조건으로 요구하지 않는다.',
'APPLY 후임무':'APPLY 후에는 임무 ID와 설정이 고정된다. 자동 RTH 또는 수동 개입 후 RTH는 현재 위치와 Course에서 연결 경로를 생성하고 지형·반경 조건을 검사한다. Scan 말단에서는 후속 복귀 경로까지 Lookahead 목표를 이어 계산하여 불필요한 끝점 선회를 줄인다. Backend에 Continue Scan 기능이 남아 있더라도 최종 GUI의 수동 개입 후 자동 운용은 RTH를 사용한다.',
'CSC-06 의핵심':'CSC-06은 coverage.cpp의 route_guidance와 supervisor_recon.cpp, supervisor_flight.cpp에서 구현된다. 경로, 현재 NED/World 위치, 속도, Cursor, 지형, 실제 모드 및 시뮬레이션 시간을 입력받는다. 출력은 MC의 N/E/D/Yaw 또는 FW의 Va/h/L1/Eta 목표이며 구동기 출력은 생성하지 않는다. 위치·속도가 유한하지 않거나 지상속도가 0.1 m/s 미만이면 FW 유도 계산을 거부한다.',
'모든위치·고도는':'식 (21)의 위치와 고도 단위는 m이다. o는 EngineOff 상태에서 관측한 NED 원점의 World 위치이고 H는 Heightmap의 World 높이이다. terrain.cpp의 GeographicFrame과 chart_48에 근거하여 Gazebo, ROS2 및 제어기 좌표를 일치시킨다. World Z=290 m를 제어기 고도 h=290 m로 그대로 전달하지 않고 원점 높이를 빼서 변환한다.',
'각[rad]':'식 (22)의 각은 rad, 속도는 m/s이다. World Heading은 +X 기준 반시계 방향이며 NED Course는 North 기준 시계 방향이다. coverage.hpp, coverage.cpp 및 supervisor_recon.cpp의 변환과 대응한다. Course는 지상 속도 벡터의 방향이며 기체 자세의 Yaw와 구분한다.',
'WGS84는 spherical_coordinates':'WGS84 변환은 spherical_coordinates의 기준 위도·경도·고도로부터 ECEF 차를 계산하고 ENU로 회전한다. 지구 타원체 장반경은 6,378,137 m이며 이심률 제곱은 약 0.006694이다. 원점은 Odometry와 GNSS의 관계를 이용하여 관측하며 사용자 영역 좌표의 높이를 그대로 비행 목표로 사용하지 않는다.',
'이륙은 MCMode':'이륙 시 MCMode 진입 위치의 N/E를 포착하고 D 목표를 이륙 높이만큼 감소시킨다. 초기 절대 Yaw는 계획의 출발 Heading으로 정렬한다. MC 수동 비행 후 RTH는 이전 임무 목표를 재사용하지 않고 현재 위치와 Yaw를 Hold 목표로 포착한 뒤 Home에 접근한다. 현행 MC 복귀 절차에는 자동 MC→FW 재천이를 포함하지 않는다.',
'좌표 World[m]':'식 (23)은 World 좌표[m]와 갱신 간격 dt[s]를 사용한다. 수평 목표 이동은 2 m/s, 하강은 0.3 m/s, 상승은 1 m/s로 제한한다. supervisor_flight.cpp와 recon.cpp의 mc_home_corridor_floor에 대응하며 수평 접근과 하강을 함께 수행한다. 수평 잔여거리가 0이면 이동량도 0이다. 실제 고도가 하한−0.3 m 이상이고 수평 목표 추종오차가 2 m 미만일 때만 수평 목표를 전진시킨다. 고도 추종오차가 0.5 m 이상이면 하강 목표 갱신을 동결한다. 현재 고도를 하한값으로 재설정하지 않아 불필요한 재상승을 방지한다.',
'floor는 현재→Home':'지형 하한은 현재 위치에서 Home까지의 Corridor를 1 m 간격과 측방 ±5 m 범위에서 조회하여 지형 높이 +25 m로 산출한다. Home 수평오차 0.3 m 조건과 안정 Hold를 확인한 뒤 수평 목표를 고정하고 D 목표를 증가시켜 착륙한다. dt 상한은 0.2 s이며 접촉 이후에는 추가 하강 목표를 계속 누적하지 않는다.',
'p/a/b/q는':'식 (24)의 p, a, b, q는 World XY 좌표[m], u는 무차원 투영계수, Eta는 rad, L1은 m이다. q는 투영점에서 경로를 따라 90 m 앞에 있는 점이며 기체를 중심으로 한 반경 90 m의 점이 아니다. route_guidance(D-VTOL-GUID-002)에 따라 Lookahead 설정값 90 m는 고정되지만 실제 L1 거리는 매 갱신 시 변한다. 모델의 L1 하한 20 m는 ROS2 계산 하한 1 m와 구별되는 후단 제한이다.',
's[m], Tresp':'식 (25)의 s는 m, Tresp는 기본 2 s, 속도는 m/s, h와 Z는 m, 고도 변화율은 기본 1 m/s이다. supervisor_recon.cpp의 profile_target 호출은 전방 고도 Profile과 현재 지형 하한을 함께 반영한다. Preview 거리는 측정 Vg가 아니라 설정된 직선·선회 속도의 최댓값에 2 s를 곱한 값으로, 현재 40 m이다. 계획의 terrain_lookahead 관련 200 m 설정을 곧바로 200 m 구간 최대고도 명령으로 해석하지 않는다.',
'v[m/s], a 기본':'식 (26)은 속도 v[m/s], 가속도 a=0.5 m/s², 거리 ds[m], 시간 dt[s]를 사용한다. 직선 20 m/s, 선회 16 m/s의 기본 Profile 앞에 Lookahead 90 m와 Preview 40 m를 합한 감속 구간을 적용하고 전후방 Envelope를 계산한다. 20→16 m/s 등감속 거리 144 m는 해당 계획 조건의 계산값이다. 구현 근거는 recon.cpp의 route_speed_profile과 supervisor_recon.cpp(D-VTOL-GUID-004)이다.',
'거리[m], 속도[m/s]이며목적':'식 (27)의 거리는 m, 속도는 m/s이다. coverage.cpp는 횡오차, 종단 평면 통과 및 진행 방향을 함께 검사한다. 기본 허용 횡오차는 45 m이며 마지막 Segment에는 끝점까지의 거리가 Lookahead 90 m 미만이라는 조건도 적용한다. 매번 전역 최근접 점을 선택하지 않으므로 인접 Lane으로 진행 대상이 바뀌는 것을 억제한다. 이 허용오차는 경로 통과 판정값이다.',
'remaining은 현재':'잔여거리 remaining은 현재 Segment의 잔여 길이 (1−u)와 후속 Segment 길이의 합이다. Scan 진행률과 전체 임무 진행률은 서로 다른 지표이다. GUI 진행률 표시와 별도로 COMPLETE 및 실제 모드를 표시하여 최종 정지 완료를 확인한다.',
'비유한상태,':'비유한 상태, 유효한 수평 Segment 부재, 수직 방향만 있는 FW 종단 구간 및 지형 조회 실패는 구현된 예외 조건이다. 실행 중 실제 AGL이 20 m 미만이면 실패 조건으로 처리한다. FW Hold 분기는 가능한 경우 Eta=0과 현재 고도 목표를 유지한다. 명령 나이와 시뮬레이션 Epoch 검사는 이전 목표의 재사용을 제한한다.',
'전방요청전':'전방 요청 전에 MC 안정 상태, Heading 정렬 및 준비 Hold를 확인한다. 계획 공간은 전방 천이 450 m와 Runout 200 m로 구성되지만 실제 천이 완료는 모드 피드백으로 판단한다. 복귀 경로 완료 후에는 Va≥18 m/s 등 모델 Guard에 맞는 역천이 준비 상태를 확인한다. 역천이 계획 공간은 200 m, 감속 50 m 및 여유 50 m의 합이다. 기존 시험의 전방 25.90 s/345.64 m와 역방향 21.30 s/137.75 m는 현행 시뮬레이션 계획 보정값으로 사용한다.',
'상위 requesttimeout':'상위 요청 Timeout 4 s와 천이 Timeout 30 s는 별도로 관리한다. raw27의 실제 모드와 전·역천이 Phase를 관측한다. Source Service의 ACK=true는 제어권 요청 응답이며 모드 전환 완료와 같지 않다. 높이, 속도 및 Roll/Pitch/Yaw 등의 안정 조건이 정해진 시간 동안 지속되는지 판단한다. 표본 시간이 진행하지 않으면 정상 비행으로 간주하여 상태를 계속 적분하지 않는다.',
'RTH는 비행 중지즉시':'RTH는 유효한 복귀 경로로 임무를 전환하는 명령이며 즉시 엔진을 정지시키지 않는다. 수동 전환은 MANUAL_PAUSED 상태와 진행률 동결로 처리한다. MC에서의 자동 복귀는 MC Home 접근으로 수행하며 자동 전방 재천이를 포함하지 않는다. 착륙 종료는 사용자의 지면 접촉 확인 후 Flight Stop과 Engine Stop을 순차 수행한다.',
'ManualController는 joy':'ManualController는 Joystick 축의 Deadband/Expo, Yaw Hysteresis, MC 속도·Hold 및 FW 목표 생성을 담당한다. MC Deadband 저장값은 XY 0.1, Z 0.12이고 Expo는 0.5/0.4이다. 수동 복귀에서는 현재 위치와 Yaw를 포착하여 이전 목표로의 급격한 회귀를 방지한다. 모드 3·5의 천이 중이거나 모드 값이 비유한·비정수·0~5 범위 밖이면 제어권 변경을 거부한다.',
'ModeRequestManager는 이전':'ModeRequestManager는 last_id보다 큰 양의 새 ID를 처리한다. 진행 중인 Pending 요청과 다른 새 요청의 충돌, 제어권·통신 상실 및 Pending 5 s 초과를 처리한다. ID는 Simulink 세션의 Persistent 상태와 연결되므로 GUI만 재시작해도 기체 세션의 ID가 초기화되는 것으로 가정하지 않는다.',
'recent는 50tickwatchdog':'MissionCommandRecent는 50 Tick Watchdog으로 명령의 최근성을 관리한다. Mission 제어권이나 Recent 상태가 상실되면 Pending을 취소한다. Prepared Command 검증, Relay의 동일 프레임 Echo 및 Backend 응답은 각각 별도의 확인 절차이다. 현재 raw27에는 Request Accepted/Completed ID 필드가 없으므로 diagnostic16 프로파일의 필드를 혼합하지 않는다. 연속 목표와 Event 요청을 분리하여 중복 시동·모드 요청을 억제한다.',
'CSC-09는 MissionNode의':'CSC-09는 MissionNode의 Publisher/Subscriber/Service, Python Relay/Gateway, 모델의 ROS2 Wrapper와 Bus 변환 및 실행 Manager를 포함한다. ROS_DOMAIN_ID=25와 FastRTPS 설정을 사용한다. 제어기와 ROS2 노드는 사용자 운용 절차상 별도로 시작하며, 각 통신·제어 흐름의 시간 기준을 구분한다.',
'Gateway는 raw27을':'Gateway는 raw27을 GUI용 Navigation, Velocity, Attitude, Actuator, Battery 및 Mode 배열로 변환한다. 제공되지 않는 Body Rate 등의 값은 NaN으로 표시한다. raw27 복제 Topic, Mode Label JSON 및 1 Hz Health 진단을 제공한다. GMS 전송은 별도의 UDP Bridge가 담당하며 CSCI-03 경계와 연결된다.',
'SITL의 Linux':'SITL의 Linux 네트워크와 ROS2 노드 호환성은 배포 설정에 따른다. 이 SDD에서는 실제 배포된 메시지의 좌표계·단위와 모델 Joint 순서를 기술하며, 소스에서 정의하지 않은 물리 커넥터·전압·실기 Servo PWM 사양을 추가하지 않는다.'}
for prefix,new in P.items():
 s,c=re.subn(r'(?m)^'+re.escape(prefix)+r'[^\n]*$',lambda m:new,s)
 if c!=1: print(prefix,c)
# Remove redundant caption prose (retains actual figures and technical detail in first paragraph).
s=re.sub(r'(?m)^그림 (?:6은 위치 목표|15\(a\)의 L1)[^\n]*\n','',s)
s=s.replace('본 작성 작업에서는 텍스트 검색, ZIP/XML 해석, PDF 텍스트 및 일부 페이지 시각 검사만 사용하였다.','본문의 기존 분석 근거에 더해 V3에서는 PNG 원본 조사와 SVG 렌더링·정적 문서 검사를 수행하였다.')
s=s.replace('기능 추가 를','기능 추가를').replace('저장 구현으로 부터','저장 구현으로부터').replace('별도 로표시','별도로 표시').replace('추가 한다','추가한다')
# V3 chapter references point to retained V2 decisions without re-opening them.
s=s.replace('V2에서는 V2_DECISION_LOG.md가 20개 항목의 담당자 결정과 적용 위치를 관리한다.','V3에서도 [V2_DECISION_LOG.md](../V2/V2_DECISION_LOG.md)의 20개 확정 결정을 유지한다.')
p.write_text(s)
# Fix colon-form entries inherited in register, matching captions exactly.
m=json.loads((V/'figure_metadata.json').read_text());p=V/'NUMBERING_REGISTER_V3.md';r=p.read_text()
for k,t in m['titles'].items():r=re.sub(r'(?m)^- 그림 '+k+r'[:.] [^\n]*$',f'- 그림 {k}: {t} — 제작 완료',r)
p.write_text(r)
print('polished paragraphs',len(P),'length',len(s))
