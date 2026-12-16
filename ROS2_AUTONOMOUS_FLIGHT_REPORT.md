# VTOL ROS2 자동비행 시스템 상세 기술 보고서

작성 기준: 2026-11-08, `/home/lab/VTOL_Project_Fianl` 최종 작업공간의 소스·설정 및 MCP로 읽은 `simulink/main.slx`.

이 문서는 현재 구현을 설명하는 설계·구현 분석서다. 새 비행시험 결과서가 아니며, 계획상 유효함과 실제 기체의 추종 성능을 구분한다. 과거 Polygon/등고선 연구 기능보다 **현재 사용자용 직사각형 ROI, 일정 순항 World 고도, 직선 20m/s·선회 16m/s, 자동 귀환 방식**을 중심으로 기술한다. 본 문서 작성 중 제어기·Dictionary·ROS2 소스를 수정하거나 시뮬레이션을 실행하지 않았다.

## 목차

1. 시스템 목적과 책임 분담
2. 실행 구성과 노드 연결
3. 좌표계·원점·지형
4. 사용자 입력과 Mission 생성
5. 실제 적용 변수
6. 직사각형 Coverage 경로
7. 진입·복귀 연결과 임무시간 최적화
8. 지형 기반 고도 계획
9. 구간별 속도 계획
10. 실시간 FW 경로 유도
11. Simulink 제어기와의 연결
12. 비행 단계와 전환 기준
13. MC 복귀·대각선 접근·착륙
14. 수동 전환과 RTH
15. 명령·Telemetry 계약
16. ROS2 토픽·서비스
17. 실행 주기와 시간 기준
18. GUI·진행률·카메라 Footprint
19. Payload·짐벌·지상 모니터링
20. 실패 처리와 구현 한계
21. 실행·분석 절차
22. 보고서용 설명과 소스 근거
23. 분석 기준 파일 SHA-256

## 1. 시스템 목적과 책임 분담

사용자는 GUI에서 직사각형 정찰 영역을 지정하고 경로를 계산한 뒤 시작한다. ROS2 Mission Computer는 현재 Home과 지형을 이용해 이륙, 전방 천이 이후 진입, 왕복 주사, 귀환, 역천이 및 MC 착륙을 연결한다. 최종 접촉은 현재도 사용자가 확인하며, 확인 이후 Flight Stop과 Engine Stop이 순차 수행된다.

| 구성 | 수행하는 일 | 직접 수행하지 않는 일 |
|---|---|---|
| Python Qt GCS | ROI 입력, C++ Planner 호출, 경로 표시, 시작/수동/RTH 요청, 계기 및 Footprint 표시 | 기체 자세 PID, 모터 믹싱 |
| C++ `vtol_mission` | 경로·고도·속도 계획, 실시간 L1 기하 계산, MC 위치 목표, Mission FSM, 모드 요청 | Simulink의 천이 내부 단계나 제어기 이득 변경 |
| Python Mission Relay | 10개 값 명령 검사 후 Simulink 입력 토픽으로 전달 | 경로 생성, 자동 재시도, 자체 모드 결정 |
| MATLAB/Simulink | 명령 해석·Source 선택, 비행 모드 FSM, MC/FW 제어, 천이 FSM, 액추에이터 명령, 상태 Telemetry | GUI ROI 기반 전체 Coverage 경로 탐색 |
| Gazebo | 지형·기체·짐벌 물리, 센서, 액추에이터 반응 | Mission 단계 결정 |
| Payload/GMS 연동 | 영상·위치 전송, 외부 검출 결과 수신, 짐벌 추적 | 검출 결과에 의한 자동 항로 재계획 |

상위 ROS2 루프는 원하는 위치·속도·고도·방향을 정하고, 하위 Simulink 루프는 실제 기체가 이를 추종하도록 제어한다. 따라서 `MCMode` 도달만으로 상승이 보장되는 것은 아니다. 유효한 위치 목표, Mission Source, 명령 전달, 하위 제어기 상태가 함께 성립해야 한다.

## 2. 실행 구성과 노드 연결

### 2.1 전체 정보 흐름

```mermaid
flowchart TD
    U[사용자 직사각형 ROI] --> G[Python Qt GCS]
    G -->|Preview JSON| P[C++ mission_plan 실행파일]
    T[Alpine Heightmap / 좌표계] --> P
    P -->|경로·고도·속도·평가 JSON| G
    G -->|configure / start / RTH| M[C++ mission_supervisor]
    T --> M
    M -->|command_input 10개 값| R[mission_command_interface]
    R -->|command 10개 값| S[Simulink Source / FSM / MC·FW Controller]
    S -->|모터·서보| B[ROS-Gazebo Bridges]
    B --> Z[Gazebo 물리 및 센서]
    Z -->|IMU / GNSS / Odom / Joint / Airspeed| B
    B --> S
    S -->|raw27 Telemetry| M
    S -->|raw27| W[Telemetry Gateway]
    M -->|plan / supervisor_status| G
    W --> G
    Z -->|카메라 영상| V[Payload 송신]
    E[외부 검출 장치] -->|UDP 검출 오차| K[Gimbal Monitor / Tracking]
    K -->|cmd_yaw·pitch·roll| B
```

`mission_plan`은 별도 상시 비행제어 노드가 아니라 Preview용 C++ 실행파일이다. 실제 APPLY 시에는 Supervisor가 같은 경로 계획 코드를 다시 실행하여 현재 상태와 지형에 대해 검증한다. GUI에만 유효한 경로를 그려 놓고 제어기에 다른 경로를 보내는 구조가 아니다.

### 2.2 실행되는 주요 프로세스

| 실행 항목 | 주요 역할 |
|---|---|
| `gazebo` | Alpine World와 기체 모델 실행 |
| `ros_gz_bridge` | Clock, IMU, GNSS, Odom, 모터·서보, Joint 등 변환 |
| `sensor_bridge` | RGB/열화상/Range 데이터 변환 |
| `gimbal_cmd_bridge` | `/cmd_yaw`, `/cmd_pitch`, `/cmd_roll`을 Gazebo 짐벌 제어기에 전달 |
| `airspeed_bridge` | 기체 공기속도 제공 |
| `motor_cmd_bridge` | Simulink 모터 배열을 Gazebo Actuators로 변환, JointState 정규화 |
| `joy_node` | 사용자 조이스틱 입력 |
| `mission_telemetry_gateway` | raw27 검증·분리·GUI용 상태 발행 |
| `telemetry_udp_bridge` | GMS에 비행 Telemetry 전송 |
| `mission_command_interface` | Mission 명령 Relay |
| `mission_supervisor` | 자동비행 핵심 C++ 노드 |
| `gcs_2d_map` | 지도·계기·Mission 조작 GUI |
| `send_to_board_no_gimbal` | 외부 Payload 처리장치에 영상과 위치 전송 |
| `gimbal_udp_joint_monitor` | 외부 검출 결과와 현재 짐벌 각도 제공 |
| `gimbal_tracking_controller` | 검출 오차 기반 짐벌 목표각 발행 |

실제 Python class/ROS node 이름과 manager가 붙이는 프로세스 이름은 일부 다를 수 있다. 위 표는 `scripts/manager.py`의 실행 항목 기준이다.

짐벌·Payload 세 항목은 시작 직후 무조건 실행되지 않는다. manager가 `/rgb_camera`, `/thermal_camera`, `/range`, `/tiltrotor/joint_states`, `/tiltrotor/local_pose_ned` 존재 여부를 주기적으로 확인한 다음 실행한다. 따라서 Simulink가 아직 상태를 내지 않을 때 카메라 관련 프로세스가 늦게 나타날 수 있다.

### 2.3 환경과 설정 우선순위

- ROS2 Humble, `ROS_DOMAIN_ID=25`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_LOCALHOST_ONLY=0`.
- 최종 workspace의 자체 `ros2_ws/install`을 사용한다.
- Mission 파라미터는 `mission_defaults.yaml` → `recon_live.yaml` → `fixed_scan_live.yaml` 및 launcher 인수 순으로 적용된다.
- `config/mission.json`은 GUI 기본 Mission 설정이다. 실제 Home/원점은 관측값으로 대체된다.
- GUI의 직사각형 모드는 일부 값을 코드에서 강제한다. 따라서 JSON 하나만 보고 최종 동작을 판단하면 안 된다.
- `./run.sh`는 Gazebo와 ROS2를 준비하지만 MATLAB/Simulink Run은 사용자가 수행한다.
- launcher의 live 허용 설정은 시작 서비스를 사용할 수 있게 하는 조건이다. 그것만으로 이륙하지 않으며 GUI START가 별도로 필요하다.

## 3. 좌표계·원점·지형

### 3.1 World ENU와 Local NED

현재 World는 ENU 및 spherical heading 0을 전제로 한다.

| 값 | 의미 |
|---|---|
| World x | East, m |
| World y | North, m |
| World z | Up, m |
| NED N | North, m |
| NED E | East, m |
| NED D | Down, m |
| `o=(ox,oy,oz)` | NED 원점의 World 위치 |

변환은 다음과 같다.

\[
x=o_x+E,\quad y=o_y+N,\quad z=o_z-D
\]

\[
N=y-o_y,\quad E=x-o_x,\quad D=o_z-z
\]

FW 고도 명령은 World Z 자체가 아니라 다음 값이다.

\[
h_{cmd}=-D_{target}=z_{target}-o_z
\]

실제 AGL은 다음과 같다.

\[
AGL=z_{aircraft}-H(x,y)
\]

여기서 `H(x,y)`는 지형 World 높이다. GUI의 NED 상대고도, 계획 World Z, 실제 지형 AGL은 같은 물리량이 아니다. 예를 들어 원점 World Z가 약 43.19m이고 목표 World Z가 290m이면 제어기 FW 고도 명령은 약 246.81m다. 이때 실제 AGL은 비행 위치의 지형 높이에 따라 달라진다.

World 경로 heading은 +x에서 반시계 방향이며, NED yaw/course는 North 기준이다.

\[
\psi_{NED}=wrap(\pi/2-\theta_{World})
\]

### 3.2 원점과 Home 관측

Supervisor는 Simulink NED 상태와 Gazebo `/tiltrotor/odom`을 동시에 읽는다. EngineOff에서 다음 조건을 만족하는 관측을 누적한다.

- 유효하고 최신인 Telemetry, 시뮬레이션 정지/리셋 없음.
- Odom timestamp와 Telemetry simulation time 차이 0.1초 이하.
- 수평·수직 속도 각각 0.05m/s 이하.
- GNSS를 World로 변환한 위치와 Odom 위치가 수평·수직 각각 0.3m 이내.
- 후보 원점의 연속 변화가 수평·수직 각각 0.01m 이하.
- 서로 다른 Telemetry sequence를 사용하여 20개 관측 확보.

후보 원점은 `(world.x−E, world.y−N, world.z+D)`다. APPLY 시 Home은 최신 실제 World 위치다. 파일에 저장된 Home 숫자를 실제 원점 관측 대신 그대로 신뢰하지 않는다. 이 조건이 없으면 GUI에 “EngineOff 상태의 실제 World/NED 원점과 Home 관측이 필요합니다”가 나타난다.

### 3.3 WGS84 변환

`GeographicFrame`은 WGS84 타원체 `a=6378137m`, `e²=6.6943799901413165×10⁻³`를 사용한다.

\[
\nu=\frac{a}{\sqrt{1-e^2\sin^2\varphi}}
\]

\[
X=(\nu+h)\cos\varphi\cos\lambda,\quad
Y=(\nu+h)\cos\varphi\sin\lambda,\quad
Z=(\nu(1-e^2)+h)\sin\varphi
\]

World SDF의 기준 위도·경도·표고에 대한 ECEF 차이를 ENU 회전행렬로 변환한다. 지도 픽셀을 임의 비율로 NED로 해석하지 않는다.

### 3.4 Heightmap 조회와 일치성

`terrain_profile()`은 `config/terrain_profiles.json`의 World/terrain 경로 및 SHA-256을 검증한다. `require_active_terrain()`은 `.runtime/processes.json`의 profile과 Gazebo PID, 시작 식별값, 실제 `/proc/.../cmdline`, World 파일명을 확인한다. APPLY와 START에서 검사한다.

이것은 **선택한 파일과 실행 World의 식별 검증**이다. 실행 중 충돌 표면을 매번 물리 측정하는 센서는 아니다. 원래 export의 Visual/Collision 정합은 자산 생성 단계의 검증을 전제로 한다.

`TerrainGrid::load_export()`는 `metadata.json`과 little-endian `height_world_z.float32`를 읽고 이미지 행 방향을 뒤집어 World y 증가 방향에 맞춘다. 네 격자점에 대한 쌍선형 보간은 다음과 같다.

\[
H=(1-u)(1-v)H_{00}+u(1-v)H_{10}+(1-u)vH_{01}+uvH_{11}
\]

범위 밖을 평지로 간주하지 않는다. 조회 실패는 경로 거절 또는 실행 중 실패 사유다. Terrain 바깥으로 일정 거리 외삽하는 구현도 아니다.

## 4. 사용자 입력과 Mission 생성

### 4.1 간소화된 GUI 절차

1. **사각형 지정**: 지도에서 대각 꼭짓점 두 개를 지정한다.
2. **경로 계산**: 관측한 Home/원점과 고정 운용 설정으로 C++ `mission_plan`을 실행한다.
3. 2D/3D에서 경로, 고도, 진입·복귀를 확인한다.
4. **시작**: 필요한 APPLY를 수행하고 CONFIGURED 응답 및 준비 조건이 갖춰진 뒤 START를 요청한다.
5. 비행 중 **수동비행** 또는 **중단/RTH**를 사용할 수 있다.
6. 수동 상태의 자동 복귀는 현재 GUI에서 재스캔이 아니라 RTH다.
7. 착륙 후 **착륙 접촉 확인**을 누르면 최종 정지 절차가 진행된다.

Preview 결과는 임시 JSON과 실행파일 출력으로 처리한다. 시작 시 GUI는 Preview의 전체 config에 새 Mission UUID를 부여해 `/tiltrotor/mission/configure`로 보낸다. Supervisor는 별도 비동기 계획 작업으로 같은 Planner를 호출한다. 계산 도중 상태가 바뀌거나 원점/Telemetry가 유효하지 않으면 적용을 거절한다.

### 4.2 입력 영역 제한

현재 GUI 직사각형은 짧은 변 ≥600m, 긴 변 ≥800m, 각 변 ≤2000m다. 예를 들어 600×800m는 크기 조건을 만족하지만 지형과 진입·복귀 조건까지 통과한다는 뜻은 아니다.

지형 데이터의 약 2×2km 범위와 기본 ROI는 구분해야 한다. 기본 config의 `[-800,800]×[-800,800]`는 **1.6×1.6km**다. 경로에는 경계 여유, 천이 공간, 귀환 공간이 추가로 필요하므로 전체 지형의 끝까지 채운 ROI가 항상 유효하지는 않다.

### 4.3 Mission Lock

한 Mission이 APPLY되거나 시작되면 새 configure로 덮어쓰지 않는다. `/tiltrotor/mission/plan`은 Reliable + Transient Local + depth 1로 마지막 적용 계획을 보존하여 GUI 재접속 시 복구한다. GUI만 재시작했다고 비행 중 Mission을 다시 초기화하지 않는다.

## 5. 실제 적용 변수

다음 값은 작성 시점의 최종 설정이다. 신규 사용자 ROI에서는 후보 선택 결과와 관측 Home이 달라진다.

| 변수 | 값 | 의미 |
|---|---:|---|
| `scan_strategy` | rectangle | 현재 기본 경로 형식 |
| `takeoff_agl_m` | 80m | MC 초기 상승 계획 입력 |
| `scan_agl_m` | 50m | Scan 지형 고도 하한 입력; 현재 순항 AGL 고정값이 아님 |
| `cruise_world_z` | 290m | 현재 목표 순항 World Z |
| `transit_agl_m` | 30m | 비촬영 이동 구간 계획 지형 이격 |
| `minimum_agl_m` | 20m | 실행 중 최소 AGL 판정 기준 |
| `tracking_clearance_margin_m` | 5m | 목표 생성용 추가 이격 |
| `airspeed_mps` | 16m/s | 기본/선회 목표 Va |
| `straight_airspeed_mps` | 20m/s | 직선 목표 Va |
| `speed_slew_mps2` | 0.5m/s² | 계획 가감속 및 실행 목표 속도 변화 제한 |
| `turn_radius_m` | 초기 100m | 자동 후보 탐색에서 다시 결정 |
| 실제 반경 후보 | 100,95,90,85,81m | Roll 제한을 고려한 유한 후보 |
| Lane 간격 | 2R | 162~200m |
| `roi_margin_m` | 60m | Scan/U-turn 중심선의 ROI 안쪽 여유 |
| `terrain_boundary_margin_m` | 25m | 지형 데이터 경계 여유 |
| `altitude_slew_mps` | 1m/s | 계획·목표 변화 가정, 보편적인 실제 기체 성능 인증값 아님 |
| `profile_response_s` | 기본 2s | 실행 시 계획 고도 선행 조회 |
| `lookahead_m` | 기본 90m | FW 경로 유도 선행 거리 |
| `transition_runout_m` | 200m | 전방 천이 예약 이후 직선 여유 |
| `return_agl_m` | 55m | Home 기준 복귀 목표 높이 설정; 실제 지형 corridor 하한도 적용 |
| Forward reserve | 450m | 전방 천이 계획 예약 |
| Reverse reserve | 200m | 역천이 계획 예약 |
| Braking reserve | 50m | MC 감속 계획 예약 |
| Margin | 50m | 추가 복귀 예약 |
| MC Home 접근 목표 속도 | 기본 2m/s | 위치 목표 이동 속도 |
| 최종 하강 목표 속도 | 0.3m/s | MC 접근 하강 및 착륙 |
| 초기 NED heading | 270° | 현재 기본 서쪽 전방 천이 방향 |
| Camera HFOV/VFOV | 약 59.989° | 기하 투영 입력 |
| Camera planned down-pitch | 30° | 계획 카메라 자세 |
| overlap | 5% | 일반 Coverage 설정; 현재 고정 2R Lane 간격의 직접 결정변수는 아님 |
| `allow_climb_circles` | false | 기본 고도 확보 원형 선회 미허용 |
| `evaluate_geometric_coverage` | false | 현재 기본 임무는 전체 촬영 Coverage 산출을 요구하지 않음 |
| `minimum_geometric_coverage` | 0 | 모든 ROI 촬영 보장 조건 없음 |

`takeoff_relative_m`에는 기존 기준점 보정 −0.105m가 적용된다. 즉 입력 80m에 대해 Planner는 79.895m 상대 상승량을 전달한다. 이 상수는 현재 모델의 기준점 정합에 포함된 값이며 다른 기체에도 일반화할 물리 상수가 아니다.

## 6. 직사각형 Coverage 경로

### 6.1 반경과 Lane 간격의 관계

협조 선회 근사식은 다음과 같다.

\[
R=\frac{V^2}{g\tan\phi}
\]

계획 검사는 `g=9.81m/s²`, bank 제한 18°를 사용한다. Va16에서 이론 최소 반경은 약 80.34m이므로 정확히 R80은 검사에 걸린다. 현재 후보의 최소는 R81이다. Va20에서는 같은 18°에서 약 125.5m가 필요하므로 작은 U-turn에 들어가기 전에 16m/s로 감속한다.

이 식은 무풍·협조 선회 근사다. 실제 roll rate 제한, 속도 지연, L1 응답, 바람을 포함한 최소 실비행 반경을 인증하는 식은 아니다.

서로 인접한 평행 Lane을 한 번의 반원으로 연결하기 위해

\[
\Delta y=2R
\]

로 설정한다. 사용자가 요구한 “Lane 사이 두 번 불필요하게 도는 경로”를 피하는 기하 구조다. FOV를 이용해 최대 촬영 효율을 맞추는 자유 간격 최적화와는 다르다.

### 6.2 회전 좌표계의 직선 생성

후보 Scan 방향을 θ라 하면 ROI를 회전하여 계산한다.

\[
q=R(-\theta)p
\]

회전 좌표의 경계가 `[lx,hx]×[ly,hy]`, 안쪽 여유가 m일 때 직선 끝점은

\[
x_0=l_x+m+R,\quad x_1=h_x-m-R
\]

이다. Lane 수와 중앙 정렬 시작 위치는

\[
n=\left\lfloor\frac{h_y-l_y-2m}{2R}\right\rfloor+1
\]

\[
y_0=\frac{l_y+h_y-2R(n-1)}{2},\quad y_k=y_0+2Rk
\]

로 구성한다. 매 Lane마다 x0→x1, x1→x0 방향을 번갈아 사용한다. 현재 구현은 직선 길이 최소 300m, Lane 수 2~100 등의 기하 조건도 검사한다.

### 6.3 안쪽 U-turn

한 Lane 끝의 x좌표를 xe, 다음 Lane 중간의 y좌표를 yc, 수평 진행 부호를 d, Lane 증가 방향 부호를 v라 하면 반원은 다음과 같다.

\[
x(t)=x_e+dR\sin t,\quad y(t)=y_c-vR\cos t,\quad 0\le t\le\pi
\]

\[
\theta(t)=\theta+atan2(v\sin t,d\cos t)
\]

직선 끝을 ROI 경계에서 R만큼 더 안쪽으로 이동했으므로 반원이 ROI 안쪽에 놓인다. 여기서 보장하려는 것은 **Scan과 U-turn의 계획 중심선**이다. 실제 추종 오차까지 항상 ROI 내부라는 보장은 아니며 Home→Entry, Return, 천이 corridor가 ROI 안에 있어야 한다는 규칙도 아니다.

예를 들어 1600×1600m, m=60m, R100이면 Lane 수는 8, 각 직선 길이는 1280m다. R81이면 Lane 수는 10이 된다. 작은 반경은 선회 길이를 줄이지만 Lane 수를 늘릴 수 있으므로 전체 Mission 시간이 항상 줄지는 않는다. 이 숫자는 기하 예시이며 진입·복귀 및 지형 검사를 통과한 실제 선택 결과를 의미하지 않는다.

## 7. 진입·복귀 연결과 임무시간 최적화

### 7.1 유한 후보 탐색

현재 `auto_rectangle_radius`는 5개 반경과 Entry corridor 3가지, Return corridor 3가지의 조합을 비교한다. 각 조합 내부에서 Scan 방향, 첫 Lane 위치/진행 방향을 비교한다.

- 반경: 100,95,90,85,81m.
- Scan 각도: 0,90° 및 중복을 제거한 ROI 변 방향.
- Lane 순서: 양방향.
- 첫 Lane 진행 방향: 양방향.
- Entry: 직접 연결 또는 지형 경계에서 안쪽으로 들어온 staging 지점 경유.
- Return: 직접 연결 또는 staging corridor 경유.

지형 범위가 ±1000m일 때 staging 경계는 기본 250m 안쪽인 ±750m다. `auto_rectangle_radius` 탐색은 기존 config의 고정 return corridor를 후보 corridor로 바꾸어 평가한다. 기본 전방 천이 heading은 270°이며 모든 heading을 무제한 탐색하는 알고리즘은 아니다.

따라서 이 방법은 **실행 가능한 유한 후보 중 예상 임무시간 최소 선택**이다. 전역 최적 제어 문제나 모든 가능한 경로에 대한 최적해 증명은 아니다. 긴 변에 평행한 Lawn이 보통 선회 수를 줄이지만, 진입 상승·귀환 하강을 포함한 비용 때문에 다른 방향이 선택될 수 있다.

### 7.2 방향을 가진 연결 경로

시작/끝의 위치와 heading을 함께 받아 반경 제한 곡선으로 연결한다. 현재 연결기는 LSL, RSR, LSR, RSL 형태의 원호–직선–원호(CSC)를 평가한다. LRL/RLR까지 모두 포함하는 일반 Dubins 최단경로 전체 구현이라고 기술하면 부정확하다.

각 원 중심은

\[
c=p+sR[-\sin\theta,\cos\theta],\quad s\in\{-1,+1\}
\]

이다. 두 원 사이 거리 d와 접선 offset에 따라 직선 접선 길이를 구하고,

\[
L=R(\alpha_1+\alpha_2)+L_{straight}
\]

를 평가한다. 생성된 연결도 지형 범위·이격·고도 변화율 검사를 받는다. 기하학적으로 연결되었다는 것만으로 채택하지 않는다.

### 7.3 시간 비용

각 구간의 수평 길이를 Δsi, 계획 속도를 vi라 하면 FW 시간은

\[
T_{FW}=\sum_i\frac{2\Delta s_i}{v_i+v_{i+1}}
\]

이다. 현재 직사각형 후보의 비교 비용은

\[
J=T_{FW}+T_{MC,to}+25.90+21.30+T_{MC,return}+10
\]

으로 구성된다. MC 이륙은 계획상 1m/s 상승을 가정하여 입력 상승 높이에 해당하는 초를 더한다. 역천이 후 상대 높이를 H, 최소 이격 및 tracking 여유를 제한한 값을 `C=min(H,minimum_agl+tracking_margin)`라 하면

\[
T_{MC,return}=\max\left(\frac{D_{brake}+D_{margin}}{v_{MC}},\frac{H-C}{0.3}\right)+\frac{C}{0.3}
\]

이다. 접근 중 수평 이동과 하강이 겹치는 점을 반영한다. 최종 C만큼은 별도 수직 하강으로 계산한다.

25.90초/21.30초는 **2026-11-06 Va20 단일 천이 시험**에서 얻은 전방/역방향 시간이다. 같은 기준 문자열에는 전방 이동 345.64m, 역천이 최대 변위 137.75m가 기록되어 있다. 이는 모든 조건에서 동일한 천이 성능을 보장하지 않는다. 실제 계획 예약은 더 큰 450m/200m와 별도 감속·여유를 사용한다.

시간 계산에는 바람, 실제 속도·고도 추종 지연의 완전한 동역학, 접촉 확인을 기다리는 사용자 시간, 통신/GUI 지연을 모두 모델링하지 않는다. “예상 임무시간”으로 표시해야 한다.

## 8. 지형 기반 고도 계획

### 8.1 현재 기본은 일정 순항 World 고도

현재 설정은 원래의 전 구간 30m AGL 추종 요구에서 단순한 성공 우선 운용으로 변경된 상태다. 목표 순항 World Z는 290m이며, 지형 위 AGL은 위치마다 변한다. `scan_agl_m=50`이 있다고 해서 전 구간 AGL50m를 명령하는 것은 아니다.

또한 MC로 처음부터 290m World 고도까지 상승하지 않는다. MC는 약 80m 상대 상승과 heading 정렬 후 FW로 바꾸고, FW 진입·이동에서 순항 고도까지 오른다. 복귀는 FW에서 낮춘 뒤 역천이하여 MC 시간을 줄인다.

### 8.2 지형 하한

경로 표본 i에서

\[
z_{floor,i}=H(x_i,y_i)+a_i
\]

이며 ai는 Scan 설정 50m 또는 Transit 설정 30m다. 약 5m 간격의 경로 표본만 확인하지 않고 표본 사이를 약 1m 간격으로 조사하여 중간 지형이 더 높으면 양 끝의 하한을 올린다.

### 8.3 전방·후방 pass

최대 계획 속도 20m/s와 고도 변화율 1m/s로

\[
k=\frac{1}{20}=0.05\ \mathrm{m/m}
\]

의 상승·하강 기울기를 사용한다. 뒤쪽의 높은 지형 때문에 미리 높여야 하는 구간은 backward pass로 계산한다.

\[
z_i\leftarrow\max(z_i,z_{i+1}-k_{up}\Delta s_i)
\]

앞쪽의 높은 고도에서 너무 빨리 하강할 수 없는 조건은 forward pass로 계산한다.

\[
z_{i+1}\leftarrow\max(z_{i+1},z_i-k_{down}\Delta s_i)
\]

현재 기본은 상승·하강에 같은 0.05를 사용한다. 이 과정을 통해 지형 하한 이상이면서 양방향 변화율 제약을 만족하는 높이 envelope를 만든다. 측정된 현재 기체 높이를 매번 지형 하한으로 포함하지 않으므로, 높은 곳에 있다고 하강 목표가 사라지는 과거 문제를 피한다.

### 8.4 이륙–순항–복귀 연결

시작 World 높이는

\[
z_{start}=z_{home}+takeoff\_agl-0.105
\]

이다. 경로상 누적 거리 s, 전체 S, 복귀 높이 zterminal에 대해 희망 profile은 개념적으로 다음 형태다.

\[
z_{desired}(s)=\min\{z_{cruise},z_{start}+ks,z_{terminal}+k\max(0,S-s-100)\}
\]

실제 plan은 지형 envelope와 희망 profile 중 높은 값을 사용하고 다시 변화율을 맞춘다. 낮은 높이를 강제하기 위해 지형 안전 하한을 잘라내지 않는다. 마지막 약 100m는 역천이 준비를 위한 평탄 고도 구간으로 검사한다.

복귀 고도는 단순 Home+55m 하나만 사용하지 않는다. 역천이 corridor의 최대 지형+Transit 이격과 Home+55m 중 필요한 높이를 사용한다. 최종 지점에서 요구 높이를 유지하면서 정상 하강 거리도 확보하지 못하면 후보를 거절한다.

순항 고도에 도달하기 전/후의 직선 구간은 Lawn 형태라도 `scan=false`인 Transit으로 분류될 수 있다. 현재 구현은 순항 고도의 연속 Scan 직선이 최소 200m 있어야 하는 조건도 검사한다.

### 8.5 전방 천이 공간

Home의 전방 heading으로 450m를 예약하고, 이후 200m runout을 둔다. 전방 천이 corridor는 약 2m 간격으로 지형을 검사하며 시작 고도에서 Transit 이격이 있는지 확인한다. 천이 단계에서 이미 FW처럼 자유롭게 상승할 것이라고 가정하여 낮은 출발 고도를 허용하지 않는다.

필요한 초기 경로 고도가 현재 시작 높이보다 허용 오차 이상 높고 `allow_climb_circles=false`이면 실패한다. 자동으로 MC 이륙 높이를 무한히 올리거나 몰래 원형 상승을 넣는 동작은 아니다.

### 8.6 실행 중 고도 목표

계획 envelope는 미래 지형을 이미 반영한다. runtime은 그 profile에서 응답 지연만큼 앞을 조회한다.

\[
s_{preview}=s+V_{max}\tau\quad (20\times2=40m)
\]

현재 지형 보호 하한은

\[
z_{local}=H(x,y)+20+5
\]

이고, FW 고도 목표는

\[
h^*=\max(z_{profile}(s_{preview}),z_{local})-o_z
\]

\[
h_{cmd,k+1}=h_{cmd,k}+clip(h^*-h_{cmd,k},-r_h\Delta t,r_h\Delta t)
\]

이다. `rh=1m/s`, Δt는 새 Telemetry의 simulation time 차이다. 실제 AGL이 20m 미만이거나 지형 조회가 실패하면 Mission 실패 처리로 간다. 단순히 미래 200m의 최대 지형 높이를 매 tick 목표로 사용하는 방식은 현재 실행 코드에서 피하고 있다.

이 하한 계산은 계획·명령 조건이며, 하위 제어기 지연까지 상쇄한 충돌 방지 보증은 아니다.

## 9. 구간별 속도 계획

### 9.1 곡률에 의한 분류

경로 표본의 heading 변화 `Δθ=wrap(θi+1−θi)`와 수평 길이 Δs를 이용한다. 유효한 heading 변화와 곡률이 기준을 넘는 구간은 곡선으로 분류하고 양쪽 표본을 16m/s로 제한한다. 그 외 직선은 20m/s 후보가 된다.

현재 코드의 작은 수치 판정은 heading 변화 `1e−4rad`, 곡률 `1e−4rad/m` 수준이다. 이는 관측된 실제 roll을 이용한 모드 변경이 아니라 계획 기하 분류다.

### 9.2 선행 감속과 가속 envelope

선회 표본 앞쪽으로 L1 lookahead 90m +40m, 즉 약130m에 걸쳐 저속 구간을 전파한다. 추가로 계획 가감속 `a=0.5m/s²`에 대해

\[
v_i\le\sqrt{v_{i+1}^2+2a\Delta s_i}
\]

를 backward pass로, 반대 방향의 가속 제한을 forward pass로 적용한다. 20→16m/s 감속의 단순 운동학 거리만 계산하면

\[
d=\frac{20^2-16^2}{2(0.5)}=144m
\]

다. 실제 전체 감속 개시 지점은 lookahead 여유와 envelope를 함께 적용한 결과다. 선회 시작점에서 갑자기 16을 보내는 구조가 아니다.

runtime도

\[
V_{cmd,k+1}=V_{cmd,k}+clip(V_{profile}-V_{cmd,k},-a\Delta t,a\Delta t)
\]

로 변화시킨다. 목표 속도와 실제 Va는 서로 다른 필드로 관측해야 한다.

### 9.3 역천이 전 속도

복귀 마지막 직선에는 역천이 준비를 위한 가속 구간을 둔다. 현재 fixed/staged Recon은 `BACK_TRANSITION_PREPARE`에서 최소 20m/s 목표를 사용하고 실제 Va≥18m/s 조건을 함께 검사한다. **선회16, 직선20 정책이므로 역천이 직전도 무조건16인 것은 아니다.**

## 10. 실시간 FW 경로 유도

### 10.1 입력

`advance_recon()`은 새 상태마다 World 위치, NED 속도를 World 수평 속도로 바꾼 `(VE,VN)`, 현재 active route, segment cursor, lookahead를 사용한다. GNSS 위도·경도를 매 tick 직접 추종하는 것이 아니라 정합된 Local NED/World 상태를 사용한다.

### 10.2 Segment 진행

현재 선분 a→b에 대해 최근접 투영 계수는

\[
u=clip\left(\frac{(p-a)\cdot(b-a)}{\|b-a\|^2},0,1\right)
\]

이다. 하지만 전체 경로에서 가장 가까운 Lane으로 매번 점프하지 않는다. 다음 Segment로 넘어가려면 현재 선분에 대한 횡오차가 45m 이하이고, 끝점 통과 평면 `(p−b)·(b−a)≥0`을 지났으며, 속도와 선분 방향의 내적이 양수여야 한다.

이 조건은 인접 평행 Lane이 가까울 때 잘못 건너뛰는 문제를 줄인다. 반대로 실제 기체가 크게 벗어나면 progress가 잘 진행되지 않을 수 있으며, 이것을 자동으로 성공 처리하지 않는다.

### 10.3 L1 목표점과 eta

투영점에서 polyline을 따라 90m 전방의 목표 q를 찾는다. 끝점을 지난 lookahead는 마지막 tangent로 연장하여 비행기가 마지막 점을 쫓아 돌아가는 현상을 줄인다.

\[
L_1=\max(\|q-p\|,1m)
\]

\[
\chi_{target}=atan2(q_x-p_x,q_y-p_y),\quad
\chi=atan2(V_E,V_N)
\]

\[
\eta=wrap(\chi_{target}-\chi)
\]

World x가 East, y가 North이므로 `atan2(x,y)` 순서를 사용한다. 일반적인 수학 좌표의 `atan2(y,x)`를 그대로 쓰면 방향이 바뀐다.

ROS2는 이 `L1_distance_m`, `l1_eta_rad`를 보낸다. 실제 roll 명령은 Simulink가 만든다. L1 계산에는 ground track/ground speed가 사용되고 속도 유지 목표는 airspeed Va라는 점도 구분해야 한다.

### 10.4 Scan→Return 연속성

Scan 끝에 가까워지면 L1·고도·속도 preview에 Return을 이어 붙인다. Scan 완료 후 이미 지나온 Exit의 첫 점으로 다시 연결하지 않고 active polyline 뒤에 Return을 붙여 cursor를 유지한다. 단계 이름이 바뀌었다고 기체가 멈출 수 없기 때문이다.

FW Return 종료도 단순 끝점 거리 하나만 보지 않는다. 마지막 segment, 횡오차, 통과 평면, 진행 방향, 끝점까지 거리 조건을 만족해야 역천이 준비로 간다. 마지막 중복 수평점은 정규화하고 수직만 남은 FW terminal은 유효한 선분으로 보지 않는다.

## 11. Simulink 제어기와의 연결

### 11.1 명령 Adapter

MCP로 읽은 `MissionSetpointAdapter`는 유효하고 recent인 명령을 저장한 후 다음 기존 bus로 변환한다.

- MC: `yaw_sp`, `pos_sp_ned=[N,E,D]`, `vel_cmd_ned=zeros(3,1)`.
- FW: `l1_dist_m`, `l1_eta_rad`, `altitude_sp_m`, `airspeed_sp_mps`.

따라서 현재 Mission MC 접근은 ROS2가 속도를 직접 주는 방식이 아니라 위치 목표를 일정 속도로 이동시키는 방식이다. 가속도·자세·추력 제한은 기존 MC Controller가 처리한다.

### 11.2 L1→Roll 공식

실제 모델의 `L1_RollSP_FromEta`를 읽어 확인한 식은 다음과 같다.

\[
V_{eff}=\max(V_g,8),\quad L_{eff}=\max(L_1,20)
\]

\[
a_{lat}=K_{L1}\frac{2V_{eff}^2}{L_{eff}}\sin\eta
\]

\[
a_{lat}\leftarrow clip(a_{lat},-g\tan\phi_{max},g\tan\phi_{max})
\]

\[
\phi^*=clip(atan(a_{lat}/g),-\phi_{max},\phi_{max})
\]

\[
\phi_{sp,k+1}=\phi_{sp,k}+clip(\phi^*-\phi_{sp,k},-\dot\phi_{max}T_s,\dot\phi_{max}T_s)
\]

읽은 Dictionary 값은 `KL1=0.9`, `φmax=0.314159rad≈18°`, `φdotmax=0.392699rad/s≈22.5°/s`, `Ts=0.01s`다. 즉 목표 경로 반경이 작더라도 실제 roll은 즉시 바뀌지 않는다. 이것이 기하 반경과 실제 추종 반경이 다른 이유 중 하나다.

### 11.3 나머지 하위 제어

FW 고도 목표는 기존 고도/상승률·자세 루프, Va 목표는 기존 속도/추력 루프로 전달된다. MC는 위치→속도→가속도→추력·자세→액추에이터 흐름을 사용한다. ROS2 Mission은 이 내부 PID나 믹서 계수를 계산하거나 바꾸지 않는다.

`VTOL Actuator Interface`는 모터 배열 `/simulink/motor_speed_raw`와 `/tiltrotor/servo_0_cmd`~`servo_4_cmd`를 발행한다. motor bridge와 ROS-Gazebo bridge가 이를 물리 모델에 전달한다. 따라서 ROS2의 10개 Mission 명령은 액추에이터 명령 10개가 아니다.

### 11.4 천이 요청과 실제 전환

ROS2는 REQUEST_FW/REQUEST_MC를 요청한다. 실제 전환 수락과 AccelHold/TiltSweep/DecelHold/MotorBlend 단계 진행은 Simulink Stateflow 및 guard가 소유한다. ROS2의 안정조건을 만족했다고 Simulink가 즉시 전환해야 하는 것은 아니다. 요청 후 실제 Telemetry의 전환 진입과 최종 모드를 관측해야 성공으로 판정한다.

## 12. 비행 단계와 전환 기준

### 12.1 정상 자동 임무 FSM

```mermaid
flowchart TD
 A[READY: 적용·명령 준비] -->|START| B[AUTHORITY_PREPARE / ACQUIRE]
 B --> C[ENGINE_START: EngineOff→Idle]
 C --> D[FLIGHT_START: Idle→MC]
 D --> E[MC_TAKEOFF / STABILIZE]
 E --> F[FORWARD_TRANSITION_PREPARE]
 F --> G[FORWARD_TRANSITION]
 G --> H[FW_STABILIZE]
 H --> I[FW_ENTRY / SURVEY]
 I --> J[FW_RETURN]
 J --> K[BACK_TRANSITION_PREPARE]
 K --> L[BACK_TRANSITION]
 L --> M[MC_STABILIZE_AFTER_BACK]
 M --> N[MC_HOME_APPROACH]
 N --> O[MC_LANDING]
 O --> P[TOUCHDOWN_CONFIRM]
 P -->|사용자 접촉 확인| Q[FLIGHT_STOP→Idle]
 Q --> R[ENGINE_STOP→EngineOff]
 R --> S[COMPLETE]
```

### 12.2 단계별 상세

| 단계 | 주요 목표/명령 | 다음 단계 조건 |
|---|---|---|
| READY/APPLY | 정지 상태의 현재 목표와 유효한 FW 필드 준비 | 사용자의 START 및 준비 gate 통과 |
| AUTHORITY_PREPARE | ID0/NONE 전달 | 전달 증거와 새 상태 확보 |
| AUTHORITY_ACQUIRE | Mission Source 요청 또는 이미 확인된 Source 사용 | 서비스 승인 및 새 상태 |
| ENGINE_START | 양의 ID, ENGINE_START | 실제 Idle 관측 |
| FLIGHT_START | 새 ID, FLIGHT_START | 실제 MCMode 관측 |
| MC_TAKEOFF | 현재 N/E, 계획 D, 출발 yaw | MC 안정조건 |
| MC_STABILIZE | 동일 위치·고도·yaw | 안정 dwell 2초 |
| FORWARD_PREPARE | MC 안정 및 각도 변화 안정 | 강화 안정조건 4초 |
| FORWARD_TRANSITION | REQUEST_FW 후 NONE 유지 | FWTransition 실제 관측 후 FWMode |
| FW_STABILIZE | Va/고도/자세 유지 | FW 안정조건 2초 |
| FW_ENTRY/SURVEY | 경로 L1, 고도·속도 profile | route cursor·scan tag에 따라 구분 |
| FW_RETURN | 연속 또는 RTH 재진입 경로 | 마지막 경로 완료 조건 |
| BACK_PREPARE | 고도 유지, Va 목표≥20 | 실제 Va≥18 및 FW 안정 dwell |
| BACK_TRANSITION | REQUEST_MC, 현재 MC 목표 갱신 | MCTransition 관측 후 MCMode |
| MC_STABILIZE_AFTER_BACK | MC 도달 위치/yaw 캡처, 감속 | MC 안정 dwell |
| MC_HOME_APPROACH | 지형 하한을 지키며 Home으로 이동·하강 | Home 수평0.3m 이내 및 속도 안정 dwell |
| MC_LANDING | Home N/E 유지, 0.3m/s 목표 하강 | Home 높이·위치·속도 안정 dwell |
| TOUCHDOWN_CONFIRM | 패드 위 NONE 유지 | 사용자 접촉 확인 |
| FLIGHT_STOP / ENGINE_STOP | 순차 정지 요청 | 실제 Idle→EngineOff |
| COMPLETE | ID0/NONE | 최종 EngineOff 유지 확인 |

### 12.3 안정조건과 시간 제한

MC 안정은 고도오차≤0.5m, 수평위치오차≤1m, |VD|≤0.3m/s, 수평속도≤0.5m/s, |roll|·|pitch|≤0.15rad, yaw오차≤0.15rad를 동시에 요구한다.

전방 천이 직전에는 추가로 Euler pitch/yaw 차분 각속도≤0.035rad/s, yaw오차≤0.035rad, |VD|≤0.1m/s를 4초 동안 요구한다. 이 차분은 body gyro p/q/r 직접 측정과 다르다.

FW 안정은 Va오차≤1m/s, 상대고도오차≤0.5m, |VD|≤0.3m/s, |roll|·|pitch|≤0.15rad다. 역천이 준비에서는 staged Recon의 실제 Va≥18 조건도 적용한다.

- 요청 수락/진입 대기: 4초.
- 실제 천이 진입 후 전환 제한: 30초.
- 이륙 및 안정화 제한: 현재 override 600초.
- 일반 안정 dwell: simulation time 2초.
- 새 표본 간격 0.3초 초과: dwell 누적을 리셋하며 일부 경로 갱신을 건너뛴다.

요청 후 source mode에서 곧바로 target mode만 보이고 중간 transition을 관측하지 못하면 `transition_entry_not_observed`로 처리한다. ROS2가 전환 시간을 추정하여 임의로 다음 단계를 진행하지 않는다.

### 12.4 예약 공간과 실제 위치

전방 천이 완료 시 기체가 계획 450m 지점에 정확히 있다고 가정하지 않는다. 실제 World 위치·course·고도를 이용해 준비된 경로에 재진입 연결을 만든다.

역천이 예약 시작점은 Home에서 복귀 방향의 반대쪽으로 `200+50+50=300m` 떨어진 위치를 기준으로 계획한다. 실제 MC 안정 위치는 그 지점과 다를 수 있다. 역천이 동안 MC 목표를 현재 기체 위치 근처로 갱신하고, 실제 MCMode 첫 표본에서 최종 캡처하여 과거 이륙 위치로 갑자기 끌려가지 않도록 한다.

## 13. MC 복귀·대각선 접근·착륙

### 13.1 지형 corridor 높이

현재 위치에서 Home까지의 선분을 약1m 간격으로 검사하고 각 표본의 중심 및 ±5m lateral offset 지형을 확인한다.

\[
z_{required}=\max_{corridor}(H)+minimum\_agl+tracking\_margin
\]

현재 설정에서는 마지막 두 항의 합이25m다. **현재 기체 높이 자체를 하한에 넣지 않는다.** 불필요한 재상승은 줄이되 실제 corridor가 높다면 상승 목표는 여전히 필요할 수 있다.

### 13.2 수평 이동과 하강 동시 수행

Home까지 남은 목표 벡터를 `(dn,de)`, 그 길이를 d라 하면 위치 목표는

\[
\Delta p_{NE}=\frac{(dn,de)}{d}\min(d,v_{MC}\Delta t)
\]

만큼 움직인다. 현재 기체가 요구 지형 높이보다0.3m 이상 낮지 않고, 기체와 현재 수평 목표의 오차가2m 미만일 때만 수평 목표를 전진시킨다.

Down 목표는 지형 corridor 하한을 향해 움직이며 상승은 `altitude_slew`(기본1m/s), 하강은0.3m/s로 제한한다. 하강 시 실제 D가 목표에서0.5m 이상 뒤처지면 내려가는 목표를 일시 정지한다. 이 때문에 이상적인 직선 대각선 궤적을 강제하는 것이 아니라, 추종 및 지형 조건이 허용할 때 수평 이동과 하강을 겹친다.

접근 중 yaw 목표는 현재 yaw를 사용한다. 착륙을 위해 출발 heading으로 다시 정렬할 필요는 없다.

### 13.3 최종 착륙과 정지

Home 근처에서는 수평 목표를 Home에 고정하고 0.3m/s Down 목표로 최종 착륙한다. 이때 적분 Δt는 최대0.2초로 제한하고 실제/목표 D오차가0.5m 미만일 때만 하강 목표를 진행한다.

접촉 후보는 MCMode, 정상 Telemetry, 안정조건, Home 높이오차≤0.15m, 수평오차≤0.5m를 만족해야 한다. 그러나 이것은 물리 접촉 센서가 아니다. `TOUCHDOWN_CONFIRM`에서 사용자가 Gazebo 접촉을 확인해야 한다.

확인 서비스 성공 → FLIGHT_STOP → 실제 Idle → ENGINE_STOP → 실제 EngineOff → COMPLETE 순서다. Scan100%나 Return 종료만으로 E2E 완료를 판정하지 않는다.

## 14. 수동 전환과 RTH

### 14.1 Source와 모드의 차이

Source는 누가 목표를 만드는가이고, FlightMode는 기체가 어떤 제어모드인가다. 수동 FW와 자동 FW는 같은 FWMode를 사용할 수 있다.

- `/tiltrotor/control/request_source`: Supervisor wrapper, `SetBool`.
- `false`: Manual 요청.
- `true`: Mission 요청.
- 실제 backend `/tiltrotor/control/select_source`는 Simulink 측에서 처리한다.

천이 중 또는 전환 의도가 pending일 때 Source 변경을 막는다. 서비스 요청이 진행 중일 때 새 모드 요청도 만들지 않는다.

### 14.2 자동비행 중 RTH

SURVEY/FW_ENTRY 등 허용 상태에서 RTH를 받으면 현재 상태로 복귀 경로를 준비한다. 자동 Source가 이미 확인되어 있으면 새로운 수동 전환 없이 FW_RETURN으로 간다. 현재 staged profile은 충분한 하강 거리를 보존하기 위해 검증된 Return corridor를 재사용한다. 그러므로 모든 위치에서 Home까지 단순 직선 최단 RTH를 한다고 설명해서는 안 된다.

### 14.3 수동→자동 RTH

Manual로 전환하면 `MANUAL_PAUSED`에서 Mission 진행을 고정한다. 자동 RTH 요청 시 다음을 수행한다.

1. 현재 mode, 상태 freshness, epoch, 천이 잠금을 확인한다.
2. 현재 위치·course·고도로 Return 재진입 경로를 계산한다.
3. 현재 상태를 담은 NONE 목표를 먼저 준비한다.
4. Relay 전달을 확인하고 Mission Source를 요청한다.
5. 승인 후 현재 상태 Hold를 캡처한다.
6. 준비한 FW_RETURN 또는 MC 복귀를 활성화한다.

경로가 지형/상승·하강 조건을 만족하지 못하면 Source를 강제로 확보하고 불가능한 경로를 진행하는 대신 거절한다.

### 14.4 MC 수동에서의 복귀

현재 MCMode에서 자동 RTH를 선택하면 현재 위치/yaw Hold → 안정화 → MC Home 접근 → 착륙으로 간다. **MC에서 자동으로 다시 FW로 천이하여 장거리 귀환하는 정책은 현재 구현이 아니다.** 사용자가 원거리 MC 복귀를 선택하면 시간이 오래 걸릴 수 있다.

Backend에는 FW Continue Scan 서비스가 남아 있지만 현재 단순 GUI 운용은 수동 후 자동 RTH를 제공한다. Continue 구현은 마지막 완료 Lane/segment를 보존하고 첫 미완료 Scan으로 재진입하는 기능이며, 이를 현재 GUI의 기본 동작으로 혼동하지 않는다.

## 15. 명령·Telemetry 계약

### 15.1 Mission Command: Float64MultiArray 10개

아래 index는 Python/C++ 0-based다. MATLAB index는 각각+1이다.

| Index | 이름 | 단위/의미 |
|---:|---|---|
| 0 | request_id | uint32 범위 정수값을 double로 전달 |
| 1 | mode_request | 0~7 정수 |
| 2 | north_m | MC N 목표, m |
| 3 | east_m | MC E 목표, m |
| 4 | down_m | MC D 목표, m, 아래가 양수 |
| 5 | yaw_rad | MC yaw 목표, rad |
| 6 | airspeed_mps | FW Va 목표, m/s |
| 7 | altitude_m | FW `−D` 목표, m |
| 8 | l1_distance_m | FW L1 거리, m |
| 9 | l1_eta_rad | FW course 오차, rad |

| mode_request | 의미 |
|---:|---|
| 0 | NONE |
| 1 | ENGINE_START |
| 2 | ENGINE_STOP |
| 3 | FLIGHT_START |
| 4 | FLIGHT_STOP |
| 5 | REQUEST_FW |
| 6 | REQUEST_MC |
| 7 | CANCEL_PENDING |

ROS2에서는 NONE일 때 ID0, 나머지는 양의 ID를 요구한다. 모든10개 값이 finite여야 하며 길이가 정확히10이어야 한다. 새 이벤트는 증가하는 ID를 사용하고 동일 요청을 기다리는 동안 같은 ID를 반복한다. 매 tick 새 ID를 만들어 새로운 천이를 요청하지 않는다.

모드 이벤트가 끝나면 ID0/NONE으로 돌아가지만 **위치·속도·고도 유도 명령은 계속 전달**한다. NONE은 “모든 제어를 끈다”는 의미가 아니다.

현재 raw27 서비스 profile에는 Simulink 내부 request ID high-water가 Telemetry로 직접 나오지 않는다. 설정 첫ID가1이므로 receiver 실행 세션을 유지한 채 Supervisor만 재시작하면 ID 세션 불일치가 발생할 수 있다. 새 시험 재시작 절차에서 이 점을 고려해야 한다.

### 15.2 Mission Telemetry: raw27

| Index | 값 | 단위 |
|---:|---|---|
| 0 | simulation time | s |
| 1,2,3 | N,E,D | m |
| 4,5,6 | latitude,longitude,LLA altitude | deg,deg,m |
| 7,8,9 | VN,VE,VD | m/s |
| 10 | ground speed | m/s |
| 11 | course | rad |
| 12 | airspeed Va | m/s |
| 13,14,15 | roll,pitch,yaw | rad |
| 16 | heading | deg,0~360 |
| 17,18 | 앞 좌/우 tilt | 아래 단위 주의 참고 |
| 19 | pack SOC | 0~1 |
| 20 | operational SOC | 0~1 |
| 21 | pack voltage | V |
| 22 | pack current | A |
| 23 | low battery | 0/1 |
| 24 | FlightMode | enum0~5 |
| 25 | ForwardTransitionPhase | enum0~5 |
| 26 | BackTransitionPhase | enum0~4 |

모델의 `MissionComputerTelemetryBuilder` 내부는128개 고정 배열을 만들고 앞27개를 유효 데이터로 채운다. ROS2 소비자는 **전송된 배열 길이27**을 요구한다. 내부 저장 배열128과 실제 메시지 valid length를 혼동해128개를 발행하면 거절된다.

Tilt 입력/주석에는 `_deg`가 남아 있으나 기존 연결에서는 Joint position 기반 rad 값과 명칭이 불일치할 수 있다. 보고서나 분석에서 이름만 보고 degree 변환을 중복 적용하면 안 된다. 주 제어·경로 결정은 이 두 숫자로 선회반경을 계산하지 않는다.

raw27에는 body gyro p/q/r, 실제 active Source, Simulink command RX counter, processed request high-water가 없다. 없는 값을 측정값처럼 채워 넣지 않는다.

### 15.3 Enum

| raw FlightMode | 의미 |
|---:|---|
| 0 | EngineOff |
| 1 | Idle |
| 2 | MCMode |
| 3 | FWTransition |
| 4 | FWMode |
| 5 | MCTransition |

Forward phase: Idle0, AccelHold1, TiltSweep2, AbortReturn3, Complete4, AbortComplete5.

Back phase: Idle0, DecelHold1, TiltSweep2, MotorBlend3, Complete4.

GMS용 legacy vehicle status는 FW=3, transition=4 등 다른 mapping이다. raw FlightMode의3과 legacy status의3은 같은 의미가 아니다.

### 15.4 실제 Source와 ACK 구분

현재 `raw27_service` profile에서는 Source 서비스 응답을 `backend_acknowledged_source`로 보관한다. `actual_active_source`를 실제 Telemetry로 관측했다고 주장하지 않는다. 또한 Relay echo는 ROS 토픽에 명령이 전달됐다는 증거이지 Simulink 내부에서 그 명령을 사용했다는 직접 RX ACK가 아니다.

이 차이는 경로 이탈·MC 정지 같은 오류 분석에서 중요하다. 서비스 성공, Relay 전달, 실제 Mode 전환, 실제 기체 운동을 각각 분리해서 확인해야 한다.

## 16. ROS2 토픽·서비스

### 16.1 자동비행 핵심 토픽

| 토픽 | 타입 | 송신→수신 | 내용 |
|---|---|---|---|
| `/tiltrotor/mission/configure` | std_msgs/String | GCS→Supervisor | Mission JSON |
| `/tiltrotor/mission/plan` | std_msgs/String | Supervisor→GCS | CONFIGURED/REJECTED, config, route, 평가 |
| `/tiltrotor/mission/supervisor_status` | std_msgs/String | Supervisor→GCS/관측 | phase, state, 명령, progress, 오류, 좌표, Footprint |
| `/tiltrotor/mission/command_input` | Float64MultiArray | Supervisor→Relay | 10개 유도·모드 값 |
| `/tiltrotor/mission/command` | Float64MultiArray | Relay→Simulink, Supervisor echo | 동일10개 값 |
| `/tiltrotor/telemetry_to_missionComputer` | Float64MultiArray | Simulink→Supervisor/Gateway | raw27 |
| `/tiltrotor/mission/transition_performance` | std_msgs/String | Supervisor→관측 | 천이 측정 기록 |
| `/tiltrotor/odom` | nav_msgs/Odometry | Gazebo bridge→Supervisor 등 | World 위치 및 timestamp |
| `/tiltrotor/joint_states` | sensor_msgs/JointState | 정규화 bridge→Simulink/GCS/짐벌 | 이름별 joint position |
| `/tiltrotor/local_pose_ned` | geometry_msgs/Pose | Simulink→GUI/Payload | Local NED 위치 |
| `/tiltrotor/attitude_euler` | geometry_msgs/Vector3 | Simulink→GUI 등 | 자세 |

명령 및 raw27은 Reliable/Volatile/depth1의 최신 샘플 전달을 중심으로 한다. Plan만 Transient Local로 마지막 Mission을 보관한다. Odom/Joint Supervisor 구독은 SensorDataQoS다.

### 16.2 Mission 서비스

| 서비스 | 타입 | 용도 |
|---|---|---|
| `/tiltrotor/mission/start` | std_srvs/Trigger | 명시적 비행 시작 |
| `/tiltrotor/mission/acquire_authority` | Trigger | 현재 목표 준비 및 Mission Source 확보; 시동 아님 |
| `/tiltrotor/mission/prepare` | Trigger | 초기 준비용 인터페이스 |
| `/tiltrotor/control/request_source` | SetBool | Supervisor가 검사하는 Source wrapper |
| `/tiltrotor/control/select_source` | SetBool | Simulink backend Source 선택 |
| `/tiltrotor/mission/return_to_base` | Trigger | 자동 또는 수동 후 RTH |
| `/tiltrotor/mission/continue_scan` | Trigger | Backend FW Continue; 단순 GUI 기본 정책과 구분 |
| `/tiltrotor/mission/land` | Trigger | 별도 Stage2 Home hover 착륙 요청용; 일반 Recon은 자동 착륙 단계 진입 |
| `/tiltrotor/mission/confirm_touchdown` | Trigger | 접촉 확인 후 Flight Stop/Engine Stop |

### 16.3 센서와 액추에이터

`config/tiltrotor_e2e_bridges.yaml`은 `/clock`, `/tiltrotor/imu`, `/tiltrotor/navsat`, `/tiltrotor/air_pressure`, `/tiltrotor/magnetometer`, pose 정보, Odom, JointState를 Gazebo→ROS로 연결한다. 모터 `/tiltrotor/motor_speed_cmd`는 `actuator_msgs/Actuators`, 서보0~4는 `std_msgs/Float64`로 ROS→Gazebo 방향이다.

`/tiltrotor/joint_states_raw`는 Gazebo 원본이고, 정규화된 `/tiltrotor/joint_states`를 소비한다. 이름/인덱스 순서가 어긋나면 tilt나 짐벌 상태를 잘못 해석할 수 있으므로 단순 배열 위치가 아닌 이름 mapping이 중요하다.

Gateway는 raw27을 검증한 뒤 `/tiltrotor/state/navigation`, `velocity`, `attitude`, `actuator`, `battery`, `mode`, `vehicle_status`, `/tiltrotor/v7/vehicle_state`, `mode_labels`, `gateway_health` 등 GUI/진단용 토픽으로 나눈다. 이 Gateway가 새 비행 유도 명령을 생성하는 것은 아니다.

## 17. 실행 주기와 시간 기준

### 17.1 코드상 설정 주기

| 기능 | 주기/빈도 | 기준 및 주의 |
|---|---:|---|
| Supervisor 일반 `tick()`/상태 report | 20Hz | wall timer, backend timeout 및 상태 보고 |
| 실제 `tick_live_sequence()` | **10Hz** | 100ms wall timer, Mission 진행·명령 발행 |
| Relay | 입력 callback마다 | 독립 재발행 타이머 없음 |
| Gateway 상태 분리 | raw27 수신마다 | 입력 빈도에 종속 |
| Gateway health | 1Hz | 상태감시 |
| GUI Mission 상태 반영 | 10Hz | Qt100ms |
| GUI 지도 갱신 | 10Hz | Qt100ms |
| GUI 개요/전체 경로 progress | 4Hz | Qt250ms |
| 현재 카메라 지형 투영 | 최대 약5Hz | Supervisor의 투영 갱신 제한 |
| airspeed bridge | 50Hz 설정 | launcher 값, 실제 측정 Hz와 구분 |
| GMS UDP | 20Hz 설정 | launcher 값 |
| 짐벌 UDP 상태 발행 | 30Hz | 최신 UDP/Joint 상태를 토픽화 |
| 짐벌 tracking timer | **1000Hz 설정** | Python timer 목표, 실시간1000Hz 보장 아님 |
| Simulink L1 | 100Hz | `l1_guidance_s=0.01` |
| Simulink FW climb-rate / airspeed | 100Hz | 각0.01s |
| Simulink FW attitude / rate | 250Hz | 각0.004s |
| Mission 명령 freshness 로직 | 0.01s 주석/설계 | 50tick watchdog=0.5s |

Simulink ROS Publish 블록은 상위 신호·실행 sample time을 따른다. 본 문서 작성에서는 stopped 모델을 읽었고 새 실행·컴파일을 하지 않았다. 따라서 raw27의 실제 wire 수신 Hz와 센서별 실측 Hz를 고정 숫자로 단정하지 않는다. Publisher mask의 QoS 설정이나 FW L1 sample time만으로 Telemetry가 정확히100Hz라고 결론 내릴 수 없다.

### 17.2 Wall time과 simulation time

- ROS wall timer: OS 실제 시간 기준으로 callback을 호출한다.
- 안정 dwell, 고도/속도 slew 적분: Telemetry simulation time을 사용한다.
- 통신 freshness, 서비스 deadline: monotonic/steady 실제 시간 기준이다.
- Gazebo real-time factor가1보다 작으면 simulation time 기준의 비행시간과 사용자가 기다리는 시간이 달라진다.

### 17.3 Freshness와 watchdog

| 항목 | 현재 기준 |
|---|---:|
| Supervisor Telemetry 수신 timeout | 1.0s (`fixed_scan_live` override) |
| Relay echo recent | 0.5s 미만 |
| 준비 명령 age 제한 | 0.5s |
| Backend 서비스 timeout | 0.5s |
| Supervisor command publication stall | 0.4s |
| 새 상태 간 simulation gap | 0.3s |
| APPLY/START 좌표 Odom recent | 0.5s |
| 관측 카메라 joint receipt freshness | 0.5s |
| 카메라 joint와 상태 timestamp 차이 | 0.2s |
| 외부 검출 UDP fresh | 0.5s |
| Gateway 자체 stale 기준 | 2s |

Gateway가 정상 표시된다고 Supervisor의 더 엄격한 조건도 통과한다는 뜻은 아니다. Simulation time이 역행하면 epoch/reset을 감지하고 재시작이 필요한 상태로 latch한다. 같은 시간 표본만 계속 들어오는 것도 simulation 진행으로 인정하지 않는다.

## 18. GUI·진행률·카메라 Footprint

### 18.1 현재 GUI 구조

Python PyQt5 기반 기존 GCS를 사용한다. 비행 계기·조작 패널과 지도 영역으로 구성하며, 지도 영역에서2D와3D Terrain/Route를 전환한다. 사용자는 상세 제어기 parameter를 매번 입력하지 않고 ROI, 경로 계산, 시작, 수동, RTH를 중심으로 조작한다.

2D/3D는 같은 World 좌표 경로와 terrain asset을 사용한다. 3D는 높이가 있는 실제 grid surface를 표시하며, 평면 지도를 기울이는 것만으로 구성하지 않는다.

### 18.2 두 종류의 진행률

**Scan 진행률**은 원래 경로에서 `scan=true`, 동일 Lane인 선분 길이의 합을 분모로 한다. 완료 판정을 통과한 선분 길이의 합을 분자로 한다. 연결 곡선이나 재진입 connector는 Scan 완료로 누적하지 않는다.

\[
P_{scan}=100\frac{\sum L_{completed\ scan}}{\sum L_{planned\ scan}}
\]

**전체 경로 진행률**은 GUI가 계획 FW 거리와 active route의 remaining을 이용해 계산한다.

\[
P_{route}=clip\left(100\left(1-\frac{L_{remaining}}{L_{plan}}\right),0,100\right)
\]

Scan 전에는 아직 붙지 않은 Return 거리를 remaining에 추가한다. 역천이 준비 이후는100%로 표시한다. 이륙·천이·MC 착륙 시간까지 포함한 전체 임무 시간 진행률이 아니며, 영상 Coverage도 아니다. RTH 재계획에서는 분모의 원 계획과 새 경로 길이가 달라 추정치가 바뀔 수 있다. Manual에서는 알 수 없음으로 표시될 수 있다.

### 18.3 계획 Camera와 실제 관측 Camera

계획 Camera는 FOV와 장착 pitch, 계획 기체 자세를 사용한다. 실제 화면 Footprint는 **관측 기체 자세와 실제 gimbal joint yaw/pitch/roll**을 사용한다. `/cmd_pitch` 목표를 실제 joint 각도로 대체해서 사용하지 않는다.

현재 RGB camera mount는 body FLU에서 pivot `(0,0,−0.2)`, sensor offset `(0,0,0.1)`을 회전한 위치를 사용한다. 짐벌 회전은

\[
R_g=R_z(\psi_g)R_y(\theta_g)R_x(\phi_g)
\]

이며 optical forward +X, right −Y, down −Z 기준을 적용한다. 기체 NED 자세를 통해 World로 변환한다.

### 18.4 Terrain ray intersection

카메라 축을 f,r,d, 영상 정규 좌표를 u,v∈[−1,1]로 놓으면 ray는

\[
\ell=f+u\tan(HFOV/2)r+v\tan(VFOV/2)d
\]

이다. 정규화한 ray에 대해 `p(t)=camera_position+tℓ`와 지형의 최초 교점을 찾는다. Terrain grid spacing에 따른 작은 step으로 march하고 교차 구간은 이분법32회로 정밀화한다. 최대 사거리 설정은2500m다.

네 corner가 모두 교차하면 전체 외곽, 일부만 유효하면8×8 영상 격자의 유효 cell 경계를 표시한다. 오래된 상태나 지형 밖 ray를 과거의 정상 Footprint로 계속 남겨두지 않는다.

표현은 테두리 없는 연회색, opacity 약30%(투명도70%)다. 현재 Footprint는 지금 카메라가 볼 수 있는 기하 영역이며 실제 수신 영상의 해상도, 화재 검출 성공, 과거 전체 촬영 Coverage를 보장하지 않는다.

### 18.5 선택적 Coverage 검증

일반 Coverage 계산을 활성화하면 ROI 내부 지표 cell을 만들고, 계획 camera frustum 및 terrain occlusion을 검사하여 보이는 cell들의 합집합을 센다. 중복 촬영 cell을 여러 번 더하지 않는다.

\[
Coverage\approx\frac{N_{visible\ union}}{N_{ROI}}\times100
\]

이는 유한 격자 기반 기하 추정이다. 현재 단순 rectangle mission은 이 계산과 최소 Coverage 요구가 비활성화되어 있어 “ROI100% 촬영”을 성공 기준으로 쓰지 않는다.

## 19. Payload·짐벌·지상 모니터링

### 19.1 외부 정보 흐름

- GMS 송신 목적지: 현재 launcher 기본 `192.168.0.13:14550`, drone ID1,20Hz.
- 영상 처리장치 송신 목적지: 현재 기본 `192.168.137.100`, RGB5000/열화상5001/위치5005.
- 검출 결과 수신: 현재 host의 UDP5006, bind `0.0.0.0`.

`0.0.0.0`은 수신 bind 주소이며 외부 장치의 송신 목적지 IP로 쓰는 값이 아니다. 외부 장치는 이 PC의 해당 LAN 인터페이스 실제 IP:5006으로 보내야 한다. host IP는 네트워크 구성에 따라 바뀌며 보고서에서 고정값으로 추정하지 않는다.

수신 JSON은 다음 필드를 사용한다.

```json
{"xDiff": 12.0, "yDiff": -8.0, "detection_flag": true}
```

`is_detected` ROS topic은 `detection_flag`와 수신 freshness를 결합한 결과다. ROS2가 화재 이미지를 보고 자체적으로 dx/dy를 만들어내는 구조가 아니다.

### 19.2 짐벌 제어

`gimbal_udp_joint_monitor`는 joint 이름으로 현재 yaw/pitch를 읽고 외부 오차와 함께 `/gimbal/x_diff`, `/gimbal/y_diff`, `/gimbal/is_detected`, `/gimbal/current_yaw`, `/gimbal/current_pitch` 등으로 발행한다.

Tracking controller의 deadband는10pixel, pixel→radian 계수는 `1.57/640`이다. 검출 시

\[
\psi_{cmd}=\psi_{joint}-0.2\frac{1.57}{640}dx
\]

\[
\theta_{cmd}=\theta_{joint}+0.2\frac{1.57}{640}dy
\]

를 만들고 yaw[−1,1], pitch[0,1.22], roll[−0.78,0.78]rad 범위로 제한한다. `/cmd_yaw`, `/cmd_pitch`, `/cmd_roll`은 `Float64` 각도 명령이다.

미검출 시 neutral yaw0/pitch0.52/roll0을 기준으로 IMU가 있으면 기체 자세를 보상한 상대 짐벌 자세를 계산한다. 검출이 없다고 publish를 멈추는 구현은 아니다.

현재 `/gimbal/target_lock`은 deadband 적용 후 **dx 또는 dy 중 하나가0이면 true**가 될 수 있는 코드다. 양 축 오차가 모두 작다는 엄격한 lock 판정과 동일하지 않으므로 보고서에서 검출 정확도 인증값처럼 해석하면 안 된다.

### 19.3 비행 제어와의 관계

짐벌 명령과 비행 Mission 명령은 다른 토픽·다른 controller로 전달된다. 짐벌이 움직이면 Gazebo 물리적으로 기체에 영향을 줄 가능성은 있지만, ROS2 Mission이 dx/dy를 받아 비행 roll/pitch를 직접 바꾸는 구조는 아니다. 비행 pitch 진동의 원인을 영상 오차만으로 확정할 수 없으며 Va, 실제 pitch, 고도 목표, 실제 높이, 짐벌 joint 및 액추에이터 상태를 동기 비교해야 한다.

## 20. 실패 처리와 구현 한계

### 20.1 주요 거절 조건

- EngineOff 원점/Home 미관측, 오래된 Odom/Telemetry.
- World와 Terrain profile/asset/hash 불일치.
- ROI 크기·형상·지형 범위 조건 실패.
- 선회반경과 속도/bank 조건 불일치.
- 전방/역방향 천이 corridor 지형 이격 부족.
- 시작 고도에서 계획 profile에 도달할 상승거리 부족.
- Return 끝까지 정상 하강할 거리 부족.
- 계획 중 상태가 바뀜, Mission 이미 잠김.
- 실제 비행 중 예상 모드 상실, 통신/시간 역행, 제어권 불확실.

실패 사유는 `REJECTED`, `live_error`, `failure_reason` 등으로 전달된다. 현재 조건에서 실패한 경로를 지형 높이를 낮추거나 AGL을 잘라 유효한 것으로 바꾸지 않는다.

### 20.2 FAIL은 자동 안전 복귀와 다르다

특정 공간/지형 실패에서 FW는 진행을 멈추고 현재 고도와 eta0의 유효 NONE 명령을 유지할 수 있다. MC는 현재 Hold를 캡처할 수 있다. 그러나 모든 통신 실패에도 항상 명령이 지속되는 것은 아니며, 데이터·Source·전달 증거가 상실되면 stream이 중단될 수 있다.

이 처리는 새로운 안전 복귀 경로가 아니다. eta0은 “현재 ground track 방향으로 직진하도록 L1 횡가속0”에 가깝고 지형 회피를 보장하지 않는다. 공중 FAIL에서 자동 ENGINE_STOP을 보내지 않는다. 운영자는 상태를 확인해 수동 개입 또는 시뮬레이션 종료 절차를 사용해야 한다.

### 20.3 현재 구현 범위

- 유한 후보 최적화이며 전역 최단시간 보장은 아니다.
- terrain-map 기반 계획이며 동적 장애물 감지/회피는 없다.
- 실제 반경과 고도 추종 성능에는 제어기·바람·지연 영향이 있다.
- 1m/s 계획 상승률,0.5m/s² 계획 가감속은 모든 조건의 검증된 성능곡선이 아니다.
- 일정 World 순항 고도 정책이므로 AGL이50m보다 크게 증가할 수 있다.
- 직사각형 크기 제한을 통과해도 “현재 지형 어디든 항상 비행 가능”은 아니다.
- MC 수동→자동 RTH에서 자동 FW 재천이는 없다.
- 실제 Source와 controller 명령 수신 카운터는 현재 raw27에 없다.
- 영상 전체 Coverage와 Scan 경로 완료를 구분한다.
- 접촉은 사용자가 확인하므로 완전 무인 자동 접촉 검출까지 입증된 시스템으로 표현하지 않는다.
- Qt/Python 및 일반 ROS2 wall timer는 hard real-time 실행 보장이 아니다.

## 21. 실행·분석 절차

### 21.1 사용자 실행

터미널:

```bash
cd /home/lab/VTOL_Project_Fianl
./run.sh
```

MATLAB:

```matlab
cd('/home/lab/VTOL_Project_Fianl');
start_controller;
```

그 다음 사용자가 `main.slx` Run을 수행한다. GUI에 EngineOff 상태와 좌표가 준비된 뒤 사각형 지정→경로 계산→검토→시작한다. 이 문서 작성 과정에서는 위 실행을 수행하지 않았다.

정상 종료는 Mission COMPLETE/EngineOff 확인 후 Simulink Stop, 실행 터미널 Ctrl+C 또는 launcher `quit`다. launcher는 자신이 시작한 프로세스를 역순으로 정리한다. 상시 독립 실행한 다른 노드는 별도로 확인해야 한다.

### 21.2 읽기 전용 관측 예

```bash
source /opt/ros/humble/setup.bash
source /home/lab/VTOL_Project_Fianl/ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
ros2 node list
ros2 topic info /tiltrotor/mission/command --verbose
ros2 topic hz /tiltrotor/telemetry_to_missionComputer
ros2 topic echo /tiltrotor/mission/supervisor_status --once
```

`topic hz`는 그 관측 프로세스가 실제로 받은 빈도다. 생산 노드의 코드상 timer와 동일하다고 가정하지 않는다. 또한 이 명령은 비행 시작/제어권 변경을 수행하지 않는다.

### 21.3 경로 이탈 분석

동일 simulation time 기준으로 다음을 비교한다.

1. 계획 route, active segment, 실제 World 위치, 실제 course.
2. L1 목표점·거리·eta, 실제 roll, roll 제한.
3. 계획 Va, 명령 Va, 실제 Va와 ground speed.
4. 곡선 진입 전 감속 거리, 실제 반경, cross-track.
5. 마지막 segment 진행 조건, Scan→Return 연결.
6. 명령 발행·Relay echo·Telemetry 수신 간격.

Plan 수평거리와 실제 비행거리는 같은 phase 범위로 비교해야 한다. Forward transition/안정화 또는 MC 구간을 한쪽에만 포함하면 거리 증가율을 잘못 해석하게 된다.

### 21.4 고도 문제 분석

World Z, `−D`, terrain Z, 실제 AGL, profile Z, command altitude를 분리해서 저장한다. 계획이 이미 높은지, 명령이 높아졌는지, 실제 기체만 높아졌는지 먼저 구분한다. 최저 AGL은 발생 phase·위치·지형 및 수직속도와 함께 기록한다.

### 21.5 천이 분석

REQUEST 시각, 실제 transition 진입 시각, target mode 시각, 안정 완료 시각을 각각 기록한다. 거리도 누적 ground-track, 시작점 대비 최대 변위, 진행방향 거리로 나누어 본다. 현재 snapshot의 단일 시험 근거값을 다른 풍속·고도·속도에 그대로 보편화하지 않는다.

## 22. 보고서용 설명과 소스 근거

### 22.1 보고서에 사용할 수 있는 요약 서술

> 본 시스템은 ROS2 기반 Mission Computer와 Simulink 기반 비행제어기를 계층적으로 결합한다. Mission Computer는 사용자 직사각형 관심영역과 사전 지형 Heightmap을 이용하여 반경 제한 Lawn-Mowing 경로, 진입·귀환 경로 및 고도·속도 profile을 생성한다. 반경·주사 방향·진입/귀환 corridor의 유한 후보를 지형 이격 및 상승·하강 제약으로 선별하고, 계획 임무시간이 가장 작은 후보를 선택한다. 비행 중에는 Local NED 상태를 World 좌표로 변환하여 경로 진행을 추적하고, 전방 경로점에 대한 L1 거리와 course 오차를 계산한다. 이 값과 FW 속도·고도 목표 또는 MC 위치·yaw 목표를10개 원소의 ROS2 명령으로 전송한다. Simulink는 Source 선택, 비행모드와 천이 FSM, 자세·속도·위치 제어 및 액추에이터 출력을 담당한다. Mission Computer는 실제 모드 Telemetry와 안정조건을 관측하여 단계 전환을 결정하고, 최종 지면 접촉 확인 후 EngineOff까지 수행한다.

### 22.2 핵심 소스 위치

링크는 이 문서가 최종 workspace 루트에 있는 것을 기준으로 한 상대경로다.

| 파일 | 확인할 내용 |
|---|---|
| [run.sh](run.sh) | 단일 실행 진입점 |
| [manager.py](scripts/manager.py) | 노드 실행, 환경, Payload 지연 시작, 종료 |
| [mission.json](config/mission.json) | 기본 운용 변수 |
| [terrain_profiles.json](config/terrain_profiles.json) | World/Heightmap 선택 및 해시 |
| [bridge config](config/tiltrotor_e2e_bridges.yaml) | ROS-Gazebo 센서·액추에이터 mapping |
| [mission_panel.py](ros2_ws/src/test_gcs/test_gcs/mission_panel.py) | ROI, Preview, APPLY/START, RTH, 진행률 |
| [gcs_2d_map_node.py](ros2_ws/src/test_gcs/test_gcs/gcs_2d_map_node.py) | GUI 통합 및 지도·계기 |
| [recon_config.cpp](ros2_ws/src/vtol_mission/src/core/recon_config.cpp) | 후보 탐색, 고도 연결, 시간 비용, snapshot |
| [coverage.cpp](ros2_ws/src/vtol_mission/src/core/coverage.cpp) | Lawn, connector, route_guidance, Coverage |
| [recon.cpp](ros2_ws/src/vtol_mission/src/core/recon.cpp) | altitude/speed profile, 재진입, MC corridor |
| [terrain.cpp](ros2_ws/src/vtol_mission/src/core/terrain.cpp) | WGS84/NED/World, grid, ray intersection |
| [terrain_profile.cpp](ros2_ws/src/vtol_mission/src/core/terrain_profile.cpp) | 실행 World identity와 hash 검사 |
| [supervisor_flight.cpp](ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp) | 이륙·천이·착륙 FSM, dwell, requestID |
| [supervisor_recon.cpp](ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp) | FW 실행 유도, RTH, MC 동시 이동·하강 |
| [core.cpp](ros2_ws/src/vtol_mission/src/core/core.cpp) | wire encode/decode, 상태 검증 |
| [mission_node.cpp](ros2_ws/src/vtol_mission/src/ros/mission_node.cpp) | ROS publisher/subscriber, Source wrapper, status |
| [live_sequence.cpp](ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp) | 실제10Hz Mission 루프 및 ACK/delivery |
| [recon_interface.cpp](ros2_ws/src/vtol_mission/src/ros/recon_interface.cpp) | 원점 관측, APPLY, plan, RTB 서비스 |
| [command_protocol.py](ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_protocol.py) | Python 명령 계약 |
| [command_interface_node.py](ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_interface_node.py) | Relay |
| [telemetry_gateway_node.py](ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py) | raw27 Gateway |
| [gimbal_tracking_controller.py](ros2_ws/src/vtol_gimbal_control/vtol_gimbal_control/gimbal_tracking_controller.py) | 짐벌 오차/보상/각도 명령 |
| [gimbal_udp_joint_monitor.py](ros2_ws/src/vtol_gimbal_control/vtol_gimbal_control/gimbal_udp_joint_monitor.py) | 외부 검출 JSON 및 freshness |
| [send_to_board_no_gimbal.py](ros2_ws/src/vtol_gimbal_control/vtol_gimbal_control/send_to_board_no_gimbal.py) | 영상·위치 전송 |
| [telemetry_udp_bridge_node.py](ros2_ws/src/tiltrotor_telemetry_receiver/tiltrotor_telemetry_receiver/telemetry_udp_bridge_node.py) | GMS 전송 |
| [그림 목록](picture/FIGURE_INDEX.md) | 보고서용 Simulink 모델 캡처 명칭·경로 |

모델 내부에서 MCP로 읽은 주요 경로:

- `main/VTOL Command Source Manager/Mission Computer Command Interface/MissionSetpointAdapter`
- 같은 Interface의 `MissionCommandDecoder`, `MissionCommandRecent` MATLAB Function.
- `main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing/MATLAB Function`의 `L1_RollSP_FromEta`.
- `main/Vehicle State & Telemetry Interface/MATLAB Function1`의 `MissionComputerTelemetryBuilder`.
- `fw_param.sample_time`, `fw_param.l1_guidance`의 모델 global data 값.

현재 문서는 ROS2 자동비행 관점의 경계와 알고리즘을 설명한다. Simulink 내부 모든 PID 이득·Stateflow guard의 식을 전부 재작성한 제어기 설계서는 아니다. 모드 요청과 실제 전환 소유권을 구분하여 읽어야 한다.

## 23. 분석 기준 파일 SHA-256

아래 해시는 문서 작성 기준 파일을 식별하기 위한 것이며 새 실행 승인 또는 비행 검증을 의미하지 않는다. 본 문서 작성 중 모델 저장, Run/Stop, parameter 변경은 수행하지 않았다.

| 파일 | SHA-256 |
|---|---|
| `config/mission.json` | `e2b1e6e9b1334cb65cbd382970b172639b4a114d47969fd7cd7bc1827072087b` |
| `simulink/main.slx` | `8a4f6ff7b784572f2a928257de9e316d44c0473b3ea3d7082a1f86e538751531` |
| `simulink/data/param.sldd` | `434b724cc6024f551b0f502222ff252312074616b092faefa1da2c035ce0f6bc` |
| `ros2_ws/src/vtol_mission/src/core/recon_config.cpp` | `8704be3a2252e8539f3cc3bab1a813455772d8b656de477ec1283eb0ee9ba009` |
| `ros2_ws/src/vtol_mission/src/core/coverage.cpp` | `09c3dd8b9b34fb39fc35f039724178c8ee72a80c932cd1d22062a49b795c1c60` |
| `ros2_ws/src/vtol_mission/src/core/recon.cpp` | `776d7bfbef2561f7bfe14900c2c418f0a519b7b6698b228bda68acb0d3bf88c2` |
| `ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp` | `827877e429d9494e8dd67fa033fa9999c2cd9a6bfb149af3833918a4c3c76f34` |
| `ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp` | `7427e8b1b639bbbd13a14db7b68607973720fea151942216ce42d84974be5138` |
| `ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp` | `c2ecafc8451e8829dd27c51f22efae7bff80607380362de31a25946649207273` |
| `ros2_ws/src/test_gcs/test_gcs/mission_panel.py` | `5f05a5a805103e6b6db968b580e4fd0051620c09d4dbe07e6e8f61caceffffe9` |
