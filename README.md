# Tiltrotor VTOL UAV — 비행제어 및 자율비행 E2E 시뮬레이션

산불 대응 영역 탐색용 **틸트로터 수직이착륙(VTOL) 무인항공기**의 비행제어기와 자율 임무 운용 소프트웨어입니다.
**MATLAB/Simulink 비행제어기**, **ROS2 Humble 임무·지상국 노드**, **Gazebo Harmonic 물리 시뮬레이션(Alpine 산악 지형)** 을 연결했습니다.
운용자가 지도에서 정찰 영역을 지정하면 아래 과정이 하나의 임무로 자동 수행됩니다.

> 이륙(MC) → 전방 천이 → 고정익(FW) 왕복 스캔 → 귀환 → 역천이 → MC 접근 → 착륙

![Gazebo에 구현된 틸트로터 VTOL과 임무 운용 화면](MY_CSCI/image/CSCI_01_기체_A_Gazebo_사선전경.png)

---

## 목차
1. [주요 기능](#1-주요-기능)
2. [시스템 구조](#2-시스템-구조)
3. [대상 기체](#3-대상-기체)
4. [저장소 구조](#4-저장소-구조)
5. [소프트웨어 구성 (CSCI-01: CSC 9개 / CSU 38개)](#5-소프트웨어-구성-csci-01)
6. [ROS2 패키지](#6-ros2-패키지)
7. [임무 흐름 (Mission FSM)](#7-임무-흐름-mission-fsm)
8. [인터페이스 (토픽·서비스·명령 형식)](#8-인터페이스)
9. [요구 환경](#9-요구-환경)
10. [설치 및 빌드](#10-설치-및-빌드)
11. [실행 방법](#11-실행-방법)
12. [주요 설정값](#12-주요-설정값)
13. [문서 및 자료](#13-문서-및-자료)
14. [제약 및 알려진 한계](#14-제약-및-알려진-한계)

---

## 1. 주요 기능

| 분류 | 기능 |
|---|---|
| **멀티콥터(MC) 제어** | 위치 → 속도 → 추력·자세 목표 → 쿼터니언 자세 제어 → 각속도 PID(Anti-windup)의 캐스케이드 구조 |
| **고정익(FW) 제어** | 대기속도 PI 제어, 고도·상승률 제어, L1 유도 기반 롤 목표 생성, 자세·각속도 제어 및 협조선회 |
| **비행모드·천이 관리** | `EngineOff / Idle / MCMode / FWTransition / FWMode / MCTransition` 상태머신. 전방 천이(AccelHold → TiltSweep)와 역천이(DecelHold → TiltSweep → MotorBlend), 진입·중단 조건 감시 |
| **구동기 할당** | MC·FW 각각의 제어 할당과 VTOL 혼합. 4개 로터 회전속도, 전방 2개 로터 틸트, 조종면 명령을 ROS2로 출력 |
| **임무 경로 계획 (C++)** | 직사각형 ROI에 대한 왕복(lawnmower) 스캔 경로와 U-turn 선회 생성. 선회반경 후보(100–81 m) 평가와 임무시간 최소 경로 선택, 진입·귀환 연결 경로 생성 |
| **지형 기반 고도·속도 계획** | Alpine Heightmap 조회, 지형 이격 하한, 전·후방 pass 고도 프로파일. 곡률 기반 구간 속도(직선 20 m/s, 선회 16 m/s)와 가감속 envelope |
| **실시간 유도** | 경로 진행 추적, L1 목표점·course 오차(η) 계산, MC 귀환점 대각선 접근·하강 목표 생성 |
| **임무 단계 관리** | 이륙부터 착륙 접촉 확인까지 FSM, 단계별 안정 조건과 타임아웃, 실패 판정 |
| **제어권·수동 개입** | 조이스틱 수동 비행 / 자동 임무 Source 전환, 수동 후 자동 RTH 재진입, 천이 중 전환 잠금 |
| **지상국 GUI (PyQt5)** | 2D 지도에서 ROI 지정, 경로 미리보기, 시작·RTH·착륙 확인, 계기 표시, 카메라 Footprint 및 진행률 표시 |
| **Payload·짐벌** | RGB·열화상 영상과 위치를 외부 처리장치로 UDP 송신, 외부 화재 검출 오차를 받아 짐벌 자동 추적 |
| **텔레메트리** | raw27 상태 벡터 검증·분배, 외부 GMS로 20 Hz UDP 송신 |
| **실행 관리** | 원커맨드 실행(`./run.sh`), 설치·지형 자산 무결성(SHA-256) 검사, 프로세스 기동·상태·종료 관리 |

---

## 2. 시스템 구조

![CSCI-01 전체 동작 데이터 흐름](MY_CSCI/image/CSCI_01_B_전체동작_데이터흐름.png)

상위 ROS2 루프가 원하는 위치·속도·고도·방향을 정하고, 하위 Simulink 루프가 기체가 이를 따라가도록 제어합니다.

```mermaid
flowchart TD
    U[사용자 직사각형 ROI] --> G[Python Qt GCS]
    G -->|Preview JSON| P[C++ mission_plan]
    T[Alpine Heightmap / 좌표계] --> P
    P -->|경로·고도·속도·평가 JSON| G
    G -->|configure / start / RTH| M[C++ mission_supervisor]
    T --> M
    M -->|command_input 10개 값| R[mission_command_interface]
    R -->|command 10개 값| S[Simulink: Source 선택 / 모드 FSM / MC·FW 제어기]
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

| 구성 | 담당 | 담당하지 않음 |
|---|---|---|
| Python Qt GCS | ROI 입력, Planner 호출, 경로 표시, 시작·수동·RTH 요청, 계기·Footprint 표시 | 자세 PID, 모터 믹싱 |
| C++ `vtol_mission` | 경로·고도·속도 계획, 실시간 L1 기하 계산, MC 위치 목표, Mission FSM, 모드 요청 | Simulink 천이 내부 단계, 제어 이득 변경 |
| Python Mission Relay | 10개 값 명령 검사 후 Simulink 입력 토픽으로 전달 | 경로 생성, 자체 모드 결정 |
| MATLAB/Simulink | 명령 해석·Source 선택, 비행모드 FSM, MC/FW 제어, 천이 FSM, 구동기 명령, 상태 텔레메트리 | ROI 기반 경로 탐색 |
| Gazebo | 지형·기체·짐벌 물리, 센서, 구동기 반응 | 임무 단계 결정 |
| Payload/GMS 연동 | 영상·위치 송신, 외부 검출 결과 수신, 짐벌 추적 | 검출 결과에 따른 항로 재계획 |

제어기 상세 구조는 [`report/controller_architecture_20261111`](report/controller_architecture_20261111)에 있습니다.

| MC 제어 구조 | FW 제어 구조 |
|---|---|
| ![MC](report/controller_architecture_20261111/mc_control_architecture.png) | ![FW](report/controller_architecture_20261111/fw_control_architecture.png) |

---

## 3. 대상 기체

- 고정익 날개와 로터 4개를 결합한 **틸트로터** 형상입니다.
- 전방 로터 2개는 틸트 각을 바꿔 추력 방향을 전환하고, 후방 로터 2개는 수직 비행 때 양력을 보조합니다.
- **MC 모드**에서는 4개 로터로 수직 이착륙과 정지비행을 합니다. **FW 모드**에서는 날개 양력과 전방 로터 추진, 조종면으로 비행합니다.
- Gazebo 모델([`gazebo/models/tiltrotor_freeflight/model.sdf`](gazebo/models/tiltrotor_freeflight/model.sdf))의 센서 구성은 다음과 같습니다.
  - 항법: IMU, 기압, 지자기, GNSS(NavSat), 대기속도
  - 짐벌 탑재체: RGB 카메라, 열화상 카메라, 2D LiDAR(거리)
- 월드: [`gazebo/worlds/tiltrotor_alpine.sdf`](gazebo/worlds/tiltrotor_alpine.sdf)는 Alpine 산악 지형에 착륙 패드와 화재 모델을 배치한 월드입니다.

---

## 4. 저장소 구조

```text
.
├── README.md
├── run.sh                      # 실행 진입점 (e2e | check | gui | status | stop)
├── build.sh                    # ROS2 워크스페이스 빌드 + 무결성 검사
├── start_controller.m          # MATLAB에서 실행: Simulink 프로젝트/모델 열기
│
├── simulink/                   # ── MATLAB/Simulink 비행제어기
│   ├── main.slx                #    비행제어 메인 모델 (MC/FW/천이/할당/텔레메트리)
│   ├── data/param.sldd         #    제어 파라미터 Data Dictionary
│   ├── VTOL_controller_v7.prj  #    MATLAB Project
│   ├── resources/project/      #    프로젝트 메타데이터
│   └── +bus_conv_fcns/+ros2/   #    ROS2 메시지 ↔ Simulink Bus 변환 함수
│
├── ros2_ws/src/                # ── ROS2 Humble 패키지 6개 (§6)
│   ├── vtol_mission/                  # C++  경로 계획·유도·Mission Supervisor
│   ├── vtol_mission_interface/        # Py   명령 Relay·텔레메트리 Gateway
│   ├── vtol_airspeed_bridge/          # C++  대기속도·모터 명령 브리지
│   ├── test_gcs/                      # Py   지상국 GUI (PyQt5)
│   ├── vtol_gimbal_control/           # Py   짐벌 추적·Payload 송신
│   └── tiltrotor_telemetry_receiver/  # Py   GMS UDP 텔레메트리 송신
│
├── gazebo/                     # ── Gazebo Harmonic 자산
│   ├── worlds/tiltrotor_alpine.sdf
│   ├── models/                 #    tiltrotor_freeflight, standard_vtol, airspeed
│   ├── Landing_Sign/           #    착륙 패드
│   ├── fire_box/               #    화재(연기) 모델
│   └── materials/              #    지형 텍스처
├── exports/terrain_alpine/     # 지형 높이맵 (float32 grid, npz, 메타데이터)
│
├── config/
│   ├── mission.json            # GUI 기본 임무 설정
│   ├── fixed_e2e.env           # GMS·Payload 목적지 IP, 짐벌 추적 활성화
│   ├── tiltrotor_e2e_bridges.yaml  # ros_gz_bridge 토픽 매핑
│   ├── terrain_profiles.json   # 지형 자산 SHA-256 (불일치 시 실행 차단)
│   └── controller_hashes.json  # 제어기 파일 SHA-256 (불일치 시 경고만)
│
├── scripts/
│   ├── environment.sh          # ROS/Gazebo 환경변수, ROS_DOMAIN_ID=25
│   ├── manager.py              # 전체 프로세스 기동·감시·종료
│   ├── prepare_gazebo.py       # 실행용 월드 파일 생성
│   ├── check_runtime.py        # 의존성·무결성 검사
│   └── vtol_startup.m          # MATLAB 경로/프로젝트/모델 로드
│
├── MY_CSCI/                    # ── 소프트웨어 설계 문서 (CSCI-01)
│   ├── CSCI_01_비행제어_자율비행_통합문서.md
│   ├── CSC_개요/               #    CSC 9개 도입절
│   ├── CSU_설명서/             #    CSU 38개 상세 설명
│   └── image/                  #    설계 그림
├── picture/                    # Simulink 블록 다이어그램 캡처 43종 + 인덱스
├── report/                     # SDD 초안·검토본, 제어 구조도, 임무 지도 예시, 발표자료
└── ROS2_AUTONOMOUS_FLIGHT_REPORT.md   # ROS2 자율비행 상세 기술 보고서
```

`ros2_ws/install`, `.runtime/`, `logs/`, `simulink/slprj/`는 빌드·실행 때 생성되므로 저장소에 넣지 않았습니다.

---

## 5. 소프트웨어 구성 (CSCI-01)

![CSC/CSU 계층 구성](MY_CSCI/image/CSCI_01_A_CSC_CSU_계층구성.png)

CSCI-01(비행제어 및 자율비행 운용)은 **CSC 9개, CSU 38개**로 구성됩니다. CSU마다 설명서가 [`MY_CSCI/CSU_설명서`](MY_CSCI/CSU_설명서)에 있습니다.

| CSC | 이름 | 구현 위치 | 포함 CSU |
|---|---|---|---|
| CSC-01 | 멀티콥터 비행 제어 | Simulink | 위치 목표·위치 제어 / 속도·추력·자세 목표 생성 / 쿼터니언 자세 제어 / 각속도 제어 |
| CSC-02 | 고정익 비행 제어 | Simulink | 대기속도 제어 / 고도·상승률 제어 / L1 롤 목표 생성 / 자세·각속도 및 협조선회 제어 |
| CSC-03 | 비행모드 및 천이 관리 | Simulink | VTOL 비행모드 관리 / 전방 천이 / 역방향 천이 / 천이 출력 정책·제어기 활성·초기화 |
| CSC-04 | 구동기 할당 및 출력 | Simulink | MC 할당 / FW 할당 / VTOL 혼합 / 구동기 명령 ROS2 출력 |
| CSC-05 | 임무 영역 지정 및 경로 계획 | ROS2 C++ / GUI | 스캔 경로·선회 연결 생성 / 후보 경로 평가·선정 / 고도 프로파일·복귀 경로 / 기하학적 촬영 커버리지 평가 |
| CSC-06 | 유도 및 목표 생성 | ROS2 C++ | 지리 좌표·지형 처리 / 경로 진행 추적·L1 유도 / MC 복귀점 접근 목표 / FW 고도·속도 목표 |
| CSC-07 | 임무 단계 관리 | ROS2 C++ | 시작 준비·주기 실행 / 이륙·천이·착륙 단계 / 스캔·복귀·접근 단계 / 수동 개입·복귀 재진입·실패 처리 |
| CSC-08 | 제어권 및 명령 처리 | Simulink | 자동·수동 제어권 및 수동 명령 / 임무 명령 검증·모드 요청 / MC·FW 목표 버스 변환 |
| CSC-09 | 센서·ROS2 통신 및 텔레메트리 | Simulink / ROS2 | 임무 ROS2 입출력 / 명령 중계·프로토콜 검증 / 텔레메트리 수신·변환 / 프로세스 관리 / 센서 수신·좌표 변환 / 모델 텔레메트리 / 시뮬레이터·GMS 어댑터 |

---

## 6. ROS2 패키지

| 패키지 | 언어 | 실행 파일 | 역할 |
|---|---|---|---|
| `vtol_mission` | C++ | `mission_supervisor_node` | 자동비행 핵심 노드. 계획 검증, 실시간 유도, Mission FSM, 모드 요청 |
| | | `mission_plan` | GUI 미리보기용 경로 계획 실행 파일 (설정 JSON 입력 → 경로·평가 JSON 출력) |
| `vtol_mission_interface` | Python | `mission_command_interface_node` | 10개 값 명령의 형식·유한성·ID 검증 후 Simulink로 중계 |
| | | `telemetry_gateway_node` | raw27 검증 후 항법·자세·배터리·모드 등 GUI용 토픽으로 분리 |
| `vtol_airspeed_bridge` | C++ | `vtol_airspeed_bridge_node` | 기체 대기속도 계산·발행 |
| | | `vtol_motor_cmd_bridge_node` | Simulink 모터 배열 → Gazebo `Actuators` 변환, JointState 이름 정규화 |
| `test_gcs` | Python (PyQt5) | `gcs_2d_map_node` | 지상국 GUI: 지도, ROI, 경로, 계기, Gazebo 뷰, 임무 패널 |
| `vtol_gimbal_control` | Python | `gimbal_udp_joint_monitor` | 외부 검출 오차(UDP 5006) 수신, 현재 짐벌 각 발행 |
| | | `gimbal_tracking_controller` | 검출 오차 기반 짐벌 yaw/pitch 목표각 생성 (deadband 10 px) |
| | | `send_to_board_no_gimbal` | RGB/열화상 영상과 위치를 외부 처리장치로 송신 |
| `tiltrotor_telemetry_receiver` | Python | `telemetry_udp_bridge` | GMS로 비행 텔레메트리 UDP 송신 (20 Hz) |

임무 파라미터는 [`vtol_mission/config`](ros2_ws/src/vtol_mission/config)에서 `mission_defaults.yaml` → `recon_live.yaml` → `fixed_scan_live.yaml` 순서로 덮어써서 적용됩니다.

---

## 7. 임무 흐름 (Mission FSM)

```mermaid
flowchart TD
 A[READY] -->|START| B[AUTHORITY_PREPARE / ACQUIRE]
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

**수동 개입과 RTH**
- 조이스틱 수동 비행으로 전환하면 임무가 `MANUAL_PAUSED`에서 멈춥니다.
- 이후 자동 RTH를 요청하면 다음 순서로 진행합니다: 현재 위치·course·고도로 복귀 경로 재계산 → Mission Source 재확보 → `FW_RETURN` 또는 MC 복귀.
- 지형이나 상승·하강 조건을 만족하는 경로가 없으면 RTH를 거절합니다.
- MC 상태에서 RTH를 요청하면 MC로 Home에 접근해 착륙합니다. FW로 다시 천이하지는 않습니다.

![임무 경로 예시](report/mission_map_example_20261111/alpine_mission_route_example.png)

---

## 8. 인터페이스

### Mission Command — `Float64MultiArray` (10개, 0-based)

| Index | 이름 | 의미 |
|---:|---|---|
| 0 | request_id | 요청 ID (NONE이면 0) |
| 1 | mode_request | 0 NONE, 1 ENGINE_START, 2 ENGINE_STOP, 3 FLIGHT_START, 4 FLIGHT_STOP, 5 REQUEST_FW, 6 REQUEST_MC, 7 CANCEL_PENDING |
| 2–4 | north / east / down | MC 위치 목표 (m, NED) |
| 5 | yaw | MC yaw 목표 (rad) |
| 6 | airspeed | FW 대기속도 목표 (m/s) |
| 7 | altitude | FW 고도 목표 (m) |
| 8 | l1_distance | FW L1 거리 (m) |
| 9 | l1_eta | FW course 오차 (rad) |

### Telemetry — raw27 (`/tiltrotor/telemetry_to_missionComputer`)
시뮬레이션 시간, NED 위치, LLA, NED 속도, 지면속도, course, 대기속도, roll/pitch/yaw, heading, 전방 좌·우 틸트, 배터리(SOC·전압·전류·저전압), FlightMode, 전방·역천이 Phase로 구성된 27개 값입니다.

**FlightMode:** 0 EngineOff · 1 Idle · 2 MCMode · 3 FWTransition · 4 FWMode · 5 MCTransition

### 주요 토픽

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/tiltrotor/mission/configure` | String (JSON) | GCS → Supervisor |
| `/tiltrotor/mission/plan` | String (JSON) | Supervisor → GCS |
| `/tiltrotor/mission/supervisor_status` | String (JSON) | Supervisor → GCS |
| `/tiltrotor/mission/command_input` | Float64MultiArray | Supervisor → Relay |
| `/tiltrotor/mission/command` | Float64MultiArray | Relay → Simulink |
| `/tiltrotor/telemetry_to_missionComputer` | Float64MultiArray | Simulink → Supervisor/Gateway |
| `/tiltrotor/motor_speed_cmd` | actuator_msgs/Actuators | Simulink → Gazebo |
| `/tiltrotor/imu`, `/navsat`, `/air_pressure`, `/magnetometer`, `/odom`, `/joint_states` | 센서 | Gazebo → ROS2 |
| `/cmd_yaw`, `/cmd_pitch`, `/cmd_roll` | Float64 | 짐벌 추적 → Gazebo |

### 주요 서비스

| 서비스 | 타입 | 용도 |
|---|---|---|
| `/tiltrotor/mission/start` | Trigger | 비행 시작 |
| `/tiltrotor/mission/return_to_base` | Trigger | 자동 또는 수동 후 RTH |
| `/tiltrotor/mission/confirm_touchdown` | Trigger | 착륙 접촉 확인 → Flight Stop / Engine Stop |
| `/tiltrotor/control/request_source` | SetBool | 제어권 요청 (true: Mission, false: Manual) |
| `/tiltrotor/mission/acquire_authority` | Trigger | Mission Source 확보 (시동 아님) |

전체 목록과 QoS는 [`ROS2_AUTONOMOUS_FLIGHT_REPORT.md`](ROS2_AUTONOMOUS_FLIGHT_REPORT.md) §15–16에 있습니다.

---

## 9. 요구 환경

| 항목 | 버전/비고 |
|---|---|
| OS | Ubuntu 22.04 (x86_64) |
| ROS2 | Humble (`/opt/ros/humble`) |
| Gazebo | Harmonic (gz-sim 8) + `ros_gz_sim`, `ros_gz_bridge` |
| ROS 패키지 | `joy`, `actuator_msgs` |
| MATLAB | MATLAB + Simulink + ROS Toolbox (라이선스 필요) |
| Python 모듈 | `numpy`, `Pillow`, `PyQt5`, `pyqtgraph`, `matplotlib`, `PyYAML`, `opencv-python` |
| 빌드 도구 | `colcon`, CMake, C++17 컴파일러, Boost |

DDS 설정은 `ROS_DOMAIN_ID=25`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`입니다. MATLAB도 같은 값으로 맞춥니다(`vtol_startup.m`에서 자동 설정).

---

## 10. 설치 및 빌드

```bash
git clone https://github.com/unLIMited72/VTOL_Project.git
cd VTOL_Project
chmod +x build.sh run.sh     # 실행 권한이 빠진 경우
./build.sh                   # ros2_ws/install 생성 + ./run.sh check 자동 실행
```

빌드가 정상이면 다음과 같이 출력됩니다.
```text
PASS vtol_airspeed_bridge ...
...
PASS controller files present / Alpine terrain / dynamic airframe / latest GUI and gimbal
READY for user-managed Gazebo and Simulink. GUI START is required; no automatic takeoff.
```

- 빌드 결과는 **빌드한 폴더 경로에 고정**됩니다. 폴더를 옮기거나 소스를 바꾸면 `./build.sh`를 다시 실행합니다.
- `controller hash differs` 경고는 제어기 파일이 기준 해시와 다르다는 뜻이며, 실행을 막지 않습니다.
- 지형 자산 해시가 다르면 실행이 차단됩니다. 저장소의 `.gitattributes`(`* -text`)는 clone할 때 바이트가 바뀌지 않도록 줄바꿈 변환을 끕니다.

---

## 11. 실행 방법

1. **시뮬레이터와 ROS2 스택 실행:** 저장소 루트에서 다음을 실행합니다.
   ```bash
   ./run.sh          # = ./run.sh e2e : Gazebo + 브리지 + Mission + GUI 실행
   ```
2. **Simulink 제어기 실행:** MATLAB Current Folder를 저장소 루트로 바꾸고 다음을 실행합니다.
   ```matlab
   start_controller
   ```
   `main.slx`가 열리면 **Run**을 누릅니다.
3. **임무 시작:** GUI에서 **사각형 지정 → 경로 계산 → 시작** 순서로 진행합니다. START를 누르기 전에는 자동 이륙하지 않습니다.
4. **착륙 확인:** 착륙 후 패드 접촉을 눈으로 확인하고 GUI의 **착륙 접촉 확인**을 누릅니다. 상태가 `EngineOff / COMPLETE`가 되는지 확인합니다.
5. **종료:** Simulink를 **Stop**한 뒤 실행 터미널에서 `Ctrl+C`를 누릅니다.

| 명령 | 설명 |
|---|---|
| `./run.sh check` | 노드·시뮬레이터를 띄우지 않고 설치·자산 무결성만 검사 |
| `./run.sh gui` | 스택은 유지한 채 닫힌 GUI만 다시 실행 (중복 실행 금지) |
| `./run.sh status` | 현재 작업공간 실행 상태 |
| `./run.sh stop` | 실행 중인 스택 종료 |
| `./build.sh` | 소스 재빌드 (폴더 이동·소스 변경 후) |

**주의**
- 다른 폴더의 `main` 모델이나 MATLAB Project가 열려 있으면 먼저 닫은 뒤 시작합니다.
- 실행 중에 모델과 Dictionary를 저장하지 않습니다.
- 실행 중인 Mission을 중복으로 시작하지 않습니다.

---

## 12. 주요 설정값

| 항목 | 값 |
|---|---|
| 스캔 방식 | 직사각형 왕복 (lawnmower) |
| MC 이륙 고도 | 80 m AGL |
| 순항 고도 | World Z 290 m |
| 대기속도 | 직선 20 m/s, 선회 16 m/s |
| 선회반경 후보 | 100, 95, 90, 85, 81 m (Lane 간격 = 2R) |
| 최소 AGL | 20 m |
| 전방 천이 / 역천이 예약 거리 | 450 m / 200 m |
| MC 귀환 접근 속도 / 최종 하강 속도 | 2 m/s / 0.3 m/s |
| ROS Domain | 25 |

**외부 연동 (`config/fixed_e2e.env`)**
- GMS: `GMS_HOST:14550` (기본 `192.168.0.28`)
- Payload 처리장치: `192.168.137.100` (RGB 5000 / 열화상 5001 / 위치 5005)
- 검출 결과 수신: UDP 5006

네트워크 환경이 다르면 이 파일이나 환경변수로 바꿉니다. 연동이 필요 없으면 아래처럼 끄고 실행합니다.
```bash
ENABLE_GMS=0 ENABLE_JETSON=0 ENABLE_GIMBAL_TRACKING=0 ./run.sh
```

---

## 13. 문서 및 자료

| 문서 | 내용 |
|---|---|
| [`ROS2_AUTONOMOUS_FLIGHT_REPORT.md`](ROS2_AUTONOMOUS_FLIGHT_REPORT.md) | 좌표계, 경로·고도·속도 계획 수식, L1 유도, FSM, 인터페이스, 실행 주기, 한계까지 정리한 상세 기술 보고서 |
| [`MY_CSCI/CSCI_01_비행제어_자율비행_통합문서.md`](MY_CSCI/CSCI_01_비행제어_자율비행_통합문서.md) | CSCI-01 설계 통합 문서 (CSC 9 / CSU 38) |
| [`MY_CSCI/CSC_개요`](MY_CSCI/CSC_개요), [`MY_CSCI/CSU_설명서`](MY_CSCI/CSU_설명서) | CSC별 도입, CSU별 상세 설명 |
| [`picture/FIGURE_INDEX.md`](picture/FIGURE_INDEX.md) | Simulink 블록 다이어그램 43종 목록 |
| [`report/CSCI01_SDD`](report/CSCI01_SDD) | 소프트웨어 설계서(SDD) 초안 및 V2/V3/V3.1 검토본 |
| [`report/controller_architecture_20261111`](report/controller_architecture_20261111) | MC/FW 제어 구조, 전방·역천이 구조도 |
| [`report/mission_map_example_20261111`](report/mission_map_example_20261111) | Alpine 지형 임무 경로 예시 |
| [`report/ppt/ppt.pptx`](report/ppt) | 발표자료 |

---

## 14. 제약 및 알려진 한계

- **착륙 접촉 판정:** 최종 착륙 접촉은 운용자가 GUI에서 확인합니다. 자동 접촉 판정은 하지 않습니다.
- **촬영 Coverage:** 카메라 Footprint는 실제 짐벌 Joint 기준으로 표시합니다. 다만 현재 기본 설정은 ROI 전체 촬영 Coverage를 보장하지 않습니다(`evaluate_geometric_coverage=false`).
- **수동 후 복귀:** 자동 RTH는 재스캔하지 않습니다. MC 상태 RTH는 FW로 다시 천이하지 않습니다.
- **화재 검출:** 화재 판독은 외부 처리장치가 담당합니다. ROS2는 검출 오차를 받아 짐벌만 추적하고, 항로를 재계획하지는 않습니다.
- **시뮬레이션 전용:** 계획에 쓰는 기동 성능 값(고도 변화율 1 m/s 등)은 시뮬레이션 가정입니다. 실제 기체에서 인증된 값이 아닙니다.
- **저장소 용량:** 비행 캡처 영상(mp4/gif), 백업 zip, SDD Windows 배포 패키지 등 대용량 파일은 넣지 않았습니다.

자세한 한계와 실패 처리는 [`ROS2_AUTONOMOUS_FLIGHT_REPORT.md`](ROS2_AUTONOMOUS_FLIGHT_REPORT.md) §20에 있습니다.
