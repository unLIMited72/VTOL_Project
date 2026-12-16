# CSCI-01 CSU 목록 및 그림 작업 대장

검토일: 2026-12-08. 기준: 임성준.zip의 4장 표 8, 현재 main.slx 저장 XML, ros2_ws/src 및 실행 설정. 정적 구조 검토이며 실행 검증 결과는 아니다.

권장안은 **9개 CSC / 38개 CSU**이다. 압축파일 원안은 35개이며, 기존 번호를 유지하고 CSC-09에 3개를 추가한다. 새 번호·명칭은 이번 검토의 제안이며 기존 SDD 승인 항목이 아니다. 기존 SDD와 원본 모델·코드는 변경하지 않았다.

CSU는 기능 책임 단위로 잡는다. 파일·ROS 노드·사진 한 장과 일대일 대응시키지 않는다. MC/FW 제어는 하위 신호 처리 단계, 천이는 상태기계와 정책, ROS2는 입력·출력 및 검토 가능한 알고리즘 책임으로 나눈다. 이 문서의 38개는 기존 SDD 분해 수준을 유지한 논리적 단위이며 모두 독립 실행파일 또는 독립 단위시험 모듈이라는 의미는 아니다.

기존 35개 표에는 센서 상태 구성, 모델 송신 패킷 생성, 외부 전송 브리지에 대한 전용 항목이 없다. 이를 각각 09-05/06/07로 명시한다. CSC-09의 표시 명칭은 ‘센서·ROS2 통신 및 텔레메트리’로 보완한다. 09-07은 공통 외부 전송 책임 아래 세 어댑터를 패널로 구분한다.

구성: CSC-01~07 각각 4개, CSC-08 3개, CSC-09 7개. 모델 중심 21개, 코드/구조도 중심 17개. CSU-05-04는 구현 존재, 현재 config/mission.json에서 evaluate_geometric_coverage=false 및 minimum_geometric_coverage=0이다. 목록에 남기되 기본 운용 비활성으로 표시한다.

촬영 기본: MATLAB에서 프로젝트 루트의 start_controller로 모델을 열고 아래 경로로 이동한다. 모델 구조 그림은 시뮬레이션 없이 캡처 가능하다. Stateflow는 해당 Chart 내부, MATLAB Function은 부모 Subsystem과 필요한 함수 내용을 함께 보여준다. picture 자료는 기존 촬영 후보이며 이번에 43장 전체의 시각적 최신성을 재검증한 것은 아니다. 현재 모델과 최종 배선을 대조하여 재사용하거나 다시 캡처한다.

ROS2 그림은 아래 소스 책임을 기준으로 편집 가능한 흐름도·상태도·시퀀스도로 작성한다. Planner/Guidance/Supervisor 내부 함수를 독립 ROS 노드로 오인해 그리지 않는다. 코드 캡처는 핵심 조건의 보조 근거로 사용한다.


| CSU | 권장 명칭 | 구현 | 그림 |
|---|---|---|---|
| CSU-01-01 | MC 위치 목표 및 위치 제어 | Simulink | 입력 위치 제한과 속도 목표 |
| CSU-01-02 | MC 속도·추력·자세 목표 생성 | Simulink | 속도 PID에서 추력·자세까지 2개 패널 |
| CSU-01-03 | MC 쿼터니언 자세 제어 | Simulink | Quaternion 오차→각속도 목표 |
| CSU-01-04 | MC 각속도 제어 | Simulink | Rate PID·포화·모멘트 출력 |
| CSU-02-01 | FW 대기속도 제어 | Simulink | Va 오차→PI→추력 |
| CSU-02-02 | FW 고도·상승률 제어 | Simulink | 고도→상승률→pitch 부분을 확대 |
| CSU-02-03 | FW L1 롤 목표 생성 | Simulink | L1·Eta→roll 부분을 확대; CSU-02-02와 같은 화면의 다른 책임 |
| CSU-02-04 | FW 자세·각속도 및 협조선회 제어 | Simulink | 자세·rate·협조선회 구조 |
| CSU-03-01 | VTOL 비행모드 관리 | Simulink | Stateflow 전체 상태·전이 조건 |
| CSU-03-02 | 전방 천이 관리 | Simulink | 전방 Stateflow + 완료·abort 조건 |
| CSU-03-03 | 역방향 천이 관리 | Simulink | 역방향 Stateflow + 완료 조건 |
| CSU-03-04 | 천이 출력 정책 및 제어기 활성·초기화 | Simulink | 정책 생성 + enable/reset 연결 |
| CSU-04-01 | MC 구동기 할당 | Simulink | 모멘트·추력→4모터 |
| CSU-04-02 | FW 구동기 할당 | Simulink | 모멘트·추력→조종면·전방모터 |
| CSU-04-03 | VTOL 구동기 혼합 | Simulink | MC/FW 출력 선택·혼합·틸트 |
| CSU-04-04 | 구동기 명령 ROS2 출력 | Simulink | ActuatorCommandBus→ROS publisher |
| CSU-05-01 | 스캔 경로 및 선회 연결 생성 | 코드 | ROI→lane→선회 연결 흐름도와 경로 평면도 |
| CSU-05-02 | 후보 경로 평가·선정 및 계획 고정 | 코드 | 후보 생성→제약 검사→시간 비교→snapshot 흐름도 |
| CSU-05-03 | 고도 프로파일 및 복귀 연결 경로 생성 | 코드 | 지형 고도 envelope 및 현재 자세에서 복귀 경로 연결도 |
| CSU-05-04 | 기하학적 촬영 커버리지 평가 | 코드 | Footprint 투영→가시성→cell 합집합→coverage 흐름도; 기본 비활성 표시 |
| CSU-06-01 | 지리 좌표 및 지형 데이터 처리 | 코드 | LLA/World/NED 관계 및 TerrainGrid 보간도 |
| CSU-06-02 | 경로 진행 추적 및 L1 유도량 생성 | 코드 | 현재 위치 투영→segment cursor→lookahead→L1/Eta 기하도 |
| CSU-06-03 | MC Home 접근 목표 생성 | 코드 | 현재 hold→지형 floor→Home 접근 목표 흐름도 |
| CSU-06-04 | FW 고도·속도 목표 생성 | 코드 | profile preview→고도/속도 선택→slew 흐름도 |
| CSU-07-01 | 임무 시작 준비 및 주기 실행 | 코드 | START→prepare→source 응답→주기 명령 시퀀스 |
| CSU-07-02 | 이륙·천이·착륙 임무 단계 관리 | 코드 | 임무 FSM; Simulink 실제 모드 피드백을 별도 레인에 표시 |
| CSU-07-03 | 스캔·복귀·착륙 접근 단계 관리 | 코드 | SCAN→RETURN→MC 접근 상태도; 착륙 상세는 CSU-07-02 참조 |
| CSU-07-04 | 수동 개입·복귀 재진입 및 실패 처리 | 코드 | 수동 pause·진행 보존·RTH·실패 hold 분기도 |
| CSU-08-01 | 자동·수동 제어권 및 수동 명령 생성 | Simulink | 제어권 선택·잠금 + 수동 목표 생성 |
| CSU-08-02 | 임무 명령 검증·해석 및 모드 요청 처리 | Simulink | command10→검증→ID/freshness→모드 요청 |
| CSU-08-03 | MC/FW 목표 버스 변환 | Simulink | 검증된 명령→MCCommandBus/FWCommandBus |
| CSU-09-01 | Mission ROS2 입출력 및 서비스 연계 | 코드 | MissionNode 중심 Topic/Service 연결도; 내부 알고리즘은 노드로 그리지 않음 |
| CSU-09-02 | 임무 명령 중계 및 프로토콜 검증 | 코드 | command_input→validate_command→command 흐름도 |
| CSU-09-03 | 텔레메트리 수신·검증 및 운용 상태 변환 | 코드 | raw27→decode/freshness→상태 Topic 흐름도 |
| CSU-09-04 | 실행 프로세스 기동·상태·종료 관리 | 코드 | 의존 순서 기동→소유 PID 기록→상태 확인→소유 프로세스 종료 |
| CSU-09-05 | 센서 수신·좌표 변환 및 상태 구성 | Simulink | Estimator 전체 + ENU/NED·IMU·대기속도 세부 패널; EKF 구현으로 표기하지 않음 |
| CSU-09-06 | 모델 텔레메트리 생성·송신 | Simulink | 기체 상태→mission raw27 / GMS / payload 분기; CSU-09-03 수신 처리와 분리 |
| CSU-09-07 | 시뮬레이터·외부 GMS 전송 어댑터 | 코드 | Gazebo↔ROS2 센서·구동기와 GMS UDP 송신을 구분한 배치·데이터 흐름도 |

## CSU-01-01 — MC 위치 목표 및 위치 제어

- 상위: CSC-01; 설계 ID: `D-VTOL-MC-001`
- 구현 책임: Position Controller for Multicopter / PositionSetpointRateLimiter; 위치 목표 제한·속도 목표 생성
- 그림 구성: 입력 위치 제한과 속도 목표
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Multicopter Controller/Position Controller for Multicopter` / 기존 [43번 이미지](/home/lab/VTOL_Project_Fianl/picture/43_Multicopter_Position_Setpoint_and_Velocity.png)

## CSU-01-02 — MC 속도·추력·자세 목표 생성

- 상위: CSC-01; 설계 ID: `D-VTOL-MC-002`
- 구현 책임: Velocity Controller for Multicopter / Acceleration to Thrust & Attitude; 속도 PID·축 gate·추력 방향과 포화
- 그림 구성: 속도 PID에서 추력·자세까지 2개 패널
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Multicopter Controller/Velocity Controller for Multicopter` / 기존 [42번 이미지](/home/lab/VTOL_Project_Fianl/picture/42_Multicopter_Velocity_PID_Feedforward.png)
- 캡처 위치: `main/Multicopter Controller/Acceleration to Thrust & Attitude` / 기존 [40번 이미지](/home/lab/VTOL_Project_Fianl/picture/40_Acceleration_to_Thrust_and_Attitude.png)
- 캡처 위치: `main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority` / 기존 [41번 이미지](/home/lab/VTOL_Project_Fianl/picture/41_Thrust_Saturation_and_Priority.png)

## CSU-01-03 — MC 쿼터니언 자세 제어

- 상위: CSC-01; 설계 ID: `D-VTOL-MC-003`
- 구현 책임: Attitude Quaternion Controller / Quaternion Error Calculator; 자세 quaternion 오차와 rate 목표
- 그림 구성: Quaternion 오차→각속도 목표
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller` / 기존 [39번 이미지](/home/lab/VTOL_Project_Fianl/picture/39_Quaternion_Attitude_Rate_Setpoint.png)

## CSU-01-04 — MC 각속도 제어

- 상위: CSC-01; 설계 ID: `D-VTOL-MC-004`
- 구현 책임: Attitude Controller for Multicopter / Rate PID; 각속도·모멘트 제어
- 그림 구성: Rate PID·포화·모멘트 출력
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Multicopter Controller/Attitude Controller for Multicopter` / 기존 [38번 이미지](/home/lab/VTOL_Project_Fianl/picture/38_Multicopter_Cascaded_Attitude_Rate_Control.png)

## CSU-02-01 — FW 대기속도 제어

- 상위: CSC-02; 설계 ID: `D-VTOL-FW-001`
- 구현 책임: Airspeed Controller for Fixed Wing / Airspeed PI; Va 오차→가속도→추력
- 그림 구성: Va 오차→PI→추력
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Fixed Wing Controller/Airspeed Controller for Fixed Wing` / 기존 [29번 이미지](/home/lab/VTOL_Project_Fianl/picture/29_Fixed_Wing_Airspeed_PI_Control.png)

## CSU-02-02 — FW 고도·상승률 제어

- 상위: CSC-02; 설계 ID: `D-VTOL-FW-002`
- 구현 책임: Attitude Setpoint Generator for Fixed Wing / Climb Rate PI; 고도→상승률→pitch
- 그림 구성: 고도→상승률→pitch 부분을 확대
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing` / 기존 [31번 이미지](/home/lab/VTOL_Project_Fianl/picture/31_Fixed_Wing_L1_and_Altitude_Setpoints.png)

## CSU-02-03 — FW L1 롤 목표 생성

- 상위: CSC-02; 설계 ID: `D-VTOL-FW-003`
- 구현 책임: L1_RollSP_FromEta; L1/Eta/Vg→roll 목표
- 그림 구성: L1·Eta→roll 부분을 확대; CSU-02-02와 같은 화면의 다른 책임
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing` / 기존 [31번 이미지](/home/lab/VTOL_Project_Fianl/picture/31_Fixed_Wing_L1_and_Altitude_Setpoints.png)

## CSU-02-04 — FW 자세·각속도 및 협조선회 제어

- 상위: CSC-02; 설계 ID: `D-VTOL-FW-004`
- 구현 책임: Attitude Controller for Fixed Wing / CoordinatedTurn_Rsp_Generator; 자세·rate·yaw 참조
- 그림 구성: 자세·rate·협조선회 구조
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Fixed Wing Controller/Attitude Controller for Fixed Wing` / 기존 [30번 이미지](/home/lab/VTOL_Project_Fianl/picture/30_Fixed_Wing_Cascaded_Attitude_Rate_Control.png)
- 캡처 위치: `main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller` / 기존 [32번 이미지](/home/lab/VTOL_Project_Fianl/picture/32_Fixed_Wing_Attitude_and_Coordinated_Turn.png)

## CSU-03-01 — VTOL 비행모드 관리

- 상위: CSC-03; 설계 ID: `D-VTOL-TRN-001`
- 구현 책임: VTOL Flight Mode Manager; 6모드 Guard 기반 전이
- 그림 구성: Stateflow 전체 상태·전이 조건
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/VTOL Flight Mode Manager` / 기존 [13번 이미지](/home/lab/VTOL_Project_Fianl/picture/13_VTOL_Flight_Mode_State_Machine.png)

## CSU-03-02 — 전방 천이 관리

- 상위: CSC-03; 설계 ID: `D-VTOL-TRN-002`
- 구현 책임: Forward Transition Manager / ForwardSweepReadyCondition; 전방 phase 및 완료·abort
- 그림 구성: 전방 Stateflow + 완료·abort 조건
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Transition Manager/Forward Transition Manager` / 기존 [23번 이미지](/home/lab/VTOL_Project_Fianl/picture/23_Forward_Transition_State_Machine.png)
- 캡처 위치: `main/Transition Manager/Forward Transition Condition Monitor` / 기존 [20번 이미지](/home/lab/VTOL_Project_Fianl/picture/20_Forward_Transition_Condition_Monitor.png)

## CSU-03-03 — 역방향 천이 관리

- 상위: CSC-03; 설계 ID: `D-VTOL-TRN-003`
- 구현 책임: Back Transition Manager / BackTransitionEntryGuard; 역방향 phase 및 준비
- 그림 구성: 역방향 Stateflow + 완료 조건
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Transition Manager/Back Transition Manager` / 기존 [24번 이미지](/home/lab/VTOL_Project_Fianl/picture/24_Back_Transition_State_Machine.png)
- 캡처 위치: `main/Transition Manager/Back Transition Condition Monitor` / 기존 [22번 이미지](/home/lab/VTOL_Project_Fianl/picture/22_Back_Transition_Condition_Monitor.png)

## CSU-03-04 — 천이 출력 정책 및 제어기 활성·초기화

- 상위: CSC-03; 설계 ID: `D-VTOL-TRN-004`
- 구현 책임: Transition Manager / Control Flags Manager; tilt·Va·motor·surface·controller 정책 및 reset
- 그림 구성: 정책 생성 + enable/reset 연결
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Transition Manager` / 기존 [19번 이미지](/home/lab/VTOL_Project_Fianl/picture/19_Transition_Manager_Overview.png)
- 캡처 위치: `main/Control Flags Manager` / 기존 [14번 이미지](/home/lab/VTOL_Project_Fianl/picture/14_Controller_Enable_and_Reset_Flags.png)
- 캡처 위치: `main/Transition Manager/Transition Enable & Abort Monitor` / 기존 [21번 이미지](/home/lab/VTOL_Project_Fianl/picture/21_Transition_Entry_and_Abort_Guards.png)

## CSU-04-01 — MC 구동기 할당

- 상위: CSC-04; 설계 ID: `D-VTOL-ACT-001`
- 구현 책임: Control Allocation for Multicopter; 모멘트·추력→4모터
- 그림 구성: 모멘트·추력→4모터
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Multicopter Controller/Control Allocation for Multicopter` / 기존 [36번 이미지](/home/lab/VTOL_Project_Fianl/picture/36_Multicopter_Control_Allocation.png)
- 캡처 위치: `main/Multicopter Controller/Control Allocation for Multicopter/Subsystem` / 기존 [37번 이미지](/home/lab/VTOL_Project_Fianl/picture/37_Multicopter_Rotor_Thrust_Mixing.png)

## CSU-04-02 — FW 구동기 할당

- 상위: CSC-04; 설계 ID: `D-VTOL-ACT-002`
- 구현 책임: Control Allocation for Fixed Wing; 모멘트·추력→surface·전방모터
- 그림 구성: 모멘트·추력→조종면·전방모터
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Fixed Wing Controller/Control Allocation for Fixed Wing` / 기존 [28번 이미지](/home/lab/VTOL_Project_Fianl/picture/28_Fixed_Wing_Control_Allocation.png)

## CSU-04-03 — VTOL 구동기 혼합

- 상위: CSC-04; 설계 ID: `D-VTOL-ACT-003`
- 구현 책임: VTOL Actuator Mixer; 속도 혼합·spool·틸트·surface 선택
- 그림 구성: MC/FW 출력 선택·혼합·틸트
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/VTOL Actuator Mixer` / 기존 [25번 이미지](/home/lab/VTOL_Project_Fianl/picture/25_VTOL_Actuator_Command_Mixing.png)

## CSU-04-04 — 구동기 명령 ROS2 출력

- 상위: CSC-04; 설계 ID: `D-VTOL-ACT-004`
- 구현 책임: VTOL Actuator Interface; ROS actuator message 연결
- 그림 구성: ActuatorCommandBus→ROS publisher
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/VTOL Actuator Interface` / 기존 [26번 이미지](/home/lab/VTOL_Project_Fianl/picture/26_Actuator_ROS2_Command_Interface.png)

## CSU-05-01 — 스캔 경로 및 선회 연결 생성

- 상위: CSC-05; 설계 ID: `D-VTOL-PATH-001`
- 구현 책임: plan_coverage / curvature_connector; rectangle/일반 경로 기하와 선회 연결
- 그림 구성: ROI→lane→선회 연결 흐름도와 경로 평면도
- 소스: [ros2_ws/src/vtol_mission/src/core/coverage.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/coverage.cpp)

## CSU-05-02 — 후보 경로 평가·선정 및 계획 고정

- 상위: CSC-05; 설계 ID: `D-VTOL-PATH-002`
- 구현 책임: prepare_recon_config; 45후보·경로 방향·시간 비교·snapshot
- 그림 구성: 후보 생성→제약 검사→시간 비교→snapshot 흐름도
- 소스: [ros2_ws/src/vtol_mission/src/core/recon_config.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/recon_config.cpp)

## CSU-05-03 — 고도 프로파일 및 복귀 연결 경로 생성

- 상위: CSC-05; 설계 ID: `D-VTOL-PATH-003`
- 구현 책임: altitude_profile / recon_reentry; 지형 고도 envelope·RTH 경로 재연결
- 그림 구성: 지형 고도 envelope 및 현재 자세에서 복귀 경로 연결도
- 소스: [ros2_ws/src/vtol_mission/src/core/recon.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/recon.cpp)

## CSU-05-04 — 기하학적 촬영 커버리지 평가

- 상위: CSC-05; 설계 ID: `D-VTOL-PATH-004`
- 구현 책임: recompute_coverage; 지형 cell의 가시 Footprint 합집합; 기본 비활성
- 그림 구성: Footprint 투영→가시성→cell 합집합→coverage 흐름도; 기본 비활성 표시
- 소스: [ros2_ws/src/vtol_mission/src/core/coverage.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/coverage.cpp)

## CSU-06-01 — 지리 좌표 및 지형 데이터 처리

- 상위: CSC-06; 설계 ID: `D-VTOL-GUID-001`
- 구현 책임: GeographicFrame / TerrainGrid; 좌표 변환·지형 보간
- 그림 구성: LLA/World/NED 관계 및 TerrainGrid 보간도
- 소스: [ros2_ws/src/vtol_mission/src/core/terrain.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/terrain.cpp)

## CSU-06-02 — 경로 진행 추적 및 L1 유도량 생성

- 상위: CSC-06; 설계 ID: `D-VTOL-GUID-002`
- 구현 책임: route_guidance; cursor·투영·L1·Eta·완료 판단
- 그림 구성: 현재 위치 투영→segment cursor→lookahead→L1/Eta 기하도
- 소스: [ros2_ws/src/vtol_mission/src/core/coverage.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/coverage.cpp)

## CSU-06-03 — MC Home 접근 목표 생성

- 상위: CSC-06; 설계 ID: `D-VTOL-GUID-003`
- 구현 책임: Supervisor MC_HOME_APPROACH 처리; 현재 hold·지형 floor·MC 대각선 접근
- 그림 구성: 현재 hold→지형 floor→Home 접근 목표 흐름도
- 소스: [ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp)

## CSU-06-04 — FW 고도·속도 목표 생성

- 상위: CSC-06; 설계 ID: `D-VTOL-GUID-004`
- 구현 책임: profile_target / route_speed_profile 호출; FW 목표 고도·속도 preview·slew
- 그림 구성: profile preview→고도/속도 선택→slew 흐름도
- 소스: [ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp)
- 소스: [ros2_ws/src/vtol_mission/src/core/recon.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/recon.cpp)

## CSU-07-01 — 임무 시작 준비 및 주기 실행

- 상위: CSC-07; 설계 ID: `D-VTOL-MSN-001`
- 구현 책임: MissionNode live sequence; START·주기 실행·통신/권한 준비
- 그림 구성: START→prepare→source 응답→주기 명령 시퀀스
- 소스: [ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp)

## CSU-07-02 — 이륙·천이·착륙 임무 단계 관리

- 상위: CSC-07; 설계 ID: `D-VTOL-MSN-002`
- 구현 책임: Supervisor 비행 FSM; 이륙·천이·안정화·모드 요청
- 그림 구성: 임무 FSM; Simulink 실제 모드 피드백을 별도 레인에 표시
- 소스: [ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp)

## CSU-07-03 — 스캔·복귀·착륙 접근 단계 관리

- 상위: CSC-07; 설계 ID: `D-VTOL-MSN-003`
- 구현 책임: Supervisor 복귀·착륙 접근 분기; Scan/Return·MC 접근, 착륙은 supervisor_flight.cpp 공유
- 그림 구성: SCAN→RETURN→MC 접근 상태도; 착륙 상세는 CSU-07-02 참조
- 소스: [ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp)
- 소스: [ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp)

## CSU-07-04 — 수동 개입·복귀 재진입 및 실패 처리

- 상위: CSC-07; 설계 ID: `D-VTOL-MSN-004`
- 구현 책임: fail_recon_hold / 재진입 처리; 수동·복귀·진행 보존·terrain 실패
- 그림 구성: 수동 pause·진행 보존·RTH·실패 hold 분기도
- 소스: [ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp)

## CSU-08-01 — 자동·수동 제어권 및 수동 명령 생성

- 상위: CSC-08; 설계 ID: `D-VTOL-AUTH-001`
- 구현 책임: ControlAuthorityManager / Manual Controller; source 선택·천이 잠금·수동 목표
- 그림 구성: 제어권 선택·잠금 + 수동 목표 생성
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/VTOL Command Source Manager` / 기존 [09번 이미지](/home/lab/VTOL_Project_Fianl/picture/09_Control_Authority_and_Command_Selection.png)
- 캡처 위치: `main/VTOL Command Source Manager/Manual Controller` / 기존 [10번 이미지](/home/lab/VTOL_Project_Fianl/picture/10_Joystick_Manual_Command_Generation.png)
- 캡처 위치: `main/VTOL Command Source Manager/Control Source Response Handler` / 기존 [12번 이미지](/home/lab/VTOL_Project_Fianl/picture/12_Control_Authority_Service_Response.png)

## CSU-08-02 — 임무 명령 검증·해석 및 모드 요청 처리

- 상위: CSC-08; 설계 ID: `D-VTOL-AUTH-002`
- 구현 책임: MissionCommandDecoder / ModeRequestManager / MissionCommandRecent; 명령 검증·ID·pending·freshness
- 그림 구성: command10→검증→ID/freshness→모드 요청
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/VTOL Command Source Manager/Mission Computer Command Interface` / 기존 [11번 이미지](/home/lab/VTOL_Project_Fianl/picture/11_Mission_Command_Decoding_and_Adaptation.png)

## CSU-08-03 — MC/FW 목표 버스 변환

- 상위: CSC-08; 설계 ID: `D-VTOL-AUTH-003`
- 구현 책임: MissionSetpointAdapter; MC/FW Bus 목표 변환
- 그림 구성: 검증된 명령→MCCommandBus/FWCommandBus
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/VTOL Command Source Manager/Mission Computer Command Interface` / 기존 [11번 이미지](/home/lab/VTOL_Project_Fianl/picture/11_Mission_Command_Decoding_and_Adaptation.png)
- 상세 열기: `main/VTOL Command Source Manager/Mission Computer Command Interface/MissionSetpointAdapter`

## CSU-09-01 — Mission ROS2 입출력 및 서비스 연계

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-001`
- 구현 책임: MissionNode / MissionCommandClient; Pub/Sub·source wrapper·prepare
- 그림 구성: MissionNode 중심 Topic/Service 연결도; 내부 알고리즘은 노드로 그리지 않음
- 소스: [ros2_ws/src/vtol_mission/src/ros/mission_node.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/ros/mission_node.cpp)
- 소스: [ros2_ws/src/vtol_mission/src/ros/recon_interface.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission/src/ros/recon_interface.cpp)

## CSU-09-02 — 임무 명령 중계 및 프로토콜 검증

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-002`
- 구현 책임: MissionCommandInterfaceNode; command10 검증 Relay
- 그림 구성: command_input→validate_command→command 흐름도
- 소스: [ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_interface_node.py](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_interface_node.py)
- 소스: [ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_protocol.py](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_protocol.py)

## CSU-09-03 — 텔레메트리 수신·검증 및 운용 상태 변환

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-003`
- 구현 책임: TelemetryGateway / decode; raw27 검증·GUI 상태 변환
- 그림 구성: raw27→decode/freshness→상태 Topic 흐름도
- 소스: [ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py)

## CSU-09-04 — 실행 프로세스 기동·상태·종료 관리

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-004`
- 구현 책임: run / launch / owned / stop; 프로세스 실행 의존성과 소유권 관리
- 그림 구성: 의존 순서 기동→소유 PID 기록→상태 확인→소유 프로세스 종료
- 소스: [scripts/manager.py](/home/lab/VTOL_Project_Fianl/scripts/manager.py)

## CSU-09-05 — 센서 수신·좌표 변환 및 상태 구성

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-005` (추가 제안)
- 구현 책임: Estimator; 센서 수신·좌표 변환·비행 상태 구성
- 그림 구성: Estimator 전체 + ENU/NED·IMU·대기속도 세부 패널; EKF 구현으로 표기하지 않음
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Estimator` / 기존 [02번 이미지](/home/lab/VTOL_Project_Fianl/picture/02_State_Estimator_Overview.png)
- 캡처 위치: `main/Estimator/Odometry_State_Conversion` / 기존 [03번 이미지](/home/lab/VTOL_Project_Fianl/picture/03_Odometry_ENU_to_Local_NED.png)
- 캡처 위치: `main/Estimator/IMU` / 기존 [04번 이미지](/home/lab/VTOL_Project_Fianl/picture/04_IMU_Attitude_Frame_Conversion.png)
- 캡처 위치: `main/Estimator/Magnetometer` / 기존 [05번 이미지](/home/lab/VTOL_Project_Fianl/picture/05_Tilt_Compensated_Magnetic_Heading.png)
- 캡처 위치: `main/Estimator/Air_Data_Sensor` / 기존 [06번 이미지](/home/lab/VTOL_Project_Fianl/picture/06_Air_Data_Density_and_Airspeed.png)
- 캡처 위치: `main/Estimator/Tilt_&_Surface_Angle_Sensor` / 기존 [07번 이미지](/home/lab/VTOL_Project_Fianl/picture/07_Tilt_and_Control_Surface_Feedback.png)
- 캡처 위치: `main/Estimator/Navigation_Satellite` / 기존 [08번 이미지](/home/lab/VTOL_Project_Fianl/picture/08_GNSS_LLA_Receiver.png)

## CSU-09-06 — 모델 텔레메트리 생성·송신

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-006` (추가 제안)
- 구현 책임: Vehicle State & Telemetry Interface; 모델 상태 패킷 생성 및 송신
- 그림 구성: 기체 상태→mission raw27 / GMS / payload 분기; CSU-09-03 수신 처리와 분리
- 소스: [simulink/main.slx](/home/lab/VTOL_Project_Fianl/simulink/main.slx)
- 캡처 위치: `main/Vehicle State & Telemetry Interface` / 기존 [16번 이미지](/home/lab/VTOL_Project_Fianl/picture/16_Payload_Pose_and_Attitude_Telemetry.png)
- 캡처 위치: `main/Vehicle State & Telemetry Interface` / 기존 [17번 이미지](/home/lab/VTOL_Project_Fianl/picture/17_Ground_Monitoring_Telemetry.png)
- 캡처 위치: `main/Vehicle State & Telemetry Interface` / 기존 [18번 이미지](/home/lab/VTOL_Project_Fianl/picture/18_Mission_Computer_Telemetry.png)

## CSU-09-07 — 시뮬레이터·외부 GMS 전송 어댑터

- 상위: CSC-09; 설계 ID: `D-VTOL-COMM-007` (추가 제안)
- 구현 책임: VtolAirspeedBridge / motor bridge / TelemetryUdpBridgeNode; Gazebo·외부 GMS 전송 어댑터
- 그림 구성: Gazebo↔ROS2 센서·구동기와 GMS UDP 송신을 구분한 배치·데이터 흐름도
- 소스: [ros2_ws/src/vtol_airspeed_bridge/src/vtol_airspeed_bridge.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_airspeed_bridge/src/vtol_airspeed_bridge.cpp)
- 소스: [ros2_ws/src/vtol_airspeed_bridge/src/vtol_motor_cmd_bridge.cpp](/home/lab/VTOL_Project_Fianl/ros2_ws/src/vtol_airspeed_bridge/src/vtol_motor_cmd_bridge.cpp)
- 소스: [ros2_ws/src/tiltrotor_telemetry_receiver/tiltrotor_telemetry_receiver/telemetry_udp_bridge_node.py](/home/lab/VTOL_Project_Fianl/ros2_ws/src/tiltrotor_telemetry_receiver/tiltrotor_telemetry_receiver/telemetry_udp_bridge_node.py)
- 소스: [config/tiltrotor_e2e_bridges.yaml](/home/lab/VTOL_Project_Fianl/config/tiltrotor_e2e_bridges.yaml)

## 중복 계산 방지 및 범위

- CSU-01-03은 자세→rate 목표, 01-04는 rate→모멘트이다. 같은 Attitude Controller 부모 안에 있어도 책임이 다르다.
- CSU-02-02/03은 동일 자세 목표 생성 Subsystem 안의 종방향/횡방향 기능이다. 사진은 공용 가능하다.
- CSU-03은 Simulink 실제 모드·천이, CSU-07은 ROS2 임무 단계·모드 요청이다.
- CSU-05-03은 경로/프로파일 생성, 06-04는 현재 상태에서 목표 샘플링·제한이다.
- CSU-06-03은 MC 접근 목표 계산, 07-03은 접근 단계 진입·종료 판단이다. 같은 소스의 책임을 분리한다.
- CSU-09-06은 모델 송신 데이터 생성, 09-03은 수신 데이터 검증·변환, 09-07은 외부 전송이다.
- CSU-09-04는 개발·운용 지원 단위로 표시한다. 비행 알고리즘과 같은 실행 위치에 배치하지 않는다.
- `test_gcs` 전체는 CSCI-01 CSU로 추가하지 않는다. ROI/START/RTH 등 임무 입력 계약은 09-01 및 07-01에 연결하고 화면은 외부 사용자 인터페이스로 표시한다.
- 짐벌 추적·카메라·영상처리는 압축파일상 CSCI-02, 지상 모니터링 화면은 CSCI-03이다. CSCI-04 화재 예측은 이 목록에 포함하지 않는다.
- Gazebo 기체·지형·카메라 모델, `Battery Model`은 검증/모사 환경으로 별도 그림에 표시한다. 배터리 SOC를 실측 장치나 자체 BMS 알고리즘으로 주장하지 않는다.
- `install`, `slprj`, 버스 변환 생성물, 로그·보고서·과거 실험 자료를 CSU로 중복 계산하지 않는다. core.cpp의 공통 형식/직렬화와 diagnostics.cpp 등의 보조 코드는 관련 07/09 단위의 지원 구현으로 추적한다.

## 추가로 필요한 화면·사진

CSU 목록 확정에는 실물 기체나 별도 GUI 사진이 필수는 아니다. 최종 보고서에는 다음 4종의 보조 그림을 권장한다.

1. 임무 GUI: ROI와 계산 경로가 보이는 화면 + START/수동/RTH/착륙 접촉 확인 조작부. `ros2_ws/src/test_gcs/test_gcs/gcs_2d_map_node.py`, `mission_panel.py`가 근거다. CSU-05/07의 결과·사용자 입력 설명용이며 알고리즘 그림을 대체하지 않는다.
2. Gazebo 기체 전체: 전방 틸트 로터, 후방 로터, 조종면, 좌표축·구동기 번호를 주석으로 표시한다. `gazebo/models/tiltrotor_freeflight/model.sdf`와 대조한다. 기존 `picture/gazebo1.png`~`gazebo3.png`가 후보다. 실물 적용을 기술할 경우에만 실제 기체 사진을 별도로 확보한다.
3. 운용 화면: 스캔 경로/비행 궤적/복귀 또는 착륙 상태를 보여주는 화면. 검증 보조 자료이며 CSU 수에는 포함하지 않는다.
4. 외부 GMS: CSCI-01 출력이 상대 시스템에 표시됨을 설명할 때 사용한다. 로컬 test_gcs와 실제 외부 GMS는 구분한다. 외부 GMS 화면 및 실제 장비 배치 사진은 사용자가 확보할 자료다.

그림 개수를 38장으로 강제할 필요는 없다. 동일 Subsystem의 CSU는 하나의 그림 안에서 영역을 구분하고, 전방 천이처럼 복잡한 CSU는 상태도·조건부를 2개 패널로 나눈다. 본 대장의 모델 21개/코드 17개는 작업 책임 수이며 최종 그림 장수가 아니다.

## 작업 폴더 권장

- 모델: `simulink/main.slx`; 기존 이미지: `picture/`.
- 코드 그림 작성 근거: `ros2_ws/src/`, `scripts/manager.py`, `config/`.
- 새 그림 저장 권장 위치: `report/CSU_inventory_20261208/figures/`; 파일명 `CSU_01_01_position_control.png`, `CSU_05_01_path_generation.svg` 형식.
- 기존 SDD 그림 참조: `report/CSCI01_SDD/V3_1/figures/`. 기존 20개 그림은 전체 구조/CSC 요약이 섞여 있으므로 CSU별 그림과 동일하게 세지 않는다.

확인 범위: 원안 35개 행 추출, 주 구현 파일의 존재, 주요 경로·유도 함수 및 실행 어댑터 확인, 모델 Subsystem 경로와 그림 대장 경로 대조. 전체 함수의 정확성·모든 요구사항 완전성·비행 성능은 이번 정적 목록 검토로 입증하지 않는다.
