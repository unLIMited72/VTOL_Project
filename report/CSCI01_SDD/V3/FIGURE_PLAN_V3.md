# Ver.0.3 그림 제작·근거 대장

20개 SVG와 PNG를 제작하고 본문에 삽입하였다. SVG는 편집 원본이며 PNG는 Qt 렌더링 결과이다. 원본 사진은 수정하지 않고 V3/figures/assets에 사본을 보존했다. 그림 1은 동일 계층 CSCI 배치를 개선했고 2·6·7·8·12·15는 V2 도식을 보존했다. 그림 3·4·5·9·10·11·13·14·16·17·18·19·20은 신규 도식이다.

## 그림 1. 전체 시스템 운용 및 4개 CSCI 책임 구성도

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_01_system_cscis.svg) / [PNG](figures/fig_01_system_cscis.png)
- 관련 단위: CSU-05-01 / D-VTOL-PATH-001, CSU-05-02 / D-VTOL-PATH-002, CSU-05-03 / D-VTOL-PATH-003, CSU-05-04 / D-VTOL-PATH-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004, CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: 네 개 CSCI는 동일한 시스템 계층에서 책임을 분담한다. Mission Computer는 CSCI-01의 자율비행 기능이며 외부 GMS와 구별된다. CSCI-04에는 확인되지 않은 비행명령 연결을 부여하지 않았다.




- 유형: 운용개념도. 목적: Mission Computer 와 외부 GMS 의 경계 명확화.
- 구성요소/흐름: 사용자 → ROI·START → CSCI-01 → 항공기; 기체 상태 → CSCI-02/03. CSCI-04는 책임 분류만 표시하고 직접 제어 연결을 추가하지 않는다.
- 근거: `scripts/manager.py`, `ros2_ws/src/vtol_mission/src/ros/mission_node.cpp`, `ROS2_AUTONOMOUS_FLIGHT_REPORT.md`.
- 연결: CSC-05~09. 외부 CSCI 내부 알고리즘은 그리지 않는다.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 2. CSCI-01의 9개 CSC 및 실행환경 구조도

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_02_csci01_architecture.svg) / [PNG](figures/fig_02_csci01_architecture.png)
- 관련 단위: CSU-01-01 / D-VTOL-MC-001, CSU-01-02 / D-VTOL-MC-002, CSU-01-03 / D-VTOL-MC-003, CSU-01-04 / D-VTOL-MC-004, CSU-02-01 / D-VTOL-FW-001, CSU-02-02 / D-VTOL-FW-002, CSU-02-03 / D-VTOL-FW-003, CSU-02-04 / D-VTOL-FW-004, CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004, CSU-05-01 / D-VTOL-PATH-001, CSU-05-02 / D-VTOL-PATH-002, CSU-05-03 / D-VTOL-PATH-003, CSU-05-04 / D-VTOL-PATH-004, CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004, CSU-08-01 / D-VTOL-AUTH-001, CSU-08-02 / D-VTOL-AUTH-002, CSU-08-03 / D-VTOL-AUTH-003, CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: CSC는 논리적 책임 단위이며 반드시 독립 프로세스와 일치하지 않는다. 경로와 모드 요청은 ROS2에서 생성하고, 실제 모드 전환과 구동기 출력은 Simulink에서 수행한다.




- 유형: 계층·배치 블록도. 목적: 논리 CSC 와 실제 파일의 다대다 대응 설명.
- 구성요소: main.slx, MissionNode/Supervisor, planner library, Relay/Gateway, GCS 임무 어댑터, Gazebo.
- 흐름: ROI→계획→유도/모드요청→command10→모델→actuator; raw27→Supervisor 로 피드백.
- 근거: main.slx system_root.xml, vtol_mission/src/ros/mission_node.cpp, scripts/manager.py. 연결: CSC-01~09.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 3. ROI 계산에서 START와 착륙 완료까지의 시퀀스

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_03_mission_sequence.svg) / [PNG](figures/fig_03_mission_sequence.png)
- 관련 단위: CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-05-01 / D-VTOL-PATH-001, CSU-05-02 / D-VTOL-PATH-002, CSU-05-03 / D-VTOL-PATH-003, CSU-05-04 / D-VTOL-PATH-004, CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004, CSU-08-01 / D-VTOL-AUTH-001, CSU-08-02 / D-VTOL-AUTH-002, CSU-08-03 / D-VTOL-AUTH-003, CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: Planner와 Supervisor는 MissionNode가 사용하는 내부 구현체이다. 서비스 응답, 명령 전달 및 raw27의 실제 모드 관측을 분리하여 표시하였다. 착륙 종료에는 사용자 접촉 확인이 포함된다.



- 유형: 시퀀스/타이밍도. 목적: 비동기 계산, service ACK, 실제 mode 관측 분리.
- 구성: 사용자, GCS, planner, Supervisor, Relay, Simulink, Gazebo.
- 흐름: Preview/APPLY→plan snapshot→START→prepare/source→command10→raw27→착륙 확인→정지.
- 근거: recon_interface.cpp, live_sequence.cpp, command_interface_node.py, chart_637/648/660. 연결: CSC-05~09 및 CSC-03.


- 권장 편집: 가로 A4 또는 전면 너비 배치.

## 그림 4. 외부 센서·구동기·GMS·Payload 연동도

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_04_external_interfaces.svg) / [PNG](figures/fig_04_external_interfaces.png)
- 관련 단위: CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004, CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: Gazebo 센서 상태는 Bridge를 거쳐 비행제어와 임무 운용에 사용되며, 구동기 명령은 반대 방향으로 전달된다. GMS와 임무장비에는 각각 정의된 상태 인터페이스를 사용한다.



- 유형: 데이터 흐름도. 목적: 비행제어와 외부 장비의 경계 명시.
- 구성: Gazebo 센서/기체, bridge, CSCI-01, payload, 외부 GMS, 조이스틱.
- 흐름: odom/IMU/airspeed/joints→상태; motor/tilt/surface→Gazebo; 상태→GMS/payload.
- 근거: config/tiltrotor_e2e_bridges.yaml, scripts/manager.py, main.slx VTOL Actuator Interface. 연결: CSC-04/09, IE 계열.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 5. CSCI-01 내부 Topic·Service·Bus 연결도

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_05_topics_services_buses.svg) / [PNG](figures/fig_05_topics_services_buses.png)
- 관련 단위: CSU-01-01 / D-VTOL-MC-001, CSU-01-02 / D-VTOL-MC-002, CSU-01-03 / D-VTOL-MC-003, CSU-01-04 / D-VTOL-MC-004, CSU-02-01 / D-VTOL-FW-001, CSU-02-02 / D-VTOL-FW-002, CSU-02-03 / D-VTOL-FW-003, CSU-02-04 / D-VTOL-FW-004, CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004, CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004, CSU-08-01 / D-VTOL-AUTH-001, CSU-08-02 / D-VTOL-AUTH-002, CSU-08-03 / D-VTOL-AUTH-003, CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: command10은 목표와 운용 명령을, raw27은 기체 상태와 실제 모드를 전달한다. Source Service는 별도의 요청·응답 계약이며 MCCommandBus, FWCommandBus 및 ActuatorCommandBus는 모델 내부 신호 계약이다.



- 유형: 내부 인터페이스 구성도. 목적: command/telemetry/source 와 control Bus 연결.
- 구성: planner/Supervisor/Relay/Gateway/model source selector/MC/FW/mixer.
- 흐름: 계획→유도→command10→Bus; 모드 및 상태→raw27→FSM; source service 는 별도 요청/응답.
- 근거: mission_node.cpp, recon_interface.cpp, main.slx system_2337.xml 및 param.sldd. 연결: CSC-01~09, II 계열.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 6. MC 위치·속도·자세·각속도 제어 신호 흐름

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_06_mc_controller.svg) / [PNG](figures/fig_06_mc_controller.png)
- 관련 단위: CSU-01-01 / D-VTOL-MC-001, CSU-01-02 / D-VTOL-MC-002, CSU-01-03 / D-VTOL-MC-003, CSU-01-04 / D-VTOL-MC-004, CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/35_Multicopter_Controller_Overview.png`
- 본문 설명: 위치·속도·자세·각속도의 계층별 피드백과 목표 신호를 구분하였다. 제어 출력의 제한, Gate 및 Reset은 현행 모델의 역할을 유지하며, 실제 구현 화면은 하단 참고 패널에 수록하였다.




- 유형: 제어 블록도. 목적: 직렬 제어계층과 gate/anti-windup 경로 설명.
- 구성: 위치 rate limiter, 위치 P, 속도 PID, thrust saturation, quaternion error, rate PID, allocator.
- 흐름: MCCommandBus 와 EstimatedStatesBus→목표/오차→추력·모멘트; saturation residual→적분기.
- 근거: main.slx system_173/188/191/192/193/194.xml. 연결: CSU-01-01~04, CSC-04.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 7. FW Va·고도·L1 입력에서 추력·자세까지의 구조

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_07_fw_controller.svg) / [PNG](figures/fig_07_fw_controller.png)
- 관련 단위: CSU-02-01 / D-VTOL-FW-001, CSU-02-02 / D-VTOL-FW-002, CSU-02-03 / D-VTOL-FW-003, CSU-02-04 / D-VTOL-FW-004, CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/27_Fixed_Wing_Controller_Overview.png`
- 본문 설명: Va 경로는 추력을, 고도와 상승률 경로는 Pitch 목표를, L1/Eta 경로는 Roll 목표를 생성한다. 자세와 각속도 제어의 출력은 Control Allocation 및 모드별 Mixing으로 연결된다.




- 유형: 제어 블록도. 목적: Va/Vg 및 h/L1/eta 의 역할 분리.
- 요소: Airspeed PI, 고도 P, climb PI 와 asin feedforward, L1 roll, attitude/rate, allocator.
- 흐름: FWCommandBus→추력/roll/pitch→모멘트→surface/motor; feedback→각 계층.
- 근거: system_682/1474/1512/1618/1624.xml, chart_236/246. 연결: CSC-02 및 CSC-04.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 8. 실제 비행모드 Stateflow 전이도

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_08_vtol_stateflow.svg) / [PNG](figures/fig_08_vtol_stateflow.png)
- 관련 단위: CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/13_VTOL_Flight_Mode_State_Machine.png`
- 본문 설명: 상위 여섯 Flight Mode와 천이 내부 Phase는 서로 다른 계층이다. 번호가 붙은 상위 전이 조건은 표 16과 대응하며, 정천이 AbortReturn은 내부 Phase로 구분한다.




- 유형: 상태전이도. 목적: 요청과 Guard 및완료신호의역할구분.
- 요소: EngineOff/Idle/MCMode/FWTransition/FWMode/MCTransition.
- 흐름: chart_158 의전이 label 그대로표시; abortcomplete 는 MC 로복귀.
- 근거: main.slx chart_158.xml 및 system_param. 연결: CSU-03-01, D-VTOL-TRN-001.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 9. MC→FW 정천이 실행 과정

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_09_forward_transition.svg) / [PNG](figures/fig_09_forward_transition.png)
- 관련 단위: CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/23_Forward_Transition_State_Machine.png`
- 본문 설명: 전방 요청과 Entry Guard 이후 AccelHold, TiltSweep, Complete 순으로 진행한다. AbortReturn과 AbortComplete는 실제 모델에 존재하는 복귀 분기이며 실제 FWMode 관측 후 ROS2가 다음 단계를 진행한다.



- 유형: 흐름/타이밍도. 목적: MC 수직이륙후 FW 진입까지공간·시간관계설명.
- 요소: ROS2PREPARE, REQUEST_FW, EntryGuard, AccelHold, TiltSweep, Complete/AbortReturn.
- 흐름: 모드피드백과 tilt/Va/고도 손실→phase→motor/controllerpolicy.
- 근거: chart_196/257/309/324 및 live_sequence.cpp, supervisor_flight.cpp. 연결: CSU-03-02/04, CSC-07.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 10. FW→MC 역천이 및 MC 안정화 과정

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_10_back_transition.svg) / [PNG](figures/fig_10_back_transition.png)
- 관련 단위: CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/24_Back_Transition_State_Machine.png`
- 본문 설명: Simulink의 DecelHold, TiltSweep, MotorBlend와 ROS2의 MC 안정화 단계를 구분하였다. 역천이 완료 모드 피드백을 확인한 뒤 Home 접근을 진행한다.



- 유형: 타이밍/상태흐름도. 목적: reserve300m 와실제 mode/phase 관측의관계.
- 요소: FW_RETURN, BACK_TRANSITION_PREPARE, DecelHold/TiltSweep/MotorBlend, MC_STABILIZE_AFTER_BACK.
- 흐름: Va20 회복→Guard→역천이→MC 속도안정→Home 접근.
- 근거: chart_209/286, system_param.transition.back, supervisor_flight.cpp. 연결: CSU-03-03/04, CSU-07-02/03.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 11. Actuator Allocation & Mixing

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_11_actuator_mixing.svg) / [PNG](figures/fig_11_actuator_mixing.png)
- 관련 단위: CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/25_VTOL_Actuator_Command_Mixing.png`
- 본문 설명: MC와 FW의 Control Allocation 결과는 모드·천이 정책에 따라 모터 속도, 틸트 및 제어면 명령으로 선택·혼합된다. 모델의 1-based 채널과 Gazebo의 0-based motorNumber를 구분하여 실제 로터 배치를 표시하였다.



- 유형: 블록도. 목적: 모터순서와 mode 별선택을명확화.
- 요소: MCallocator, FWallocator, spool, MotorPolicy, TiltPolicy, SurfacePolicy, ROS 출력.
- 흐름: 추력·모멘트→각 allocator→mode 별혼합→joint/motorbridge.
- 근거: system_194/651/963/2017/1659.xml, chart_401/410/417/438. 연결: CSU-04-01~04.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 12. 직사각형 입력과 후보 경로 생성 구조

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_12_path_generation.svg) / [PNG](figures/fig_12_path_generation.png)
- 관련 단위: CSU-05-01 / D-VTOL-PATH-001, CSU-05-02 / D-VTOL-PATH-002, CSU-05-03 / D-VTOL-PATH-003, CSU-05-04 / D-VTOL-PATH-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: 반경 후보 100/95/90/85/81 m별 경로와 진입·복귀 조건을 평가한다. 선택 기준은 평가 가능한 후보의 예상 임무시간이며 전역 최적해 또는 완전 촬영 Coverage를 의미하지 않는다.




- 유형: 처리흐름도. 목적: 하나의입력에서제약검사와시간비교까지표시.
- 요소: 관측원점, rectangle, terrain, 반경 5 종×entry3×return3, geometry/altitude/speed 검사.
- 흐름: 입력검증→후보계산→부적합이유기록→최소추정시간선택→snapshot.
- 근거: recon_config.cpp, coverage.cpp, config/mission.json. 연결: CSU-05-01~03.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 13. RoutePoint·Lane·Segment Cursor와 경로 갱신

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_13_route_cursor.svg) / [PNG](figures/fig_13_route_cursor.png)
- 관련 단위: CSU-05-01 / D-VTOL-PATH-001, CSU-05-02 / D-VTOL-PATH-002, CSU-05-03 / D-VTOL-PATH-003, CSU-05-04 / D-VTOL-PATH-004, CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: Cursor는 현재 Segment의 통과 조건과 진행 방향을 바탕으로 순차 증가한다. 기체가 다른 평행 Lane에 가까워졌다는 이유만으로 해당 Lane을 임의 선택하지 않는다.



- 유형: 자료구조/경로개념도. 목적: 평행 lane 간잘못된최근접점전환방지.
- 요소: world/heading/scan/lane, 현재 segment, endpointplane, lookahead, returnroute.
- 흐름: 순차 segment 검사→전방 target→remaining→phase 판정.
- 근거: coverage.hpp/coverage.cpp, supervisor_recon.cpp. 연결: CSU-05-02, CSU-06-02.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 14. MC Home 접근 및 복귀 유도

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_14_mc_home_approach.svg) / [PNG](figures/fig_14_mc_home_approach.png)
- 관련 단위: CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: 식 (23)에 따라 현재 상태에서 수평 목표를 제한된 거리만큼 전진시키고 고도 목표를 함께 갱신한다. 지형 하한과 추종오차 Gate를 적용하며 Home 안정화 후 착륙 및 사용자 접촉 확인으로 이어진다.



- 유형: 측면/평면유도개념도. 목적: terrainfloor 와현재 고도분리.
- 요소: 현재 hold, Home, corridorfloor, XY 진행 gate, Zslew, landing 전환.
- 흐름: manual 복귀또는역천이안정→동시 XY/Z 접근→Home 고정하강.
- 근거: supervisor_flight.cpp, recon.cpp. 연결: CSU-06-03, CSU-07-03.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 15. FW L1·Eta의 기하와 고도·속도 Profile

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_15_l1_guidance.svg) / [PNG](figures/fig_15_l1_guidance.png)
- 관련 단위: CSU-02-01 / D-VTOL-FW-001, CSU-02-02 / D-VTOL-FW-002, CSU-02-03 / D-VTOL-FW-003, CSU-02-04 / D-VTOL-FW-004, CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: Lookahead는 경로를 따라 전방 목표점을 찾는 설정거리이며 실제 L1은 기체와 해당 목표점 사이의 수평거리이다. Eta는 목표 방위와 실제 지상 Course의 차이다. 하단 속도·고도 Profile은 실측 결과가 아닌 형상 설명이다.




- 유형: 평면기하/거리축 profile 도. 목적: L1 과경로 lookahead 의차이설명.
- 요소: a, b, p, p_perp, q, groundcourse, eta,90m 경로거리, Va16/20, World 고도와 terrain.
- 흐름: 현재 segment→target→L1/eta; progress→previewz/속도→slew→command.
- 근거: coverage.cpp route_guidance, recon.cpp, supervisor_recon.cpp. 연결: CSU-06-02/04.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 16. Mission FSM과 실제 Flight Mode 관계

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_16_mission_flight_modes.svg) / [PNG](figures/fig_16_mission_flight_modes.png)
- 관련 단위: CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: 상위 임무 단계는 필요한 목표와 모드를 요청한다. 하위 Flight Mode의 실제 관측 결과가 다음 임무 단계의 진행 조건으로 사용되므로 요청 전송만으로 천이 완료를 선언하지 않는다.



- 유형: 계층상태도. 목적: 임무 phase 와기체 mode 의구분.
- 요소: 위단계, 수동분기, RTH 분기, 실패분기, 접촉확인.
- 흐름: phase 가 mode 요청→model 관측후진행; scan 완료와 E2E 완료분리.
- 근거: core.hpp, supervisor_flight.cpp, supervisor_recon.cpp, live_sequence.cpp. 연결: CSU-07-01~04.


- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.

## 그림 17. 자동·수동 제어권 전환

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_17_control_authority.svg) / [PNG](figures/fig_17_control_authority.png)
- 관련 단위: CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004, CSU-08-01 / D-VTOL-AUTH-001, CSU-08-02 / D-VTOL-AUTH-002, CSU-08-03 / D-VTOL-AUTH-003
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/09_Control_Authority_and_Command_Selection.png`
- 본문 설명: Joystick과 Mission Computer의 목표는 ControlAuthorityManager의 선택에 따라 제어기로 전달된다. 수동 개입 후 자동 복귀는 RTH 절차로 연결되며 raw27에 없는 active_source 필드를 추가하지 않는다.



- 유형: 제어흐름도. 목적: source 초기값/missionready/transitionlock 표시.
- 요소: joystick, missiondecoder, recent, sourceSetBool, ControlAuthorityManager, MC/FWselector.
- 흐름: 유효프레임→ready; source 요청→lock 검사→선택; modeguard 는후속계층.
- 근거: main.slx chart_597/626/637/648/660 및 mission_node.cpp. 연결: CSU-08-01~03.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 18. ROS2 노드·Topic·Service 구성

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_18_ros2_graph.svg) / [PNG](figures/fig_18_ros2_graph.png)
- 관련 단위: CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: Runtime 노드명과 명령·상태 흐름을 표시하였다. MissionNode는 경로계획과 Supervisor를 포함하며 명령 Relay 및 Telemetry Gateway와 역할을 나눈다. Source Service는 Topic과 별도의 요청·응답 경로이다.



- 유형: 노드연결도. 목적:실행파일명과 runtime 노드명의차이명확화.
- 구성: mission_supervisor_node, mission_command_interface, telemetry_gateway, GCS, bridge 와모델.
- 흐름: command_input→command; raw27→Supervisor/Gateway; sourcewrapper→modelservice; plan/status→GUI.
- 근거: mission_node.cpp, command_interface_node.py, telemetry_gateway_node.py, scripts/manager.py. 연결: CSC-09 및 II 계열.


- 권장 편집: 가로 A4 또는 전면 너비 배치.

## 그림 19. Telemetry 데이터 흐름

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_19_telemetry_flow.svg) / [PNG](figures/fig_19_telemetry_flow.png)
- 관련 단위: CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: `/home/lab/VTOL_Project_Fianl/picture/17_Ground_Monitoring_Telemetry.png`; `/home/lab/VTOL_Project_Fianl/picture/18_Mission_Computer_Telemetry.png`
- 본문 설명: Mission Computer용 raw27과 GMS용 유효 길이 12의 배열은 각각의 Builder에서 생성된다. Gateway의 GUI 상태 변환과 GMS UDP 직렬화를 서로 다른 데이터 흐름으로 표시하였다.



- 유형: 데이터흐름도. 목적:원본필드와재구성/미제공필드구분.
- 요소:modelbuilder, raw27, Supervisor, Gateway, legacyarrays, GMSUDP.
- 흐름: 유효길이/finite/enum 검사→원본보존/단위변환→소비자.
- 근거:chart_477, telemetry_gateway_node.py, tiltrotor_telemetry_receiver. 연결: CSU-09-02/03, IE-0003.


- 권장 편집: 구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.

## 그림 20. Gazebo E2E 통합 검증 및 근거 연결

- 상태: 제작 완료 / 본문 삽입 완료
- 파일: [SVG](figures/fig_20_e2e_evidence.svg) / [PNG](figures/fig_20_e2e_evidence.png)
- 관련 단위: CSU-01-01 / D-VTOL-MC-001, CSU-01-02 / D-VTOL-MC-002, CSU-01-03 / D-VTOL-MC-003, CSU-01-04 / D-VTOL-MC-004, CSU-02-01 / D-VTOL-FW-001, CSU-02-02 / D-VTOL-FW-002, CSU-02-03 / D-VTOL-FW-003, CSU-02-04 / D-VTOL-FW-004, CSU-03-01 / D-VTOL-TRN-001, CSU-03-02 / D-VTOL-TRN-002, CSU-03-03 / D-VTOL-TRN-003, CSU-03-04 / D-VTOL-TRN-004, CSU-04-01 / D-VTOL-ACT-001, CSU-04-02 / D-VTOL-ACT-002, CSU-04-03 / D-VTOL-ACT-003, CSU-04-04 / D-VTOL-ACT-004, CSU-05-01 / D-VTOL-PATH-001, CSU-05-02 / D-VTOL-PATH-002, CSU-05-03 / D-VTOL-PATH-003, CSU-05-04 / D-VTOL-PATH-004, CSU-06-01 / D-VTOL-GUID-001, CSU-06-02 / D-VTOL-GUID-002, CSU-06-03 / D-VTOL-GUID-003, CSU-06-04 / D-VTOL-GUID-004, CSU-07-01 / D-VTOL-MSN-001, CSU-07-02 / D-VTOL-MSN-002, CSU-07-03 / D-VTOL-MSN-003, CSU-07-04 / D-VTOL-MSN-004, CSU-08-01 / D-VTOL-AUTH-001, CSU-08-02 / D-VTOL-AUTH-002, CSU-08-03 / D-VTOL-AUTH-003, CSU-09-01 / D-VTOL-COMM-001, CSU-09-02 / D-VTOL-COMM-002, CSU-09-03 / D-VTOL-COMM-003, CSU-09-04 / D-VTOL-COMM-004
- 실제 사용 이미지: 없음; 소스·모델 기반 벡터 도식
- 본문 설명: 기존 로그의 관측 결과(EV-TEST)와 프로젝트 담당자의 최종 완료 확인(EV-OWNER)을 별도로 연결하였다. 이 그림은 검증 구성과 자료의 관계를 나타내며 새로운 시험이나 합성된 Gazebo 시험 화면을 나타내지 않는다.



- 유형: 시험 구성/자료 흐름도. 목적: 현재 배포 형상과 과거 실험 증거 구분.
- 요소: O 시험 실행 환경, 원본 관측, analysis JSON, 결과 문서, F 소스 비교, SDD 추적표.
- 흐름: 시험기록→조건·종료상태 확인→설계 관련 항목 연결. 최종 운용 완료는 담당자 확인 근거로 별도 연결한다.
- 근거: O/logs/20261108_163421/rectangle_live_analysis.json, O/logs/20261108_170840/auto_rth_live_analysis.json, SOURCE_INVENTORY.md.
- 연결: CSC-01~09 통합 근거. 그림이 현재 형상의 새로운 시험 완료를 의미하지 않는다.


## 제작·가독성 기준

흰 배경, 동일 글꼴 계열, 기능별 연한 채움색과 데이터 방향 화살표를 사용하였다. 그림 8의 번호는 해당 전이 조건과 연결하는 도식 내부 표식이다. 그림 15의 Profile은 실제 로그 그래프가 아닌 개념도이다. 그림 6의 점선은 피드백, 실선은 목표·출력 경로이다. A4 최종 삽입 크기는 후속 편집에서 확정한다.

- 권장 편집: A4 본문 너비 160~170 mm 기준으로 배치.
