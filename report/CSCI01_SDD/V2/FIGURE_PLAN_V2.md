# Ver.0.2 그림 제작 및 근거 계획

전체 20개 번호 유지. SVG 7개는 직접 제작한 벡터 원본이며 같은 이름의 PNG는 Qt SVG 렌더링 결과이다. Mermaid로 손실 변환하지 않고 SVG를 편집 원본으로 제공한다. 13개는 제작 예정이다.

## 그림 1. 전체 시스템 운용 및 4개 CSCI 책임 구성도

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_01_system_cscis.svg) · [PNG](figures/fig_01_system_cscis.png)

- 유형: 운용개념도. 목적: Mission Computer 와 외부 GMS 의 경계 명확화.
- 구성요소/흐름: 사용자 → ROI·START → CSCI-01 → 항공기; 기체 상태 → CSCI-02/03. CSCI-04는 책임 분류만 표시하고 직접 제어 연결을 추가하지 않는다.
- 근거: `scripts/manager.py`, `ros2_ws/src/vtol_mission/src/ros/mission_node.cpp`, `ROS2_AUTONOMOUS_FLIGHT_REPORT.md`.
- 연결: CSC-05~09. 외부 CSCI 내부 알고리즘은 그리지 않는다.


## 그림 2. CSCI-01의 9개 CSC 및 실행환경 구조도

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_02_csci01_architecture.svg) · [PNG](figures/fig_02_csci01_architecture.png)

- 유형: 계층·배치 블록도. 목적: 논리 CSC 와 실제 파일의 다대다 대응 설명.
- 구성요소: main.slx, MissionNode/Supervisor, planner library, Relay/Gateway, GCS 임무 어댑터, Gazebo.
- 흐름: ROI→계획→유도/모드요청→command10→모델→actuator; raw27→Supervisor 로 피드백.
- 근거: main.slx system_root.xml, vtol_mission/src/ros/mission_node.cpp, scripts/manager.py. 연결: CSC-01~09.


## 그림 3. ROI 계산에서 START 와 착륙 완료까지의 시퀀스

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 시퀀스/타이밍도. 목적: 비동기 계산, service ACK, 실제 mode 관측 분리.
- 구성: 사용자, GCS, planner, Supervisor, Relay, Simulink, Gazebo.
- 흐름: Preview/APPLY→plan snapshot→START→prepare/source→command10→raw27→착륙 확인→정지.
- 근거: recon_interface.cpp, live_sequence.cpp, command_interface_node.py, chart_637/648/660. 연결: CSC-05~09 및 CSC-03.


## 그림 4. 외부 센서·구동기·GMS·payload 연동도

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 데이터 흐름도. 목적: 비행제어와 외부 장비의 경계 명시.
- 구성: Gazebo 센서/기체, bridge, CSCI-01, payload, 외부 GMS, 조이스틱.
- 흐름: odom/IMU/airspeed/joints→상태; motor/tilt/surface→Gazebo; 상태→GMS/payload.
- 근거: config/tiltrotor_e2e_bridges.yaml, scripts/manager.py, main.slx VTOL Actuator Interface. 연결: CSC-04/09, IE 계열.


## 그림 5. CSCI-01 내부 Topic·Service·Bus 연결도

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 내부 인터페이스 구성도. 목적: command/telemetry/source 와 control Bus 연결.
- 구성: planner/Supervisor/Relay/Gateway/model source selector/MC/FW/mixer.
- 흐름: 계획→유도→command10→Bus; 모드 및 상태→raw27→FSM; source service 는 별도 요청/응답.
- 근거: mission_node.cpp, recon_interface.cpp, main.slx system_2337.xml 및 param.sldd. 연결: CSC-01~09, II 계열.


## 그림 6. MC 위치·속도·자세·각속도 제어 신호 흐름

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_06_mc_controller.svg) · [PNG](figures/fig_06_mc_controller.png)

- 유형: 제어 블록도. 목적: 직렬 제어계층과 gate/anti-windup 경로 설명.
- 구성: 위치 rate limiter, 위치 P, 속도 PID, thrust saturation, quaternion error, rate PID, allocator.
- 흐름: MCCommandBus 와 EstimatedStatesBus→목표/오차→추력·모멘트; saturation residual→적분기.
- 근거: main.slx system_173/188/191/192/193/194.xml. 연결: CSU-01-01~04, CSC-04.


## 그림 7. FW Va·고도·L1 입력에서 추력·자세까지의 구조

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_07_fw_controller.svg) · [PNG](figures/fig_07_fw_controller.png)

- 유형: 제어 블록도. 목적: Va/Vg 및 h/L1/eta 의 역할 분리.
- 요소: Airspeed PI, 고도 P, climb PI 와 asin feedforward, L1 roll, attitude/rate, allocator.
- 흐름: FWCommandBus→추력/roll/pitch→모멘트→surface/motor; feedback→각 계층.
- 근거: system_682/1474/1512/1618/1624.xml, chart_236/246. 연결: CSC-02 및 CSC-04.


## 그림 8. 실제 비행모드 Stateflow 전이도

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_08_vtol_stateflow.svg) · [PNG](figures/fig_08_vtol_stateflow.png)

- 유형: 상태전이도. 목적: 요청과 Guard 및완료신호의역할구분.
- 요소: EngineOff/Idle/MCMode/FWTransition/FWMode/MCTransition.
- 흐름: chart_158 의전이 label 그대로표시; abortcomplete 는 MC 로복귀.
- 근거: main.slx chart_158.xml 및 system_param. 연결: CSU-03-01, D-VTOL-TRN-001.


## 그림 9. 전방 천이의 Guard·phase·정책 실행 흐름

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 흐름/타이밍도. 목적: MC 수직이륙후 FW 진입까지공간·시간관계설명.
- 요소: ROS2PREPARE, REQUEST_FW, EntryGuard, AccelHold, TiltSweep, Complete/AbortReturn.
- 흐름: 모드피드백과 tilt/Va/고도 손실→phase→motor/controllerpolicy.
- 근거: chart_196/257/309/324 및 live_sequence.cpp, supervisor_flight.cpp. 연결: CSU-03-02/04, CSC-07.


## 그림 10. 역천이·감속·MC 안정화의 분리된 타이밍

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 타이밍/상태흐름도. 목적: reserve300m 와실제 mode/phase 관측의관계.
- 요소: FW_RETURN, BACK_TRANSITION_PREPARE, DecelHold/TiltSweep/MotorBlend, MC_STABILIZE_AFTER_BACK.
- 흐름: Va20 회복→Guard→역천이→MC 속도안정→Home 접근.
- 근거: chart_209/286, system_param.transition.back, supervisor_flight.cpp. 연결: CSU-03-03/04, CSU-07-02/03.


## 그림 11. 모터·틸트·제어면 allocation 과 mixing

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 블록도. 목적: 모터순서와 mode 별선택을명확화.
- 요소: MCallocator, FWallocator, spool, MotorPolicy, TiltPolicy, SurfacePolicy, ROS 출력.
- 흐름: 추력·모멘트→각 allocator→mode 별혼합→joint/motorbridge.
- 근거: system_194/651/963/2017/1659.xml, chart_401/410/417/438. 연결: CSU-04-01~04.


## 그림 12. 직사각형 입력과 후보 경로 생성 구조

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_12_path_generation.svg) · [PNG](figures/fig_12_path_generation.png)

- 유형: 처리흐름도. 목적: 하나의입력에서제약검사와시간비교까지표시.
- 요소: 관측원점, rectangle, terrain, 반경 5 종×entry3×return3, geometry/altitude/speed 검사.
- 흐름: 입력검증→후보계산→부적합이유기록→최소추정시간선택→snapshot.
- 근거: recon_config.cpp, coverage.cpp, config/mission.json. 연결: CSU-05-01~03.


## 그림 13. RoutePoint·lane·segment cursor 와 경로 갱신

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 자료구조/경로개념도. 목적: 평행 lane 간잘못된최근접점전환방지.
- 요소: world/heading/scan/lane, 현재 segment, endpointplane, lookahead, returnroute.
- 흐름: 순차 segment 검사→전방 target→remaining→phase 판정.
- 근거: coverage.hpp/coverage.cpp, supervisor_recon.cpp. 연결: CSU-05-02, CSU-06-02.


## 그림 14. MC 현재 위치 포착과 대각선 Home 접근

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 측면/평면유도개념도. 목적: terrainfloor 와현재 고도분리.
- 요소: 현재 hold, Home, corridorfloor, XY 진행 gate, Zslew, landing 전환.
- 흐름: manual 복귀또는역천이안정→동시 XY/Z 접근→Home 고정하강.
- 근거: supervisor_flight.cpp, recon.cpp. 연결: CSU-06-03, CSU-07-03.


## 그림 15. FW L1·Eta의 기하와 고도·속도 Profile

- 상태: 제작 완료 / 본문 삽입 완료
- 벡터: [SVG](figures/fig_15_l1_guidance.svg) · [PNG](figures/fig_15_l1_guidance.png)

- 유형: 평면기하/거리축 profile 도. 목적: L1 과경로 lookahead 의차이설명.
- 요소: a, b, p, p_perp, q, groundcourse, eta,90m 경로거리, Va16/20, World 고도와 terrain.
- 흐름: 현재 segment→target→L1/eta; progress→previewz/속도→slew→command.
- 근거: coverage.cpp route_guidance, recon.cpp, supervisor_recon.cpp. 연결: CSU-06-02/04.


## 그림 16. Mission FSM 과 실제 flight mode 의 이중 상태도

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 계층상태도. 목적: 임무 phase 와기체 mode 의구분.
- 요소: 위단계, 수동분기, RTH 분기, 실패분기, 접촉확인.
- 흐름: phase 가 mode 요청→model 관측후진행; scan 완료와 E2E 완료분리.
- 근거: core.hpp, supervisor_flight.cpp, supervisor_recon.cpp, live_sequence.cpp. 연결: CSU-07-01~04.


## 그림 17. 자동·수동 source 선택과 command 검증

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 제어흐름도. 목적: source 초기값/missionready/transitionlock 표시.
- 요소: joystick, missiondecoder, recent, sourceSetBool, ControlAuthorityManager, MC/FWselector.
- 흐름: 유효프레임→ready; source 요청→lock 검사→선택; modeguard 는후속계층.
- 근거: main.slx chart_597/626/637/648/660 및 mission_node.cpp. 연결: CSU-08-01~03.


## 그림 18. ROS2 노드·Topic·Service 실행 구성

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 노드연결도. 목적:실행파일명과 runtime 노드명의차이명확화.
- 구성: mission_supervisor_node, mission_command_interface, telemetry_gateway, GCS, bridge 와모델.
- 흐름: command_input→command; raw27→Supervisor/Gateway; sourcewrapper→modelservice; plan/status→GUI.
- 근거: mission_node.cpp, command_interface_node.py, telemetry_gateway_node.py, scripts/manager.py. 연결: CSC-09 및 II 계열.


## 그림 19. raw27 과 GUI·GMS Telemetry 분기 흐름

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 데이터흐름도. 목적:원본필드와재구성/미제공필드구분.
- 요소:modelbuilder, raw27, Supervisor, Gateway, legacyarrays, GMSUDP.
- 흐름: 유효길이/finite/enum 검사→원본보존/단위변환→소비자.
- 근거:chart_477, telemetry_gateway_node.py, tiltrotor_telemetry_receiver. 연결: CSU-09-02/03, IE-0003.


## 그림 20. 기존 Gazebo E2E 시험과 설계 근거 추적 구성

- 상태: 제작 예정 / 본문 예정 블록 유지

- 유형: 시험 구성/자료 흐름도. 목적: 현재 배포 형상과 과거 실험 증거 구분.
- 요소: O 시험 실행 환경, 원본 관측, analysis JSON, 결과 문서, F 소스 비교, SDD 추적표.
- 흐름: 시험기록→조건·종료상태 확인→설계 관련 항목 연결. 최종 운용 완료는 담당자 확인 근거로 별도 연결한다.
- 근거: O/logs/20261108_163421/rectangle_live_analysis.json, O/logs/20261108_170840/auto_rth_live_analysis.json, SOURCE_INVENTORY.md.
- 연결: CSC-01~09 통합 근거. 그림이 현재 형상의 새로운 시험 완료를 의미하지 않는다.


## 제작·가독성 기준

흰 배경, 동일 글꼴 계열, 기능별 연한 채움색과 데이터 방향 화살표를 사용하였다. 그림 8의 번호는 해당 전이 조건과 연결하는 도식 내부 표식이다. 그림 15의 Profile은 실제 로그 그래프가 아닌 개념도이다. 그림 6의 점선은 피드백, 실선은 목표·출력 경로이다. A4 최종 삽입 크기는 후속 편집에서 확정한다.
