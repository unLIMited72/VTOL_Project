# CSCI-01 Ver.0.3 근거 연결표

기준은 현재 배포본 F이다. 모든 CSU는 저장 소스/모델의 구현 확인이며 개별 단위시험 PASS를 뜻하지 않는다. O의 시험은 과거 형상 증거로 한정한다.


**CSC/CSU 구현 연결**

| CSC | CSU | 설계 ID | 함수/블록 | 책임 | F 상대경로 |
|---|---|---|---|---|---|
| CSC-01 | CSU-01-01 | D-VTOL-MC-001 | Position Controller for Multicopter / PositionSetpointRateLimiter | 위치 목표 제한·속도 목표 생성 | simulink/main.slx |
| CSC-01 | CSU-01-02 | D-VTOL-MC-002 | Velocity Controller for Multicopter / Acceleration to Thrust & Attitude | 속도 PID·축 gate·추력 방향과 포화 | simulink/main.slx |
| CSC-01 | CSU-01-03 | D-VTOL-MC-003 | Attitude Quaternion Controller / Quaternion Error Calculator | 자세 quaternion 오차와 rate 목표 | simulink/main.slx |
| CSC-01 | CSU-01-04 | D-VTOL-MC-004 | Attitude Controller for Multicopter / Rate PID | 각속도·모멘트 제어 | simulink/main.slx |
| CSC-02 | CSU-02-01 | D-VTOL-FW-001 | Airspeed Controller for Fixed Wing / Airspeed PI | Va 오차→가속도→추력 | simulink/main.slx |
| CSC-02 | CSU-02-02 | D-VTOL-FW-002 | Attitude Setpoint Generator for Fixed Wing / Climb Rate PI | 고도→상승률→pitch | simulink/main.slx |
| CSC-02 | CSU-02-03 | D-VTOL-FW-003 | L1_RollSP_FromEta | L1/Eta/Vg→roll 목표 | simulink/main.slx |
| CSC-02 | CSU-02-04 | D-VTOL-FW-004 | Attitude Controller for Fixed Wing / CoordinatedTurn_Rsp_Generator | 자세·rate·yaw 참조 | simulink/main.slx |
| CSC-03 | CSU-03-01 | D-VTOL-TRN-001 | VTOL Flight Mode Manager | 6모드 Guard 기반 전이 | simulink/main.slx |
| CSC-03 | CSU-03-02 | D-VTOL-TRN-002 | Forward Transition Manager / ForwardSweepReadyCondition | 전방 phase 및 완료·abort | simulink/main.slx |
| CSC-03 | CSU-03-03 | D-VTOL-TRN-003 | Back Transition Manager / BackTransitionEntryGuard | 역방향 phase 및 준비 | simulink/main.slx |
| CSC-03 | CSU-03-04 | D-VTOL-TRN-004 | Transition Manager / Control Flags Manager | tilt·Va·motor·surface·controller 정책 및 reset | simulink/main.slx |
| CSC-04 | CSU-04-01 | D-VTOL-ACT-001 | Control Allocation for Multicopter | 모멘트·추력→4모터 | simulink/main.slx |
| CSC-04 | CSU-04-02 | D-VTOL-ACT-002 | Control Allocation for Fixed Wing | 모멘트·추력→surface·전방모터 | simulink/main.slx |
| CSC-04 | CSU-04-03 | D-VTOL-ACT-003 | VTOL Actuator Mixer | 속도 혼합·spool·틸트·surface 선택 | simulink/main.slx |
| CSC-04 | CSU-04-04 | D-VTOL-ACT-004 | VTOL Actuator Interface | ROS actuator message 연결 | simulink/main.slx |
| CSC-05 | CSU-05-01 | D-VTOL-PATH-001 | plan_coverage / curvature_connector | rectangle/일반 경로 기하와 선회 연결 | ros2_ws/src/vtol_mission/src/core/coverage.cpp |
| CSC-05 | CSU-05-02 | D-VTOL-PATH-002 | prepare_recon_config | 45후보·경로 방향·시간 비교·snapshot | ros2_ws/src/vtol_mission/src/core/recon_config.cpp |
| CSC-05 | CSU-05-03 | D-VTOL-PATH-003 | altitude_profile / recon_reentry | 지형 고도 envelope·RTH 경로 재연결 | ros2_ws/src/vtol_mission/src/core/recon.cpp |
| CSC-05 | CSU-05-04 | D-VTOL-PATH-004 | recompute_coverage | 지형 cell의 가시 Footprint 합집합; 기본 비활성 | ros2_ws/src/vtol_mission/src/core/coverage.cpp |
| CSC-06 | CSU-06-01 | D-VTOL-GUID-001 | GeographicFrame / TerrainGrid | 좌표 변환·지형 보간 | ros2_ws/src/vtol_mission/src/core/terrain.cpp |
| CSC-06 | CSU-06-02 | D-VTOL-GUID-002 | route_guidance | cursor·투영·L1·Eta·완료 판단 | ros2_ws/src/vtol_mission/src/core/coverage.cpp |
| CSC-06 | CSU-06-03 | D-VTOL-GUID-003 | Supervisor MC_HOME_APPROACH 처리 | 현재 hold·지형 floor·MC 대각선 접근 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp |
| CSC-06 | CSU-06-04 | D-VTOL-GUID-004 | profile_target / route_speed_profile 호출 | FW 목표 고도·속도 preview·slew | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp |
| CSC-07 | CSU-07-01 | D-VTOL-MSN-001 | MissionNode live sequence | START·주기 실행·통신/권한 준비 | ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp |
| CSC-07 | CSU-07-02 | D-VTOL-MSN-002 | Supervisor 비행 FSM | 이륙·천이·안정화·모드 요청 | ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp |
| CSC-07 | CSU-07-03 | D-VTOL-MSN-003 | Supervisor 복귀·착륙 접근 분기 | Scan/Return·MC 접근, 착륙은 supervisor_flight.cpp 공유 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp |
| CSC-07 | CSU-07-04 | D-VTOL-MSN-004 | fail_recon_hold / 재진입 처리 | 수동·복귀·진행 보존·terrain 실패 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp |
| CSC-08 | CSU-08-01 | D-VTOL-AUTH-001 | ControlAuthorityManager / Manual Controller | source 선택·천이 잠금·수동 목표 | simulink/main.slx |
| CSC-08 | CSU-08-02 | D-VTOL-AUTH-002 | MissionCommandDecoder / ModeRequestManager / MissionCommandRecent | 명령 검증·ID·pending·freshness | simulink/main.slx |
| CSC-08 | CSU-08-03 | D-VTOL-AUTH-003 | MissionSetpointAdapter | MC/FW Bus 목표 변환 | simulink/main.slx |
| CSC-09 | CSU-09-01 | D-VTOL-COMM-001 | MissionNode / MissionCommandClient | Pub/Sub·source wrapper·prepare | ros2_ws/src/vtol_mission/src/ros/mission_node.cpp |
| CSC-09 | CSU-09-02 | D-VTOL-COMM-002 | MissionCommandInterfaceNode | command10 검증 Relay | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_interface_node.py |
| CSC-09 | CSU-09-03 | D-VTOL-COMM-003 | TelemetryGateway / decode | raw27 검증·GUI 상태 변환 | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py |
| CSC-09 | CSU-09-04 | D-VTOL-COMM-004 | run / launch / owned / stop | 프로세스 실행 의존성과 소유권 관리 | scripts/manager.py |


## 교차 책임

Supervisor와MissionNode는CSC-06/07/08/09에공유된다. 모델ControlAllocation은MC/FW폴더에있지만CSC-04로논리분류한다. GCS의임무입력adapter는CSC-05/09경계이며전체GMS를MissionComputer로분류하지않는다.

## 확인된 시험 자료


**과거 형상 시험 근거**

| 근거 ID(본 문서 부여) | 실제 기록 | 확인 범위 | 한계 |
|---|---|---|---|
| EV-TEST-001 | O/logs/20261108_163421/rectangle_live_analysis.json | COMPLETE/mode0, Home오차0.00365712045m | 현재 main.slx 해시 재검증 아님 |
| EV-TEST-002 | O/logs/20261108_170840/auto_rth_live_analysis.json | 자동 RTH 후 COMPLETE/mode0, 오차0.00421420372m | 요청은 FW_ENTRY connector에서 관측 |
| EV-TEST-003 | O/logs/20261108_175034/manual_rth_live_analysis.json | MANUAL_PAUSED→FW_RETURN→TOUCHDOWN_CONFIRM | 마지막MC_HOME_APPROACH/mode2; EngineOff 미확인 |
| EV-TEST-004 | O/docs/mission_live_execution/FINAL_WORKSPACE_MIGRATION.md | 배포 이전 빌드·격리 검토 보고 | 이 작업에서 재실행하지 않음 |


## 전체 설계별 요구·검증 연결

| 설계 ID | CSU | F 구현 | 요구 연결 | 시험 근거 | 상태 |
|---|---|---|---|---|---|
| D-VTOL-MC-001 | CSU-01-01 | simulink/main.slx | R-VTOL-SFR-001 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MC-002 | CSU-01-02 | simulink/main.slx | R-VTOL-SFR-002 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MC-003 | CSU-01-03 | simulink/main.slx | R-VTOL-SFR-003 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MC-004 | CSU-01-04 | simulink/main.slx | R-VTOL-SFR-004 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-FW-001 | CSU-02-01 | simulink/main.slx | R-VTOL-SFR-005 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-FW-002 | CSU-02-02 | simulink/main.slx | R-VTOL-SFR-006 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-FW-003 | CSU-02-03 | simulink/main.slx | R-VTOL-SFR-007 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-FW-004 | CSU-02-04 | simulink/main.slx | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-TRN-001 | CSU-03-01 | simulink/main.slx | R-VTOL-SFR-008 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-TRN-002 | CSU-03-02 | simulink/main.slx | R-VTOL-SFR-009 | EV-TEST-001; abort 독립 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-TRN-003 | CSU-03-03 | simulink/main.slx | R-VTOL-SFR-010 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-TRN-004 | CSU-03-04 | simulink/main.slx | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-ACT-001 | CSU-04-01 | simulink/main.slx | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-ACT-002 | CSU-04-02 | simulink/main.slx | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-ACT-003 | CSU-04-03 | simulink/main.slx | R-VTOL-SFR-011 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-ACT-004 | CSU-04-04 | simulink/main.slx | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-PATH-001 | CSU-05-01 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | R-VTOL-SFR-012 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-PATH-002 | CSU-05-02 | ros2_ws/src/vtol_mission/src/core/recon_config.cpp | R-VTOL-SFR-013; R-VTOL-IDR-002 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-PATH-003 | CSU-05-03 | ros2_ws/src/vtol_mission/src/core/recon.cpp | R-VTOL-SSR-001 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-PATH-004 | CSU-05-04 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-GUID-001 | CSU-06-01 | ros2_ws/src/vtol_mission/src/core/terrain.cpp | R-VTOL-IDR-001 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-GUID-002 | CSU-06-02 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | R-VTOL-SFR-014 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-GUID-003 | CSU-06-03 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-019 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-GUID-004 | CSU-06-04 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-020 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MSN-001 | CSU-07-01 | ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp | R-VTOL-SFR-017 | EV-TEST-001/002 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MSN-002 | CSU-07-02 | ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MSN-003 | CSU-07-03 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-018 | EV-TEST-002 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-MSN-004 | CSU-07-04 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-015 | EV-TEST-003(부분) | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-AUTH-001 | CSU-08-01 | simulink/main.slx | R-VTOL-SFR-016 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-AUTH-002 | CSU-08-02 | simulink/main.slx | R-VTOL-SSR-002 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-AUTH-003 | CSU-08-03 | simulink/main.slx | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-COMM-001 | CSU-09-01 | ros2_ws/src/vtol_mission/src/ros/mission_node.cpp | R-VTOL-IEIR-002; R-VTOL-SSR-003 | EV-TEST-003(부분); 미정; 보안기능 구현 확인 아님 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-COMM-002 | CSU-09-02 | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_interface_node.py | R-VTOL-IEIR-001 | EV-TEST-001 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-COMM-003 | CSU-09-03 | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py | 상위 CSC 도출 요구에 포함 | 미정 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |
| D-VTOL-COMM-004 | CSU-09-04 | scripts/manager.py | R-VTOL-ECRR-001; R-VTOL-SQR-001 | EV-TEST-004(보고); 미정; 문서 관리 도출 | 구현 확인; 최종 통합 운용은 담당자 확인 근거 참조 |

## Ver.0.3 담당자 확인 근거

| 근거 ID | 근거 유형 | 담당자 확인 내용 | 연결 위치·설계 | 구분 |
|---|---|---|---|---|
| EV-OWNER-003 | 사용자 개정 지시서 | 최종 Gazebo E2E 정상 수행 완료 | 6.2; CSC-01~09 통합 운용 | 신규 시험 아님; 개별 CSU 단위 PASS로 확대하지 않음 |
| EV-OWNER-004 | 사용자 개정 지시서 | 자동·수동 제어권 검증 완료 | 5.8; D-VTOL-AUTH-001~003 / COMM-001 | raw27 필드 추가 없음 |
| EV-OWNER-005 | 사용자 개정 지시서 | 수동 후 자동 RTH 정상 수행 완료 | 5.7~5.8; D-VTOL-MSN-003/004, GUID-003 | EV-TEST-003의 과거 종료 상태와 별도 |
| EV-OWNER-014 | 사용자 개정 지시서 | 이전·최종 모델의 기능적 운용 동일성 수용 | 3.11.1, 부록 A | 저장 바이트 또는 해시 동일성 주장 아님 |

## 개정 참조

모든 35개 CSU의 구현 근거는 위 표를 유지한다. 상세설계 참조는 V2 본문의 동일 5.1~5.9 및 부록 C이다. 그림별 소스·CSU 연결은 FIGURE_PLAN_V2.md에 정리하였다. 파라미터 연결은 표 12·14, 실제 전이는 표 16 및 그림 8, 후보 반경과 시간 비교는 식 (15)~(20), L1/Eta 기하는 식 (24) 및 그림 15에 대응한다.


## V3 시각자료 연결

사진은 구현 구조를 설명하는 자료이며 EV-TEST의 새 측정자료가 아니다. 20개 그림별 소스·CSC/CSU·설계 ID는 [그림 근거대장](FIGURE_PLAN_V3.md)을 참조한다. 담당자 확인 EV-OWNER와 과거 로그 EV-TEST는 V2와 동일하게 관리한다.
