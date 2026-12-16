# 번호 및 식별자 관리대장

문서번호: CAP-VTOL-CSCI01-SDD / Ver.0.3 / 검토 전 개정 초안. 요구사항은 초안 도출이며 승인 SRS ID가 아니다.

## CSCI

- CSCI-01: 비행제어 및 자율비행 운용 — 상세 대상
- CSCI-02: 임무장비 제어 — 외부 경계
- CSCI-03: 지상 모니터링 — 외부 경계
- CSCI-04: 강화학습 기반 화재확산 예측 — 상세 설계는 별도 CSCI 문서

## CSC·CSU·설계식별자

| CSC | CSU | 설계 ID | 실제 단위 |
|---|---|---|---|
| CSC-01 | CSU-01-01 | D-VTOL-MC-001 | Position Controller for Multicopter / PositionSetpointRateLimiter |
| CSC-01 | CSU-01-02 | D-VTOL-MC-002 | Velocity Controller for Multicopter / Acceleration to Thrust & Attitude |
| CSC-01 | CSU-01-03 | D-VTOL-MC-003 | Attitude Quaternion Controller / Quaternion Error Calculator |
| CSC-01 | CSU-01-04 | D-VTOL-MC-004 | Attitude Controller for Multicopter / Rate PID |
| CSC-02 | CSU-02-01 | D-VTOL-FW-001 | Airspeed Controller for Fixed Wing / Airspeed PI |
| CSC-02 | CSU-02-02 | D-VTOL-FW-002 | Attitude Setpoint Generator for Fixed Wing / Climb Rate PI |
| CSC-02 | CSU-02-03 | D-VTOL-FW-003 | L1_RollSP_FromEta |
| CSC-02 | CSU-02-04 | D-VTOL-FW-004 | Attitude Controller for Fixed Wing / CoordinatedTurn_Rsp_Generator |
| CSC-03 | CSU-03-01 | D-VTOL-TRN-001 | VTOL Flight Mode Manager |
| CSC-03 | CSU-03-02 | D-VTOL-TRN-002 | Forward Transition Manager / ForwardSweepReadyCondition |
| CSC-03 | CSU-03-03 | D-VTOL-TRN-003 | Back Transition Manager / BackTransitionEntryGuard |
| CSC-03 | CSU-03-04 | D-VTOL-TRN-004 | Transition Manager / Control Flags Manager |
| CSC-04 | CSU-04-01 | D-VTOL-ACT-001 | Control Allocation for Multicopter |
| CSC-04 | CSU-04-02 | D-VTOL-ACT-002 | Control Allocation for Fixed Wing |
| CSC-04 | CSU-04-03 | D-VTOL-ACT-003 | VTOL Actuator Mixer |
| CSC-04 | CSU-04-04 | D-VTOL-ACT-004 | VTOL Actuator Interface |
| CSC-05 | CSU-05-01 | D-VTOL-PATH-001 | plan_coverage / curvature_connector |
| CSC-05 | CSU-05-02 | D-VTOL-PATH-002 | prepare_recon_config |
| CSC-05 | CSU-05-03 | D-VTOL-PATH-003 | altitude_profile / recon_reentry |
| CSC-05 | CSU-05-04 | D-VTOL-PATH-004 | recompute_coverage |
| CSC-06 | CSU-06-01 | D-VTOL-GUID-001 | GeographicFrame / TerrainGrid |
| CSC-06 | CSU-06-02 | D-VTOL-GUID-002 | route_guidance |
| CSC-06 | CSU-06-03 | D-VTOL-GUID-003 | Supervisor MC_HOME_APPROACH 처리 |
| CSC-06 | CSU-06-04 | D-VTOL-GUID-004 | profile_target / route_speed_profile 호출 |
| CSC-07 | CSU-07-01 | D-VTOL-MSN-001 | MissionNode live sequence |
| CSC-07 | CSU-07-02 | D-VTOL-MSN-002 | Supervisor 비행 FSM |
| CSC-07 | CSU-07-03 | D-VTOL-MSN-003 | Supervisor 복귀·착륙 접근 분기 |
| CSC-07 | CSU-07-04 | D-VTOL-MSN-004 | fail_recon_hold / 재진입 처리 |
| CSC-08 | CSU-08-01 | D-VTOL-AUTH-001 | ControlAuthorityManager / Manual Controller |
| CSC-08 | CSU-08-02 | D-VTOL-AUTH-002 | MissionCommandDecoder / ModeRequestManager / MissionCommandRecent |
| CSC-08 | CSU-08-03 | D-VTOL-AUTH-003 | MissionSetpointAdapter |
| CSC-09 | CSU-09-01 | D-VTOL-COMM-001 | MissionNode / MissionCommandClient |
| CSC-09 | CSU-09-02 | D-VTOL-COMM-002 | MissionCommandInterfaceNode |
| CSC-09 | CSU-09-03 | D-VTOL-COMM-003 | TelemetryGateway / decode |
| CSC-09 | CSU-09-04 | D-VTOL-COMM-004 | run / launch / owned / stop |

## 요구사항

- R-VTOL-SFR-001: MC 위치 목표와 NED/Yaw를 제어한다 [초안 도출]
- R-VTOL-SFR-002: MC 속도·추력 포화를 처리한다 [초안 도출]
- R-VTOL-SFR-003: Quaternion 자세 오차를 rate 목표로 변환한다 [초안 도출]
- R-VTOL-SFR-004: MC 각속도 모멘트를 제한한다 [초안 도출]
- R-VTOL-SFR-005: FW Va PI로 추력을 생성한다 [초안 도출]
- R-VTOL-SFR-006: FW 고도·상승률로 pitch를 생성한다 [초안 도출]
- R-VTOL-SFR-007: 실제 L1/Eta/Vg 식으로 roll을 생성한다 [초안 도출]
- R-VTOL-SFR-008: 6개 실제 flight mode를 Guard로 전환한다 [초안 도출]
- R-VTOL-SFR-009: 정천이 phase와 abort 복귀를 처리한다 [초안 도출]
- R-VTOL-SFR-010: 역천이·모터 혼합·완료를 처리한다 [초안 도출]
- R-VTOL-SFR-011: 모드별 actuator 출력을 혼합한다 [초안 도출]
- R-VTOL-SFR-012: 직사각형 내부 U-turn 경로를 생성한다 [초안 도출]
- R-VTOL-SFR-013: 가능 후보의 예상 임무시간을 비교한다 [초안 도출]
- R-VTOL-SFR-014: 순차 segment로 L1/Eta를 생성한다 [초안 도출]
- R-VTOL-SFR-015: 수동 중 진행을 보존하고 RTH를 준비한다 [초안 도출]
- R-VTOL-SFR-016: 천이 중 source 전환을 거부한다 [초안 도출]
- R-VTOL-SFR-017: 명시 START·사용자 접촉 확인으로 운용한다 [초안 도출]
- R-VTOL-SFR-018: 현재 상태에서 자동 RTH를 수행한다 [초안 도출]
- R-VTOL-SFR-019: 대각선 MC Home 접근 시 지형 floor를 사용한다 [초안 도출]
- R-VTOL-SFR-020: 직선20/선회16 속도와 고도 slew를 적용한다 [초안 도출]
- R-VTOL-IEIR-001: 10double 명령과 27double Telemetry 계약을 유지한다 [초안 도출]
- R-VTOL-IEIR-002: SetBool source 요청과 실제 mode 관측을 분리한다 [초안 도출]
- R-VTOL-IDR-001: World/NED/h/AGL 단위를 일관되게 변환한다 [초안 도출]
- R-VTOL-IDR-002: APPLY 후 임무를 고정하고 경로를 보존한다 [초안 도출]
- R-VTOL-SSR-001: terrain/profile 정합 실패 시 임무를 거부한다 [초안 도출]
- R-VTOL-SSR-002: stale·불량 배열·중복 ID를 검증한다 [초안 도출]
- R-VTOL-SSR-003: 암호화·인증 부재를 운용제약으로 관리한다 [초안 도출]
- R-VTOL-ECRR-001: 배포 루트에서 의존 프로세스를 구성한다 [초안 도출]
- R-VTOL-SQR-001: 소스 형상과 검증 근거를 구분하여 추적한다 [초안 도출]

## 인터페이스

- IE-0001: Gazebo 센서/상태
- IE-0002: 구동기
- IE-0003: GMS Telemetry
- IE-0004: payload 연계
- IEC-0001: ROS/Gazebo bridge
- IEC-0002: UDP
- IEP-0001: Gazebo-ROS 메시지 매핑
- IEP-0002: GMS JSON UTF-8
- II-0001: command10
- II-0002: raw27
- II-0003: source service
- II-0004: config/plan/status
- II-0005: MCCommandBus
- II-0006: FWCommandBus
- II-0007: 모드·천이 정책
- II-0008: ActuatorCommandBus
- IIC-0001: ROS Topic
- IIC-0002: ROS Service
- IIC-0003: 모델 Bus
- IIP-0001: command10 protocol
- IIP-0002: raw27 protocol
- IIP-0003: JSON
- IIP-0004: SetBool/Trigger
- U-0001: 사각형/경로계산
- U-0002: START
- U-0003: 수동
- U-0004: RTH/자동복귀
- U-0005: 접촉확인

## 표

- 표 1: 문서 관리 책임
- 표 2: 본 개정 초안 산출물
- 표 3: 제·개정 이력
- 표 4: A4 편집 분량 배분
- 표 5: 전체 시스템 CSCI 책임 경계
- 표 6: 주요 참고자료와 적용 우선순위
- 표 7: 실제 비행모드 열거값
- 표 8: CSC·CSU·설계식별자와 실제 구현 대응
- 표 9: 외부 인터페이스 목록
- 표 10: 내부 인터페이스 목록
- 표 11: 사용자 인터페이스 목록
- 표 12: MC 제어식 기호와 데이터 사전 파라미터 대응
- 표 13: MC 인터페이스와 실행 계약
- 표 14: FW 제어식 기호와 데이터 사전 파라미터 대응
- 표 15: FW 주요 입출력
- 표 16: chart_158 의 실제 전이 조건
- 표 17: 모드 Guard·천이 저장 파라미터 — param.sldd data/chunk0.xml
- 표 18: 구동기·기체 공통 저장 파라미터 — param.sldd data/chunk0.xml
- 표 19: 경로 자료구조와 불변성
- 표 20: 실제 자동 E2E 단계와 전이 관측
- 표 21: ModeRequest 명령과 허용 source mode
- 표 22: 현재 배포 실행 구성
- 표 23: Topic 데이터 계약
- 표 24: Service 계약
- 표 25: 초안 도출 요구사항–설계–구현–시험 추적
- 표 26: 실제 분석 파일의 종료 상태
- 표 27: 비행 용어
- 표 28: ROS2·임무 용어
- 표 29: 설계·형상 용어
- 표 30: 주요 현재 배포 형상
- 표 31: command10 필드
- 표 32: raw27 필드
- 표 33: 현재 mission.json 기본값
- 표 34: 명령·상태 전달의 실행 계층과 유효성 관리
- 표 35: 실제 모델 함수의 입력·출력·처리
- 표 36: 주요 C++·Python 함수 설명
- 표 37: 전체 35개 설계식별자의 요구·시험 연결

## 그림

- 그림 1: 전체 시스템 운용 및 4개 CSCI 책임 구성도 — 제작 완료
- 그림 2: CSCI-01의 9개 CSC 및 실행환경 구조도 — 제작 완료
- 그림 3: ROI 계산에서 START와 착륙 완료까지의 시퀀스 — 제작 완료
- 그림 4: 외부 센서·구동기·GMS·Payload 연동도 — 제작 완료
- 그림 5: CSCI-01 내부 Topic·Service·Bus 연결도 — 제작 완료
- 그림 6: MC 위치·속도·자세·각속도 제어 신호 흐름 — 제작 완료
- 그림 7: FW Va·고도·L1 입력에서 추력·자세까지의 구조 — 제작 완료
- 그림 8: 실제 비행모드 Stateflow 전이도 — 제작 완료
- 그림 9: MC→FW 정천이 실행 과정 — 제작 완료
- 그림 10: FW→MC 역천이 및 MC 안정화 과정 — 제작 완료
- 그림 11: Actuator Allocation & Mixing — 제작 완료
- 그림 12: 직사각형 입력과 후보 경로 생성 구조 — 제작 완료
- 그림 13: RoutePoint·Lane·Segment Cursor와 경로 갱신 — 제작 완료
- 그림 14: MC Home 접근 및 복귀 유도 — 제작 완료
- 그림 15: FW L1·Eta의 기하와 고도·속도 Profile — 제작 완료
- 그림 16: Mission FSM과 실제 Flight Mode 관계 — 제작 완료
- 그림 17: 자동·수동 제어권 전환 — 제작 완료
- 그림 18: ROS2 노드·Topic·Service 구성 — 제작 완료
- 그림 19: Telemetry 데이터 흐름 — 제작 완료
- 그림 20: Gazebo E2E 통합 검증 및 근거 연결 — 제작 완료

## 수식

- 식 1: MC 위치 목표의 이산 이동 제한
- 식 2: MC 위치 오차의 속도 목표 변환
- 식 3: MC 속도 PID 의 출력 합성 관계
- 식 4: MC 추력 방향과 collective 사전 포화 계산
- 식 5: Quaternion 자세 오차와 MC rate 목표
- 식 6: MC rate 제어의 합산 및 포화 구조
- 식 7: FW 속도 PI 와 body X 추력
- 식 8: FW 고도에서 상승률·pitch 목표 생성
- 식 9: 실제 L1 횡가속도 및 roll 목표
- 식 10: FW roll 목표 변화율 제한
- 식 11: Coordinated-turn yaw rate 참조
- 식 12: MC 로터별 추력 배분
- 식 13: 모터 추력에서 각속도 명령 변환
- 식 14: 천이 중 전·후방 모터 속도 혼합
- 식 15: 직사각형 로컬 좌표 변환과 lane 배치
- 식 16: 인접 lane 사이 단일 반원 연결
- 식 17: 계획 bank 한계에 따른 선회반경 필터
- 식 18: 후보 임무시간 비용
- 식 19: 전후방 terrain altitude envelope
- 식 20: 단계형 순항 고도 의도값
- 식 21: World 와 local NED 및 고도 관계
- 식 22: Heading 변환과 지상 course
- 식 23: MC Home 접근의 목표 이동과 동시 하강
- 식 24: Segment 투영과 실제 L1·Eta
- 식 25: FW 목표 고도 preview 와 slew
- 식 26: 선회 감속을 위한 속도 envelope
- 식 27: 횡오차와 순차 segment 완료 조건

## 근거 유형 보조 식별자

EV-OWNER-003/004/005/014는 사용자 확인을 연결하는 문서 근거 ID이며 시험 ID 또는 새 설계식별자가 아니다. 기존 EV-TEST-001~004와 구분한다. 기존 CSCI/CSC/CSU/요구사항/설계/인터페이스 ID는 모두 보존하였다.


## V3 정합성

기존 표 1~37, 식 (1)~(27), CSC 9개, CSU·설계 ID 각 35개, 도출 요구사항 29개를 유지한다. 표 12·14의 전체 필드는 PARAMETER_MAPPING_V3.md로 연결한다. 그림 제목의 표현은 V3 본문과 FIGURE_PLAN_V3.md를 기준으로 통일하였다.
