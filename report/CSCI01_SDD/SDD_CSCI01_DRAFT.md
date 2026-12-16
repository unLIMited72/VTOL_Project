# 산불 대응 VTOL 무인항공기 통합 시스템

# CSCI-01 비행제어 및 자율비행 운용 소프트웨어 설계기술서

문서번호: **CAP-VTOL-CSCI01-SDD** 
버전: **Ver. 0.1 — 검토 전 초안** 
제정 기준일: **2026-11-08** 
분석 기준: `/home/lab/VTOL_Project_Fianl`의 저장 소스·모델 및 `/home/lab/VTOL_V7_E2E`의 기존 시험자료 
문서 성격: 구현 역분석에 의한 설계 원고. 요구사항 승인·비행 인증·안전성 보증 문서가 아니다.

## 문서 작성·검토·승인

**표 1. 문서 관리 책임**

표 1은 문서 관리 책임을 정리한다.

| 구분 | 담당 | 상태 |
|---|---|---|
| 초안 작성 | Codex 지원 소스·모델 정적 분석 | 작성, 사람 검토 전 |
| 기술 검토 | 프로젝트 담당자 | 검토 예정 |
| 승인 | 미확정 | 미승인 |
| 형상 기준 | SOURCE_INVENTORY.md의 파일별 SHA-256 | Git HEAD 확인 불가 |

원본 소스, Simulink 모델, 데이터 사전, 설정 및 시험 로그는 변경하지 않았다. 모델 실행·컴파일·빌드·새로운 시험은 수행하지 않았다. 본문에 제시하는 성능은 특정 과거 시뮬레이션 조건의 관측이며 최종 배포 형상 전체의 재검증 결과가 아니다. `Fianl`은 실제 디렉터리 이름이다. 그림은 삽입하지 않고 제작 예정 블록으로 관리한다.

## 소프트웨어 산출물 목록

**표 2. 본 초안 산출물**

표 2은 본 초안 산출물을 정리한다.

| 파일 | 목적 | 관리 상태 |
|---|---|---|
| SDD_CSCI01_DRAFT.md | 전체 설계 본문 | Ver.0.1 |
| SOURCE_INVENTORY.md | 최종/이전 파일 비교, 크기·시각·해시 | 조사 기준 |
| EVIDENCE_MATRIX.md | CSC/CSU와 구현·검증 연결 | 초안 |
| FIGURE_PLAN.md | 그림 제작 지침 | 그림 미제작 |
| NUMBERING_REGISTER.md | 식별자·표·그림·수식 대장 | 본문에서 추출 |
| UNVERIFIED_ITEMS.md | 미확인 및 상충 근거 | 후속 검토 대상 |
| DRAFT_REVIEW.md | 정합성 자체 점검 | 정적 검사 |
| REF_FORMAT_ANALYSIS.md | 참고 SDD의 양식과 적용 방침 | 49페이지 조사 |
| MODEL_READONLY_ANALYSIS.md | SLX 내부 함수·블록·배선 및 SLDD 값 | 읽기 전용 추출, 컴파일 아님 |

## 제·개정 이력서

**표 3. 제·개정 이력**

표 3은 제·개정 이력을 정리한다.

| 제·개정일자 | 버전번호 | 개정내용 | 관련근거 |
|---|---|---|---|
| 2026-11-08 | 0.1 | 9개 CSC 기반 구현 역분석, 인터페이스·유도식·시험 추적 초안 | ref.pdf, 최종 소스·모델, 기존 E2E 자료 |

## 편집 분량 계획

**표 4. A4 편집 분량 배분**

표 4은 A4 편집 분량 배분을 정리한다.

| 구분 | 목표 페이지 | 주의사항 |
|---|---:|---|
| 표지·관리·목차 | 8 | 실제 페이지는 편집 후 확정 |
| 1장 | 6 | 체계 및 범위 |
| 2장 | 3 | 참조자료 |
| 3장 | 15 | 정책·제약 |
| 4장 | 20 | 구조·실행·인터페이스 |
| 5장 | 38 | MC5/FW5/천이5/구동기3/경로3/유도5/임무3/제어권3/통신3/연동3 |
| 6장 | 5 | 추적성 |
| 7장 | 2 | 용어·참고 |
| 부록 | 3 | 목록·데이터·추적 |
| 합계 | 100 | 목표이며 확정 조판 결과가 아님 |

5.5~5.7은 합계 11 페이지의 편집 목표이다. 실제 그림 제작, 표의 줄바꿈, 서체와 여백에 따라 분량이 달라지며 페이지를 맞추기 위한 반복 설명은 사용하지 않는다.

## 목차

페이지는 모두 **편집 후 확정**이다. 다음 목록은 현재 본문의 장·절 번호이다.

- 1. 개요 — 편집 후 확정
 - 1.1 적용범위 — 편집 후 확정
 - 1.1.1 대상 시스템 식별 — 편집 후 확정
 - 1.1.2 CSCI-01 소프트웨어 식별 — 편집 후 확정
 - 1.1.3 개발 및 설계 범위 — 편집 후 확정
 - 1.1.4 타 CSCI와의 책임 범위 구분 — 편집 후 확정
 - 1.2 체계개요 — 편집 후 확정
 - 1.2.1 산불 대응 VTOL 무인항공기 개발 목적 — 편집 후 확정
 - 1.2.2 전체 시스템 구성 및 4개 CSCI 분류 — 편집 후 확정
 - 1.2.3 VTOL 무인항공기 운용개념 — 편집 후 확정
 - 1.2.4 CSCI-01의 시스템 내 역할 — 편집 후 확정
 - 1.2.5 체계 개발 경위 및 개발 환경 — 편집 후 확정
 - 1.3 문서개요 — 편집 후 확정
 - 1.3.1 문서 목적 — 편집 후 확정
 - 1.3.2 문서 구성 및 내용 요약 — 편집 후 확정
 - 1.3.3 문서 관리 및 주의사항 — 편집 후 확정
 - 1.3.4 설계식별자 부여 규칙 — 편집 후 확정
 - 1.3.5 인터페이스 식별자 부여 규칙 — 편집 후 확정
- 2. 관련문서 — 편집 후 확정
 - 2.1 정부문서 — 편집 후 확정
 - 2.1.1 관련 정부문서 및 적용 여부 — 편집 후 확정
 - 2.2 비정부문서 — 편집 후 확정
 - 2.2.1 캡스톤디자인 프로젝트 요구사항 및 설계자료 — 편집 후 확정
 - 2.2.2 MATLAB/Simulink 관련 기술문서 — 편집 후 확정
 - 2.2.3 ROS2 관련 기술문서 — 편집 후 확정
 - 2.2.4 Gazebo 및 시뮬레이션 관련 기술문서 — 편집 후 확정
 - 2.2.5 비행제어 및 경로계획 관련 참고자료 — 편집 후 확정
- 3. 소프트웨어 설계 시 고려사항 — 편집 후 확정
 - 3.1 설계 정책 — 편집 후 확정
 - 3.1.1 소프트웨어 개발 적용 모델 — 편집 후 확정
 - 3.1.2 모델 기반 설계 방법론 — 편집 후 확정
 - 3.1.3 개발 및 설계 자동화도구 — 편집 후 확정
 - 3.1.4 소프트웨어 모듈화 및 구성요소 설계 — 편집 후 확정
 - 3.1.5 MATLAB/Simulink 및 ROS2 통합 설계 방침 — 편집 후 확정
 - 3.2 상태와 모드 — 편집 후 확정
 - 3.2.1 시스템 운용 상태 — 편집 후 확정
 - 3.2.2 멀티콥터 및 고정익 비행모드 — 편집 후 확정
 - 3.2.3 MC→FW 및 FW→MC 천이모드 — 편집 후 확정
 - 3.2.4 자동·수동 비행모드 및 제어권 — 편집 후 확정
 - 3.2.5 자율비행 임무 진행 상태 — 편집 후 확정
 - 3.2.6 비정상 상태 및 운용 제한조건 — 편집 후 확정
 - 3.3 상용제품 활용방안 — 편집 후 확정
 - 3.3.1 MATLAB/Simulink 활용 — 편집 후 확정
 - 3.3.2 ROS2 미들웨어 활용 — 편집 후 확정
 - 3.3.3 Gazebo 시뮬레이션 환경 활용 — 편집 후 확정
 - 3.3.4 개발 및 운용 소프트웨어 구성 — 편집 후 확정
 - 3.4 보안방안 — 편집 후 확정
 - 3.4.1 ROS2 통신 접근 및 명령 처리 정책 — 편집 후 확정
 - 3.4.2 제어권 관리에 따른 비인가 명령 처리 — 편집 후 확정
 - 3.4.3 명령 및 데이터 보호 방안 — 편집 후 확정
 - 3.5 시스템 메시지관리 및 오류 대처방안 — 편집 후 확정
 - 3.5.1 ROS2 메시지 및 명령 상태 관리 — 편집 후 확정
 - 3.5.2 통신 중단 및 데이터 유효성 오류 처리 — 편집 후 확정
 - 3.5.3 비행모드 전환 실패 대응 — 편집 후 확정
 - 3.5.4 경로 추종 및 자율비행 명령 이상 대응 — 편집 후 확정
 - 3.6 재활용방안 — 편집 후 확정
 - 3.6.1 재사용 가능 소프트웨어 구성요소 식별 — 편집 후 확정
 - 3.6.2 유지보수 및 확장성 고려사항 — 편집 후 확정
 - 3.7 요구사항에 대한 결정사항 — 편집 후 확정
 - 3.7.1 소프트웨어 기능요구 결정사항 — 편집 후 확정
 - 3.7.2 내·외부 인터페이스 요구 결정사항 — 편집 후 확정
 - 3.7.3 데이터 처리 요구 결정사항 — 편집 후 확정
 - 3.7.4 안전·보안 요구 결정사항 — 편집 후 확정
 - 3.7.5 환경 및 컴퓨터 자원 요구 결정사항 — 편집 후 확정
 - 3.8 인터페이스 설계 결정사항 — 편집 후 확정
 - 3.8.1 CSCI 간 외부 인터페이스 설계 정책 — 편집 후 확정
 - 3.8.2 CSCI-01 내부 인터페이스 설계 정책 — 편집 후 확정
 - 3.8.3 ROS2–Simulink 데이터 전달 및 명령 연동 정책 — 편집 후 확정
 - 3.9 설계규칙 — 편집 후 확정
 - 3.9.1 좌표계 및 물리량 단위 정의 — 편집 후 확정
 - 3.9.2 변수·신호·함수 명명규칙 — 편집 후 확정
 - 3.9.3 샘플시간 및 데이터형 관리규칙 — 편집 후 확정
 - 3.10 자원활용 계획 — 편집 후 확정
 - 3.10.1 개발 및 시뮬레이션 환경 — 편집 후 확정
 - 3.10.2 소프트웨어 실행 자원 — 편집 후 확정
 - 3.11 소프트웨어 패키징 — 편집 후 확정
 - 3.11.1 Simulink 모델 및 설정자료 구성 — 편집 후 확정
 - 3.11.2 ROS2 패키지 및 실행파일 구성 — 편집 후 확정
 - 3.11.3 통합 실행 및 형상관리 구조 — 편집 후 확정
- 4. 소프트웨어 형상항목 구조설계 — 편집 후 확정
 - 4.1 소프트웨어 형상항목(CSCI) — 편집 후 확정
 - 4.1.1 CSCI-01 전체 소프트웨어 구성 — 편집 후 확정
 - 4.1.2 CSC 및 CSU 계층구조 — 편집 후 확정
 - 4.1.3 구성요소별 설계식별자 부여 — 편집 후 확정
 - 4.1.4 소프트웨어 개발형태 및 재사용 식별 — 편집 후 확정
 - 4.1.5 하드웨어 및 실행 자원 — 편집 후 확정
 - 4.2 소프트웨어 구성요소 간 실행개념 — 편집 후 확정
 - 4.2.1 CSCI-01 전체 실행개념 — 편집 후 확정
 - 4.2.2 Multicopter Flight Controller 실행개념 — 편집 후 확정
 - 4.2.3 Fixed-Wing Flight Controller 실행개념 — 편집 후 확정
 - 4.2.4 Flight Mode & Transition Manager 실행개념 — 편집 후 확정
 - 4.2.5 Actuator Control & Mixing 실행개념 — 편집 후 확정
 - 4.2.6 Path Generation & Management 실행개념 — 편집 후 확정
 - 4.2.7 Guidance Command Generation 실행개념 — 편집 후 확정
 - 4.2.8 Mission Sequencing & Automatic Mode Scheduling 실행개념 — 편집 후 확정
 - 4.2.9 Flight Authority & Command Processing 실행개념 — 편집 후 확정
 - 4.2.10 ROS2 Communication & Telemetry 실행개념 — 편집 후 확정
 - 4.2.11 경로 생성부터 제어명령 실행까지 의 통합 실행개념 — 편집 후 확정
 - 4.3 인터페이스 간 연동개념 — 편집 후 확정
 - 4.3.1 인터페이스 대상 식별과 다이어그램 — 편집 후 확정
 - 4.3.1.1 외부 인터페이스 — 편집 후 확정
 - 4.3.1.1.1 외부 인터페이스 구성도 — 편집 후 확정
 - 4.3.1.1.2 외부 인터페이스 목록 — 편집 후 확정
 - 4.3.1.2 내부 인터페이스 — 편집 후 확정
 - 4.3.1.2.1 내부 인터페이스 구성도 — 편집 후 확정
 - 4.3.1.2.2 내부 인터페이스 목록 — 편집 후 확정
 - 4.3.1.3 사용자 인터페이스 — 편집 후 확정
 - 4.3.1.3.1 사용자 인터페이스 목록 — 편집 후 확정
 - 4.4 데이터베이스 설계 — 편집 후 확정
 - 4.4.1 데이터베이스 적용 여부 및 데이터 관리 대상 — 편집 후 확정
 - 4.4.2 경로·비행 파라미터·설정 데이터 관리구조 — 편집 후 확정
 - 4.4.3 데이터 파일 형식 및 저장 정책 — 편집 후 확정
- 5. 소프트웨어 형상항목 상세설계 — 편집 후 확정
 - 5.1 Multicopter Flight Controller — 편집 후 확정
 - 5.1.1 멀티콥터 비행제어기 개요 — 편집 후 확정
 - 5.1.2 위치제어 알고리즘 — 편집 후 확정
 - 5.1.3 속도제어 알고리즘 — 편집 후 확정
 - 5.1.4 자세제어 알고리즘 — 편집 후 확정
 - 5.1.5 각속도제어 알고리즘 — 편집 후 확정
 - 5.1.6 입력·출력 및 제어 파라미터 — 편집 후 확정
 - 5.1.7 제어기 설계 제한사항 — 편집 후 확정
 - 5.2 Fixed-Wing Flight Controller — 편집 후 확정
 - 5.2.1 고정익 비행제어기 개요 — 편집 후 확정
 - 5.2.2 대기속도 제어 알고리즘 — 편집 후 확정
 - 5.2.3 고도 및 종방향 제어 알고리즘 — 편집 후 확정
 - 5.2.4 횡방향 제어 알고리즘 — 편집 후 확정
 - 5.2.5 자세 및 각속도 제어 알고리즘 — 편집 후 확정
 - 5.2.6 입력·출력 및 제어 파라미터 — 편집 후 확정
 - 5.2.7 제어기 설계 제한사항 — 편집 후 확정
 - 5.3 Flight Mode & Transition Manager — 편집 후 확정
 - 5.3.1 비행모드 관리 구조 — 편집 후 확정
 - 5.3.2 Stateflow 기반 상태전이 설계 — 편집 후 확정
 - 5.3.3 MC→FW 정천이 제어 — 편집 후 확정
 - 5.3.4 FW→MC 역천이 제어 — 편집 후 확정
 - 5.3.5 비행모드 전환 승인 및 거부 조건 — 편집 후 확정
 - 5.3.6 천이 과정의 제어출력 선택 및 전환 — 편집 후 확정
 - 5.3.7 비정상 천이 및 오류 처리 — 편집 후 확정
 - 5.4 Actuator Control & Mixing — 편집 후 확정
 - 5.4.1 구동기 제어 구조 — 편집 후 확정
 - 5.4.2 로터 추력 명령 생성 — 편집 후 확정
 - 5.4.3 틸트각 명령 생성 — 편집 후 확정
 - 5.4.4 고정익 제어면 명령 생성 — 편집 후 확정
 - 5.4.5 모드별 구동기 명령 혼합 및 제한 — 편집 후 확정
 - 5.5 Path Generation & Management — 편집 후 확정
 - 5.5.1 경로 생성 소프트웨어의 구성 및 입력 데이터 — 편집 후 확정
 - 5.5.2 경로 생성 알고리즘 및 수학적 정의 — 편집 후 확정
 - 5.5.3 경유점·경로 구간 관리 — 편집 후 확정
 - 5.5.4 경로 갱신 및 도달 판단 — 편집 후 확정
 - 5.6 Guidance Command Generation — 편집 후 확정
 - 5.6.1 유도 알고리즘 전체 구조 및 입출력 — 편집 후 확정
 - 5.6.2 경로 및 기체 상태의 좌표계 정의 — 편집 후 확정
 - 5.6.3 멀티콥터 유도명령 생성 — NED 위치 및 Yaw — 편집 후 확정
 - 5.6.4 고정익 유도명령 생성 — Va, h, L1, Eta — 편집 후 확정
 - 5.6.5 경로 오차 계산 및 경로 추종 조건 — 편집 후 확정
 - 5.6.6 유도명령 제한조건과 예외 처리 — 편집 후 확정
 - 5.7 Mission Sequencing & Automatic Mode Scheduling — 편집 후 확정
 - 5.7.1 자율비행 임무 단계 정의 — 편집 후 확정
 - 5.7.2 임무 단계별 비행모드 선정 — 편집 후 확정
 - 5.7.3 MC/FW 자동 전환 요청 생성 조건 — 편집 후 확정
 - 5.7.4 비행모드 전환 결과에 따른 임무 진행 — 편집 후 확정
 - 5.7.5 전환 실패 및 임무 중단 처리 — 편집 후 확정
 - 5.8 Flight Authority & Command Processing — 편집 후 확정
 - 5.8.1 자동·수동 비행 운용개념 — 편집 후 확정
 - 5.8.2 Mission Computer 제어권 관리 — 편집 후 확정
 - 5.8.3 Joystick 제어권 및 Override 관리 — 편집 후 확정
 - 5.8.4 비행명령 종류와 명령 해석 — 편집 후 확정
 - 5.8.5 MC/FW 목표값 선택 및 전달 — 편집 후 확정
 - 5.8.6 명령 상태 응답 및 오류 처리 — 편집 후 확정
 - 5.9 ROS2 Communication & Telemetry — 편집 후 확정
 - 5.9.1 ROS2 통신 아키텍처 — 편집 후 확정
 - 5.9.2 ROS2 노드 및 패키지 구성 — 편집 후 확정
 - 5.9.3 Topic/Service 인터페이스 — 편집 후 확정
 - 5.9.4 ROS2–Simulink Wrapper 및 데이터 변환 — 편집 후 확정
 - 5.9.5 Telemetry 송신 및 비행상태 전달 — 편집 후 확정
 - 5.9.6 통신 유효성 및 예외 처리 — 편집 후 확정
 - 5.10 인터페이스 대상과 상호연동 내역 — 편집 후 확정
 - 5.10.1 외부 인터페이스 설계 — 편집 후 확정
 - 5.10.1.1 데이터요소 목록 — 편집 후 확정
 - 5.10.1.2 통신방법 특성 — 편집 후 확정
 - 5.10.1.3 프로토콜 특성 — 편집 후 확정
 - 5.10.1.4 물리적 호환성 등 기타 특성 — 편집 후 확정
 - 5.10.2 내부 인터페이스 설계 — 편집 후 확정
 - 5.10.2.1 데이터요소 목록 — 편집 후 확정
 - 5.10.2.2 통신방법 특성 — 편집 후 확정
 - 5.10.2.3 프로토콜 특성 — 편집 후 확정
 - 5.10.2.4 물리적 호환성 등 기타 특성 — 편집 후 확정
 - 5.10.3 사용자 인터페이스 설계 — 편집 후 확정
- 6. 요구사항 추적성 — 편집 후 확정
 - 6.1 CSCI-01 요구사항 식별 — 편집 후 확정
 - 6.1.1 비행제어 관련 기능 요구사항 — 편집 후 확정
 - 6.1.2 VTOL 비행모드 및 천이 요구사항 — 편집 후 확정
 - 6.1.3 자동·수동 비행 운용 요구사항 — 편집 후 확정
 - 6.1.4 ROS2 경로계획 및 유도 요구사항 — 편집 후 확정
 - 6.1.5 통신 및 외부 인터페이스 요구사항 — 편집 후 확정
 - 6.2 요구사항 추적표 — 편집 후 확정
 - 6.2.1 요구사항–설계식별자 추적표 — 편집 후 확정
 - 6.2.2 설계식별자–시험식별자 추적표 — 편집 후 확정
 - 6.2.3 검증 상태 및 미완료 검증 항목 — 편집 후 확정
- 7. 참고사항 — 편집 후 확정
 - 7.1 용어/약어 설명 — 편집 후 확정
 - 7.1.1 VTOL 및 항공기 비행제어 관련 용어 — 편집 후 확정
 - 7.1.2 ROS2 및 자율비행 관련 용어 — 편집 후 확정
 - 7.1.3 CSCI/CSC/CSU 및 소프트웨어 설계 관련 용어 — 편집 후 확정
 - 7.2 기타 참고자료 — 편집 후 확정
 - 7.2.1 프로젝트 기술자료 — 편집 후 확정
 - 7.2.2 개발도구 및 관련 참고문헌 — 편집 후 확정
- 부록 A. CSCI-01 소프트웨어 형상항목 및 모델 파일 목록 — 편집 후 확정
- 부록 B. ROS2 명령·Telemetry 및 경로 데이터 정의 — 편집 후 확정
 - B.1 command10 wire 계약 — 편집 후 확정
 - B.2 raw27 wire 계약 — 편집 후 확정
 - B.3 GMS 외부 상태 계약 — 편집 후 확정
 - B.4 경로 및 설정 계약 — 편집 후 확정
 - B.5 시간·QoS·유효성 계약 — 편집 후 확정
- 부록 C. 설계식별자별 변수·함수 및 설계자료 추적목록 — 편집 후 확정
 - C.1 함수 및 Subsystem 설명표 — 편집 후 확정
 - C.2 신호·파라미터 추적과 검토 기준 — 편집 후 확정
 - C.3 미확인 사항 및 후속 검토 연결 — 편집 후 확정

  - C.4 전체 설계식별자별 검증 근거 — 편집 후 확정

## 표 목차

- 표 1. 문서 관리 책임 — 편집 후 확정
- 표 2. 본 초안 산출물 — 편집 후 확정
- 표 3. 제·개정 이력 — 편집 후 확정
- 표 4. A4 편집 분량 배분 — 편집 후 확정
- 표 5. 전체 시스템 CSCI 책임 경계 — 편집 후 확정
- 표 6. 주요 참고자료와 적용 우선순위 — 편집 후 확정
- 표 7. 실제 비행모드 열거값 — 편집 후 확정
- 표 8. CSC·CSU·설계식별자와 실제 구현 대응 — 편집 후 확정
- 표 9. 외부 인터페이스 목록 — 편집 후 확정
- 표 10. 내부 인터페이스 목록 — 편집 후 확정
- 표 11. 사용자 인터페이스 목록 — 편집 후 확정
- 표 12. MC 저장 파라미터 — param.sldd data/chunk0.xml — 편집 후 확정
- 표 13. MC 인터페이스와 실행 계약 — 편집 후 확정
- 표 14. FW 저장 파라미터 — param.sldd data/chunk0.xml — 편집 후 확정
- 표 15. FW 주요 입출력 — 편집 후 확정
- 표 16. chart_158 의 실제 전이 조건 — 편집 후 확정
- 표 17. 모드 Guard·천이 저장 파라미터 — param.sldd data/chunk0.xml — 편집 후 확정
- 표 18. 구동기·기체 공통 저장 파라미터 — param.sldd data/chunk0.xml — 편집 후 확정
- 표 19. 경로 자료구조와 불변성 — 편집 후 확정
- 표 20. 실제 자동 E2E 단계와 전이 관측 — 편집 후 확정
- 표 21. ModeRequest 명령과 허용 source mode — 편집 후 확정
- 표 22. 현재 배포 실행 구성 — 편집 후 확정
- 표 23. Topic 데이터 계약 — 편집 후 확정
- 표 24. Service 계약 — 편집 후 확정
- 표 25. 초안 도출 요구사항–설계–구현–시험 추적 — 편집 후 확정
- 표 26. 실제 분석 파일의 종료 상태 — 편집 후 확정
- 표 27. 비행 용어 — 편집 후 확정
- 표 28. ROS2·임무 용어 — 편집 후 확정
- 표 29. 설계·형상 용어 — 편집 후 확정
- 표 30. 주요 현재 배포 형상 — 편집 후 확정
- 표 31. command10 필드 — 편집 후 확정
- 표 32. raw27 필드 — 편집 후 확정
- 표 33. 현재 mission.json 기본값 — 편집 후 확정
- 표 34. 저장 설정과 실행 계층별 주기 — 편집 후 확정
- 표 35. 실제 모델 함수의 입력·출력·처리 — 편집 후 확정
- 표 36. 주요 C++·Python 함수 설명 — 편집 후 확정

- 표 37. 전체 35개 설계식별자의 요구·시험 연결 — 편집 후 확정

## 그림 목차

- 그림 1. 전체 시스템 운용 및 4 개 CSCI 책임 구성도 — 그림 제작 예정 / 편집 후 확정
- 그림 2. CSCI-01 의 9 개 CSC 및 실행 환경 구조도 — 그림 제작 예정 / 편집 후 확정
- 그림 3. ROI 계산에서 START 와 착륙 완료까지의 시퀀스 — 그림 제작 예정 / 편집 후 확정
- 그림 4. 외부 센서·구동기·GMS·payload 연동도 — 그림 제작 예정 / 편집 후 확정
- 그림 5. CSCI-01 내부 Topic·Service·Bus 연결도 — 그림 제작 예정 / 편집 후 확정
- 그림 6. MC 위치·속도·자세·각속도 제어 신호 흐름 — 그림 제작 예정 / 편집 후 확정
- 그림 7. FW Va·고도·L1 입력에서 추력·자세까지의 구조 — 그림 제작 예정 / 편집 후 확정
- 그림 8. 실제 비행모드 Stateflow 전이도 — 그림 제작 예정 / 편집 후 확정
- 그림 9. 전방 천이의 Guard·phase·정책 실행 흐름 — 그림 제작 예정 / 편집 후 확정
- 그림 10. 역천이·감속·MC 안정화의 분리된 타이밍 — 그림 제작 예정 / 편집 후 확정
- 그림 11. 모터·틸트·제어면 allocation 과 mixing — 그림 제작 예정 / 편집 후 확정
- 그림 12. 직사각형 입력과 후보 경로 생성 구조 — 그림 제작 예정 / 편집 후 확정
- 그림 13. RoutePoint·lane·segment cursor 와 경로 갱신 — 그림 제작 예정 / 편집 후 확정
- 그림 14. MC 현재 위치 포착과 대각선 Home 접근 — 그림 제작 예정 / 편집 후 확정
- 그림 15. FW L1·Eta 의 실제 기하와 altitude·speed profile — 그림 제작 예정 / 편집 후 확정
- 그림 16. Mission FSM 과 실제 flight mode 의 이중 상태도 — 그림 제작 예정 / 편집 후 확정
- 그림 17. 자동·수동 source 선택과 command 검증 — 그림 제작 예정 / 편집 후 확정
- 그림 18. ROS2 노드·Topic·Service 실행 구성 — 그림 제작 예정 / 편집 후 확정
- 그림 19. raw27 과 GUI·GMS Telemetry 분기 흐름 — 그림 제작 예정 / 편집 후 확정
- 그림 20. 기존 Gazebo E2E 시험과 설계 근거 추적 구성 — 그림 제작 예정 / 편집 후 확정

## 수식 목록

- 식 (1). MC 위치 목표의 이산 이동 제한
- 식 (2). MC 위치 오차의 속도 목표 변환
- 식 (3). MC 속도 PID 의 출력 합성 관계
- 식 (4). MC 추력 방향과 collective 사전 포화 계산
- 식 (5). Quaternion 자세 오차와 MC rate 목표
- 식 (6). MC rate 제어의 합산 및 포화 구조
- 식 (7). FW 속도 PI 와 body X 추력
- 식 (8). FW 고도에서 상승률·pitch 목표 생성
- 식 (9). 실제 L1 횡가속도 및 roll 목표
- 식 (10). FW roll 목표 변화율 제한
- 식 (11). Coordinated-turn yaw rate 참조
- 식 (12). MC 로터별 추력 배분
- 식 (13). 모터 추력에서 각속도 명령 변환
- 식 (14). 천이 중 전·후방 모터 속도 혼합
- 식 (15). 직사각형 로컬 좌표 변환과 lane 배치
- 식 (16). 인접 lane 사이 단일 반원 연결
- 식 (17). 계획 bank 한계에 따른 선회반경 필터
- 식 (18). 후보 임무시간 비용
- 식 (19). 전후방 terrain altitude envelope
- 식 (20). 단계형 순항 고도 의도값
- 식 (21). World 와 local NED 및 고도 관계
- 식 (22). Heading 변환과 지상 course
- 식 (23). MC Home 접근의 목표 이동과 동시 하강
- 식 (24). Segment 투영과 실제 L1·Eta
- 식 (25). FW 목표 고도 preview 와 slew
- 식 (26). 선회 감속을 위한 속도 envelope
- 식 (27). 횡오차와 순차 segment 완료 조건


# 1. 개요

## 1.1 적용범위

### 1.1.1 대상 시스템 식별

대상은 산불 대응 VTOL 무인항공기 통합 시스템이다. Gazebo의 기체·지형·센서 모델, MATLAB/Simulink의 비행제어 모델, ROS2 Mission Computer 및 운용 GUI를 결합한다. 이번 문서는 실물 항공기 형식승인이나 산불 현장 운용 적합성을 주장하지 않는다. 구현 확인의 범위는 저장된 최종 배포 프로젝트와 이에 대응하는 과거 SITL 근거이다.

### 1.1.2 CSCI-01 소프트웨어 식별

CSCI-01은 폐루프 MC/FW 제어, 천이, 구동기 혼합, 경로 생성·유도, 임무 순서, 자동·수동 제어권, 명령과 Telemetry를 포함한다. 최종 모델은 `simulink/main.slx`이다. 별도 `vtol_controller.slx`는 최종 프로젝트에서 확인되지 않았으므로 존재하는 독립 모델로 목록화하지 않는다. `.prj`는 프로젝트 진입 자료이며 제어 알고리즘 모델과 구분한다.

### 1.1.3 개발 및 설계 범위

본 문서는 이미 구현된 소프트웨어를 역분석한 초안이다. CSC는 논리적 분류이며 파일 디렉터리와 일대일 대응하지 않는다. 예를 들어 `live_sequence.cpp`와 Supervisor는 CSC-07/08/09를 함께 담당한다. C++의 경로 함수는 GUI Preview와 실제 APPLY에 재사용되며 별도 의 경로계획 ROS 노드가 항상 실행된다고 기술하지 않는다.

### 1.1.4 타 CSCI와의 책임 범위 구분

**표 5. 전체 시스템 CSCI 책임 경계**

표 5은 전체 시스템 CSCI 책임 경계을 정리한다.

| CSCI | 명칭 | CSCI-01과의 관계 |
|---|---|---|
| CSCI-01 | 비행제어 및 자율비행 운용 | 본 문서의 상세설계 대상 |
| CSCI-02 | 임무장비 제어 | 짐벌·카메라 및 검출 데이터, 자세·위치 공유 |
| CSCI-03 | 지상 모니터링 | 운용 화면·외부 GMS 및 Telemetry 소비 |
| CSCI-04 | 강화학습 기반 화재확산 예측 | 전체 체계의 논리 분류; 최종 비행제어와 직접 연결 근거 미확인 |

Mission Computer는 지상 모니터링 시스템과 동일하지 않다. 현재 `test_gcs`에는 지상 화면과 CSCI-01 임무 입력 어댑터가 함께 있으므로 GUI의 ROI·START·RTH 명령 경계만 CSCI-01 설계에 포함한다. payload 내부 영상 검출 또는 강화학습 모델은 상세설계 범위에서 제외한다.

## 1.2 체계개요

### 1.2.1 산불 대응 VTOL 무인항공기 개발 목적

사용자가 정한 관심 영역에 대해 수직 이륙 후 고정익 스캔을 수행하고 Home 으로 복귀하는 자동 운용이 목적이다. 수직이착륙의 공간 이점과 고정익 순항을 결합한다. 최종 운용은 직사각형 영역을 중심으로 단순화되었으며, 모든 지형과 모든 영역에 대한 비행 가능 또는 완전 촬영을 보장하지 않는다.

### 1.2.2 전체 시스템 구성 및 4개 CSCI 분류

CSCI-01은 위치·속도·자세와 임무 경로를 사용하여 제어 목표를 만든다. CSCI-02는 payload를 운용하며 기체 조종 명령 생성 주체가 아니다. CSCI-03은 관측과 사용자 입력을 제공한다. CSCI-04의 예측 결과가 실제 임무 경로를 자동 수정한다는 연동은 확인되지 않았다.

[그림 예정: 그림 1. 전체 시스템 운용 및 4 개 CSCI 책임 구성도]

- 유형: 운용개념도. 목적: Mission Computer와 외부 GMS의 경계 명확화.
- 구성요소/흐름: 사용자 → ROI·START → CSCI-01 → 항공기; 기체 상태 → CSCI-02/03. CSCI-04는 점선으로 미확인 연동 표시.
- 근거: `scripts/manager.py`, `ros2_ws/src/vtol_mission/src/ros/mission_node.cpp`, `ROS2_AUTONOMOUS_FLIGHT_REPORT.md`.
- 연결: CSC-05~09. 외부 CSCI 내부 알고리즘은 그리지 않는다.

### 1.2.3 VTOL 무인항공기 운용개념

기체가 EngineOff로 안정된 상태에서 원점·Home을 관측한다. 영역 계산과 APPLY로 임무를 고정하고 START 요청으로 제어권 준비, 시동, MC 이륙, 전방 천이, FW 진입·스캔·복귀, 역천이, MC 감속·접근·착륙을 수행한다. 최종 지면 접촉은 사용자 확인 후 FLIGHT_STOP, ENGINE_STOP 으로 마무리한다. GUI의 경로 계산만으로 이륙하지 않는다.

### 1.2.4 CSCI-01의 시스템 내 역할

ROS2는 경로 및 상위 유도를 담당하고 Simulink는 안정화·모드 실행·구동기 출력을 담당한다. 따라 서 ROS2 가 보내는 FW 요청은 기체가 즉시 FWMode 가 되었다는 의미가 아니다. Simulink Guard와 실제 Telemetry 모드 확인이 임무의 다음 단계 진행에 필요하다.

### 1.2.5 체계 개발 경위 및 개발 환경

과거 T2와 짧은 지형 시험을 거쳐 고정 순항 고도, 직선/선회 속도 분리, 직사각형 안쪽 U-turn, 시간 비용 기반 후보 비교와 대각선 MC 접근으로 변경되었다. 최종 폴더에는 실행에 필요한 6 개 ROS 패키지 및 모델·자산이 이전되었다. 과거 개발 Overlay의 테스트 PASS를 최종 변경 모델의 PASS로 자동 승계하지 않는다. Linux/ROS2 Humble 환경은 실행 스크립트에서 확인되지만 정확한 OS 패치·MATLAB 설치제품·Gazebo 실행 버전의 현장 형상은 별도 확정이 필요하다.

## 1.3 문서개요

### 1.3.1 문서 목적

보고서 작성자가 구현의 책임, 신호 흐름, 알고리즘, 인터페이스, 제한과 검증 근거를 재현 가능하게 검토하도록 한다. 기존 소프트웨어의 신규 설계나 기능 추가 를 수행한 문서가 아니다.

### 1.3.2 문서 구성 및 내용 요약

3 장은 설계 판단, 4 장은 구조와 실행, 5 장은 단위 알고리즘과 데이터 계약을 기술한다. 6 장은 도출 요구와 실제 근거를 연결하고 7 장 및 부록은 용어와 형상 자료를 제공한다. 별도 관리대장은 본문을 대체하지 않고 검토를 지원한다.

### 1.3.3 문서 관리 및 주의사항

F는 `/home/lab/VTOL_Project_Fianl`, O는 `/home/lab/VTOL_V7_E2E`를 뜻한다. 별도 표기가 없는 상대경로는 F 기준이다. 모델의 `system_N.xml`, `chart_N.xml`은 `main.slx` ZIP 내부 경로이며 독립 디스크 파일이 아니다. 함수 코드와 저장 파라미터는 확인 가능하지만 상속 샘플시간·실행 스케줄·라이브러리 전개 결과는 컴파일 없이 확정하지 않는다.

### 1.3.4 설계식별자 부여 규칙

CSCI-01 아래 CSC-01~09를 고정한다. CSU는 CSC 별 실제 단위에 `CSU-xx-yy`를 부여한다. 설계식별자는 `D-VTOL-{MC,FW,TRN,ACT,PATH,GUID,MSN,AUTH,COMM}-nnn`이다. 같은 구현을 여러 CSC 에서 참조할 경우 주책임 CSU를 지정하고 교차 참조한다. 요구사항 ID는 기존 승인 SRS 가 확인되지 않아 본 초안에서 도출한 `R-VTOL-유형-nnn`을 사용한다.

### 1.3.5 인터페이스 식별자 부여 규칙

IE/IEC/IEP는 CSCI 외부 데이터·통신방법·프로토콜, II/IIC/IIP는 CSCI 내부의 같은 구분이다. U는 사용자 인터페이스이다. ROS2 라는 전송수단만으로 외부/내부를 정하지 않으며 논리적 책임 경계로 정한다. 번호는 NUMBERING_REGISTER.md와 일치시킨다.

# 2. 관련문서

## 2.1 정부문서

### 2.1.1 관련 정부문서 및 적용 여부

`report/ref.pdf`는 SDD 작성방식 참고로 사용하였다. 그 안의 국방사업 납품·보안·승인 권한을 본 캡스톤의 법적 요구로 적용하지 않았다. 특정 정부 표준 준수 인증이나 국방 소프트웨어 승인 절차 수행은 확인되지 않았다. 적용 문서는 양식 참조와 의무 준수를 구분한다.

## 2.2 비정부문서

### 2.2.1 캡스톤디자인 프로젝트 요구사항 및 설계자료

우선 근거는 최종 소스·모델·설정이며 `ROS2_AUTONOMOUS_FLIGHT_REPORT.md`는 해설 보조자료이다. O의 `docs/mission_live_execution/RECTANGLE_RTB_20261108.md`, `FINAL_WORKSPACE_MIGRATION.md`와 로그 분석 JSON은 개발 경위와 시험 근거로 사용한다. 사용자 운용 요구를 정리한 승인 SRS의 독립 파일은 미확인이다.

**표 6. 주요 참고자료와 적용 우선순위**

표 6은 주요 참고자료와 적용 우선순위을 정리한다.

| 자료 | 위치 | 적용 |
|---|---|---|
| SDD 서식 참고 | F/report/ref.pdf | 장·절·표·단위설계 양식 |
| 실제 모델 | F/simulink/main.slx | 제어식·상태·신호 최우선 |
| 데이터 사전 | F/simulink/data/param.sldd | 저장 이득·제한·Bus |
| 경로·유도·FSM | F/ros2_ws/src/vtol_mission | 실제 C++ 알고리즘 |
| 명령·Telemetry 어댑터 | F/ros2_ws/src/vtol_mission_interface | 메시지 계약 |
| 실행·임무 설정 | F/scripts/manager.py, F/config/mission.json | 활성 운용 경로 |
| 자율비행 해설 | F/ROS2_AUTONOMOUS_FLIGHT_REPORT.md | 소스 대조 후 보조 |
| 직사각형 시험 | O/docs/mission_live_execution/RECTANGLE_RTB_20261108.md | 이전 형상 시험 |
| 배포 이전 검토 | O/docs/mission_live_execution/FINAL_WORKSPACE_MIGRATION.md | 이전/패키징 근거 |

### 2.2.2 MATLAB/Simulink 관련 기술문서

실제 분석은 SLX 저장 XML, Stateflow MATLAB Function 코드, SLDD의 DD.ENTRY 값을 사용하였다. 기본 라이브러리 블록의 일반적인 동작과 프로젝트의 실제 배선은 구분한다. 제품 온라인 도움말의 특정 릴리스 본문을 이번 분석에서 별도 로 조회하지 않았으므로 공식 문서의 절 번호를 임의 기재하지 않는다.

### 2.2.3 ROS2 관련 기술문서

패키지 `package.xml`, CMakeLists.txt, Python setup.py, Publisher/Subscriber/Service 생성 코드를 근거로 한다. Humble 및 rmw_fastrtps_cpp 설정은 environment.sh 에서 식별한다. DDS의 일반론을 코드에 없는 암호화·실시간 보장 기능으로 확대하지 않는다.

### 2.2.4 Gazebo 및 시뮬레이션 관련 기술문서

`gazebo/worlds/tiltrotor_alpine.sdf`, `gazebo/models/tiltrotor_freeflight/model.sdf`, bridge YAML, terrain metadata를 연결한다. Gazebo는 CSCI-01을 시험하는 환경이자 센서·구동기 상대이다. 물리엔진 접촉 정합은 정적 해시 확인과 별도 의 검증 항목이다.

### 2.2.5 비행제어 및 경로계획 관련 참고자료

L1, quaternion, Dubins 형태의 연결, 지형 envelope 라는 용어를 사용하되 수식은 실제 코드 연산을 기준으로 한다. 이론상 최소 선회반경은 계획 필터이며 실측 추종 가능성 증명이 아니다. 미확인 논문이나 참고문헌의 서지정보를 생성하지 않았다.

# 3. 소프트웨어 설계 시 고려사항

## 3.1 설계 정책

### 3.1.1 소프트웨어 개발 적용 모델

기존 개발은 단계별 격리 검사와 사용자 승인 SITL의 반복 개선 기록을 갖는다. 이를 정식 V-모델 인증 절차가 완료된 것으로 표현하지 않는다. 이번 SDD는 실행 형상을 먼저 고정한 후 요구사항·설계·검증 관계를 역추적하는 초안이다.

### 3.1.2 모델 기반 설계 방법론

MC/FW 폐루프 제어와 천이는 main.slx의 블록·MATLAB Function·Stateflow로 구성된다. 사전은 이득·Bus·열거형을 분리한다. ROS2는 목표를 생성하며 모델의 제어 이득을 임무 중 재조정하지 않는다. 모델 그림 대신 실제 하위 시스템 명칭을 근거로 블록도 제작 위치를 지정한다.

### 3.1.3 개발 및 설계 자동화도구

C++/ament_cmake, Python/ament_python, Qt 계열 GUI, MATLAB/Simulink, Gazebo 및 ROS2 bridge를 사용한다. 본 작성 작업에서는 텍스트 검색, ZIP/XML 해석, PDF 텍스트 및 일부 페이지 시각 검사만 사용하였다. 새로운 시험 실행 없이 기존 결과를 검토하였다.

### 3.1.4 소프트웨어 모듈화 및 구성요소 설계

9 CSC는 책임을 분리하는 설계 관점이다. `Supervisor`, `MissionNode`, `ReconMission`을 CSC 마다 복제한 것으로 설명하지 않는다. 경로 geometry, terrain profile, runtime guidance, authority wrapper는 같은 mission 패키지에서 역할을 나눈다. 사용하지 않는 전략이 소스에 남아 있는 사실과 기본 운용의 활성 기능을 구별한다.

### 3.1.5 MATLAB/Simulink 및 ROS2 통합 설계 방침

10 개 double 명령 배열과 27 개 double 상태 배열을 경계 계약으로 사용한다. 형식의 단순성 대신 순서·단위의 엄격한 관리가 필요하다. World Z를 제어기 h에 직접 넣지 않고 NED 원점 기준으로 변환한다. ROS2 상태 ACK는 실제 제어권 피드백을 대체하지 않는다.

## 3.2 상태와 모드

### 3.2.1 시스템 운용 상태

프로세스 실행, Telemetry 유효, 원점 관측, 경로 준비, Mission 고정, START 승인, 비행, 접촉 확인, COMPLETE는 다른 상태이다. GUI 가 보이거나 노드가 존재한다는 사실만으로 이륙 가능 상태가 되지 않는다. 정지된 Simulink의 이전 상태값도 통신 신선도 검사 대상이다.

### 3.2.2 멀티콥터 및 고정익 비행모드

**표 7. 실제 비행모드 열거값**

표 7은 실제 비행모드 열거값을 정리한다.

| 값 | 이름 | 주책임 |
|---:|---|---|
| 0 | EngineOff | 시동 전/정지 완료 |
| 1 | Idle | 시동 상태, 지상 회전 |
| 2 | MCMode | MC 제어 |
| 3 | FWTransition | 전방 천이 |
| 4 | FWMode | FW 제어 |
| 5 | MCTransition | 역천이 |

Mode 255 나 None은 유효 모드가 아니라 미수신/미정 표시로 취급해야 한다. Gateway의 legacy status 숫자는 이 열거값과 다르므로 raw V7 필드를 우선한다.

### 3.2.3 MC→FW 및 FW→MC 천이모드

전방은 AccelHold→TiltSweep→Complete 이며 AbortReturn→AbortComplete 분기가 있다. 역방향은 DecelHold→TiltSweep→MotorBlend→Complete 이다. ROS2의 MC_STABILIZE_AFTER_BACK은 Simulink DecelHold와 별개이다. 후자는 역천이 내부 상태, 전자는 MCMode 도달 후 상위 임무 안정화이다.

### 3.2.4 자동·수동 비행모드 및 제어권

모델의 persistent current_source 초기값은 0(수동)이다. 자동 운용은 준비된 명령 스트림을 만든 뒤 Mission 제어권을 요청하여 성립한다. 따라 서 운용 정책상 자동 기본과 모델 초기값은 동일한 의미가 아니다. 천이 모드 3/5 또는 비정상 모드 값에서 제어권 전환은 거부된다.

### 3.2.5 자율비행 임무 진행 상태

MissionPhase는 실제 비행모드보다 세밀하다. FW_ENTRY와 SURVEY는 모두 FWMode 일 수 있고, 선회 connector의 scan=false 때문에 FW_ENTRY 표시가 다시 나타날 수 있다. Scan 100%만으로 착륙·EngineOff 완료를 판정하지 않는다. 수동 중 진행률을 동결하고 RTH는 원래 미완료 Scan을 재실행하지 않는다.

### 3.2.6 비정상 상태 및 운용 제한조건

지형 범위 밖, 원점 미관측, 불일치 world profile, 불가능한 천이 corridor, 신선도 초과, source 불명확, timeout은 실행 제한이다. 임의 영역을 그릴 수 있는 GUI와 임의 영역의 비행 가능성은 구분된다. 바람·stall 여유·payload 동역학에 대한 전 운용영역 검증은 없다.

## 3.3 상용제품 활용방안

### 3.3.1 MATLAB/Simulink 활용

모델·Stateflow·ROS2 Wrapper와 Bus 변환은 상용 도구 런타임에 의존한다. 저장 라이브러리 참조를 조사하였으며 자동 코드 생성 후 탑재된 실물 펌웨어로 확인된 것은 아니다. `.slxc`는 캐시로서 설계 원본에 우선하지 않는다.

### 3.3.2 ROS2 미들웨어 활용

Humble 환경에서 노드별 Pub/Sub 및 service를 사용한다. Mission Computer는 애플리케이션이고 ROS2는 미들웨어이다. Domain25는 discovery 분리 설정이며 보안 인증 경계로 보지 않는다.

### 3.3.3 Gazebo 시뮬레이션 환경 활용

Alpine world의 visual/collision heightmap과 export terrain을 맞추어 계획한다. 센서 및 actuator bridge는 시뮬레이터 메시지를 ROS2 인터페이스로 연결한다. 일치 해시는 파일 조합 검증이며 실제 collision 샘플과 기체 모델 원점 오프셋까지 자동 증명하지 않는다.

### 3.3.4 개발 및 운용 소프트웨어 구성

최종 실행은 `./run.sh`의 e2e 기본 동작과 사용자 별도 제어기 Run을 결합한다. manager는 자식 프로세스 lifecycle을 관리하고 핵심 GUI 종료 오류가 전체 stack 종료로 이어질 수 있다. 모든 프로세스가 단일 ROS launch 파일에 있다는 가정은 부정확하다.

## 3.4 보안방안

### 3.4.1 ROS2 통신 접근 및 명령 처리 정책

명령 길이·유한성·열거범위·request ID와 준비 신선도를 검증한다. 이는 형식 및 상태 검증이지 송신자 인증이 아니다. ROS_LOCALHOST_ONLY=0 이므로 네트워크의 다른 참여자가 접근할 수 있는 구성이다. SROS2 인증서나 암호화 정책 적용은 확인되지 않았다.

### 3.4.2 제어권 관리에 따른 비인가 명령 처리

Mission mode request는 active_source=1과 recent=true 일 때만 유효하다. 천이 중 source 변경을 막으며 허용되지 않은 source-mode 조합의 요청을 적용하지 않는다. 그러나 SetBool 서비스 호출자의 신원을 검증하는 별도 ACL 구현 근거는 없다.

### 3.4.3 명령 및 데이터 보호 방안

Request ID의 단조 증가와 중복 검증은 동일 세션의 중복 이벤트 방지이다. 암호학적 replay 방어와 같지 않다. JSON과 UDP에 기밀성·무결성 인증이 있다고 기술하지 않는다. 네트워크 격리·인증 적용은 후속 설계 검토 사항이며 현재 구현 상태와 구분한다.

## 3.5 시스템 메시지관리 및 오류 대처방안

### 3.5.1 ROS2 메시지 및 명령 상태 관리

NONE는 지속 목표 스트림, 양의 ID를 갖는 요청은 이벤트이다. ROS2의 pending/ack 상태와 모델 ModeRequestManager의 pending_op는 서로 다른 계층이다. 모델은 원래 모드를 떠나면 pending을 지우므로 요청 전송 성공을 천이 완료로 해석하지 않는다.

### 3.5.2 통신 중단 및 데이터 유효성 오류 처리

모델 MissionCommandRecent는 유효 프레임 수신 시 카운터를 0 으로 하고 50tick 까지 증가시켜 recent를 판정한다. 코드의 가정 주기는 0.01 초이다. ROS2 에는 Telemetry, relay echo, prepared command, backend reply의 서로 다른 timeout 이 있다. Gateway의 2 초 stale 진단은 비행 Supervisor의 더 짧은 유효성 판단과 별개이다.

### 3.5.3 비행모드 전환 실패 대응

요청 timeout과 천이 timeout을 별도 로 적용하고, 전방 abort는 모델의 감속·틸트 복귀 정책을 따른 다. 역천이에 전방과 동일한 AbortReturn 상태가 있다고 기재하지 않는다. 실패 시 공중 ENGINE_STOP을 일반적인 복구 방법으로 사용하지 않는다.

### 3.5.4 경로 추종 및 자율비행 명령 이상 대응

route cursor는 현재 진행 구간을 중심으로 평가하여 가까운 다른 평행 lane 으로 건너뛰는 것을 방지한다. terrain failure의 FW hold는 eta=0 및 현재 높이 목표 유지 경로가 존재한다. 그러나 모든 generic failure 가 항상 정상 command stream을 유지한다고 일반화할 근거는 없으며 오류별 분기 검토가 필요하다.

## 3.6 재활용방안

### 3.6.1 재사용 가능 소프트웨어 구성요소 식별

기존 MC/FW 제어기, FSM, mixer, 명령 어댑터를 유지하고 ROS2 경로·유도 기능을 연결하였다. terrain interpolation, coordinate frame, geometry connector는 Preview·APPLY·RTH에 재사용된다. 최종 배포는 과거 테스트 도구를 제외하지만 일부 test 이름의 core 소스가 패키지에 남아 있어 파일명만으로 실행 여부를 판정하지 않는다.

### 3.6.2 유지보수 및 확장성 고려사항

변경 시 배열 index와 단위, 모델과 C++ enum, active config precedence를 함께 검토해야 한다. 기존 Controller 동결 정책 때문에 새 임무 기능은 ROS2 쪽 변경을 우선한다. Source telemetry 가 확장될 경우 기존 raw27을 암묵적으로 바꾸지 말고 명시적 버전 관리가 필요하다.

## 3.7 요구사항에 대한 결정사항

### 3.7.1 소프트웨어 기능요구 결정사항

현행 우선 기능은 직사각형 자동 E2E와 수동 개입 후 RTH 이다. 낮은 일정 AGL·완전 Coverage·임의 polygon 최적화는 과거 목표와 현재 활성 설정이 다르다. 직선 20m/s, 선회 16m/s, R 후보 81~100m, cruise WorldZ290m 가 배포 기본이다.

### 3.7.2 내·외부 인터페이스 요구 결정사항

ROS2–Simulink는 CSCI-01 내부 인터페이스이다. Gazebo 센서/actuator, 사용자 조이스틱/GUI, GMS Telemetry는 외부 또는 사용자 경계이다. 외부 payload 검출값은 비행제어 안전 판정의 직접 증거로 쓰지 않는다.

### 3.7.3 데이터 처리 요구 결정사항

좌표 변환은 관측 원점과 terrain profile을 사용한다. APPLY 후 설정은 immutable로 보존하고 RTH 경로만 현재 상태를 기준으로 새로 생성한다. unknown은 0 으로 채워 정상 상태처럼 표시하지 않는다. Gateway 미제공 legacy 필드는 NaN 이다.

### 3.7.4 안전·보안 요구 결정사항

명시적 START, source 전환 잠금, 지형/천이 feasibility, stale 검사, 사용자 접촉 확인을 유지한다. 지형 경로 샘플링은 연속 공간의 수학적 충돌 부재 증명과 다르다. 인증·암호화·실물 비행 인증은 미확인 또는 범위 밖이다.

### 3.7.5 환경 및 컴퓨터 자원 요구 결정사항

정확한 CPU/RAM 예산이나 WCET 상한은 측정 근거가 없어 지정하지 않는다. 계획 계산은 비동기 처리로 live tick과 구분되지만 모든 상황의 deadline 보장을 주장하지 않는다. 대형 terrain/GUI mesh는 처리 부담이 될 수 있어 실제 자원 profiling은 후속 항목이다.

## 3.8 인터페이스 설계 결정사항

### 3.8.1 CSCI 간 외부 인터페이스 설계 정책

GMS 목적지 설정은 비행제어 명령 topic과 분리된다. CSCI-02의 짐벌 실제 joint pose는 footprint 관측에 활용되며 내부 추적 제어식은 본 문서에서 제외한다. CSCI-04 연결은 근거 확인 전 논리적 예정 경계만 표시한다.

### 3.8.2 CSCI-01 내부 인터페이스 설계 정책

직렬화 계약은 command_protocol.py와 core.cpp, 모델 decoder를 대조한다. typed C++ struct와 숫자 배열 사이에서 손실 없이 변환하며 Request ID 범위를 제한한다. 실제 source feedback 이 없는 raw27은 별도 UNKNOWN 상태를 유지한다.

### 3.8.3 ROS2–Simulink 데이터 전달 및 명령 연동 정책

Relay는 callback 에서 검증 후 전달하며 독립적인 목표 재생 timer 가 아니다. Simulink decoder는 마지막 유효 프레임을 유지하되 mode command recent 검사를 적용한다. 구동기 제어는 Relay 가 직접 수행하지 않는다.

## 3.9 설계규칙

### 3.9.1 좌표계 및 물리량 단위 정의

World는 ENU x=East, y=North, z=Up, local NED는 N, E, D 이다. 기체 고도 h 는−D, AGL은 WorldZ−terrainZ 이다. yaw NED와 world heading은 90 도 기준 차이가 있다. 각 내부 계산은 rad, 일부 표시·Telemetry heading 만 deg 이다. Va와 Vg는 각각 대기속도와 지상속도이며 L1 횡유도는 Vg를 사용한다.

### 3.9.2 변수·신호·함수 명명규칙

`_m`, `_mps`, `_rad`, `_s` 접미사는 단위 확인에 유용하나 절대적 증거는 아니다. raw27의 tilt 입력 이름은 deg로 남아 있지만 실제 연결은 joint radians 이고 Gateway 에서 deg로 변환한다. 이름과 배선이 충돌하면 실제 배선을 기준으로 기술하고 불일치를 등록한다.

### 3.9.3 샘플시간 및 데이터형 관리규칙

double 메시지에 정수 enum을 넣더라도 정수성 검사가 필요하다. 실제 mode/source는 enum 또는 uint8, 유효성은 bool 이다. 사전 sample_time, 명시적 블록 SampleTime, 상속시간, ROS wall timer, simulation timestamp를 구분한다. FW PI의 명시 0.004 초와 사전 0.01 초 차이는 실행 스케줄 검토 전까지 단일 주기로 정리하지 않는다.

## 3.10 자원활용 계획

### 3.10.1 개발 및 시뮬레이션 환경

한 Linux 호스트에 Gazebo·ROS2·GUI·MATLAB/Simulink 가 함께 실행되는 개발 구조이다. 실제 배치 하드웨어는 별도 확인 사항이다. SITL 에서 사용한 localhost/유선 네트워크와 실제 기체 무선 링크 성능은 동일하지 않다.

### 3.10.2 소프트웨어 실행 자원

live_sequence는 10Hz, MissionNode 일반 tick은 기본 20Hz 이다. GUI와 bridge는 각자 timer를 갖는다. 명령 배열의 유효 payload는 80byte, raw27은 216byte 이며 DDS 헤더·배열 길이·정렬 및 전송 overhead를 포함한 네트워크 대역폭 값은 아니다.

## 3.11 소프트웨어 패키징

### 3.11.1 Simulink 모델 및 설정자료 구성

main.slx, param.sldd, Bus 변환 함수와 시작 스크립트를 배포한다. 현재 모델 SHA-256은 인벤토리 기준 8a4f6ff7…이며 기존 controller_hashes 기준과 다를 수 있다. check_runtime은 mismatch를 경고하고 실행을 허용하도록 되어 있다. 이는 변경 승인이나 모델 동등성 검증이 아니다.

### 3.11.2 ROS2 패키지 및 실행파일 구성

vtol_mission, vtol_mission_interface, test_gcs, vtol_airspeed_bridge, vtol_gimbal_control, tiltrotor_telemetry_receiver 가 최종 6 패키지이다. payload 관련 패키지는 전체 실행 의존성에는 포함하되 내부 설계는 CSCI-02 범위이다. build/install은 파생 실행물로 소스 목록과 구별한다.

### 3.11.3 통합 실행 및 형상관리 구조

run.sh는 프로젝트 위치에서 환경을 구성하고 manager를 호출한다. manager 가 Gazebo·bridge·Supervisor·Relay·GUI를 관리하고 Simulink는 사용자 시작/정지 대상이다. main.slx의 최종 본과 O 버전은 바이트가 다르다. 조사한 3 개 Stateflow chart의 상태명·전이 label은 동일하지만 모든 변경이 화면 편집뿐이라고 확정하지 않는다.

# 4. 소프트웨어 형상항목 구조설계

## 4.1 소프트웨어 형상항목(CSCI)

### 4.1.1 CSCI-01 전체 소프트웨어 구성

입력은 GUI ROI·시작/수동/RTH와 센서 상태이다. CSC-05 가 계획을 고정하고 CSC-06 이 현재 경로에서 목표를 만들며 CSC-07 이 단계와 모드 요청을 결정한다. CSC-08 이 제어권 및 명령 적합성을 처리하고 CSC-09 가 데이터 계약을 연결한다. CSC-01~04는 모델 내부에서 안정화와 실제 천이를 실행한다.

[그림 예정: 그림 2. CSCI-01 의 9 개 CSC 및 실행 환경 구조도]

- 유형: 계층·배치 블록도. 목적: 논리 CSC와 실제 파일의 다대다 대응 설명.
- 구성요소: main.slx, MissionNode/Supervisor, planner library, Relay/Gateway, GCS 임무 어댑터, Gazebo.
- 흐름: ROI→계획→유도/모드요청→command10→모델→actuator; raw27→Supervisor로 피드백.
- 근거: main.slx system_root.xml, vtol_mission/src/ros/mission_node.cpp, scripts/manager.py. 연결: CSC-01~09.

### 4.1.2 CSC 및 CSU 계층구조

아래 구성표는 실제 함수 또는 Subsystem을 기준으로 부여한다. CSU의 ID는 파일을 새로 만들었다는 의미가 아니며 해당 기능 책임을 식별한다.


**표 8. CSC·CSU·설계식별자와 실제 구현 대응**

표 8은 CSC·CSU·설계식별자와 실제 구현 대응을 정리한다.

| CSC | CSU | 설계 ID | 실제 단위 | 기능 | F 기준 구현 |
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



### 4.1.3 구성요소별 설계식별자 부여

각 CSU에 하나의 주 설계 ID를 대응시켰다. 공유 구현은 표의 근거 열에 표시한다. 수식·인터페이스·요구사항에서 이 ID를 재사용하여 추적성을 유지하며, 다른 의미로 번호를 재할당하지 않는다.

### 4.1.4 소프트웨어 개발형태 및 재사용 식별

main.slx의 기존 제어 구조와 명령·Telemetry 어댑터는 재사용 대상이다. ROS2 terrain/path 및 rectangle 기능은 실제 코드에 확인되는 추가 기능이다. 외부 라이브러리 블록의 내부 구현까지 자체 개발로 분류하지 않는다. 최종/이전 동일 파일은 해시로 확인하며 상이 파일은 최종 본을 선택한다.

### 4.1.5 하드웨어 및 실행 자원

Gazebo 기체는 틸트 전방 로터와 후방 로터, FW 제어면을 포함한다. 모델의 ActuatorCommandBus는 모터 4·틸트 2·surface 출력을 가진다. 실제 비행컴퓨터, servo PWM 장치, 통신장치의 인증된 하드웨어 요구는 이번 프로젝트 자료만으로 확정하지 않는다.

## 4.2 소프트웨어 구성요소 간 실행개념

### 4.2.1 CSCI-01 전체 실행개념

센서 callback과 모델 제어주기, mission timer는 독립적이다. Supervisor는 수신 시각과 simulation timestamp를 검사하여 최근 상태를 사용한다. 경로계산은 APPLY 이전의 준비 단계이고 FW 경로 추종은 비행 중 주기 연산이다. 비행 중 전체 경로 최적화를 매 tick 수행하지 않는다.

### 4.2.2 Multicopter Flight Controller 실행개념

MCCommandBus의 pos_sp_ned/yaw_sp를 받아 rate-limited 위치 목표, 속도 목표, 가속도, 추력·자세, 각속도·모멘트, 로터 명령 순으로 처리한다. 천이 정책의 gate 가 XY/Z 가속도 및 적분기의 활성·reset을 제어한다. MC controller 가 존재해도 출력 선택 정책에 따라 actuator로 전달되지 않을 수 있다.

### 4.2.3 Fixed-Wing Flight Controller 실행개념

FWCommandBus의 Va/h/L1/eta를 받는다. Va PI는 body X 추력, 고도→상승률 PI는 pitch, L1은 roll, 자세·rate 제어는 모멘트를 생성한다. control allocation 이 surface와 전방 모터 출력을 산출하고 최종 mixer 가 모드에 따라 선택한다.

### 4.2.4 Flight Mode & Transition Manager 실행개념

VTOLModeCommandBus와 Guard를 통해 6 모드 chart 가 전이한다. Transition Manager의 전·역 manager는 phase와 완료 flag를 산출하며 tilt/airspeed/controller/motor/surface policy를 생성한다. Mode 전이와 actuator 혼합은 같은 단일 스위치가 아니라 이 계층의 협업이다.

### 4.2.5 Actuator Control & Mixing 실행개념

MC/FW allocator 출력과 정책을 입력으로 모터의 선형 속도 혼합, 틸트 공통각 확장, surface enable 선택을 수행한다. MC idle spool과 전환 구간의 rear fade-out 이 포함된다. 최종 값은 ROS actuator interface와 bridge를 통해 Gazebo joint/motor로 전달한다.

### 4.2.6 Path Generation & Management 실행개념

영역의 유효성→여러 반경·진입/복귀 corridor→스캔 방향과 lane 순서→terrain altitude/speed profile→feasibility→예상 임무시간 최소 후보 선택 순이다. 실패 후보는 이유를 보존한다. 선택은 유한 후보집합 안의 최소이며 전역 최적 경로의 증명이 아니다.

### 4.2.7 Guidance Command Generation 실행개념

현재 world 위치와 ground velocity를 경로 segment에 투영한다. 순차 cursor로 앞쪽 target을 찾고 NED course 기준 eta와 실제 target 거리 L1을 산출한다. profile preview 에서 altitude, 곡률 기반 속도 profile 에서 Va를 가져와 slew를 적용한다. MC는 위치·yaw 목표를 별도 로 산출한다.

### 4.2.8 Mission Sequencing & Automatic Mode Scheduling 실행개념

START 이후 모드 피드백·안정화·경로완료·사용자 요청을 조건으로 FSM을 진행한다. 전방/역방향 공간 예약은 계획에서 결정하지만 실제 모드 변경은 조건과 Telemetry에 따라 이루어진다. 계획상 reverse point를 통과했다고 MCMode를 가정하지 않는다.

### 4.2.9 Flight Authority & Command Processing 실행개념

Mission 목표를 먼저 prepare 하고 source service를 요청한 후 실제 명령 stream을 사용한다. 수동 해제 후 FW RTH는 현재 위치·course로 연결 경로를 검증한 후 권한을 획득한다. MC RTH는 현재 위치/yaw를 hold로 포착한다. GUI의 자동 복귀는 Continue Scan과 동일하지 않다.

### 4.2.10 ROS2 Communication & Telemetry 실행개념

Relay는 command_input의 숫자 배열을 검증하여 command로 전달한다. 모델이 실제 mode/상태를 raw27로 보낸다. Supervisor는 이를 직접 사용하며 Gateway는 legacy GUI 용 navigation/velocity/attitude/actuator/battery/mode와 진단을 생성한다. Gateway 재구성값을 실제 로 측정되지 않은 source로 확장하지 않는다.

### 4.2.11 경로 생성부터 제어명령 실행까지의 통합 실행개념

경로 계산 결과를 화면에 표시하고 APPLY 한 snapshot의 mission_id를 고정한다. START 가 Trigger service로 전달되면 준비와 authority 검사를 거쳐 event ID의 시동·비행시작 요청을 송신한다. 이후 매 10Hz의 목표는 모델의 하위 제어주기에서 유지·추종된다. 착륙 접촉 확인은 별도 service 이며 사용자 확인 없는 COMPLETE 선언을 하지 않는다.

[그림 예정: 그림 3. ROI 계산에서 START 와 착륙 완료까지의 시퀀스]

- 유형: 시퀀스/타이밍도. 목적: 비동기 계산, service ACK, 실제 mode 관측 분리.
- 구성: 사용자, GCS, planner, Supervisor, Relay, Simulink, Gazebo.
- 흐름: Preview/APPLY→plan snapshot→START→prepare/source→command10→raw27→착륙 확인→정지.
- 근거: recon_interface.cpp, live_sequence.cpp, command_interface_node.py, chart_637/648/660. 연결: CSC-05~09 및 CSC-03.

## 4.3 인터페이스 간 연동개념

### 4.3.1 인터페이스 대상 식별과 다이어그램

인터페이스는 배치 프로세스 경계와 CSCI 책임 경계를 함께 표시한다. CSCI-01 내부 ROS2–Simulink 연결은 물리적으로 메시지를 사용하더라도 외부 CSCI 연결이 아니다.

#### 4.3.1.1 외부 인터페이스

##### 4.3.1.1.1 외부 인터페이스 구성도

[그림 예정: 그림 4. 외부 센서·구동기·GMS·payload 연동도]

- 유형: 데이터 흐름도. 목적: 비행제어와 외부 장비의 경계 명시.
- 구성: Gazebo 센서/기체, bridge, CSCI-01, payload, 외부 GMS, 조이스틱.
- 흐름: odom/IMU/airspeed/joints→상태; motor/tilt/surface→Gazebo; 상태→GMS/payload.
- 근거: config/tiltrotor_e2e_bridges.yaml, scripts/manager.py, main.slx VTOL Actuator Interface. 연결: CSC-04/09, IE 계열.

##### 4.3.1.1.2 외부 인터페이스 목록


**표 9. 외부 인터페이스 목록**

표 9은 외부 인터페이스 목록을 정리한다.

| ID | 상대 | 데이터 | 책임 |
|---|---|---|---|
| IE-0001 | Gazebo 센서/상태 | odom,IMU,GNSS,airspeed,joint 상태 | CSC-01/02/09 |
| IE-0002 | Gazebo 구동기 | motor4,tilt2,surface 명령 | CSC-04/09 |
| IE-0003 | CSCI-03 GMS | telemetry_to_gms → UDP JSON | CSC-09 |
| IE-0004 | CSCI-02 payload 연계 | 기체 pose/joints와 실제 짐벌 방향, 카메라 footprint 관측 | CSC-09; payload 내부는 범위 밖 |



#### 4.3.1.2 내부 인터페이스

##### 4.3.1.2.1 내부 인터페이스 구성도

[그림 예정: 그림 5. CSCI-01 내부 Topic·Service·Bus 연결도]

- 유형: 내부 인터페이스 구성도. 목적: command/telemetry/source와 control Bus 연결.
- 구성: planner/Supervisor/Relay/Gateway/model source selector/MC/FW/mixer.
- 흐름: 계획→유도→command10→Bus; 모드 및 상태→raw27→FSM; source service는 별도 요청/응답.
- 근거: mission_node.cpp, recon_interface.cpp, main.slx system_2337.xml 및 param.sldd. 연결: CSC-01~09, II 계열.

##### 4.3.1.2.2 내부 인터페이스 목록


**표 10. 내부 인터페이스 목록**

표 10은 내부 인터페이스 목록을 정리한다.

| ID | 계약 | 흐름 | 책임 |
|---|---|---|---|
| II-0001 | command10 | Supervisor→Relay→모델 | CSC-06/07/08/09 |
| II-0002 | raw27 | 모델→Supervisor/Gateway | CSC-03/07/09 |
| II-0003 | source SetBool | wrapper→모델, 응답 | CSC-08/09 |
| II-0004 | config/plan/status JSON | GCS 임무 어댑터↔MissionNode | CSC-05/07/09 |
| II-0005 | MCCommandBus | source selector→MC | CSC-08/01 |
| II-0006 | FWCommandBus | source selector→FW | CSC-08/02 |
| II-0007 | mode/transition policy Bus | mode/transition→flags/mixer | CSC-03/04 |
| II-0008 | ActuatorCommandBus | mixer→actuator interface | CSC-04/09 |



#### 4.3.1.3 사용자 인터페이스

##### 4.3.1.3.1 사용자 인터페이스 목록


**표 11. 사용자 인터페이스 목록**

표 11은 사용자 인터페이스 목록을 정리한다.

| ID | 조작 | 조건 |
|---|---|---|
| U-0001 | 사각형 지정/경로 계산 | 원점 관측·terrain 정합·크기/경로 feasibility 필요 |
| U-0002 | START | 계획 적용·정상 준비 후 명시 요청; 자동 이륙 없음 |
| U-0003 | 수동비행 | 천이 잠금; progress 동결 |
| U-0004 | 중단/RTH·자동복귀 | 현재 상태 검증; 수동 이후 Scan 재시작 아님 |
| U-0005 | 착륙 접촉 확인 | TOUCHDOWN_CONFIRM 및 실제 지면 접촉 확인 |



## 4.4 데이터베이스 설계

### 4.4.1 데이터베이스 적용 여부 및 데이터 관리 대상

별도 DBMS 사용 근거는 없다. 경로는 메모리의 vector 및 JSON snapshot, terrain은 export 자료, 파라미터는 SLDD/JSON/YAML로 관리한다. SQL table/schema/transaction 설계를 새로 가정하지 않는다.

### 4.4.2 경로·비행 파라미터·설정 데이터 관리구조

ReconMission은 terrain/frame shared read-only 객체, coverage config, scan plan, return_route, Home과 profile 제한을 가진다. APPLY 이후 임무 설정을 고정하고 resume/return의 active route는 별도 보관한다. GUI 재실행이 mission을 새로 초기화해서는 안 된다.

### 4.4.3 데이터 파일 형식 및 저장 정책

mission.json은 기본 운용값, YAML은 노드 동작 설정, terrain metadata는 범위·해시·좌표 정보, SLDD는 모델의 typed parameter/Bus 이다. 로그는 원본 관측과 후처리 요약을 구분하여 보존한다. 이번 문서는 기존 로그에 분석 결과를 덮어쓰지 않는다.


# 5. 소프트웨어 형상항목 상세설계

수식은 별도 표시가 없으면 **A: 저장 구현으로 부터 정리한 식**이다. 식의 변수는 설명 문단에서 정의하며 코드의 saturation·reset·gate를 생략한 무제한 제어기로 해석하지 않는다. B는 이론/계획 관계, C는 향후 검토식으로 구분한다. 본 초안에 미구현 개선식을 확정식으로 추가 하지 않았다. 파라미터 전체 저장값은 MODEL_READONLY_ANALYSIS.md, 본문의 사용 위치는 아래 CSU 및 함수표로 연결한다.

## 5.1 Multicopter Flight Controller

### 5.1.1 멀티콥터 비행제어기 개요

CSC-01은 `main/Multicopter Controller`에 대응한다. Position Controller for Multicopter, Velocity Controller for Multicopter, Acceleration to Thrust & Attitude, Attitude Controller for Multicopter 가 주 단위이다. Control Allocation은 물리적으로 같은 하위 모델에 있지만 논리적으로 CSC-04에 배정하였다. 관련 도출 요구는 R-VTOL-SFR-001~004 이며 외부 Mission 목표를 실제 제어기로 연결하는 기능을 대상으로 한다.

[그림 예정: 그림 6. MC 위치·속도·자세·각속도 제어 신호 흐름]

- 유형: 제어 블록도. 목적: 직렬 제어계층과 gate/anti-windup 경로 설명.
- 구성: 위치 rate limiter, 위치 P, 속도 PID, thrust saturation, quaternion error, rate PID, allocator.
- 흐름: MCCommandBus와 EstimatedStatesBus→목표/오차→추력·모멘트; saturation residual→적분기.
- 근거: main.slx system_173/188/191/192/193/194.xml. 연결: CSU-01-01~04, CSC-04.

### 5.1.2 위치제어 알고리즘

PositionSetpointRateLimiter는 현재 실제 위치, 이전 내부 목표, Mission 목표를 구분한다. reset 시 이전 Mission 위치로 점프하지 않고 실제 위치를 포착한다. XY 이동량은 원형 norm 제한, NED D 이동량은 상승/하강의 비대칭 제한이다. Ts 가 0 이하이면 이전 목표를 유지하고 feedforward를 0 으로 만든다.

**식 1. MC 위치 목표의 이산 이동 제한**

식 (1)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\begin{aligned}
\Delta\mathbf p_{NE}&=\mathbf p_{target,NE}-\mathbf p_{sp,NE}^{k-1},\\
\widehat{\Delta\mathbf p}_{NE}&=\Delta\mathbf p_{NE}\min\left(1,\frac{\max(V_{ff},0)T_s}{\|\Delta\mathbf p_{NE}\|}\right),\\
\widehat{\Delta D}&=\operatorname{clip}(D_{target}-D_{sp}^{k-1},-V_{up}T_s,V_{down}T_s),\\
\mathbf p_{sp}^k&=\mathbf p_{sp}^{k-1}+\widehat{\Delta\mathbf p}.
\end{aligned}\tag{1}
$$

목적은 목표 급변 완화이다. p는 NED 위치[m], V 는[m/s], Ts 는[s]이며 입력은 실제/목표/이전 위치, 출력은 내부 위치 목표이다. XY norm 이 0 인 경우 나눗셈을 하지 않는 코드 분기를 적용한다. 근거: chart_60, D-VTOL-MC-001. feedforward 활성 시 제한된 이동량/Ts를 더하며 비활성 시 0 이다.

**식 2. MC 위치 오차의 속도 목표 변환**

식 (2)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\mathbf v_{raw}=\operatorname{diag}(0.45,0.45,1.0)(\mathbf p_{sp}-\mathbf p)+\mathbf v_{ff},\qquad
\mathbf v_{NE,sp}=\mathbf v_{raw,NE}\min(1,2/\|\mathbf v_{raw,NE}\|),\quad
v_{D,sp}=\operatorname{clip}(v_{raw,D},-1,0.7).\tag{2}
$$

p 는[m], v는 NED[m/s], 위치 P 이득은[s⁻¹]이다. 목적은 위치 오차로부터 제한 속도 생성이며 system_188의 Gain/Sum/Saturation 및 chart_76의 VecNorm2 가 근거다. norm0 예외는 위와 같다. 수동 velocity override flag 가 켜지면 이 계산의 출력 대신 vel_cmd_ned를 선택한다. 위치 목표 feedforward XY 상한 1.5m/s와 최종 XY 속도 상한 2m/s는 서로 다르다.

### 5.1.3 속도제어 알고리즘

Velocity Controller는 목표-측정 속도 오차와 가속도 추정 D 항, 적분 상태, saturation feedback을 사용한다. 축별 적분 enable/reset과 적분 출력 제한이 있으며 , AccelXYZSelector는 mc/xy/z gate에 따라 가속도를 0 또는 계산값으로 선택한다. 따라 서 전방 천이에서 XY 제어 억제와 Z 유지가 가능하다.

**식 3. MC 속도 PID 의 출력 합성 관계**

식 (3)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\mathbf e_v=\mathbf v_{sp}-\mathbf v,\qquad
\mathbf a_{raw}=\mathbf K_{pv}\odot\mathbf e_v+\mathbf I_v-\mathbf K_{dv}\odot\widehat{\dot{\mathbf v}},\qquad
\mathbf a_{cmd}=\operatorname{diag}(g_{mc}g_{xy},g_{mc}g_{xy},g_{mc}g_z)\mathbf a_{raw}.\tag{3}
$$

속도[m/s], 가속도[m/s²], gate는 bool의 0/1 값이며 NED 축이다. 현재 ff 파라미터는 0 이라 feedforward 기여는 0 이다. 적분기 reset과 anti-windup의 분기 연산은 system_276 및 추출 배선표를 기준으로 하며 단순 무조건 적분으로 대체하지 않는다. Kpv=[1.2,1.2,4], Kiv=[0.6,0.6,0.8], Kdv=[0.2,0.2,0]. 근거: Velocity PID와 chart_84, D-VTOL-MC-002.

가속도에서 body Z를 만드는 vector 는[-ax,-ay, g−az]이다. 중력축을 NED Down 으로 취급하므로 고도 상승 명령의 az는 음수이다. TiltLimit의 입력 한계는 사전의 max_tilt에 Gain0.8 이 곱해진 값이다. 단순히 사전 90 도를 실제 tilt 제한이라고 적으면 배선과 다르다.

**식 4. MC 추력 방향과 collective 사전 포화 계산**

식 (4)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\mathbf b_{z,raw}=\frac{[-a_x,-a_y,g-a_z]^T}{\|[-a_x,-a_y,g-a_z]^T\|},\qquad
T_c=\min\left(\frac{m(a_z-g)}{\max(b_{z,limited,z},0.001)},-mg\,r_{idle}\right).\tag{4}
$$

a는 NED[m/s²], m=5.135kg, g는 vehicle_param, Tc는 부호 있는 NED 추력[N], ridle=0.1 이다. 목적은 기울기 보상과 최소 추력 유지이며 system_387/389 가 근거다. norm 이 작으면[0,0,1]을 사용한다. 이후 system_384 에서 Z 우선 dynamic saturation 및 남은 XY 추력 크기를 계산하므로 이 식만으로 최종 actuator 추력을 정의하지 않는다. XY 제한은 총 추력 한도와 제한된 Z의 제곱 차의 sqrt를 이용하고 음수는 0 으로 포화한다.

### 5.1.4 자세제어 알고리즘

YawAndBodyZToRotM은 yaw reference yC=[−sinψ, cosψ,0]와 제한 body Z의 외적으로 body X를 구성한다. 역전/수평 thrust 특이점과 작은 norm 대체값을 가진다. 생성 회전행렬을 목표 quaternion 으로 변환한 후 현재 quaternion과 비교한다. quaternion의 q 와−q 가 같은 자세라는 성질을 이용해 scalar 성분 음수일 때 부호를 뒤집는다.

**식 5. Quaternion 자세 오차와 MC rate 목표**

식 (5)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
q_e=\operatorname{canon}\{\operatorname{canon}(q)^{-1}\otimes\operatorname{canon}(q_{sp})\},\quad
\mathbf e_R=2[q_{e1},q_{e2},q_{e3}]^T,\quad
\boldsymbol\omega_{sp}=\operatorname{clip}(\mathbf K_R\odot\mathbf e_R,\boldsymbol\omega_{min},\boldsymbol\omega_{max}).\tag{5}
$$

q는 scalar-first 무차원 quaternion, rate는 body[rad/s], KR=[2.5,2.5,1.5]이다. 제한은 축별±[0.5,0.8,0.5]rad/s 이다. 목적은 자세 오차를 각속도 목표로 변환하는 것이며 system_486/497, chart_137/144/151 이 근거다. IMU enable 검출 전 출력 gate와 별도 의 attitude SP feedforward 경로가 존재하므로 전체 입력 합성은 상위 Attitude Controller 배선을 함께 참조한다.

### 5.1.5 각속도제어 알고리즘

Rate PID는 body rate 오차의 P+I와 추정 각가속도 D 감쇠를 구성한다. 명령 rate 변화 feedforward 및 measured angular acceleration의 이산 필터를 구별한다. 파라미터 Kp=[2.5,2,1.2], Ki=[0.6,1.2,0.009], Kd=[0.12,0.1,0], ff=[0.05,0.05,0]이며 출력 모멘트 제한은±[3,3,1]이다. 적분기 범위는±[0.5,0.5,0.15], antiwindup gain5 이다.

**식 6. MC rate 제어의 합산 및 포화 구조**

식 (6)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\boldsymbol\tau_{raw}=\mathbf K_{p\omega}\odot(\boldsymbol\omega_{sp}-\boldsymbol\omega)+\mathbf I_\omega-\mathbf K_{d\omega}\odot\widehat{\dot{\boldsymbol\omega}},\qquad
\boldsymbol\tau_{cmd}=\operatorname{clip}(\boldsymbol\tau_{raw},[-3,-3,-1],[3,3,1]).\tag{6}
$$

목적은 body 모멘트[N·m] 생성, 입력 rate[rad/s]/각가속도[rad/s²]이다. 근거는 Rate PID와 상위 rate 합성 배선, D-VTOL-MC-004 이다. 이 식은 PID 합산부이며 별도 feedforward 가산 위치와 anti-windup residual은 MODEL_READONLY_ANALYSIS의 해당 시스템으로 추적한다. 포화가 발생하면 적분 enable 논리 및 residual 피드백이 동작한다. 전체 이산 필터 전달함수와 라이브러리 유효 샘플시간은 추가 검토 대상으로 남긴다.

### 5.1.6 입력·출력 및 제어 파라미터


**표 12. MC 저장 파라미터 — param.sldd data/chunk0.xml**

표 12은 MC 저장 파라미터 — param.sldd data/chunk0.xml을 정리한다.

| 항목 | 형 | 배열 크기 | 저장 값 |
|---|---|---|---|
| mc_param.control_allocation.arm_x_rear_m | double | scalar | 0.35681597 |
| mc_param.control_allocation.arm_x_front_m | double | scalar | 0.34318403 |
| mc_param.control_allocation.arm_y_m | double | scalar | 0.35 |
| mc_param.control_allocation.thrust_alpha | double | 1*4 | 0.2552516 0.2447484 0.2552516 0.2447484 |
| mc_param.control_allocation.idle_ratio | double | scalar | 0.1 |
| mc_param.control_allocation.hover_thrust_total | double | scalar | 50.254999999999995 |
| mc_param.attitude_control.kp.x | double | scalar | 2.5 |
| mc_param.attitude_control.kp.y | double | scalar | 2.5 |
| mc_param.attitude_control.kp.z | double | scalar | 1.5 |
| mc_param.attitude_control.limit.max.x | double | scalar | 0.5 |
| mc_param.attitude_control.limit.max.y | double | scalar | 0.8 |
| mc_param.attitude_control.limit.max.z | double | scalar | 0.5 |
| mc_param.attitude_control.limit.min.x | double | scalar | -0.5 |
| mc_param.attitude_control.limit.min.y | double | scalar | -0.8 |
| mc_param.attitude_control.limit.min.z | double | scalar | -0.5 |
| mc_param.sample_time.attitude_control_s | double | scalar | 0.004 |
| mc_param.sample_time.rate_control_s | double | scalar | 0.004 |
| mc_param.sample_time.velocity_control_s | double | scalar | 0.01 |
| mc_param.sample_time.position_control_s | double | scalar | 0.01 |
| mc_param.rate_control.output_limit.max.x | double | scalar | 3.0 |
| mc_param.rate_control.output_limit.max.y | double | scalar | 3.0 |
| mc_param.rate_control.output_limit.max.z | double | scalar | 1.0 |
| mc_param.rate_control.output_limit.min.x | double | scalar | -3.0 |
| mc_param.rate_control.output_limit.min.y | double | scalar | -3.0 |
| mc_param.rate_control.output_limit.min.z | double | scalar | -1.0 |
| mc_param.rate_control.integral_limit.max.x | double | scalar | 0.5 |
| mc_param.rate_control.integral_limit.max.y | double | scalar | 0.5 |
| mc_param.rate_control.integral_limit.max.z | double | scalar | 0.15 |
| mc_param.rate_control.integral_limit.min.x | double | scalar | -0.5 |
| mc_param.rate_control.integral_limit.min.y | double | scalar | -0.5 |
| mc_param.rate_control.integral_limit.min.z | double | scalar | -0.15 |
| mc_param.rate_control.antiwindup_gain | double | scalar | 5.0 |
| mc_param.rate_control.kp.x | double | scalar | 2.5 |
| mc_param.rate_control.kp.y | double | scalar | 2.0 |
| mc_param.rate_control.kp.z | double | scalar | 1.2 |
| mc_param.rate_control.ki.x | double | scalar | 0.6 |
| mc_param.rate_control.ki.y | double | scalar | 1.2 |
| mc_param.rate_control.ki.z | double | scalar | 0.009 |
| mc_param.rate_control.kd.x | double | scalar | 0.12 |
| mc_param.rate_control.kd.y | double | scalar | 0.1 |
| mc_param.rate_control.kd.z | double | scalar | 0.0 |
| mc_param.rate_control.ff.x | double | scalar | 0.05 |
| mc_param.rate_control.ff.y | double | scalar | 0.05 |
| mc_param.rate_control.ff.z | double | scalar | 0.0 |
| mc_param.filter.rate_alpha | double | scalar | 0.78 |
| mc_param.filter.velocity_alpha | double | scalar | 0.65 |
| mc_param.accel_to_attitude.limit.max_tilt_rad | double | scalar | 1.5707963267948966 |
| mc_param.accel_to_attitude.limit.min_body_z | double | scalar | 0.001 |
| mc_param.accel_to_attitude.thrust_limit.upper_hover_ratio | double | scalar | 0.7 |
| mc_param.accel_to_attitude.thrust_limit.lower_hover_ratio | double | scalar | 1.4 |
| mc_param.accel_to_attitude.thrust_limit.threshold_hover_ratio | double | scalar | 0.5 |
| mc_param.velocity_control.antiwindup_gain | double | scalar | 5.0 |
| mc_param.velocity_control.kp.x | double | scalar | 1.2 |
| mc_param.velocity_control.kp.y | double | scalar | 1.2 |
| mc_param.velocity_control.kp.z | double | scalar | 4.0 |
| mc_param.velocity_control.ki.x | double | scalar | 0.6 |
| mc_param.velocity_control.ki.y | double | scalar | 0.6 |
| mc_param.velocity_control.ki.z | double | scalar | 0.8 |
| mc_param.velocity_control.kd.x | double | scalar | 0.2 |
| mc_param.velocity_control.kd.y | double | scalar | 0.2 |
| mc_param.velocity_control.kd.z | double | scalar | 0.0 |
| mc_param.velocity_control.ff.x | double | scalar | 0.0 |
| mc_param.velocity_control.ff.y | double | scalar | 0.0 |
| mc_param.velocity_control.ff.z | double | scalar | 0.0 |
| mc_param.velocity_control.integral_limit.max.x | double | scalar | 0.5 |
| mc_param.velocity_control.integral_limit.max.y | double | scalar | 0.5 |
| mc_param.velocity_control.integral_limit.max.z | double | scalar | 0.5 |
| mc_param.velocity_control.integral_limit.min.x | double | scalar | -0.5 |
| mc_param.velocity_control.integral_limit.min.y | double | scalar | -0.5 |
| mc_param.velocity_control.integral_limit.min.z | double | scalar | -0.5 |
| mc_param.position_control.kp.x | double | scalar | 0.45 |
| mc_param.position_control.kp.y | double | scalar | 0.45 |
| mc_param.position_control.kp.z | double | scalar | 1.0 |
| mc_param.position_control.limit.max_xy_velocity_mps | double | scalar | 2.0 |
| mc_param.position_control.limit.max_up_velocity_mps | double | scalar | 1.0 |
| mc_param.position_control.limit.max_down_velocity_mps | double | scalar | 0.7 |
| mc_param.position_control.limit.max_z | double | scalar | 0.7 |
| mc_param.position_control.limit.min_z | double | scalar | -1.0 |
| mc_param.position_control.limit.max_xy_feedforward_velocity_mps | double | scalar | 1.5 |
| mc_param.motor_spool.idle_thrust_n | double | 4*1 | 1.28 1.23 1.28 1.23 |
| mc_param.motor_spool.spool_up_time_s | double | scalar | 2.0 |
| mc_param.motor_spool.spool_down_time_s | double | scalar | 2.0 |
| mc_param.manual_control.z_stick_deadband | double | scalar | 0.12 |
| mc_param.manual_control.z_stick_expo | double | scalar | 0.4 |
| mc_param.manual_control.xy_stick_deadband | double | scalar | 0.1 |
| mc_param.manual_control.xy_stick_expo | double | scalar | 0.5 |
| mc_param.manual_control.yaw_on_threshold | double | scalar | 0.8 |
| mc_param.manual_control.yaw_off_threshold | double | scalar | 0.6 |
| mc_param.manual_control.max_yaw_rate_rad_s | double | scalar | 0.1745 |
| mc_param.manual_control.max_xy_velocity_mps | double | scalar | 2.0 |
| mc_param.manual_control.max_climb_rate_mps | double | scalar | 1.0 |
| mc_param.manual_control.max_descent_rate_mps | double | scalar | 0.7 |
| mc_param.manual_control.active_epsilon | double | scalar | 0.001 |
| mc_param.manual_control.yaw_dt_max_s | double | scalar | 0.05 |

파라미터 접미사는 단위를 나타낸다. 무차원 이득·비율 및 각 축의 제한은 연결된 신호 단위를 따른 다. 이 표의 sample_time 값은 저장 파라미터이며 모든 블록의 유효 실행 주기 확인 결과가 아니다.


**표 13. MC 인터페이스와 실행 계약**

표 13은 MC 인터페이스와 실행 계약을 정리한다.

| 입력/출력 | 자료·단위 | 사용/처리 |
|---|---|---|
| MCCommandBus.pos_sp_ned | double3, m NED | rate-limited 위치 목표 |
| MCCommandBus.yaw_sp | double, rad | 절대yaw |
| MCCommandBus.vel_cmd_ned | double3, m/s NED | 수동속도 override 경로 |
| EstimatedStatesBus | 위치·속도·자세·각속도 | 측정/추정 피드백 |
| ControllerFlags/MCAccelGate | bool 구조 | reset·enable·축 gate |
| MC 추력·모멘트 | N / N·m | CSC-04 allocator 입력 |
| 사전 주기 | 위치/속도0.01s, 자세/rate0.004s | 저장값; 상속 블록의 컴파일 시간과 구분 |

### 5.1.7 제어기 설계 제한사항

본 분석은 저장 블록 구조와 코드 확인이다. 제어 안정영역, 실제 payload 교란에 대한 강건성, 센서 지연별 성능 및 실물 추력 보정 검증은 미확인이다. PID 이득의 단위는 입력/출력 관계로 해석하되 파라미터 이름만으로 제조사 검증값으로 취급하지 않는다. 위치 제한은 목표의 속도를 제한할 뿐 외부 지형 충돌 판단을 대신하지 않는다.

## 5.2 Fixed-Wing Flight Controller

### 5.2.1 고정익 비행제어기 개요

CSC-02는 `main/Fixed Wing Controller`의 Airspeed Controller, Attitude Setpoint Generator, Attitude Controller 및 rate 제어를 포함한다. 고도와속도를 완전 결합하는 TECS 가 확인된 것은 아니며, 실제 PI 계층과 L1 횡유도를 기술한다. 관련 요구 R-VTOL-SFR-005~007, CSU-02-01~04 이다.

[그림 예정: 그림 7. FW Va·고도·L1 입력에서 추력·자세까지의 구조]

- 유형: 제어 블록도. 목적: Va/Vg 및 h/L1/eta의 역할 분리.
- 요소: Airspeed PI, 고도 P, climb PI와 asin feedforward, L1 roll, attitude/rate, allocator.
- 흐름: FWCommandBus→추력/roll/pitch→모멘트→surface/motor; feedback→각 계층.
- 근거: system_682/1474/1512/1618/1624.xml, chart_236/246. 연결: CSC-02 및 CSC-04.

### 5.2.2 대기속도 제어 알고리즘

목표 Va는 transition override 가 활성화되면 천이 정책 값을 사용한다. Airspeed PI의 결과는 가속도 제한−1.5~3.5m/s²를 거친 후 질량을 곱하고 feedforward8N을 더한다. 사전 mass5.135kg 이다. integrator limit±0.8, Kp1.2, Ki0.8, antiwindup1 이다.

**식 7. FW 속도 PI 와 body X 추력**

식 (7)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
e_a=V_{a,sp}-V_a,\quad a_{raw}=1.2e_a+I_a,\quad a_c=\operatorname{clip}(a_{raw},-1.5,3.5),\quad T_x=8+m a_c.\tag{7}
$$

입력 Va[m/s], 출력 Tx[N]는 body X 이다. PI integral의 입력에는 saturation residual과 conditional enable 이 반영된다. 목적은 목표속도 유지이며 system_1618/1624 가 근거다. 가속도 제한은 상승률 한계와 다르다. 명시적 적분 SampleTime=0.004s 이므로 사전 airspeed_control_s=0.01s를 실제 적분주기로 단정하지 않는다.

### 5.2.3 고도 및 종방향 제어 알고리즘

h=−D를 피드백한다. 목표 h는 Rate Limiter(상승 3, 하강−1.5m/s)를 지나고 위치고도 오차에 Kp1을 곱하여 상승률을 제한한다. 실제 상승률은−VD 이며 상승률 오차를 PI로 제어한다. 상승률/Va의 asin feedforward 가 더해져 최종 pitch 가−10°~15°로 제한된다.

**식 8. FW 고도에서 상승률·pitch 목표 생성**

식 (8)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\begin{aligned}
h&=-D,\quad w=-V_D,\\
w_{sp}&=\operatorname{clip}(K_h(h_{sp,limited}-h),-1.5,3),\\
\theta_{ff}&=\operatorname{clip}\left(\arcsin\frac{w_{sp}}{\max(V_a,8)},-\pi/18,\pi/18\right),\\
\theta_{sp}&=\operatorname{clip}(0.15(w_{sp}-w)+I_w+\theta_{ff},-\pi/18,\pi/12).
\end{aligned}\tag{8}
$$

h[m]는 NED 원점 상대, w[m/s]는 Up, theta[rad]는 body pitch 이다. 입력은 hsp, position, velocity, Va 이며 출력은 pitch SP 이다. 목적은 종방향 고도 추종, 근거는 system_1474/1512, D-VTOL-FW-002 이다. Ki0.1, 적분범위±0.6, antiwindup1을 사용한다. w 제한과 Va 최소 8로 asin 입력범위가 제한된다. 적분기는 여기도명시 0.004s 이다. ROS2 altitude slew1m/s와 모델 rate limit은 서로 다른 계층이다.

### 5.2.4 횡방향 제어 알고리즘

ROS2는 경로 상의 90m lookahead를 사용해 target을 정하지만 모델에 보내는 L1은 현재 기체→target 의실제 수평 거리이다. 따라 서 L1은 비행 중변한다. 모델은 L1 하한 20m, Vg 하한 8m/s, gain0.9를 적용한다. eta는 NED clockwise course와 target 방향의차이다.

**식 9. 실제 L1 횡가속도 및 roll 목표**

식 (9)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
V_e=\max(V_g,8),\quad L_e=\max(L_1,20),\quad
 a_y=\operatorname{clip}\left(0.9\frac{2V_e^2}{L_e}\sin\eta,-g\tan18^\circ,g\tan18^\circ\right),\quad
\phi_{target}=\operatorname{clip}(\arctan(a_y/g),-18^\circ,18^\circ).\tag{9}
$$

목적은 유도각을 roll 목표로 변환하는 것이다. Vg[m/s], L1[m], eta/phi[rad], ay[m/s²]를 사용한다. 코드에서는 18°가 rad 값 0.314159...로 저장된다. chart_246 `L1_RollSP_FromEta`, D-VTOL-FW-003 이 근거다. persistent 초기화와 eta wrap은 함수에 존재한다. 이 함수 내부에는 명시적 finite 검사가 없으므로 상위 명령/상태 유효성 검사에 의존한다.

**식 10. FW roll 목표 변화율 제한**

식 (10)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\phi_{sp}^k=\phi_{sp}^{k-1}+\operatorname{clip}(\phi_{target}-\phi_{sp}^{k-1},-\dot\phi_{max}T_s,\dot\phi_{max}T_s),\quad\dot\phi_{max}=0.3926990817.\tag{10}
$$

phi[rad], phidot[rad/s], Ts=0.01s(함수참조사전)이다. 목적은 bank 급변억제이며 chart_246 이 근거다. 선회/직선마다 L1 gain 자체를 전환하는 코드는 확인되지 않았다. L1 변화, Va16/20 전환, 모델최소거리및 rollrate 제한은 서로다른 기능이다.

### 5.2.5 자세 및 각속도 제어 알고리즘

roll/pitch 오차의제어계층과 bodyrate 제어계층을 직렬로둔다. FW attitude 이득은 roll Kp0.7 Ki0.2, pitch Kp3 Ki1 Kd0.2 이며출력 rate 제한은 roll±0.78, pitch±0.35 이다. rate PID는 Kp[15,39,4], Ki[5,5,0], Kd[0.2,0,0.5], 출력제한±[6,12,6]이다. yaw rate 에는 coordinated-turn generator 가사용된다.

**식 11. Coordinated-turn yaw rate 참조**

식 (11)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
r_{target}=\operatorname{clip}\left(K_{ct}\frac{g\sin\phi\cos\theta}{\max(V_a,V_{a,min})},-r_{max},r_{max}\right).\tag{11}
$$

입력 측정 roll/pitch[rad]와 Va[m/s], 출력 body yawrate[rad/s]이다. Kct0.5, Va 최소 8, rmax0.174533 이며후단 slew0.523599rad/s²가적용된다. 목적은 선회시 yawrate 참조제공, 근거 chart_236 이다. Va와 Vg를 바꾸어쓰지않는다. Euler 자세제어의전체필터·reset 분기는 모델배선과함께검토해야하며 단일교과서 PID 식으로 치환하지 않는다.

### 5.2.6 입력·출력 및 제어 파라미터


**표 14. FW 저장 파라미터 — param.sldd data/chunk0.xml**

표 14은 FW 저장 파라미터 — param.sldd data/chunk0.xml을 정리한다.

| 항목 | 형 | 배열 크기 | 저장 값 |
|---|---|---|---|
| fw_param.control_allocation.diff_thrust_max_n | double | scalar | 1.0 |
| fw_param.control_allocation.diff_thrust_ratio | double | scalar | 0.2 |
| fw_param.control_allocation.motor_arm_y_m | double | scalar | 0.35 |
| fw_param.control_allocation.airspeed_blend_start_mps | double | scalar | 8.0 |
| fw_param.control_allocation.airspeed_blend_end_mps | double | scalar | 16.0 |
| fw_param.control_allocation.diff_thrust_yaw_moment_ratio | double | scalar | 0.3 |
| fw_param.control_allocation.dynamic_pressure_limit.max_pa | double | scalar | 500.0 |
| fw_param.control_allocation.dynamic_pressure_limit.min_pa | double | scalar | 0.0 |
| fw_param.control_allocation.roll_effectiveness_limit.max_nm_per_rad | double | scalar | 80.0 |
| fw_param.control_allocation.roll_effectiveness_limit.min_nm_per_rad | double | scalar | 8.0 |
| fw_param.control_allocation.pitch_effectiveness_limit.max_nm_per_rad | double | scalar | 18.0 |
| fw_param.control_allocation.pitch_effectiveness_limit.min_nm_per_rad | double | scalar | 1.5 |
| fw_param.control_allocation.roll_effectiveness_gain_m3_per_rad | double | scalar | 0.3 |
| fw_param.control_allocation.pitch_effectiveness_gain_m3_per_rad | double | scalar | 0.06 |
| fw_param.control_allocation.surface_limit.roll.max_rad | double | scalar | 0.78539816339744828 |
| fw_param.control_allocation.surface_limit.roll.min_rad | double | scalar | -0.78539816339744828 |
| fw_param.control_allocation.surface_limit.pitch.max_rad | double | scalar | 0.5 |
| fw_param.control_allocation.surface_limit.pitch.min_rad | double | scalar | -0.5 |
| fw_param.trim.speed_table_mps | double | 1*10 | 11.0 12.0 13.0 14.0 15.0 16.0 17.0 18.0 19.0 20.0 |
| fw_param.trim.elevator_rad_table | double | 1*10 | 0.78 0.58528626000000006 0.47933964 0.39430404 0.32620614000000003 0.26530218 0.2239809 0.19048146000000002 0.15873858 0.13448604 |
| fw_param.trim.blend_start_mps | double | scalar | 11.0 |
| fw_param.trim.blend_end_mps | double | scalar | 16.0 |
| fw_param.rate_control.output_limit.max.x | double | scalar | 6.0 |
| fw_param.rate_control.output_limit.max.y | double | scalar | 12.0 |
| fw_param.rate_control.output_limit.max.z | double | scalar | 6.0 |
| fw_param.rate_control.output_limit.min.x | double | scalar | -6.0 |
| fw_param.rate_control.output_limit.min.y | double | scalar | -12.0 |
| fw_param.rate_control.output_limit.min.z | double | scalar | -6.0 |
| fw_param.rate_control.integral_limit.max.x | double | scalar | 0.06 |
| fw_param.rate_control.integral_limit.max.y | double | scalar | 0.1 |
| fw_param.rate_control.integral_limit.max.z | double | scalar | 0.6 |
| fw_param.rate_control.integral_limit.min.x | double | scalar | -0.06 |
| fw_param.rate_control.integral_limit.min.y | double | scalar | -0.1 |
| fw_param.rate_control.integral_limit.min.z | double | scalar | -0.6 |
| fw_param.rate_control.antiwindup_gain.x | double | scalar | 4.0 |
| fw_param.rate_control.antiwindup_gain.y | double | scalar | 4.0 |
| fw_param.rate_control.antiwindup_gain.z | double | scalar | 0.0 |
| fw_param.rate_control.kp.x | double | scalar | 15.0 |
| fw_param.rate_control.kp.y | double | scalar | 39.0 |
| fw_param.rate_control.kp.z | double | scalar | 4.0 |
| fw_param.rate_control.ki.x | double | scalar | 5.0 |
| fw_param.rate_control.ki.y | double | scalar | 5.0 |
| fw_param.rate_control.ki.z | double | scalar | 0.0 |
| fw_param.rate_control.kd.x | double | scalar | 0.2 |
| fw_param.rate_control.kd.y | double | scalar | 0.0 |
| fw_param.rate_control.kd.z | double | scalar | 0.5 |
| fw_param.rate_control.ff.x | double | scalar | 1.5 |
| fw_param.rate_control.ff.y | double | scalar | 0.0 |
| fw_param.rate_control.ff.z | double | scalar | 0.0 |
| fw_param.sample_time.rate_control_s | double | scalar | 0.004 |
| fw_param.sample_time.attitude_control_s | double | scalar | 0.004 |
| fw_param.sample_time.l1_guidance_s | double | scalar | 0.01 |
| fw_param.sample_time.climb_rate_control_s | double | scalar | 0.01 |
| fw_param.sample_time.airspeed_control_s | double | scalar | 0.01 |
| fw_param.filter.rate_alpha | double | scalar | 0.78 |
| fw_param.coordinated_turn.gain | double | scalar | 0.5 |
| fw_param.coordinated_turn.min_airspeed_mps | double | scalar | 8.0 |
| fw_param.coordinated_turn.yaw_rate_limit_rad_s | double | scalar | 0.17453292519943295 |
| fw_param.coordinated_turn.yaw_rate_slew_limit_rad_s2 | double | scalar | 0.52359877559829882 |
| fw_param.attitude_control.kp.x | double | scalar | 0.7 |
| fw_param.attitude_control.kp.y | double | scalar | 3.0 |
| fw_param.attitude_control.ki.x | double | scalar | 0.2 |
| fw_param.attitude_control.ki.y | double | scalar | 1.0 |
| fw_param.attitude_control.kd.x | double | scalar | 0.0 |
| fw_param.attitude_control.kd.y | double | scalar | 0.2 |
| fw_param.attitude_control.antiwindup_gain.x | double | scalar | 4.0 |
| fw_param.attitude_control.antiwindup_gain.y | double | scalar | 3.0 |
| fw_param.attitude_control.integral_limit.max.x | double | scalar | 0.06 |
| fw_param.attitude_control.integral_limit.max.y | double | scalar | 0.1 |
| fw_param.attitude_control.integral_limit.min.x | double | scalar | -0.06 |
| fw_param.attitude_control.integral_limit.min.y | double | scalar | -0.1 |
| fw_param.attitude_control.output_limit.max.x | double | scalar | 0.78 |
| fw_param.attitude_control.output_limit.max.y | double | scalar | 0.35 |
| fw_param.attitude_control.output_limit.min.x | double | scalar | -0.78 |
| fw_param.attitude_control.output_limit.min.y | double | scalar | -0.35 |
| fw_param.l1_guidance.gain | double | scalar | 0.9 |
| fw_param.l1_guidance.min_ground_speed_mps | double | scalar | 8.0 |
| fw_param.l1_guidance.min_distance_m | double | scalar | 20.0 |
| fw_param.l1_guidance.roll_limit_rad | double | scalar | 0.31415926535897931 |
| fw_param.l1_guidance.roll_rate_limit_rad_s | double | scalar | 0.39269908169872414 |
| fw_param.altitude_control.kp | double | scalar | 1.0 |
| fw_param.altitude_control.setpoint_rate_limit.rising_mps | double | scalar | 3.0 |
| fw_param.altitude_control.setpoint_rate_limit.falling_mps | double | scalar | -1.5 |
| fw_param.altitude_control.output_limit.max_mps | double | scalar | 3.0 |
| fw_param.altitude_control.output_limit.min_mps | double | scalar | -1.5 |
| fw_param.climb_rate_control.min_airspeed_mps | double | scalar | 8.0 |
| fw_param.climb_rate_control.feedforward_limit.max_rad | double | scalar | 0.17453292519943295 |
| fw_param.climb_rate_control.feedforward_limit.min_rad | double | scalar | -0.17453292519943295 |
| fw_param.climb_rate_control.output_limit.max_rad | double | scalar | 0.26179938779914941 |
| fw_param.climb_rate_control.output_limit.min_rad | double | scalar | -0.17453292519943295 |
| fw_param.climb_rate_control.kp | double | scalar | 0.15 |
| fw_param.climb_rate_control.ki | double | scalar | 0.1 |
| fw_param.climb_rate_control.antiwindup_gain | double | scalar | 1.0 |
| fw_param.climb_rate_control.integral_limit.max | double | scalar | 0.6 |
| fw_param.climb_rate_control.integral_limit.min | double | scalar | -0.6 |
| fw_param.airspeed_control.kp | double | scalar | 1.2 |
| fw_param.airspeed_control.ki | double | scalar | 0.8 |
| fw_param.airspeed_control.antiwindup_gain | double | scalar | 1.0 |
| fw_param.airspeed_control.integral_limit.max | double | scalar | 0.8 |
| fw_param.airspeed_control.integral_limit.min | double | scalar | -0.8 |
| fw_param.airspeed_control.accel_limit.max_mps2 | double | scalar | 3.5 |
| fw_param.airspeed_control.accel_limit.min_mps2 | double | scalar | -1.5 |
| fw_param.airspeed_control.thrust_feedforward_n | double | scalar | 8.0 |
| fw_param.manual_control.l1_base_m | double | scalar | 90.0 |
| fw_param.manual_control.l1_min_m | double | scalar | 60.0 |
| fw_param.manual_control.l1_max_m | double | scalar | 120.0 |
| fw_param.manual_control.l1_offset_max_m | double | scalar | 30.0 |
| fw_param.manual_control.yaw_on_threshold | double | scalar | 0.8 |
| fw_param.manual_control.yaw_off_threshold | double | scalar | 0.6 |
| fw_param.manual_control.eta_step_rad | double | scalar | 0.3490658503988659 |
| fw_param.manual_control.eta_max_rad | double | scalar | 0.52359877559829882 |
| fw_param.manual_control.altitude_min_m | double | scalar | 5.0 |
| fw_param.manual_control.altitude_max_m | double | scalar | 500.0 |
| fw_param.manual_control.altitude_slew_mps | double | scalar | 3.0 |
| fw_param.manual_control.airspeed_default_mps | double | scalar | 20.0 |
| fw_param.manual_control.airspeed_min_mps | double | scalar | 8.0 |
| fw_param.manual_control.airspeed_max_mps | double | scalar | 25.0 |
| fw_param.manual_control.airspeed_slew_mps2 | double | scalar | 0.5 |
| fw_param.manual_control.active_epsilon | double | scalar | 0.03 |

파라미터 접미사는 단위를 나타낸다. 무차원 이득·비율 및 각 축의 제한은 연결된 신호 단위를 따른 다. 이 표의 sample_time 값은 저장 파라미터이며 모든 블록의 유효 실행 주기 확인 결과가 아니다.


**표 15. FW 주요 입출력**

표 15은 FW 주요 입출력을 정리한다.

| 항목 | 단위/형 | 의미 |
|---|---|---|
| airspeed_sp_mps | double m/s | 목표대기속도, 직선20/선회16 기본 |
| altitude_sp_m | double m | NED 원점상대−D, WorldZ 아님 |
| l1_dist_m | double m | 현재기체와guidance target수평거리 |
| l1_eta_rad | double rad | course 대비target유도각 |
| Vg | double m/s | L1가속도용지상속도 |
| Va | double m/s | 속도PI·상승률feedforward·coordinatedturn |
| Tx 및 body torque | N, N·m | allocator로전달 |

### 5.2.7 제어기 설계 제한사항

18 도 banklimit 으로 계산한기하반경은 실제 경로 오차·지연·풍속을 포함하지 않는다. payload 운동이 pitch 진동의유일원인이라는 근거는 없다. 과거 16m/s 조건의관측과 20m/s 조건의관측을 일반적강건성정리로확대하지 않는다. 제어기이득은 이번문서작업에서 변경하지 않았다.

## 5.3 Flight Mode & Transition Manager

### 5.3.1 비행모드 관리 구조

CSC-03은 상위 6 상태`VTOL Flight Mode Manager`와 하위`Transition Manager`이다. Guard 생성, phase chart, 정책 생성, reset 관리가 협력한다. ROS2의 REQUEST_FW/MC는 VTOLModeCommandBus로 변환될 뿐 완료 flag를 직접 설정하지 않는다. 관련 요구 R-VTOL-SFR-008~010 이다.

### 5.3.2 Stateflow 기반 상태전이 설계


**표 16. chart_158 의 실제 전이 조건**

표 16은 chart_158의 실제 전이 조건을 정리한다.

| SSID | 출발 | 도착 | Guard / label |
|---|---|---|---|
| 2 | 초기 | EngineOff | default |
| 13 | Idle | MCMode | [VTOLModeCommand.flight_start_cmd && ...<br> VTOLModeGuard.mc_idle_entry_ready && ...<br> ~VTOLModeCommand.flight_stop_cmd && ...<br> ~VTOLModeCommand.engine_stop_cmd] |
| 15 | FWTransition | MCMode | [VTOLTransitionStatus.fw_transition_abort_complete] |
| 9 | EngineOff | Idle | [VTOLModeCommand.engine_start_cmd && ...<br> VTOLModeGuard.system_ready && ...<br> ~VTOLModeCommand.engine_stop_cmd] |
| 16 | MCMode | FWTransition | [VTOLModeCommand.mode_to_fw_cmd && ...<br> VTOLModeGuard.fw_transition_entry_ready] |
| 23 | Idle | EngineOff | [VTOLModeCommand.engine_stop_cmd] |
| 25 | MCMode | Idle | [VTOLModeCommand.flight_stop_cmd && ...<br> VTOLModeGuard.mc_idle_entry_ready] |
| 20 | MCTransition | MCMode | [VTOLTransitionStatus.mc_transition_complete] |
| 17 | FWTransition | FWMode | [VTOLTransitionStatus.fw_transition_complete] |
| 18 | FWMode | MCTransition | [VTOLModeCommand.mode_to_mc_cmd && ...<br> VTOLModeGuard.mc_transition_entry_ready] |



[그림 예정: 그림 8. 실제 비행모드 Stateflow 전이도]

- 유형: 상태전이도. 목적: 요청과 Guard 및완료 신호의역할 구분.
- 요소: EngineOff/Idle/MCMode/FWTransition/FWMode/MCTransition.
- 흐름: chart_158 의전이 label 그대로표시; abortcomplete는 MC 로복귀.
- 근거: main.slx chart_158.xml 및 system_param. 연결: CSU-03-01, D-VTOL-TRN-001.

### 5.3.3 MC→FW 정천이 제어

ForwardTransitionEntryGuard는 수직 속도·roll·pitch·양 틸트의평균/차이및확인 시간을 사용한다. 저장 기준은|Vz|≤0.4m/s, roll/pitch15°, tilt 평균 8°, 차이 5°, 확인 0.25s 이다. 비교 연산의경계는 함수 코드를 우선한다. 정천이 AccelHold의 tilt 목표 20°, sweep 준비 Va 최소 14m/s, tilt 오차 4°/차이 6°, 하강 2/상승 3m/s, 고도 손실 6m, 확인 0.5s를 사용한다.

TiltSweep 목표 90°, slew 상승 0.15rad/s 이며완료는 tilt 최소 88°, 차이 8°, Va 최소 15m/s와 hold0.5s 조건을 사용한다. 모델의 정천이 완료와 ROS2 FW_STABILIZE 완료는 별개이다. 계획 예약 450m와 runout200m는 Guard 조건을 대체하지 않는다.

[그림 예정: 그림 9. 전방 천이의 Guard·phase·정책 실행 흐름]

- 유형: 흐름/타이밍도. 목적: MC 수직이륙후 FW 진입까지 공간·시간관계설명.
- 요소: ROS2PREPARE, REQUEST_FW, EntryGuard, AccelHold, TiltSweep, Complete/AbortReturn.
- 흐름: 모드 피드백과 tilt/Va/고도 손실→phase→motor/controllerpolicy.
- 근거: chart_196/257/309/324 및 live_sequence.cpp, supervisor_flight.cpp. 연결: CSU-03-02/04, CSC-07.

### 5.3.4 FW→MC 역천이 제어

BackTransitionEntryGuard는 Va 최소 18m/s,|Vz|≤0.5m/s, roll8°, yawrate5°/s, tilt 최소 88°/차이 10°, 확인 0.3s 조건을 사용한다. 따라 서선회 16m/s 상태에서 즉시역천이를 요청하지않고복귀말단직선에서 20m/s 로회복한다.

DecelHold는 Va 목표 15m/s, 완료속도 16m/s 조건을 갖고 tilt90°를 유지한다. TiltSweep는 Va8m/s, tilt0°목표와±0.3rad/s rate를 사용한다. MotorBlend는 틸트 10°부터 2°사이의정책에따라 MC 출력을 연결한다. Complete 후 ROS2 가수평 속도/자세안정화를 추가 판정한다. 정확한 phase 입력논리는 Transition Manager 의각 policy 함수와 하위조건블록을 함께추적한다.

[그림 예정: 그림 10. 역천이·감속·MC 안정화의 분리된 타이밍]

- 유형: 타이밍/상태흐름도. 목적: reserve300m 와실제 mode/phase 관측의관계.
- 요소: FW_RETURN, BACK_TRANSITION_PREPARE, DecelHold/TiltSweep/MotorBlend, MC_STABILIZE_AFTER_BACK.
- 흐름: Va20 회복→Guard→역천이→MC 속도안정→Home 접근.
- 근거: chart_209/286, system_param.transition.back, supervisor_flight.cpp. 연결: CSU-03-03/04, CSU-07-02/03.

### 5.3.5 비행모드 전환 승인 및 거부 조건

Idle 진입 Guard는 틸트 MC 정합, 정지속도 0.2m/s 및 0.5s 확인을 사용한다. EngineStart 에는 system_ready 와상충 engine_stop 부재, FlightStart 에는 mc_idle_entry_ready 및 stop 명령부재가필요하다. 모델 pending은 5 초, ROS 요청 timeout은 별도 4 초설정이다. Source 승인 service 가성공해도 ModeGuard 가 false 이면기체모드는 전환되지않는다.

### 5.3.6 천이 과정의 제어출력 선택 및 전환

Transition Tilt/Airspeed/Surface/Controller/MotorPolicy와 ControlFlagsManager 가출력 선택을 담당한다. MC/FW 제어기를 새로생성하거나한번에전체교체하지 않는다. 전방은 앞모터 MC/FW 혼합과뒤모터 fade, 역방향은 phase 별 FW 추력해제와 MC 혼합으로 연결한다. enable/reset은 적분기누적과목표초기화에도영향을 주므로출력모터가동만으로 제어기상태를 추정하지 않는다.

### 5.3.7 비정상 천이 및 오류 처리

전방 abort 검출은 하강 4m/s, 상승 6m/s, roll45°, pitch50°, tilt 차 17°및 tilt 범위−10~105°등과 0.1s 확인조건을 사용한다. abort 후틸트 MC 복귀조건을 확인하여 MCMode 로돌아간다. 역방향의별도 abortchart는 확인되지 않았다. ROS2timeout은 임무실패처리이며실제 modelphase를 자동으로 강제완료시키지않는다.


**표 17. 모드 Guard·천이 저장 파라미터 — param.sldd data/chunk0.xml**

표 17은 모드 Guard·천이 저장 파라미터 — param.sldd data/chunk0.xml을 정리한다.

| 항목 | 형 | 배열 크기 | 저장 값 |
|---|---|---|---|
| system_param.mode_guard.mc_tilt_tolerance_rad | double | scalar | 0.034906585039886591 |
| system_param.mode_guard.stationary_speed_limit_mps | double | scalar | 0.2 |
| system_param.mode_guard.idle_entry_hold_time_s | double | scalar | 0.5 |
| system_param.mode_guard.fw_transition.vz_abs_max_mps | double | scalar | 0.4 |
| system_param.mode_guard.fw_transition.roll_abs_max_rad | double | scalar | 0.26179938779914941 |
| system_param.mode_guard.fw_transition.pitch_abs_max_rad | double | scalar | 0.26179938779914941 |
| system_param.mode_guard.fw_transition.tilt_avg_abs_max_rad | double | scalar | 0.13962634015954636 |
| system_param.mode_guard.fw_transition.tilt_diff_max_rad | double | scalar | 0.087266462599716474 |
| system_param.mode_guard.fw_transition.confirm_time_s | double | scalar | 0.25 |
| system_param.mode_guard.mc_transition.airspeed_min_mps | double | scalar | 18.0 |
| system_param.mode_guard.mc_transition.vz_abs_max_mps | double | scalar | 0.5 |
| system_param.mode_guard.mc_transition.roll_abs_max_rad | double | scalar | 0.13962634015954636 |
| system_param.mode_guard.mc_transition.yaw_rate_abs_max_rad_s | double | scalar | 0.087266462599716474 |
| system_param.mode_guard.mc_transition.tilt_min_rad | double | scalar | 1.53588974175501 |
| system_param.mode_guard.mc_transition.tilt_diff_max_rad | double | scalar | 0.17453292519943295 |
| system_param.mode_guard.mc_transition.confirm_time_s | double | scalar | 0.3 |
| system_param.transition.fw_abort.vz_descent_max_mps | double | scalar | 4.0 |
| system_param.transition.fw_abort.vz_climb_abs_max_mps | double | scalar | 6.0 |
| system_param.transition.fw_abort.roll_abs_max_rad | double | scalar | 0.78539816339744828 |
| system_param.transition.fw_abort.pitch_abs_max_rad | double | scalar | 0.87266462599716477 |
| system_param.transition.fw_abort.tilt_diff_max_rad | double | scalar | 0.29670597283903605 |
| system_param.transition.fw_abort.tilt_min_rad | double | scalar | -0.17453292519943295 |
| system_param.transition.fw_abort.tilt_max_rad | double | scalar | 1.8325957145940461 |
| system_param.transition.fw_abort.confirm_time_s | double | scalar | 0.1 |
| system_param.transition.back.decel_airspeed_target_mps | double | scalar | 15.0 |
| system_param.transition.back.decel_complete_airspeed_mps | double | scalar | 16.0 |
| system_param.transition.back.decel_tilt_target_rad | double | scalar | 1.5707963267948966 |
| system_param.transition.back.sweep_airspeed_target_mps | double | scalar | 8.0 |
| system_param.transition.back.sweep_tilt_target_rad | double | scalar | 0.0 |
| system_param.transition.back.tilt_slew_rate_up_rad_s | double | scalar | 0.3 |
| system_param.transition.back.tilt_slew_rate_down_rad_s | double | scalar | -0.3 |
| system_param.transition.back.motor_blend_start_tilt_rad | double | scalar | 0.17453292519943295 |
| system_param.transition.back.complete_tilt_max_rad | double | scalar | 0.034906585039886591 |
| system_param.transition.back.motor.mc_blend_start_rad | double | scalar | 0.17453292519943295 |
| system_param.transition.back.motor.mc_blend_complete_rad | double | scalar | 0.034906585039886591 |
| system_param.transition.fw.accel_hold_tilt_target_rad | double | scalar | 0.3490658503988659 |
| system_param.transition.fw.sweep_ready_airspeed_min_mps | double | scalar | 14.0 |
| system_param.transition.fw.sweep_ready_tilt_tolerance_rad | double | scalar | 0.069813170079773182 |
| system_param.transition.fw.sweep_ready_tilt_diff_max_rad | double | scalar | 0.10471975511965977 |
| system_param.transition.fw.sweep_ready_vz_descent_max_mps | double | scalar | 2.0 |
| system_param.transition.fw.sweep_ready_vz_climb_abs_max_mps | double | scalar | 3.0 |
| system_param.transition.fw.sweep_ready_altitude_loss_max_m | double | scalar | 6.0 |
| system_param.transition.fw.sweep_ready_confirm_time_s | double | scalar | 0.5 |
| system_param.transition.fw.complete_tilt_min_rad | double | scalar | 1.53588974175501 |
| system_param.transition.fw.complete_tilt_diff_max_rad | double | scalar | 0.13962634015954636 |
| system_param.transition.fw.complete_airspeed_min_mps | double | scalar | 15.0 |
| system_param.transition.fw.complete_hold_time_s | double | scalar | 0.5 |
| system_param.transition.fw.abort_return_tilt_abs_max_rad | double | scalar | 0.034906585039886591 |
| system_param.transition.fw.abort_return_tilt_diff_max_rad | double | scalar | 0.13962634015954636 |
| system_param.transition.fw.tilt_sweep_target_rad | double | scalar | 1.5707963267948966 |
| system_param.transition.fw.tilt_slew_rate_up_rad_s | double | scalar | 0.15 |
| system_param.transition.fw.tilt_slew_rate_down_rad_s | double | scalar | -0.15 |
| system_param.transition.fw.motor.front_blend_start_rad | double | scalar | 0.3490658503988659 |
| system_param.transition.fw.motor.front_blend_end_rad | double | scalar | 1.5707963267948966 |
| system_param.transition.fw.motor.front_full_fw_min_rad | double | scalar | 1.53588974175501 |
| system_param.transition.fw.motor.rear_fade_start_rad | double | scalar | 0.52359877559829882 |
| system_param.transition.fw.motor.rear_fade_end_rad | double | scalar | 1.5707963267948966 |
| system_param.transition.fw.motor.rear_zero_min_rad | double | scalar | 1.53588974175501 |
| system_param.sample_time.transition_manager_s | double | scalar | 0.01 |
| system_param.manual_control.sample_time_s | double | scalar | 0.01 |

파라미터 접미사는 단위를 나타낸다. 무차원 이득·비율 및 각 축의 제한은 연결된 신호 단위를 따른 다. 이 표의 sample_time 값은 저장 파라미터이며 모든 블록의 유효 실행 주기 확인 결과가 아니다.


## 5.4 Actuator Control & Mixing

### 5.4.1 구동기 제어 구조

CSC-04는 MC/FWcontrol allocation, VTOL Actuator Mixer, VTOL Actuator Interface 이다. 정책결정은 CSC-03, 실제 후단출력혼합은 CSC-04 로구분한다. 모터는 4 개, 앞쪽 index1/3(모델 1-based), 뒤쪽 2/4 이다. 틸트각은 Front-Right/Front-Left2 개이다.

[그림 예정: 그림 11. 모터·틸트·제어면 allocation 과 mixing]

- 유형: 블록도. 목적: 모터순서와 mode 별선택을 명확화.
- 요소: MCallocator, FWallocator, spool, MotorPolicy, TiltPolicy, SurfacePolicy, ROS 출력.
- 흐름: 추력·모멘트→각 allocator→mode 별혼합→joint/motorbridge.
- 근거: system_194/651/963/2017/1659.xml, chart_401/410/417/438. 연결: CSU-04-01~04.

### 5.4.2 로터 추력 명령 생성

MCallocator는 총추력 Tcol과 roll/pitch/yaw 모멘트에비대칭전후 arm과 thrust_alpha를 사용한다. 단순대칭 quad mixer 계수를 임의대입하지 않는다.

**식 12. MC 로터별 추력 배분**

식 (12)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\mathbf F=\boldsymbol\alpha T_{col}+\frac14
\begin{bmatrix}
-\tau_x/l_y+\tau_y/l_f+\tau_z/k_m\\
\tau_x/l_y-\tau_y/l_r+\tau_z/k_m\\
\tau_x/l_y+\tau_y/l_f-\tau_z/k_m\\
-\tau_x/l_y-\tau_y/l_r-\tau_z/k_m
\end{bmatrix}.\tag{12}
$$

입력총추력[N], body 모멘트[N·m], arm[m], 출력 F[N]이다. lf0.34318403, lr0.35681597, ly0.35, alpha=[0.2552516,0.2447484,0.2552516,0.2447484]이다. km은 actuator_param.moment_constant 의실제 코드분모이며명칭만으로 다른 공력계수로바꾸지않는다. 근거 system_651, D-VTOL-ACT-001.

**식 13. 모터 추력에서 각속도 명령 변환**

식 (13)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\omega_i=\operatorname{clip}\left(\sqrt{\frac{\operatorname{clip}(F_i,0,k_f\omega_{max}^2)}{k_f}},\omega_{min},\omega_{max}\right).\tag{13}
$$

F[N], kf는 motor_constant, omega[rad/s]이다. 목적은 Gazebo 모터계약에맞는 속도산출이며 system_194의 Saturation/Divide/Sqrt 가근거다. 음수추력을 sqrt 에넣지않는다. 이식과출력모터방향 부호매핑은 구분한다.

### 5.4.3 틸트각 명령 생성

TiltCommandMixer는 TiltPolicy.candidate_rad 를[FR, FL]동일값으로 확장한다. phase 판정은 upstreampolicy 이며이함수는 모드를 재판정하지 않는다. rate limit은 정천이±0.15, 역천이±0.3rad/s 정책이다. 실제 joint 순서와메시지배열순서는 Actuator Interface 및 bridge 에서 다시확인해야 한다.

### 5.4.4 고정익 제어면 명령 생성

FWallocator는 dynamicpressure 기반효율계수, roll/pitch 모멘트와 trim lookup을 사용한다. dynamicpressure 상한 500Pa, roll 효율 8~80, pitch 효율 1.5~18 의저장제한이있다. trim 표의 Va11~20m/s와 elevator 각을 보간하며 surface_enable 에따라 출력 선택한다. 표의 11m/strim0.78rad와 pitchsurface 제한±0.5rad는 서로다른 위치이므로 더해진 trim 의최종 포화경로는 모델배선 검토항목으로 남긴다. 모든 FWsurface를 일률적인 rudder/aileron 규약으로 치환하지 않는다.

### 5.4.5 모드별 구동기 명령 혼합 및 제한

**식 14. 천이 중 전·후방 모터 속도 혼합**

식 (14)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\omega_{1,3}=w_{MC}\omega_{MC,1,3}+w_{FW}\omega_{FW,1,3},\qquad
\omega_{2,4}=w_{rear}\omega_{MC,2,4},\qquad 0\le w\le1.\tag{14}
$$

입력모터 속도[rad/s]와무차원 policyweight, 출력최종 속도[rad/s]이다. 목적은 전환시출력연속혼합이며 chart_401 근거다. **추력이아닌 각속도 공간의선형혼합**이다. FWMode는 앞 FW 출력·뒤 0 으로 명시한다. MCspool은 Idle thrust[1.28,1.23,1.28,1.23]N 과상승/하강 2 초설정을 사용한다. 혼합 weight 합이항상 1 인지모든 phase 에대해가정하지 않는다.


**표 18. 구동기·기체 공통 저장 파라미터 — param.sldd data/chunk0.xml**

표 18은 구동기·기체 공통 저장 파라미터 — param.sldd data/chunk0.xml을 정리한다.

| 항목 | 형 | 배열 크기 | 저장 값 |
|---|---|---|---|
| actuator_param.limit.motor_max | double | scalar | 1500.0 |
| actuator_param.limit.tilt_max_rad | double | scalar | 1.5707963267948966 |
| actuator_param.limit.surface_max_rad | double | scalar | 0.78539816339744828 |
| actuator_param.limit.motor_min | double | scalar | 0.0 |
| actuator_param.limit.tilt_min_rad | double | scalar | 0.0 |
| actuator_param.limit.surface_min_rad | double | scalar | -0.78539816339744828 |
| actuator_param.motor_constant | double | scalar | 2.0E-5 |
| actuator_param.moment_constant | double | scalar | 0.06 |
| actuator_param.sample_time.tilt_s | double | scalar | 0.01 |
| actuator_param.sample_time.motor_s | double | scalar | 0.01 |
| actuator_param.sample_time.surface_s | double | scalar | 0.01 |
| vehicle_param.gravity_mps2 | double | scalar | 9.81 |
| vehicle_param.mass_kg | double | scalar | 5.135 |

파라미터 접미사는 단위를 나타낸다. 무차원 이득·비율 및 각 축의 제한은 연결된 신호 단위를 따른 다. 이 표의 sample_time 값은 저장 파라미터이며 모든 블록의 유효 실행 주기 확인 결과가 아니다.


## 5.5 Path Generation & Management

### 5.5.1 경로 생성 소프트웨어의 구성 및 입력 데이터

CSC-05는 coverage.cpp, recon_config.cpp, recon.cpp, terrain.cpp와 ROSrecon_interface를 사용한다. `prepare_recon_config(json,root,origin,home,offline_audit)`가공통진입점이다. `mission_plan`은 Preview 실행경로이고 MissionNode의 configurecallback은 비동기로준비한다. 동일수학구현을 사용하므로 Preview와 APPLY 의계산알고리즘을 별도 복제한것이 아니다.

입력은 GUI2 꼭짓점으로 생성한 4 개 rectanglecorner, 관측 Home/원점, terrainprofile, 기본 missionconfig 이다. 최종 GUI 에서는 사용자에게이득이나속도·반경파라미터를 직접받지않고영역·계산·시작·수동·RTH를 제공한다. 기본파일의 Worldpolygon 은±800 으로**1.6×1.6km**이며 terrain 전체 2×2km 와혼동하지 않는다. 실제 APPLY 경로의 polygon_wgs84와 World 변환이필요하므로 JSON 파일만직접함수에넣는 임의실행절차를 가정하지 않는다.

**표 19. 경로 자료구조와 불변성**

표 19은 경로 자료구조와 불변성을 정리한다.

| 실제 자료형 | 필드 | 의미/수명 |
|---|---|---|
| Point3 | x,y,z | World좌표[m] 또는명시문맥의3성분 |
| PathPose | x,y,heading | WorldXY, +X에서CCW rad |
| RoutePoint | world,heading,scan,lane | 경로위치,접선,스캔여부,라인ID(-1비Scan) |
| CoverageConfig | agl_m,airspeed_mps,radius_m,bank_limit_rad 등 | 기하·광학·제약 |
| CoveragePlan | route,distance_m,spacing_m,coverage_fraction,uncovered_samples,coverage_cell_m | 계획과기하평가 |
| ReconMission | terrain,frame,config,scan,return_route,home_world,lookahead_m 등 | APPLY후공유읽기전용임무 |
| PreparedRecon | mission,snapshot_json 등 | 준비결과와GUI표시계약 |

[그림 예정: 그림 12. 직사각형 입력과 후보 경로 생성 구조]

- 유형: 처리흐름도. 목적: 하나의입력에서 제약검사와시간비교까지 표시.
- 요소: 관측원점, rectangle, terrain, 반경 5 종×entry3×return3, geometry/altitude/speed 검사.
- 흐름: 입력검증→후보계산→부적합이유기록→최소추정시간선택→snapshot.
- 근거: recon_config.cpp, coverage.cpp, config/mission.json. 연결: CSU-05-01~03.

### 5.5.2 경로 생성 알고리즘 및 수학적 정의

직사각형짧은 변≥600m, 긴변≥800m, 두변≤2000m를 검사한다. 추가 로 terrain 경계, 최소직선 300m,2~100lane, 단일 U-turn 형상조건을 만족해야 한다. 입력범위를 만족해도 feasibility 실패가가능하다. 일반 polygon/contour 전략코드는 남아있지만 현재 배포기본은 rectangle 이다.

**식 15. 직사각형 로컬 좌표 변환과 lane 배치**

식 (15)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\mathbf q=R(-\theta)\mathbf p_{XY},\quad x_0=x_{min}+m+R_t,\quad x_1=x_{max}-m-R_t,\quad
n=\left\lfloor\frac{y_{max}-y_{min}-2m}{2R_t}\right\rfloor+1,\quad
y_j=\frac{y_{min}+y_{max}-2R_t(n-1)}2+2R_tj.\tag{15}
$$

목적은 선회가 ROI 안에들어오도록직선양끝을 반경만큼후퇴시키는 것이다. p/q/x/y/m/Rt 는[m], theta[rad], j=0..n−1 이다. m은 ROI 여유기본 60m 이며 Rt는 turnradius 이다. 근거 coverage.cpp rectanglebranch, D-VTOL-PATH-001. 실제 경로는 다시 R(theta)로 World 에돌린다.

**식 16. 인접 lane 사이 단일 반원 연결**

식 (16)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
x(t)=x_e+dR_t\sin t,\qquad y(t)=y_c-vR_t\cos t,\qquad 0\le t\le\pi.\tag{16}
$$

xe는 직선끝 x, yc는 인접 lane 중간 y, d/v는 방향 부호±1 이다. 좌표[m], t[rad]이며목적은 lane 간한번의 180 도 U-turn 이다. 근거 coverage.cpp. lane 간격 2Rt 이므로 추가 소원형선회없이연결한다. ROI 여유 60m는 관측추종오차를 고려한계획여유이며실제 기체가항상 ROI 안에있다는 증명은 아니다. 진입·복귀 corridor는 ScanROI 밖일수있다.

**식 17. 계획 bank 한계에 따른 선회반경 필터**

식 (17)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
R_{min}=\frac{V_a^2}{g\tan\phi_{max}}.\tag{17}
$$

**B: 정상 수평 선회 이론을 계획 필터에사용.** Va[m/s], g[m/s²], phi_max=18°, R[m]이다. 16m/s 에서약 80.3m 이므로 자동후보는 100,95,90,85,81m 이고간격 200,190,180,170,162m 이다. 요청규칙의하한 80m 와실제자동최소 81m 를구분한다. 20m/s 에서는같은 bank 로더큰반경이필요하므로선회전감속한다. 실제바람·지연·양력여유증명이아니다.

진입/복귀연결은 기존 curvature_connector의 LSL/RSR/LSR/RSL 형태를 사용한다. fullDubins의 CCC 종류를 모두비교하는 구현으로 기술하지 않는다. outerloop는 5 반경×3entry×3return=45 조합, innerloop는 방향·lane 순서·출발방향후보를 검토한다. corridor 대안은 terrain 경계에서 250m 안쪽위치이며최종 terrain2km 에서는 대략±750m 이다.

**식 18. 후보 임무시간 비용**

식 (18)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
J=\sum_i\frac{2\Delta s_i}{v_i+v_{i+1}}+T_{MC,up}+25.90+21.30+T_{MC,return}+10.\tag{18}
$$

거리 ds[m], 속도[m/s], 모든시간[s]이다. 목적은 가능후보중시간 최소선택이며 recon_config.cpp/route_duration_s 가근거다. 전·역천이상수는 기존 특정 시험에근거한계획값이지상시관측값이 아니다. MC 시간은 1m/s 상승,2m/s 수평접근,0.3m/s 하강의계획가정으로 계산한다. 최종 선정은 전역최적해라고기술하지 않는다.

고도계획은 terrainfloor와 cruise/enrouteclimb/descent를 결합한다. scanfloor=terrain+50m, transitfloor=terrain+30m, minimum20+margin5 이다. 목표 cruiseWorldZ290m 이며 50m는 모든 지점의고정 AGL 이 아니다. 낮은 지형에서는 AGL 이크게증가한다. 초기 MC 이륙 80m 후 FW 로상승하며 복귀는 Home 기준 55m 부근으로 낮춘다.

**식 19. 전후방 terrain altitude envelope**

식 (19)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
z_i\leftarrow\max(z_i,z_{i+1}-k_{up}\Delta s_i)\quad(역방향),\qquad
z_{i+1}\leftarrow\max(z_{i+1},z_i-k_{down}\Delta s_i)\quad(정방향).\tag{19}
$$

z는 World[m], ds 수평 거리[m], k 는[m/m]이다. 현재 계획 1m/s/20m/s 에해당하는 0.05slope를 사용한다. 목적은 미래고지대를 앞서상승하고하강도가능하게하는 최소 floorenvelope 이며 recon.cpp altitude_profile 이 근거다. terrainfloor를 65m 이하로강제잘라충돌경로를 만들지않는다.

**식 20. 단계형 순항 고도 의도값**

식 (20)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
z_d(s)=\min\{z_{cruise},z_{start}+k_{up}s,z_{end}+k_{down}\max(0,S-s-100)\}.\tag{20}
$$

s, S는 경로진행/총수평 거리[m], z는 World[m]이다. 목적은 MC 시간을 줄이면서 FW 상승·하강을 계획하는 것이다. 근거 recon_config.cpp의 cruiseprofile 처리이다. 실제 최종 z는 terrainfloor 와위 envelope를 함께적용하므로이식단독값이 아니다. 마지막 100m는 높이안정구간이며 terminal 높이+0.5m 조건과단계간연결가능성을 검사한다. 불가능하면 거부하고 allow_climb_circles=false 인현재 기본에서는 숨은 상승원형선회를 추가 하지 않는다.

### 5.5.3 경유점·경로 구간 관리

route는 5m 기하 sample 로생성하고중간지형을 1m 간격으로 점검한다. 전·역천이 corridor는 별도 검사한다. normalize_route는 위치뿐아니라고도·heading·scan 의미가같은 중복점만제거한다. 수직만변하는 FWterminalsegment는 거부한다. scan=falseconnector를 Scan 촬영진행과혼동하지 않는다.

[그림 예정: 그림 13. RoutePoint·lane·segment cursor 와 경로 갱신]

- 유형: 자료구조/경로개념도. 목적: 평행 lane 간잘못된최근접점전환방지.
- 요소: world/heading/scan/lane, 현재 segment, endpointplane, lookahead, returnroute.
- 흐름: 순차 segment 검사→전방 target→remaining→phase 판정.
- 근거: coverage.hpp/coverage.cpp, supervisor_recon.cpp. 연결: CSU-05-02, CSU-06-02.

Coverage 라이브러리는 polygon 내 terraincell을 검사하고 cameraFOV 및가림 ray 교차를 통해 coveredbool 의합집합을 계산한다. 겹쳐촬영된 cell은 한번만계수한다. 이는 연속면적의정확한 해나실제 획득영상평가가아니다. 최종 config는 evaluate_geometric_coverage=false, minimum_geometric_coverage=0 이므로 전체촬영완료를 선정조건으로 요구하지 않는다.

### 5.5.4 경로 갱신 및 도달 판단

APPLY 후임무 ID/설정은 고정된다. 자동 RTH 나수동후 RTH는 현재 위치와 course를 기준으로 연결경로를 만들고 terrain/radius 조건을 검증한뒤사용한다. Scan 말단은 후속 returnroute 까지 lookahead를 이어불필요한 끝점회전을 줄인다. backendContinueScan은 존재하나최종 GUI 의수동복귀운용은 RTH를 기본으로 한다.

## 5.6 Guidance Command Generation

### 5.6.1 유도 알고리즘 전체 구조 및 입출력

CSC-06 의핵심은 coverage.cpp의 route_guidance와 supervisor_recon.cpp, supervisor_flight.cpp 이다. 출력은 MC의 N/E/D/yaw 또는 FW의 Va/h/L1/eta 이고 actuator 출력이 아니다. 입력에는 경로, 현재 NED/World 위치, velocity, 현재 cursor, terrain, mode, simulationtime 이필요하다. 위치나 속도가 비유한하거나 지상속도 0.1m/s 미만이면 FWguidance 가거부된다.

### 5.6.2 경로 및 기체 상태의 좌표계 정의

**식 21. World 와 local NED 및 고도 관계**

식 (21)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
X=o_X+E,\quad Y=o_Y+N,\quad Z=o_Z-D,\qquad h=-D=Z-o_Z,\qquad AGL=Z-H(X,Y).\tag{21}
$$

모든위치·고도는[m], o는 EngineOff 에서 관측한 NED 원점의 World 위치, H는 heightmapWorld 높이이다. 목적은 동일 경로를 Gazebo·ROS2·제어기에정합시키는 것, 근거 terrain.cpp/GeographicFrame 및 chart_48 이다. WorldZ290을 명령 h290 으로 직접보내면원점높이만큼오류가생긴다.

**식 22. Heading 변환과 지상 course**

식 (22)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\psi_{world}=\frac\pi2-\psi_{NED},\qquad
\chi_{NED}=\operatorname{atan2}(V_E,V_N),\qquad
(v_X,v_Y)=(V_E,V_N).\tag{22}
$$

각[rad], 속도[m/s]이며 Worldheading 은+X 에서 CCW, NEDcourse는 North 에서 clockwise 이다. 목적은 경로접선과제어기유도각의부호정합, 근거 coverage.hpp/coverage.cpp/supervisor_recon.cpp 이다. heading과 bodyyaw는 바람이있으면같지않다.

WGS84는 spherical_coordinates 의기준위도·경도·고도를 사용하여 ECEF 차를 ENU 로회전한다. 지구타원체상수 a6378137m, e²0.006694...를 사용한다. 최종 원점 관측은 odom과 GNSS를 비교하며 사용자입력 polygon의 z를 그대로비행목표로사용하지 않는다.

### 5.6.3 멀티콥터 유도명령 생성 — NED 위치 및 Yaw

이륙은 MCMode 진입시현재 N/E를 포착하고 D 목표를 takeoff 높이만큼감소시킨다. 초기 yaw는 계획 departureheading 으로 정렬한다. MC 수동후 RTH는 이전 MissionMC 목표를 재사용하지 않고현재 위치/yawhold를 설정한후 Home 접근한다. 멀리있는 MC를 자동 FW 로재천이시키는 복귀기능은 현재 확인되지 않는다.

**식 23. MC Home 접근의 목표 이동과 동시 하강**

식 (23)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
\Delta\mathbf p_{XY}=\frac{\mathbf p_{home,XY}-\mathbf p_{sp,XY}}{\|\mathbf p_{home,XY}-\mathbf p_{sp,XY}\|}\min(2\Delta t,\|\mathbf p_{home,XY}-\mathbf p_{sp,XY}\|),\quad
\Delta Z=\operatorname{clip}(Z_{floor}-Z_{sp},-0.3\Delta t,1\Delta t).\tag{23}
$$

좌표 World[m], dt[s], 수평 속도 2m/s, 하강 0.3/상승 1m/s 이다. 목적은 수평접근과하강을 함께수행하여 MC 운용시간을 줄이는 것, 근거 supervisor_flight.cpp와 recon.cpp mc_home_corridor_floor 이다. norm0 이면 XY 이동 0 이다. 실제 고도가 floor−0.3 이상이면서목표와수평오차 2m 미만일때만수평목표를 전진시키며, 하강은 고도추종오차 0.5m 이상일때동결한다. 현재 고도자체를 floor 로올리지않아불필요한 재상승을 방지한다.

floor는 현재→Home 수평 corridor를 1m 간격및측방±5m 로조회하여 terrain+25m를 확보한다. Home 수평오차 0.3m 와안정 hold를 확인한후최종 착륙은 수평목표를 고정하고 D를 증가시킨다. dt 상한 0.2s, 접촉후에는 추가 하강을 계속적분하지 않는다.

[그림 예정: 그림 14. MC 현재 위치 포착과 대각선 Home 접근]

- 유형: 측면/평면유도개념도. 목적: terrainfloor 와현재 고도분리.
- 요소: 현재 hold, Home, corridorfloor, XY 진행 gate, Zslew, landing 전환.
- 흐름: manual 복귀또는 역천이안정→동시 XY/Z 접근→Home 고정하강.
- 근거: supervisor_flight.cpp, recon.cpp. 연결: CSU-06-03, CSU-07-03.

### 5.6.4 고정익 유도명령 생성 — Va, h, L1, Eta

경로의현재 segment a→b 에기체 p를 투영하고그투영점에서 경로를 따라 90m 진행한 target q를 찾는다. 경로가꺾이면남은 lookahead를 다음 segment 로넘긴다. 마지막끝점이후 에도마지막접선방향으로 연장하여 L1 이 0 으로 수축하거나뒤쪽점을 쫓아재선회하는 현상을 방지한다. 완료판정에는 가상연장점이아닌 진짜끝점을 사용한다.

**식 24. Segment 투영과 실제 L1·Eta**

식 (24)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
u=\operatorname{clip}\left(\frac{(\mathbf p-\mathbf a)\cdot(\mathbf b-\mathbf a)}{\|\mathbf b-\mathbf a\|^2},0,1\right),\quad
\mathbf p_\perp=\mathbf a+u(\mathbf b-\mathbf a),\quad
L_1=\max(\|\mathbf q-\mathbf p\|,1),\quad
\eta=\operatorname{wrap}_{[-\pi,\pi]}\{\operatorname{atan2}(q_X-p_X,q_Y-p_Y)-\operatorname{atan2}(v_X,v_Y)\}.\tag{24}
$$

p/a/b/q는 WorldXY[m], u 무차원, eta[rad], L1[m]이다. q는 p_perp 에서 경로 상 90m 전방점이지기체 앞 90m 원점이 아니다. 근거 route_guidance, D-VTOL-GUID-002. 따라 서**lookahead_m=90은 고정설정이고 L1은 매 tick 변하는 기하량**이다. 모델내 L1 최소 20m는 ROS 계산최소 1m 와별도 의후단제약이다.

**식 25. FW 목표 고도 preview 와 slew**

식 (25)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
s_{preview}=s+\max(V_{a,turn},V_{a,straight})T_{resp},\quad
h_{desired}=\max(z_{profile}(s_{preview}),H(X,Y)+20+5)-o_Z,\quad
h_{sp}^k=h_{sp}^{k-1}+\operatorname{clip}(h_{desired}-h_{sp}^{k-1},-\dot h_{max}\Delta t,\dot h_{max}\Delta t).\tag{25}
$$

s[m], Tresp 기본 2s, 속도[m/s], h/Z[m], hdot 기본 1m/s 이다. 목적은 미래 profile을 미리추종하면 서현재 terrainfloor 도확보하는 것이며 supervisor_recon.cpp의 profile_target 호출이 근거다. preview 거리는 측정 Vg 가 아니라 설정된 turn/straight 속도의 최댓값×2 초이며 현재 기본 40m 이다. 계획의 200mterrainlookahead 필드를 곧바로 200m 구간최대고도로해석하지 않는다.

**식 26. 선회 감속을 위한 속도 envelope**

식 (26)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
v_i\le\sqrt{v_{i+1}^2+2a\Delta s_i}\quad(후방감속검사),\qquad
v_{i+1}\le\sqrt{v_i^2+2a\Delta s_i}\quad(전방가속검사),\qquad
v_{cmd}^k=v_{cmd}^{k-1}+\operatorname{clip}(v_d-v_{cmd}^{k-1},-a\Delta t,a\Delta t).\tag{26}
$$

v[m/s], a 기본 0.5m/s², ds[m], dt[s]이다. 곡률구간 16, 직선 20 의기본 profile 앞에서 lookahead90+40=130m 감속구역을 먼저표시하고전후방 envelope를 적용한다. 20→16 의등감속거리 144m는 해당가정의계산값이며실측감속보장거리가아니다. 근거 recon.cpp route_speed_profile 및 supervisor_recon.cpp, D-VTOL-GUID-004.

[그림 예정: 그림 15. FW L1·Eta 의 실제 기하와 altitude·speed profile]

- 유형: 평면기하/거리축 profile 도. 목적: L1 과경로 lookahead 의차이설명.
- 요소: a, b, p, p_perp, q, groundcourse, eta,90m 경로거리, Va16/20, World 고도와 terrain.
- 흐름: 현재 segment→target→L1/eta; progress→previewz/속도→slew→command.
- 근거: coverage.cpp route_guidance, recon.cpp, supervisor_recon.cpp. 연결: CSU-06-02/04.

### 5.6.5 경로 오차 계산 및 경로 추종 조건

**식 27. 횡오차와 순차 segment 완료 조건**

식 (27)의 계산 목적과 기호·단위·구현 근거는 식 아래에 기술한다.

$$
e_\perp=\frac{|(p_X-a_X)(b_Y-a_Y)-(p_Y-a_Y)(b_X-a_X)|}{\|\mathbf b-\mathbf a\|},\quad
e_\perp\le L_{ahead}/2,\quad (\mathbf p-\mathbf b)\cdot(\mathbf b-\mathbf a)\ge0,\quad\mathbf v\cdot(\mathbf b-\mathbf a)>0.\tag{27}
$$

거리[m], 속도[m/s]이며목적은 지나간끝점의방향성있는 완료판정이다. 기본허용횡오차 45m 이다. 마지막 segment는 추가 로끝점거리<lookahead90m를 요구한다. 근거 coverage.cpp. 전역최근접 point를 매번선택하지않으므로인접 lane 으로 진행률이점프하는 것을 억제한다. 이허용값은 평균추종성능의검증결과가아니다.

remaining은 현재 segment 잔여(1−u)길이와후속 segment 길이의합이다. scanprogress 와전체임무진행은 의미가다르다. GUI 전체진행표시가최종 정지완료를 대체하지 않도록 COMPLETE/mode를 별도 로표시한다.

### 5.6.6 유도명령 제한조건과 예외처리

비유한상태, 유효수평 segment 부재, 수직만있는 FW 끝 segment, terrain 조회실패는 예외이다. runtime 실제 AGL20m 미만은 실패 조건이며 자동으로 지형을 관통하는 새 고도를 명령하지 않는다. FailFWhold는 가능할 때 eta0/현재 고도 유지로 연결하지만 이를 장애물회피나모든 방향의 안전 경로로 평가하지 않는다. commandage·simulationepoch 검사는 구식목표재사용을 제한한다.

## 5.7 Mission Sequencing & Automatic Mode Scheduling

### 5.7.1 자율비행 임무 단계 정의

**표 20. 실제 자동 E2E 단계와 전이 관측**

표 20은 실제 자동 E2E 단계와 전이 관측을 정리한다.

| 단계 | 목표/모드 | 다음단계판정 |
|---|---|---|
| READY | EngineOff, 준비상태 | 적용된임무와명시START |
| AUTHORITY_PREPARE/ACQUIRE | 현재hold목표·Mission소스 | prepare/서비스결과와유효stream |
| ENGINE_START | op1 | 실제Idle관측 |
| FLIGHT_START | op3 | 실제MCMode관측 |
| MC_TAKEOFF/MC_STABILIZE | N/Ehold,D감소,yaw정렬 | 위치·속도·자세안정hold |
| STAGE2_COMPLETE/FORWARD_TRANSITION_PREPARE | MC고도유지,출발heading | 전방준비조건 |
| FORWARD_TRANSITION | op5 | 실제FWTransition→FWMode |
| FW_STABILIZE | Va/h안정 | 안정조건 |
| FW_ENTRY/SURVEY | routeguidance | scanflag/segment진행 |
| FW_RETURN | 현재또는정규returnroute | 실제route완료 |
| BACK_TRANSITION_PREPARE/TRANSITION | Va20,op6 | Guard와실제MCMode |
| MC_STABILIZE_AFTER_BACK | 현재위치감속hold | 수평/수직/자세안정 |
| MC_HOME_APPROACH | 대각선접근 | Home오차·안정 |
| MC_LANDING | HomeXY,하강 | 접촉후보조건 |
| TOUCHDOWN_CONFIRM | hold | 사용자확인service |
| FLIGHT_STOP/ENGINE_STOP | op4/op2 | Idle→EngineOff |
| COMPLETE | mode0 | 완료보고 |
| MANUAL_PAUSED | 진행동결 | 사용자자동RTH요청및검증 |

[그림 예정: 그림 16. Mission FSM 과 실제 flight mode 의 이중 상태도]

- 유형: 계층상태도. 목적: 임무 phase 와기체 mode 의구분.
- 요소: 위단계, 수동분기, RTH 분기, 실패분기, 접촉확인.
- 흐름: phase 가 mode 요청→model 관측후진행; scan 완료와 E2E 완료분리.
- 근거: core.hpp, supervisor_flight.cpp, supervisor_recon.cpp, live_sequence.cpp. 연결: CSU-07-01~04.

### 5.7.2 임무 단계별 비행모드 선정

이륙/최종 접근/착륙은 MC, 진입/스캔/장거리복귀는 FW 이다. MC로 80m 상승한뒤 FW로 cruise290m 까지 상승하여 긴 MC 상승시간을 줄인다. 복귀는 FW로 Home55m 부근까지 하강후역천이하여 MC 하강시간을 줄인다. 높이는 terraincorridor 제약때문에 더높아질수있고, 시간 최소화가 collision 제약을 무시하지 않는다.

### 5.7.3 MC/FW 자동 전환 요청 생성 조건

전방요청전 MC 안정·heading 정렬및준비 hold를 확인한다. 계획은 forward450m+runout200m를 예약하지만 타이머만으로 FW 모드완료를 선언하지 않는다. 역방향은 returnroute 완료후 Va≥18m/s 등 modelGuard 에맞는 준비를 확인한다. reverse200+brake50+margin50m 가계획공간의기본이다. 이전단일 시험의전방 25.90s/345.64m, 역방향 21.30s/137.75m는 계획보정자료이며모든속도/상태의보장치가아니다.

### 5.7.4 비행모드 전환 결과에 따른 임무 진행

상위 requesttimeout4s와 transitiontimeout30s 가구분된다. raw27의 mode, forward_phase, back_phase를 관측한다. ACK=true는 source service 응답일수있고실제 ModeCompleted 가아니다. 안정화는 높이·속도·roll/pitch/yaw 등조건이일정시간지속되는 지판정한다. sample timestamp 가진행하지않으면정상비행으로 계속적분하지 않는다.

### 5.7.5 전환 실패 및 임무 중단 처리

RTH는 비행 중지즉시엔진정지가아니라유효한복귀 경로로임무를 바꾸는 명령이다. 수동전환은 MANUAL_PAUSED와 progress 동결을 유발한다. MC 에서 자동 복귀는 MC Home 접근이며자동 전방재천이는 없다. 사용자접촉확인전 FlightStop/EngineStop을 자동완료하지 않는다. genericfail, terrainfail, stale, epochreset 별스트림유지정책은 구분하여 검토한다.

## 5.8 Flight Authority & Command Processing

### 5.8.1 자동·수동 비행 운용개념

CSC-08은 ROS2wrapper 와모델 ControlAuthorityManager, ManualController, MissionComputerCommandInterface를 함께포함한다. 실제 선택은 모델에있고 ROS2는 prepare 와서비스를 통해요청한다. GUI 수동후자동 복귀는 미완료 lane 재스캔이아닌 RTH 이다. 관련 요구 R-VTOL-SFR-015~017 이다.

### 5.8.2 Mission Computer 제어권 관리

ControlAuthorityManager의 persistent current_source는 uint8(0)으로 초기화된다. is_new 가참이고천이잠금이없을 때수동요청은 즉시 0, 자동요청은 mission_ready 일때 1 로바뀐다. 모델 source 값은 raw27 에포함되지않아 ROS2 상태에 UNKNOWN 이남는다. 서비스 ACK를 실제 지속 sourceTelemetry 로표현하지 않는다.

### 5.8.3 Joystick 제어권 및 Override 관리

ManualController는 joy 축의 deadband/expo와 yawhysteresis, MCvelocity/hold, FW 명령생성을 처리한다. MCdeadbandXY0.1, Z0.12, expo0.5/0.4 저장값이며자세한 payload 조작매핑은 범위 밖이다. 수동복귀의현재 위치/yaw 포착은 급격한이전 목표회귀를 방지한다. 모드 3/5, 비유한/정수아닌 /0..5 범위 밖모드에서 source 변경은 거부된다.

[그림 예정: 그림 17. 자동·수동 source 선택과 command 검증]

- 유형: 제어흐름도. 목적: source 초기값/missionready/transitionlock 표시.
- 요소: joystick, missiondecoder, recent, sourceSetBool, ControlAuthorityManager, MC/FWselector.
- 흐름: 유효프레임→ready; source 요청→lock 검사→선택; modeguard는 후속 계층.
- 근거: main.slx chart_597/626/637/648/660 및 mission_node.cpp. 연결: CSU-08-01~03.

### 5.8.4 비행명령 종류와 명령 해석

command는 10double 고정 길이이며 받은 길이와 현재 길이 모두 10 이어야 한다. 모든값 finite, ID 정수 0..2³²−1, op 정수 0..7을 확인한다. 실패프레임은 last_cmd를 갱신하지 않는다.

**표 21. ModeRequest 명령과 허용 source mode**

표 21은 ModeRequest 명령과 허용 source mode을 정리한다.

| op | 명칭 | 모델허용현재mode | 완료관측 |
|---:|---|---|---|
| 0 | NONE | 지속목표 | 이벤트없음 |
| 1 | ENGINE_START | 0 | Idle1 |
| 2 | ENGINE_STOP | 1 | EngineOff0 |
| 3 | FLIGHT_START | 1 | MC2 |
| 4 | FLIGHT_STOP | 2 | Idle1,Guard필요 |
| 5 | REQUEST_FW | 2 | FWTransition3 이후FW4 |
| 6 | REQUEST_MC | 4 | MCTransition5 이후MC2 |
| 7 | CANCEL_PENDING | Mission recent/source조건 | pending해제,엔진정지아님 |

ModeRequestManager는 이전 last_id 보다큰양의새 ID 만처리한다. 진행중 pending 과다른 새요청의충돌, source/통신상실, pending5 초초과를 처리한다. ID는 새 Simulink 세션에서 초기화되는 persistent 상태와관계가 있으므로 GUI 재시작만으로 기체세션 ID를 초기화했다고가정하지 않는다.

### 5.8.5 MC/FW 목표값 선택 및 전달

MissionSetpointAdapter는 last_cmd의 3~5(MATLAB1-based)를 pos_sp_ned,6을 yaw,7을 Va,8을 h,9를 L1,10을 eta 로매핑한다. MCvel_cmd는 zero3 이다. 함수의 flight_mode/active_source 입력은 reserved 이며여기서목표를 다시 gate 하지 않는다. 후속 source 선택과 controllerflag 계층이실제 사용을 결정한다.

### 5.8.6 명령 상태 응답 및 오류 처리

recent는 50tickwatchdog 이다. Mission 권한또는 recent 상실시 pending을 취소한다. preparedcommand 검증, relay 동일프레임 echo, backendreply는 각기다른 확인이다. 현재 raw27 에는 requestAccepted/CompletedID 필드가없으므로 diagnostic16 프로파일의필드를 현재 wire 계약에섞지않는다. 정상연속명령과 event 요청을 분리한것은 중복 시동·중복 모드요청을 억제하기위함이다.

## 5.9 ROS2 Communication & Telemetry

### 5.9.1 ROS2 통신 아키텍처

CSC-09는 MissionNode의 Pub/Sub/Service, PythonRelay/Gateway, 모델 ROS2wrapper/Busconversion 과실행 manager 이다. ROS_DOMAIN_ID25와 FastRTPS 설정이사용된다. 제어기실행과 ROS 노드시작은 사용자운용상분리되어있다. 모든주기가같은 clock 으로 동기화된것은 아니다.

### 5.9.2 ROS2 노드 및 패키지 구성


**표 22. 현재 배포 실행 구성**

표 22은 현재 배포 실행 구성을 정리한다.

| 패키지 | 노드/실행파일 | 역할 | 주기 |
|---|---|---|---|
| vtol_mission | mission_supervisor_node | MissionNode/Supervisor; planner·guidance·FSM | 10Hz live,20Hz 일반tick |
| vtol_mission | mission_plan | Preview 계산 실행파일, 상주 노드로 가정하지 않음 | 호출 시 |
| vtol_mission_interface | mission_command_interface_node | command10 Relay | 입력 callback |
| vtol_mission_interface | telemetry_gateway | raw27 변환 | callback/health1Hz |
| test_gcs | gcs_2d_map_node 실행파일 | 운용 화면 및 임무 입력 | GUI timer; 실제 노드명은 소스참조 |
| vtol_airspeed_bridge | vtol_airspeed_bridge_node | Gazebo airspeed→압력/온도 | 50Hz 설정 |
| vtol_airspeed_bridge | vtol_motor_cmd_bridge_node | 모터 command·joint normalize | callback |
| ros_gz_bridge | parameter_bridge 다중 인스턴스 | 센서/구동기/카메라 bridge | 원 메시지 주기 |
| joy | game_controller_node 실행파일 | 조이스틱 입력 | 장치/패키지 설정 |
| tiltrotor_telemetry_receiver | telemetry_udp_bridge_node | GMS JSON 송신 | 20Hz 설정 |
| vtol_gimbal_control | gimbal_tracking_controller 등 실행파일 | CSCI-02, topic 준비 후 시작 | 내부 설계 범위 밖 |



[그림 예정: 그림 18. ROS2 노드·Topic·Service 실행 구성]

- 유형: 노드연결도. 목적:실행파일명과 runtime 노드명의차이명확화.
- 구성: mission_supervisor_node, mission_command_interface, telemetry_gateway, GCS, bridge 와모델.
- 흐름: command_input→command; raw27→Supervisor/Gateway; sourcewrapper→modelservice; plan/status→GUI.
- 근거: mission_node.cpp, command_interface_node.py, telemetry_gateway_node.py, scripts/manager.py. 연결: CSC-09 및 II 계열.

### 5.9.3 Topic/Service 인터페이스


**표 23. Topic 데이터 계약**

표 23은 Topic 데이터 계약을 정리한다.

| Topic | 형 | 방향 | 타이밍/QoS | ID |
|---|---|---|---|---|
| /tiltrotor/mission/command_input | std_msgs/msg/Float64MultiArray | MissionNode→Relay | 10Hz live; reliable volatile depth1 | II-0001 |
| /tiltrotor/mission/command | std_msgs/msg/Float64MultiArray | Relay→model 및 echo 관측 | callback; reliable volatile depth1 | II-0001 |
| /tiltrotor/telemetry_to_missionComputer | std_msgs/msg/Float64MultiArray | model→MissionNode/Gateway | raw27; 수신 callback | II-0002 |
| /tiltrotor/mission/configure | std_msgs/msg/String | GCS→MissionNode | event; reliable depth1 | II-0004 |
| /tiltrotor/mission/plan | std_msgs/msg/String | MissionNode→GCS | event; reliable transient_local depth1 | II-0004 |
| /tiltrotor/mission/supervisor_status | std_msgs/msg/String | MissionNode→GCS | 일반 tick 기본20Hz | II-0004 |
| /tiltrotor/mission/transition_performance | std_msgs/msg/String | MissionNode→관측 | 천이 성능 기록 | II-0004 |
| /tiltrotor/odom | nav_msgs/msg/Odometry | bridge→MissionNode/model | SensorDataQoS 소비 | IE-0001 |
| /tiltrotor/joint_states | sensor_msgs/msg/JointState | 정규화 bridge→model/GCS | SensorDataQoS 소비 | IE-0001 |
| /tiltrotor/state/{navigation,velocity,attitude,actuator,battery,mode} | std_msgs/msg/Float64MultiArray | Gateway→GCS | 위 6개 실제 topic, depth10 | II-0002 |
| /tiltrotor/v7/vehicle_state | std_msgs/msg/Float64MultiArray | Gateway→소비자 | raw27 보존 depth10 | II-0002 |
| /tiltrotor/v7/gateway_health | std_msgs/msg/String | Gateway→진단 | 1Hz, stale2s | II-0002 |
| /tiltrotor/v7/mode_labels | std_msgs/msg/String | Gateway→진단 | callback | II-0002 |
| /tiltrotor/state/vehicle_status | std_msgs/msg/String | Gateway→표시 | callback | II-0002 |
| /tiltrotor/telemetry_to_gms | std_msgs/msg/Float64MultiArray | model→UDP bridge | GMS용 배열, raw27과 별도 | IE-0003 |
| /simulink/motor_speed_raw | std_msgs/msg/Float64MultiArray | model→motor bridge | 실제 타입은 bridge 정의와 대조 | IE-0002 |




**표 24. Service 계약**

표 24은 Service 계약을 정리한다.

| Service | 형 | 서버 | 처리 |
|---|---|---|---|
| /tiltrotor/control/request_source | std_srvs/srv/SetBool | MissionNode wrapper | false수동/trueMission, 전환 잠금 |
| /tiltrotor/control/select_source | std_srvs/srv/SetBool | Simulink backend | mission_ready 및 mode 검사 |
| /tiltrotor/mission/prepare | std_srvs/srv/Trigger | MissionNode | 현재 목표 준비 |
| /tiltrotor/mission/acquire_authority | std_srvs/srv/Trigger | MissionNode | 실제 source 획득 절차 |
| /tiltrotor/mission/start | std_srvs/srv/Trigger | MissionNode | 승인된 sequence 시작 |
| /tiltrotor/mission/land | std_srvs/srv/Trigger | MissionNode | 허용 phase에서 착륙 요청 |
| /tiltrotor/mission/confirm_touchdown | std_srvs/srv/Trigger | MissionNode | 사용자 접촉 확인 |
| /tiltrotor/mission/return_to_base | std_srvs/srv/Trigger | MissionNode | 현재 상태에서 자동 RTH |
| /tiltrotor/mission/continue_scan | std_srvs/srv/Trigger | MissionNode | backend 잔여 Scan 재개; 최종 기본 GUI 숨김 |



service는 송수신주기형태가아니라이벤트호출이다. String의 JSONschema는 C++/Python 해석계약이며사용자정의.msg 로강제되는 것이 아니다. 이름이 parameter 로설정가능한 topic은 현재 기본/launchoverride를 함께관리한다.

### 5.9.4 ROS2–Simulink Wrapper 및 데이터 변환

Float64MultiArray의 variablelength는 받은 길이 검사후고정 Bus 로복사된다. 모델 Telemetrybuilder 의내부 data128 과실제 raw27 전송유효길이는 구분한다. 길이 128 전체를 현재 Mission 패킷으로 기술하지 않는다. raw27tilt는 입력명 deg 와달리 jointpositionrad 이며 Gateway 에서 degrees 변환한다. source 값은 전송되지않는다.

### 5.9.5 Telemetry 송신 및 비행상태 전달

Gateway는 raw27을 navigation/velocity/attitude/actuator/battery/modelegacy 배열로분리한다. 미제공 bodyrates 등은 NaN 으로 표시하며 상태없는 값을 0 측정치로위장하지 않는다. raw27 복제 topic과 mode label JSON,1Hzhealth 진단을 추가 한다. GMS 전송은 별도 UDPbridge 이며 CSC-03 경계이다.

[그림 예정: 그림 19. raw27 과 GUI·GMS Telemetry 분기 흐름]

- 유형: 데이터흐름도. 목적:원본필드와재구성/미제공필드구분.
- 요소:modelbuilder, raw27, Supervisor, Gateway, legacyarrays, GMSUDP.
- 흐름: 유효길이/finite/enum 검사→원본보존/단위변환→소비자.
- 근거:chart_477, telemetry_gateway_node.py, tiltrotor_telemetry_receiver. 연결: CSU-09-02/03, IE-0003.

### 5.9.6 통신 유효성 및 예외처리

MissionCommandClient의 QoS는 reliable/volatile/KeepLast1 이다. plan은 reliable/transient_local/1 로재연결 GUI 가현재 계획을 받는다. odom/joints는 SensorDataQoS를 사용한다. 모든 topic을 일괄 reliable 로기술하지 않는다. linklatency/WCET는 실측근거미확인이다. 로그에서 명령간격약 0.107s 가관측된사례는 그시험조건의결과일뿐 deadline 보장이 아니다.

## 5.10 인터페이스 대상과 상호연동 내역

### 5.10.1 외부 인터페이스 설계

#### 5.10.1.1 데이터요소 목록

IE-0001은 Gazebo 센서/상태, IE-0002는 구동기, IE-0003은 외부 GMS 상태, IE-0004는 payload 상태연계이다. 수치 field·topic은 부록 B 및노드표를 기준으로 한다. payloaddx/dy/is_detected는 외부검출계약이며비행유도 command10 의필드가아니다.

#### 5.10.1.2 통신방법 특성

IEC-0001은 ROS2/Gazebobridge, IEC-0002는 UDP 단방향상태전송이다. 센서는 생성주기, bridge 변환, consumercallback 의세단계를 거친다. 인터넷연결이나실물비행망전달을 확인한것은 아니다.

#### 5.10.1.3 프로토콜 특성

IEP-0001은 SDF/Gazebo 메시지와 ROS 메시지의명시매핑, IEP-0002는 현재 telemetryUDP 직렬화이다. 목적지 192.168.0.13:14550 설정은 실행파일에서 확인되지만 상대장치의현재 IP/수신성공은 이번정적작업에서 검증하지않았다. 외부 전송은 compact JSON을 UTF-8로 인코딩한 UDP 이며 DDS 배열이나 MAVLink binary 라고 가정하지 않는다.

#### 5.10.1.4 물리적 호환성 등 기타 특성

SITL의 Linux 네트워크와 ROS2 노드호환성은 배포설정대상이다. 랜선번호, serialpin, payload 전압, 실기 servoPWM 주기는 본소스에서 확인되지 않아기재하지 않는다. 좌표단위및 modeljoint 순서는 물리/논리호환성검토의핵심이다.

### 5.10.2 내부 인터페이스 설계

#### 5.10.2.1 데이터요소 목록

II-0001command10, II-0002raw27, II-0003source 요청응답, II-0004missionconfig/plan/status, II-0005MCCommandBus, II-0006FWCommandBus, II-0007mode/transitionpolicy, II-0008actuatorcommand 로식별한다. 상세 index는 부록 B 에한번정의하여 본문의다른 위치에서 재할당하지 않는다.

#### 5.10.2.2 통신방법 특성

IIC-0001은 ROS2Topic, IIC-0002는 ROS2Service, IIC-0003은 모델내 Bus/신호이다. Topic은 비동기최신값, Service는 요청응답, 모델신호는 제어스케줄에따라 평가된다. Service 응답시간과기체천이시간을 같은 deadline 으로 관리하지 않는다.

#### 5.10.2.3 프로토콜 특성

IIP-0001은 command10, IIP-0002는 raw27, IIP-0003은 StringJSON, IIP-0004는 SetBool/Trigger 표준 service 이다. command10은 길이 10 및 finite/enum 검사, raw27은 길이 27 및좌표/SOC/enum 검사를 갖는다. command 취소는 pendingevent 해제이고목표값초기화나비행강제종료가아니다.

#### 5.10.2.4 물리적 호환성 등 기타 특성

패키지소스와실제 installoverlay 가다르면최신소스설계와실행이불일치할수있다. 이번문서는 배포 src를 기준으로 하며 새빌드나실행파일동등성시험을 하지않았다. main.slx/SLDD/ROS2 배열의필드 순서와단위는 형상변경시함께검토해야 한다.

### 5.10.3 사용자 인터페이스 설계

사용자는 사각형지정→경로계산→시작을 수행한다. 수동비행및중단/RTH, 수동후자동 RTH, 접촉확인을 제공한다. 로그와고급설정은 기본 운용화면에서 제거되었으나 backend 진단은 유지한다. footprint는 실제 짐벌 joint 와기체자세를 사용한 terrain 투영의시각표현이며영상획득증거가아니다. GUI 표시와 START 허용여부는 backend 의현재 상태를 따라 야한다.


# 6. 요구사항 추적성

## 6.1 CSCI-01 요구사항 식별

### 6.1.1 비행제어 관련 기능 요구사항

본 장의 요구사항은 저장 구현과 사용자 운용 목적에서 **초안 도출**한 것이다. 승인된 요구사항명세서가 발견된 것으로 표현하지 않는다. MC의 위치·속도·자세·각속도 계층과 FW의 속도·고도·횡방향 제어를 각각 추적한다. 구현 확인은 성능 한계까지 검증되었다는 의미가 아니다.

### 6.1.2 VTOL 비행모드 및 천이 요구사항

모드 열거값, 전·역천이 Guard, phase, 완료 신호, 천이 중 source 잠금은 현재 모델과 소스의 근거를 가진다. 전방 abort와 역방향 phase를 같은 구조로 단순화하지 않는다. 특정 시험의 거리·시간은 계획 가정의 근거이고 요구 성능의 보장값으로 도출하지 않는다.

### 6.1.3 자동·수동 비행 운용 요구사항

자동 START의 명시성, 현재 상태 포착, 수동 중 진행 보존, 자동 복귀의 RTH 동작, 접촉 확인 이후 정지를 식별한다. 현재 배포 GUI는 Continue Scan을 기본 사용자 선택으로 제공하지 않는다. 수동→자동 RTH의 마지막 EngineOff 근거가 없는 기록은 통합 검증 완료로 표시하지 않는다.

### 6.1.4 ROS2 경로계획 및 유도 요구사항

직사각형 범위와 내부 U-turn, 시간 최소 후보, 지형 floor와 고정 순항, 속도 16/20m/s, 순차 segment 유도, 모드 준비공간을 도출한다. 전체 polygon 촬영률 100%나 모든 입력영역의 비행 가능성은 현재 요구 만족으로 주장하지 않는다. coverage 계산 기능의 존재와 기본 비활성 설정을 분리한다.

### 6.1.5 통신 및 외부 인터페이스 요구사항

배열 길이·단위·좌표계·freshness·ID·source 서비스 계약을 추적한다. Domain 분리와 명령 형식 검증을 보안 인증으로 오인하지 않는다. 외부 GMS는 별도 소비자이며 command 권한 주체로 동일시하지 않는다.

## 6.2 요구사항 추적표

### 6.2.1 요구사항–설계식별자 추적표

아래 시험 표기는 이 문서에서 부여한 **근거 자료 식별자**이며 과거 정식 시험계획서의 승인된 시험 ID를 새로 주장하는 것이 아니다. 단위별 독립 시험 결과가 없으면 '미정'으로 표시한다. O 형상 통합 결과와 F 형상 구현 확인을 각 열에서 구별한다.


**표 25. 초안 도출 요구사항–설계–구현–시험 추적**

표 25은 초안 도출 요구사항–설계–구현–시험 추적을 정리한다.

| 요구사항 ID | 요구사항 | CSC/CSU | 설계 ID | F 구현 근거 | 시험 근거 ID | 검증 상태 |
|---|---|---|---|---|---|---|
| R-VTOL-SFR-001 | MC 위치 목표와 NED/Yaw를 제어한다 [초안 도출] | CSC-01 / CSU-01-01 | D-VTOL-MC-001 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-002 | MC 속도·추력 포화를 처리한다 [초안 도출] | CSC-01 / CSU-01-02 | D-VTOL-MC-002 | simulink/main.slx | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-SFR-003 | Quaternion 자세 오차를 rate 목표로 변환한다 [초안 도출] | CSC-01 / CSU-01-03 | D-VTOL-MC-003 | simulink/main.slx | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-SFR-004 | MC 각속도 모멘트를 제한한다 [초안 도출] | CSC-01 / CSU-01-04 | D-VTOL-MC-004 | simulink/main.slx | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-SFR-005 | FW Va PI로 추력을 생성한다 [초안 도출] | CSC-02 / CSU-02-01 | D-VTOL-FW-001 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-006 | FW 고도·상승률로 pitch를 생성한다 [초안 도출] | CSC-02 / CSU-02-02 | D-VTOL-FW-002 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-007 | 실제 L1/Eta/Vg 식으로 roll을 생성한다 [초안 도출] | CSC-02 / CSU-02-03 | D-VTOL-FW-003 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-008 | 6개 실제 flight mode를 Guard로 전환한다 [초안 도출] | CSC-03 / CSU-03-01 | D-VTOL-TRN-001 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-009 | 정천이 phase와 abort 복귀를 처리한다 [초안 도출] | CSC-03 / CSU-03-02 | D-VTOL-TRN-002 | simulink/main.slx | EV-TEST-001; abort 독립 미정 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-010 | 역천이·모터 혼합·완료를 처리한다 [초안 도출] | CSC-03 / CSU-03-03 | D-VTOL-TRN-003 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-011 | 모드별 actuator 출력을 혼합한다 [초안 도출] | CSC-04 / CSU-04-03 | D-VTOL-ACT-003 | simulink/main.slx | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-012 | 직사각형 내부 U-turn 경로를 생성한다 [초안 도출] | CSC-05 / CSU-05-01 | D-VTOL-PATH-001 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-013 | 가능 후보의 예상 임무시간을 비교한다 [초안 도출] | CSC-05 / CSU-05-02 | D-VTOL-PATH-002 | ros2_ws/src/vtol_mission/src/core/recon_config.cpp | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-014 | 순차 segment로 L1/Eta를 생성한다 [초안 도출] | CSC-06 / CSU-06-02 | D-VTOL-GUID-002 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-015 | 수동 중 진행을 보존하고 RTH를 준비한다 [초안 도출] | CSC-07 / CSU-07-04 | D-VTOL-MSN-004 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | EV-TEST-003(부분) | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-016 | 천이 중 source 전환을 거부한다 [초안 도출] | CSC-08 / CSU-08-01 | D-VTOL-AUTH-001 | simulink/main.slx | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-SFR-017 | 명시 START·사용자 접촉 확인으로 운용한다 [초안 도출] | CSC-07 / CSU-07-01 | D-VTOL-MSN-001 | ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp | EV-TEST-001/002 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-018 | 현재 상태에서 자동 RTH를 수행한다 [초안 도출] | CSC-07 / CSU-07-03 | D-VTOL-MSN-003 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | EV-TEST-002 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-019 | 대각선 MC Home 접근 시 지형 floor를 사용한다 [초안 도출] | CSC-06 / CSU-06-03 | D-VTOL-GUID-003 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SFR-020 | 직선20/선회16 속도와 고도 slew를 적용한다 [초안 도출] | CSC-06 / CSU-06-04 | D-VTOL-GUID-004 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-IEIR-001 | 10double 명령과 27double Telemetry 계약을 유지한다 [초안 도출] | CSC-09 / CSU-09-02 | D-VTOL-COMM-002 | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_protocol.py | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-IEIR-002 | SetBool source 요청과 실제 mode 관측을 분리한다 [초안 도출] | CSC-09 / CSU-09-01 | D-VTOL-COMM-001 | ros2_ws/src/vtol_mission/src/ros/mission_node.cpp | EV-TEST-003(부분) | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-IDR-001 | World/NED/h/AGL 단위를 일관되게 변환한다 [초안 도출] | CSC-06 / CSU-06-01 | D-VTOL-GUID-001 | ros2_ws/src/vtol_mission/src/core/terrain.cpp | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-IDR-002 | APPLY 후 임무를 고정하고 경로를 보존한다 [초안 도출] | CSC-05 / CSU-05-02 | D-VTOL-PATH-002 | ros2_ws/src/vtol_mission/src/ros/recon_interface.cpp | EV-TEST-001 | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SSR-001 | terrain/profile 정합 실패 시 임무를 거부한다 [초안 도출] | CSC-05 / CSU-05-03 | D-VTOL-PATH-003 | ros2_ws/src/vtol_mission/src/core/terrain_profile.cpp | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-SSR-002 | stale·불량 배열·중복 ID를 검증한다 [초안 도출] | CSC-08 / CSU-08-02 | D-VTOL-AUTH-002 | simulink/main.slx | 미정 | 구현 확인 / 독립 검증 미확인 |
| R-VTOL-SSR-003 | 암호화·인증 부재를 운용제약으로 관리한다 [초안 도출] | CSC-09 / CSU-09-01 | D-VTOL-COMM-001 | scripts/environment.sh | 미정; 보안기능 구현 확인 아님 | 설계 정의·추가 검증 필요 |
| R-VTOL-ECRR-001 | 배포 루트에서 의존 프로세스를 구성한다 [초안 도출] | CSC-09 / CSU-09-04 | D-VTOL-COMM-004 | scripts/manager.py | EV-TEST-004(보고) | 현재 구현 확인 / 과거 통합 근거 제한적 |
| R-VTOL-SQR-001 | 소스 형상과 검증 근거를 구분하여 추적한다 [초안 도출] | CSC-09 / CSU-09-04 | D-VTOL-COMM-004 | config/controller_hashes.json | 미정; 문서 관리 도출 | 설계 정의·추가 검증 필요 |



### 6.2.2 설계식별자–시험식별자 추적표

표 26은 시험 자료의 실제 종료 상태를, 부록 C의 표 37은 전체 35개 설계식별자의 요구·시험 연결을 나타낸다.


**표 26. 실제 분석 파일의 종료 상태**

표 26은 실제 분석 파일의 종료 상태을 정리한다.

| 자료 식별자 | 원본 분석파일 | 최종 phase | mode | Home 수평오차 m | 관련 설계 | 제한 |
|---|---|---|---|---|---|---|
| EV-TEST-001 | /home/lab/VTOL_V7_E2E/logs/20261108_163421/rectangle_live_analysis.json | COMPLETE | 0 | 0.003657120451960299 | MC/FW/ACT/PATH/GUID/MSN 통합, 개별 성능시험 아님 | 현재 F 해시와 직접 동일 시험 미확인 |
| EV-TEST-002 | /home/lab/VTOL_V7_E2E/logs/20261108_170840/auto_rth_live_analysis.json | COMPLETE | 0 | 0.004214203720821539 | MC/FW/ACT/PATH/GUID/MSN 통합, 개별 성능시험 아님 | 현재 F 해시와 직접 동일 시험 미확인 |
| EV-TEST-003 | /home/lab/VTOL_V7_E2E/logs/20261108_175034/manual_rth_live_analysis.json | MC_HOME_APPROACH | 2 | 0.1559327934881032 | MC/FW/ACT/PATH/GUID/MSN 통합, 개별 성능시험 아님 | 현재 F 해시와 직접 동일 시험 미확인 |


EV-TEST-004는 O/docs/mission_live_execution/FINAL_WORKSPACE_MIGRATION.md의 이전 검토 보고이다. 각 디자인 ID의 정확한 파일 연결은 EVIDENCE_MATRIX.md를 참조한다.


[그림 예정: 그림 20. 기존 Gazebo E2E 시험과 설계 근거 추적 구성]

- 유형: 시험 구성/자료 흐름도. 목적: 현재 배포 형상과 과거 실험 증거 구분.
- 요소: O 시험 실행 환경, 원본 관측, analysis JSON, 결과 문서, F 소스 비교, SDD 추적표.
- 흐름: 시험기록→조건·종료상태 확인→설계 관련 항목 연결. F 재시험 화살표는 미수행으로 표시.
- 근거: O/logs/20261108_163421/rectangle_live_analysis.json, O/logs/20261108_170840/auto_rth_live_analysis.json, SOURCE_INVENTORY.md.
- 연결: CSC-01~09 통합 근거. 그림이 현재 형상의 새로운 시험 완료를 의미하지 않는다.

### 6.2.3 검증 상태 및 미완료 검증 항목

현재 배포본의 소스·모델·사전은 정적 구현 확인 상태이다. 이전 rectangle E2E와 자동 RTH 자료에서 EngineOff/COMPLETE 가 확인되지만 변경된 최종 main.slx로 동일 시험이 수행되었다는 해시 연결은 없다. 수동 RTH 기록은 접촉 후보 이후 다시 MANUAL_PAUSED와 MC_HOME_APPROACH 가 나타나 마지막 상태가 mode2 이므로 전체 종료 PASS로 판정하지 않는다.

단위검증 확인은 시험이름·입력·assertion·실행 결과와 대상 형상을 연결할 수 있어야 한다. 기존 보고서의 CTest19/19 또는 GTest 결과를 현재 배포본의 모든 CSU에 분배하지 않는다. 현재 글은 시험 결과를 재실행하거나 수정하지 않았다. 필요한 후속 검증은 UNVERIFIED_ITEMS.md에 정리한다.

# 7. 참고사항

## 7.1 용어/약어 설명

### 7.1.1 VTOL 및 항공기 비행제어 관련 용어


**표 27. 비행 용어**

표 27은 비행 용어을 정리한다.

| 용어 | 정의 |
|---|---|
| VTOL | 수직이착륙 항공기 |
| MC/FW | 멀티콥터/고정익 모드 |
| Va / Vg | 대기속도 / 지상속도 |
| NED / ENU | North-East-Down / East-North-Up |
| AGL | 기체WorldZ와terrainWorldZ의 차 |
| h | 현재 제어기에서 −NED D |
| L1 | 기체와 전방유도점 사이 거리; lookahead와 구분 |
| Eta | ground course 대비 유도점 방향의 wrap 각도 |
| Transition | 기체 모드 및 출력 정책의 천이 |
| RTH/RTB | Home/Base 복귀 |
| Touchdown | 지면 접촉; 현재 사용자 확인 필요 |



### 7.1.2 ROS2 및 자율비행 관련 용어


**표 28. ROS2·임무 용어**

표 28은 ROS2·임무 용어을 정리한다.

| 용어 | 정의 |
|---|---|
| Mission Computer | CSCI-01의 자율비행 상위 소프트웨어 |
| GMS | 외부 지상 모니터링, Mission Computer와 다름 |
| QoS | 메시지 전달정책, 실시간 deadline 보장과 다름 |
| APPLY | 경로/설정 적용·고정 |
| START | 명시적 임무 실행 요청 |
| ROI | 사용자 관심영역, 현재 직사각형 |
| Footprint | 카메라 시야의 지형 투영 |
| Coverage | 기하학적 추정 촬영 범위; 실제 영상획득과 다름 |
| ACK | 요청 처리 응답; 실제 source/mode 관측과 구분 |
| SITL | 소프트웨어 기반 통합 시뮬레이션 |
| Snapshot | 고정된 임무와 계산 결과 직렬화 |



### 7.1.3 CSCI/CSC/CSU 및 소프트웨어 설계 관련 용어


**표 29. 설계·형상 용어**

표 29은 설계·형상 용어을 정리한다.

| 용어 | 정의 |
|---|---|
| CSCI | 소프트웨어 형상항목 |
| CSC | 논리적 소프트웨어 구성요소 |
| CSU | 실제 구현에 대응시킨 소프트웨어 단위 |
| SDD | 소프트웨어설계기술서 |
| SFR/IEIR/IDR | 기능/인터페이스/데이터 처리 요구 |
| SSR/ECRR/SQR | 안전·보안/환경·자원/품질 요구 |
| 구현 확인 | 정적 코드/모델에서 동작 근거 확인 |
| 통합 검증 확인 | 특정 형상·조건의 기록 확인; 모든 영역 보증 아님 |



## 7.2 기타 참고자료

### 7.2.1 프로젝트 기술자료

SOURCE_INVENTORY.md는 실제 파일의 존재·해시·이전본 비교를 제공한다. EVIDENCE_MATRIX.md는 CSC/CSU의 구현 책임을 연결한다. MODEL_READONLY_ANALYSIS.md는 ZIP 내부 함수·블록 SID·배선 및 데이터 사전의 정적 추출이다. 이 추출물의 존재만으로 모든 상속 주기·라이브러리 내부·실시간 성능을 검증한 것으로 보지 않는다.

### 7.2.2 개발도구 및 관련 참고문헌

ref.pdf의 제어 문서 형식은 유지하되 중복 절·표 번호와 군수사업 고유 관리 문구는 프로젝트에 맞게 정리하였다. 제품 온라인 문서, 논문, 정부 표준의 미확인 판·절을 임의로 인용하지 않았다. 최종 편집 시 검토자가 공식 도구 버전 및 필요한 이론 참고문헌을 확정해야 한다.

# 부록 A. CSCI-01 소프트웨어 형상항목 및 모델 파일 목록

다음 표는 주요 설계 기준 파일이다. 전체 조사 파일의 byte·mtime·SHA-256 및 O 대응은 SOURCE_INVENTORY.md 에서 확인한다. F의 main.slx 가 현행 기준이며 O는 보조 검증 자료이다. 명칭이 같은 파일의 동일성을 가정하지 않는다.


**표 30. 주요 현재 배포 형상**

표 30은 주요 현재 배포 형상을 정리한다.

| F 상대경로 | byte | SHA-256 |
|---|---|---|
| simulink/main.slx | 3669380 | 8a4f6ff7b784572f2a928257de9e316d44c0473b3ea3d7082a1f86e538751531 |
| simulink/data/param.sldd | 11565 | 434b724cc6024f551b0f502222ff252312074616b092faefa1da2c035ce0f6bc |
| simulink/VTOL_controller_v7.prj | 177 | 11cbc269a29f55c03fe26f4ef7aab61086ba1e9eb8b1ded30024ef4b169e1980 |
| config/mission.json | 1655 | e2b1e6e9b1334cb65cbd382970b172639b4a114d47969fd7cd7bc1827072087b |
| config/terrain_profiles.json | 856 | 65b4ad53d4e29e144bd5a48bff510c94e2fad30fd4130ba07a507e11ad7efa81 |
| config/controller_hashes.json | 192 | 440104758ea5ce9e7a41f6cae63c7d108bb9c1c5e89eb2d326acabffef39aa25 |
| run.sh | 612 | 9fdf7a3d515561d7afefcd6c80cbfec7b18d4d0800beef4f2ac793cff313bf6f |
| start_controller.m | 176 | 7218293c500aea097e60cc62d4fc4a9767a0464906c68a883cd078720702e606 |
| scripts/manager.py | 10951 | a37e816fc27f7e5f1ed4dd0ef304a58bba4197d8eb73115b5dd372edbaa39b24 |
| scripts/check_runtime.py | 2510 | 54712404f0b623dc0cc90cbbc42aa730369fb954adc5b12ff5246e0f34db25f1 |
| scripts/environment.sh | 1683 | 9abdfc680c090a2fd48b06640d20f2cd6b01173c402495e341b12076f2bca6b8 |
| gazebo/worlds/tiltrotor_alpine.sdf | 9538 | e854bd52415c52fbbb5d656f459879b881a013324d7f63760ad36d09b2173c1c |
| gazebo/models/tiltrotor_freeflight/model.sdf | 36481 | 9a5aa498e9e1c78e52be4aeb8a5ab130f856610f2c001e1ec8c78203d6cd0b35 |
| exports/terrain_alpine/metadata.json | 1364 | 88c37c6b440c762a67b8fc7b97e71322fcd63d238b758cfed1d952b708330874 |



최종 `main.slx`는 O와 바이트가 다르고 param.sldd는 동일하다. chart_158/257/286의 state·transition label은 대조 결과 동일하다. UI 관련 속성을 제외하고 직접 Block 속성과 Line의 Src/Dst를 비교한 결과, system_94(Odometry_State_Conversion)의 원점 진단용 global Goto 두 개(MissionDiagOriginValid, MissionDiagOrigin)가 최종 본에서 제거되고 Terminator 가 추가 된 차이가 확인되었다. 이는 제한된 정적 비교 결과이며 전체 모델의 실행 동등성 증명은 아니다. 생성 캐시와 metadata 도 다르다.

최종 C++ core 경로·유도 소스는 조사한 O/src_unattended 대응 파일과 동일한 해시가 다수 확인되었다. 실행 manager, 환경경로, terrain manifest, World 자산 경로, GUI의 terrain asset 참조 및 패키징 파일은 배포 위치에 맞게 달라졌다. 현재 설계는 F 파일을 우선한다. 최종 본에 여러 world 이름이 parser 허용 문자열로 남아 있어도 실제 manifest와 자산에 없는 profile 까지 배포되었다고 기재하지 않는다.

# 부록 B. ROS2 명령·Telemetry 및 경로 데이터 정의

## B.1 command10 wire 계약

Python/C++는 0-based, MATLAB은 1-based 이다. 아래 index는 0-based 이며 각 원소는 Float64 8byte, 유효 data payload는 80byte 이다. DDS envelope 나 MultiArrayLayout의 메타데이터 byte는 별도 이다. 좌표/속도 범위의 임무 feasibility와 Relay의 형식 검증을 구분한다.


**표 31. command10 필드**

표 31은 command10 필드을 정리한다.

| index | 명칭 | 형·단위 | 규약 |
|---|---|---|---|
| 0 | REQUEST_ID | uint32 범위를 담은double | 0..4294967295 정수, NONE0/그외양수 |
| 1 | MODE_REQUEST | enum double | 0..7 |
| 2 | POS_N | m NED | North 목표 |
| 3 | POS_E | m NED | East 목표 |
| 4 | POS_D | m NED | Down 목표 |
| 5 | YAW_SP | rad NED | 절대 yaw 목표 |
| 6 | AIRSPEED_SP | m/s | Va 목표 |
| 7 | ALTITUDE_SP | m | −D 목표 |
| 8 | L1_DIST | m | 기체→유도점 수평거리 |
| 9 | L1_ETA | rad | NED course 대비각 |



## B.2 raw27 wire 계약

다음 27 개 원소의 유효 payload는 216byte 이다. builder 내부 임시 data128을 wire 길이로 보지 않는다. source/ack/request ID는 이 배열에 존재하지 않는다. 기체 mode와 forward/back phase는 각각 별도 정수 열거값이다.


**표 32. raw27 필드**

표 32은 raw27 필드을 정리한다.

| index | 의미 | 단위/범위 |
|---|---|---|
| 0 | simulation_time | s |
| 1 | N | m NED |
| 2 | E | m NED |
| 3 | D | m NED |
| 4 | latitude | deg |
| 5 | longitude | deg |
| 6 | altitude LLA | m, WGS84 기준 |
| 7 | VN | m/s NED |
| 8 | VE | m/s NED |
| 9 | VD | m/s NED |
| 10 | groundspeed | m/s |
| 11 | course | rad |
| 12 | airspeed | m/s |
| 13 | roll | rad |
| 14 | pitch | rad |
| 15 | yaw | rad |
| 16 | heading | deg |
| 17 | tilt_left | rad: 이름 deg 불일치 |
| 18 | tilt_right | rad: 이름 deg 불일치 |
| 19 | SOC | 0..1 |
| 20 | operational SOC | 0..1 |
| 21 | voltage | V |
| 22 | current | A |
| 23 | low battery | 0/1 |
| 24 | flight_mode | 0..5 |
| 25 | forward_phase | 0..5 |
| 26 | back_phase | 0..4 |



## B.3 GMS 외부 상태 계약

`telemetry_udp_bridge_node.py`는 `/tiltrotor/telemetry_to_gms` 배열의최소 12 필드를 읽어 compactJSON UTF-8 UDP 로내보낸다. raw27 과다른 입력이다. JSON은 simtime, drone_id, lla, relative_altitude, va, heading, battery(soc, voltage), vehicle_status를 갖는다. relative_altitude는 입력 index4 부호를 반전한다. arm_flags와 flight_enable을 읽지만 이 payload 에독립필드로포함하지 않는다. 출력은 20Hz 설정으로 마지막 payload를 재전송하므로 freshness 전달·수신측 stale 판정은 별도 확인항목이다.

## B.4 경로 및 설정 계약

최종 mission.json 의설정값은 아래표와같다. 이표는 사용자에게고급파라미터입력을 요구하는 UI 설계가아니라배포기본값의형상기록이다. World/NED 원점과 Home은 실행시관측값으로 정합해야 한다.


**표 33. 현재 mission.json 기본값**

표 33은 현재 mission.json 기본값을 정리한다.

| 키 | 값 |
|---|---|
| mission_id | "alpine_staged_trajectory" |
| full_mission | true |
| polygon | [[-800, -800, 0], [800, -800, 0], [800, 800, 0], [-800, 800, 0]] |
| polygon_frame | "world" |
| ned_origin_world | [800.0, 800.0, 43.188901] |
| home_world | [800.0, 800.0, 43.188901] |
| takeoff_agl_m | 80 |
| scan_agl_m | 50 |
| airspeed_mps | 16 |
| turn_radius_m | 100 |
| altitude_slew_mps | 1.0 |
| minimum_agl_m | 20.0 |
| tracking_clearance_margin_m | 5.0 |
| transit_agl_m | 30 |
| return_via_entry | false |
| allow_climb_circles | false |
| transition.forward_reserve_m | 450 |
| transition.reverse_reserve_m | 200 |
| transition.braking_reserve_m | 50 |
| transition.margin_m | 50 |
| camera.spacing_reference | "center" |
| camera.hfov_rad | 1.0470055649788783 |
| camera.vfov_rad | 1.0470055649788783 |
| camera.pitch_down_rad | 0.5235987755982988 |
| camera.side_overlap | 0.05 |
| terrain_profile | "alpine" |
| auto_departure_heading | false |
| auto_entry_corridor | false |
| terrain_connector_weight_m_per_m | 0 |
| terrain_boundary_margin_m | 25 |
| minimum_geometric_coverage | 0 |
| scan_strategy | "rectangle" |
| offline_audit | false |
| fixed_lane_spacing_m | 200 |
| evaluate_geometric_coverage | false |
| cruise_world_z | 290 |
| straight_airspeed_mps | 20 |
| speed_slew_mps2 | 0.5 |
| transition_runout_m | 200 |
| return_agl_m | 55 |
| departure_heading_ned_deg | 270 |
| return_corridor_world_headings | [[-700, 750, 0]] |
| roi_margin_m | 60 |
| auto_rectangle_radius | true |



## B.5 시간·QoS·유효성 계약


**표 34. 저장 설정과 실행 계층별 주기**

표 34은 저장 설정과 실행 계층별 주기을 정리한다.

| 대상 | 설정/단위 | 근거와 주의 |
|---|---|---|
| ROS live sequence | 0.1s /10Hz | live_sequence.cpp walltimer |
| MissionNode 일반tick | 0.05s /20Hz | mission_node.cpp tick_rate_hz |
| Telemetry timeout | 1.0s | fixed_scan_live.yaml이기본값override |
| request/transition timeout | 4s /30s | recon_live.yaml |
| stabilize timeout | 600s | fixed_scan_live.yaml override |
| 유효 simulation sample gap | 최대0.3s | recon_live.yaml; 초과dt는갱신생략 |
| command timeout | 0.4s | recon_live.yaml |
| 모델 recent watchdog | 50tick, 가정Ts0.01s | chart_660;유효실행주기미컴파일 |
| 모델 pending timeout | 5s, 내부Ts0.01s | chart_637 |
| MC 위치/속도 | 사전0.01s | param.sldd |
| MC/FW attitude/rate | 사전0.004s | param.sldd |
| FW L1 | 계산Ts0.01s | fw_param.l1_guidance |
| FW Airspeed/Climb PI 적분기 | 명시0.004s | system_1624/1512;사전0.01s와다름 |
| Gateway health/stale | 1Hz /2s | telemetry_gateway_node.py |
| Airspeed bridge | 50Hz | manager.py |
| GMS UDP | 20Hz | manager.py;마지막payload재전송 |
| 안정화기본 | 고도0.5m,XY1m,Vz0.3,Vxy0.5,자세/yaw0.15rad,2s | recon_live.yaml;Home판정XY0.3m은별도 |



# 부록 C. 설계식별자별 변수·함수 및 설계자료 추적목록

## C.1 함수 및 Subsystem 설명표

함수는 실제 이름과입출력을 기록한다. 모델함수의 chart 번호는 ZIP 내부식별자이다. 아래표는 CSC 공통상세설계의함수설명표를 보완하며 독립실행파일을 새로가정하지 않는다. C++공유 구현의예외는 호출자가 catch 하여 준비거부/실패이유로전달한다.


**표 35. 실제 모델 함수의 입력·출력·처리**

표 35은 실제 모델 함수의 입력·출력·처리을 정리한다.

| 함수명 | CSU | 설계 ID | main.slx 블록/ZIP위치 | 입력 | 출력 | 처리 순서 | 오류/제한 |
|---|---|---|---|---|---|---|---|
| PositionSetpointRateLimiter | CSU-01-01 | D-VTOL-MC-001 | Multicopter Controller/Position Controller for Multicopter/MATLAB Function / chart_60.xml | pos_sp_prev, pos_target, Vxy_ff_max, Vz_up_max, Vz_down_max, Ts, reset, ff_enable, pos_actual | [pos_sp_next, vel_ff] | reset→현재위치, XY/D 제한→feedforward. Ts≤0이면이전목표유지 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| VecNorm2 | CSU-01-01 | D-VTOL-MC-001 | Multicopter Controller/Position Controller for Multicopter/MATLAB Function1 / chart_76.xml | v_max, v_in | v_out | 2D norm 계산→최대norm제한;vmax≤0출력0 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| AccelXYZSelector | CSU-01-02 | D-VTOL-MC-002 | Multicopter Controller/Velocity Controller for Multicopter/MATLAB Function / chart_84.xml | Accel_XYZ_cmd_raw, accel_gate | Accel_XYZ_cmd | mc/xy/z bool gate→축별가속도출력 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| YawAndBodyZToRotM | CSU-01-03 | D-VTOL-MC-003 | Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function2 / chart_106.xml | body_z_in, yaw_sp | RotM | bodyZ정규화→yaw기준외적→회전행렬;작은norm/역전예외 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| TiltLimit | CSU-01-02 | D-VTOL-MC-002 | Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint/MATLAB Function1 / chart_121.xml | body_z_raw, tilt_max | [body_z_limited, body_z_limited_z] | dot clamp→acos→tilt제한→벡터재구성 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| canonicalize | CSU-01-03 | D-VTOL-MC-003 | Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem/MATLAB Function1 / chart_137.xml | q_in | q_out | scalar quaternion음수이면전체부호반전 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| CoordinatedTurn_Rsp_Generator | CSU-02-04 | D-VTOL-FW-004 | Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller/MATLAB Function / chart_236.xml | roll_pitch_rad, va, fw_param, vehicle_param | r_sp_rad_s | Va하한→sin(roll)cos(pitch)참조→포화→slew | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| L1_RollSP_FromEta | CSU-02-03 | D-VTOL-FW-003 | Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing/MATLAB Function / chart_246.xml | L1_dist_m, eta_rad, fw_param, vehicle_param, Vg_mps | roll_sp_rad | Vg/L1하한→eta가속도→roll포화→slew | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| ForwardTransitionEntryGuard | CSU-03-02 | D-VTOL-TRN-002 | Transition Manager/Transition Enable & Abort Monitor/MATLAB Function / chart_196.xml | Ve, Euler, tilt_fr_rad, tilt_fl_rad, simulation_time_s, reset, system_param | fw_transition_entry_ready | mode/자세/속도/tilt→확인시간Guard | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| BackTransitionEntryGuard | CSU-03-03 | D-VTOL-TRN-003 | Transition Manager/Transition Enable & Abort Monitor/MATLAB Function1 / chart_209.xml | Va_mps, Ve, Euler, tilt_fr_rad, tilt_fl_rad, simulation_time_s, reset, system_param | mc_transition_entry_ready | FW상태/Va18/tilt/속도조건→역천이Guard | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| ForwardTransitionAbortDetector | CSU-03-02 | D-VTOL-TRN-002 | Transition Manager/Transition Enable & Abort Monitor/MATLAB Function2 / chart_223.xml | Ve, Euler, tilt_fr_rad, tilt_fl_rad, simulation_time_s, reset, system_param | fw_transition_abort_detected | 전방천이이상조건→시간확인→abort flag | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| ForwardSweepReadyCondition | CSU-03-02 | D-VTOL-TRN-002 | Transition Manager/Forward Transition Condition Monitor/MATLAB Function / chart_309.xml | Va_mps, Ve, Xe, tilt_fr_rad, tilt_fl_rad, simulation_time_s, manager_enable, reset, system_param | tilt_sweep_ready | Va/tilt/고도손실/수직속도→sweep_ready | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| ForwardCompleteCondition | CSU-03-02 | D-VTOL-TRN-002 | Transition Manager/Forward Transition Condition Monitor/MATLAB Function1 / chart_324.xml | Va_mps, tilt_fr_rad, tilt_fl_rad, simulation_time_s, tilt_sweep_active, reset, system_param | fw_complete_condition | tilt/Va조건의hold→fw_complete | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| MotorCommandMixer | CSU-04-03 | D-VTOL-ACT-003 | VTOL Actuator Mixer/MATLAB Function / chart_401.xml | motor_speed_mc_rad_s, motor_speed_fw_rad_s, ActuatorMixing | motor_speed_rad_s | 모드별MC/FW/rear weight포화→모터속도혼합 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| TiltCommandMixer | CSU-04-03 | D-VTOL-ACT-003 | VTOL Actuator Mixer/MATLAB Function1 / chart_410.xml | ActuatorMixing | tilt_angle_rad | candidate tilt를FR/FL벡터로복제 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| SurfaceCommandMixer | CSU-04-03 | D-VTOL-ACT-003 | VTOL Actuator Mixer/MATLAB Function2 / chart_417.xml | surface_angle_fw_rad, ActuatorMixing | surface_angle_rad | 정책에따른surface enable/출력선택 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| MCMotorSpoolManager | CSU-04-03 | D-VTOL-ACT-003 | VTOL Actuator Mixer/MATLAB Function3 / chart_438.xml | flight_mode, motor_speed_mc_raw_rad_s, mc_param, actuator_param, system_param | motor_speed_mc_spooled_rad_s | MC/Idle상태와spool시간→회전속도명령 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| ControlAuthorityManager | CSU-08-01 | D-VTOL-AUTH-001 | VTOL Command Source Manager/MATLAB Function / chart_597.xml | is_new, requested_mission, mission_ready, flight_mode | [success, active_source] | 초기Manual→transitionlock검사→requested source/ready | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| MissionCommandDecoder | CSU-08-02 | D-VTOL-AUTH-002 | VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function / chart_626.xml | is_new, data, received_length, current_length | [cmd, frame_ok] | 길이10/finite/ID/enum검사→last_cmd갱신 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| ModeRequestManager | CSU-08-02 | D-VTOL-AUTH-002 | VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function2 / chart_637.xml | cmd,frame_ok,recent,flight_mode,active_source | mode_cmd | Mission/recent→pendingtimeout→증가ID→허용source mode | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| MissionSetpointAdapter | CSU-08-03 | D-VTOL-AUTH-003 | VTOL Command Source Manager/Mission Computer Command Interface/MissionSetpointAdapter / chart_648.xml | cmd,frame_ok,recent,flight_mode,active_source | [mc,fw] | 유효last_cmd→MC/FW Bus;reserved입력은선택에미사용 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| MissionCommandRecent | CSU-08-02 | D-VTOL-AUTH-002 | VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function1 / chart_660.xml | frame_ok | recent | frame_ok→counter0;실패tick증가→recent<50 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |
| MissionComputerTelemetryBuilder | CSU-09-03 | D-VTOL-COMM-003 | Vehicle State & Telemetry Interface/MATLAB Function1 / chart_477.xml | simulation_time_s, Xe, LLA, Ve, ground_speed_mps, course_rad, Va_mps, euler_rad, heading_deg_360, tilt_angle_fl_deg, tilt_angle_fr_deg, soc_pack, soc_operational, pack_voltage_v, pack_current_a, low_batt, flight_mode, forward_transition_phase, back_transition_phase | data128 | 모델상태→MissionTelemetrybuilder;유효길이와data128구분 | 소속 CSC의 제한/초기화·guard 정책 참조; 개별검증 미확인 |



## C.2 신호·파라미터 추적과 검토 기준

모델의각제어수식은 5 장의함수/시스템경로와 MODEL_READONLY_ANALYSIS.md의 SID 및 Line 으로 연결한다. SLDD 값은 최종 데이터사전에서 추출한저장값이다. Source 코드에는 있으나기본실행에사용되지않는 contour/ContinueScan/diagnostic16/테스트 sequence는 활성운용과별도 로구분하였다. CSCI/CSC/CSU를 파일명으로 착각하여 새모듈을 만들지않는다.

## C.3 미확인 사항 및 후속 검토 연결

UNVERIFIED_ITEMS.md는 유효실행 주기, 최종 형상시험, source 관측, collision 좌표오차, 전체 coverage, 실물 성능및보안한계를 관리한다. 미확인항목은 그대로확정설계성능에사용하지 않는다. 본문 편집완료전에는 그림 제작과검토·승인자의확정및요구사항명세서와의 ID 조정이필요하다.


**표 36. 주요 C++·Python 함수 설명**

표 36은 주요 C++·Python 함수 설명을 정리한다.

| 함수/클래스 | 소스(F) | 소속 | 입력→출력 | 순서·예외 |
|---|---|---|---|---|
| prepare_recon_config | ros2_ws/src/vtol_mission/src/core/recon_config.cpp | CSU-05-02 / D-VTOL-PATH-002 | JSON/root/origin/home/audit→PreparedRecon | 좌표/terrain→후보→profile→비용; 불가능예외 |
| plan_coverage | ros2_ws/src/vtol_mission/src/core/coverage.cpp | CSU-05-01 / D-VTOL-PATH-001 | TerrainGrid/polygon/config/entry→CoveragePlan | 영역/반경검사→lane/turn→connector; 부적합throw |
| curvature_connector | ros2_ws/src/vtol_mission/src/core/coverage.cpp | CSU-05-01 / D-VTOL-PATH-001 | from/to/radius/step/terrain→route | CSC곡선후보→경계검사→선택; CCC미포함 |
| altitude_profile | ros2_ws/src/vtol_mission/src/core/recon.cpp | CSU-05-03 / D-VTOL-PATH-003 | route/climb/descent slope→수정route | 역방향상승floor→정방향하강floor |
| route_guidance | ros2_ws/src/vtol_mission/src/core/coverage.cpp | CSU-06-02 / D-VTOL-GUID-002 | route/p/v/cursor/lookahead→PathGuidance | 순차끝면→투영→lookahead→L1/Eta; 불량상태throw |
| route_speed_profile | ros2_ws/src/vtol_mission/src/core/recon.cpp | CSU-06-04 / D-VTOL-GUID-004 | ReconMission/route→speed vector | 곡률16/직선20→선행감속→전후envelope |
| mc_home_corridor_floor | ros2_ws/src/vtol_mission/src/core/recon.cpp | CSU-06-03 / D-VTOL-GUID-003 | mission/currentWorld→floorWorldZ | terrain corridor샘플→floor; 현재Z를floor로사용안함 |
| MissionSupervisor::advance_recon | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | CSU-07-03 / D-VTOL-MSN-003 | VehicleState/time/fresh→목표/phase갱신 | dt검사→MC또는FW→profile/route→완료 |
| MissionCommandClient::prepare | ros2_ws/src/vtol_mission/src/ros/mission_node.cpp | CSU-09-01 / D-VTOL-COMM-001 | MissionCommand→prepared | encode검증→ID관리;동일ID다른op예외 |
| validate_command | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_protocol.py | CSU-09-02 / D-VTOL-COMM-002 | iterable→10float | 형/길이/finite/enum/ID관계;clamp하지않고ValueError |
| decode | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py | CSU-09-03 / D-VTOL-COMM-003 | 27values→dict | 길이/enum/SOC/LLA검사→단위변환/NaN필드 |


## C.4 전체 설계식별자별 검증 근거

**표 37. 전체 35개 설계식별자의 요구·시험 연결**

표 37은 요구가 아직 단위별로 배분되지 않은 설계도 누락 없이 표시한다. 미정은 시험 실패가 아니라 연결 가능한 독립 시험 근거가 확인되지 않았음을 뜻한다.

| 설계 ID | CSU | F 구현 | 요구 연결 | 시험 근거 | 상태 |
|---|---|---|---|---|---|
| D-VTOL-MC-001 | CSU-01-01 | simulink/main.slx | R-VTOL-SFR-001 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MC-002 | CSU-01-02 | simulink/main.slx | R-VTOL-SFR-002 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MC-003 | CSU-01-03 | simulink/main.slx | R-VTOL-SFR-003 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MC-004 | CSU-01-04 | simulink/main.slx | R-VTOL-SFR-004 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-FW-001 | CSU-02-01 | simulink/main.slx | R-VTOL-SFR-005 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-FW-002 | CSU-02-02 | simulink/main.slx | R-VTOL-SFR-006 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-FW-003 | CSU-02-03 | simulink/main.slx | R-VTOL-SFR-007 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-FW-004 | CSU-02-04 | simulink/main.slx | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-TRN-001 | CSU-03-01 | simulink/main.slx | R-VTOL-SFR-008 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-TRN-002 | CSU-03-02 | simulink/main.slx | R-VTOL-SFR-009 | EV-TEST-001; abort 독립 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-TRN-003 | CSU-03-03 | simulink/main.slx | R-VTOL-SFR-010 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-TRN-004 | CSU-03-04 | simulink/main.slx | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-ACT-001 | CSU-04-01 | simulink/main.slx | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-ACT-002 | CSU-04-02 | simulink/main.slx | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-ACT-003 | CSU-04-03 | simulink/main.slx | R-VTOL-SFR-011 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-ACT-004 | CSU-04-04 | simulink/main.slx | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-PATH-001 | CSU-05-01 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | R-VTOL-SFR-012 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-PATH-002 | CSU-05-02 | ros2_ws/src/vtol_mission/src/core/recon_config.cpp | R-VTOL-SFR-013; R-VTOL-IDR-002 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-PATH-003 | CSU-05-03 | ros2_ws/src/vtol_mission/src/core/recon.cpp | R-VTOL-SSR-001 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-PATH-004 | CSU-05-04 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-GUID-001 | CSU-06-01 | ros2_ws/src/vtol_mission/src/core/terrain.cpp | R-VTOL-IDR-001 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-GUID-002 | CSU-06-02 | ros2_ws/src/vtol_mission/src/core/coverage.cpp | R-VTOL-SFR-014 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-GUID-003 | CSU-06-03 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-019 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-GUID-004 | CSU-06-04 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-020 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MSN-001 | CSU-07-01 | ros2_ws/src/vtol_mission/src/ros/live_sequence.cpp | R-VTOL-SFR-017 | EV-TEST-001/002 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MSN-002 | CSU-07-02 | ros2_ws/src/vtol_mission/src/core/supervisor_flight.cpp | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MSN-003 | CSU-07-03 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-018 | EV-TEST-002 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-MSN-004 | CSU-07-04 | ros2_ws/src/vtol_mission/src/core/supervisor_recon.cpp | R-VTOL-SFR-015 | EV-TEST-003(부분) | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-AUTH-001 | CSU-08-01 | simulink/main.slx | R-VTOL-SFR-016 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-AUTH-002 | CSU-08-02 | simulink/main.slx | R-VTOL-SSR-002 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-AUTH-003 | CSU-08-03 | simulink/main.slx | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-COMM-001 | CSU-09-01 | ros2_ws/src/vtol_mission/src/ros/mission_node.cpp | R-VTOL-IEIR-002; R-VTOL-SSR-003 | EV-TEST-003(부분); 미정; 보안기능 구현 확인 아님 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-COMM-002 | CSU-09-02 | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/command_interface_node.py | R-VTOL-IEIR-001 | EV-TEST-001 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-COMM-003 | CSU-09-03 | ros2_ws/src/vtol_mission_interface/vtol_mission_interface/telemetry_gateway_node.py | 상위 CSC 도출 요구에 포함; 단위 배분 추가 검토 | 미정 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
| D-VTOL-COMM-004 | CSU-09-04 | scripts/manager.py | R-VTOL-ECRR-001; R-VTOL-SQR-001 | EV-TEST-004(보고); 미정; 문서 관리 도출 | 현재 정적 구현 확인 / 개별 최종형상 시험 미확인 |
