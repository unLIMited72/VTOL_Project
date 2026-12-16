# VTOL 회전익·고정익 제어 구조도

흰 배경, 연한 파란 블록, 검은 화살표, serif 글꼴로 사용자 참고 이미지의 형식을 적용했다. Built-in image_gen으로 제작한 PNG이다.

## 자료
- mc_control_architecture.png: 위치 P, 속도 PID, 추력·Quaternion 생성, 자세 P, 각속도 PID, 로터 할당.
- fw_control_architecture.png: 대기속도 PI, 고도 P·상승률 PI, L1 Roll 목표, Roll/Pitch 자세 PID, Body Rate PID, coordinated-turn Yaw Rate, 구동기 할당.
- PROMPTS.json: 제작 및 수정 지시.
- manifest.json: 사본 크기와 SHA-256.

## 조사 근거
기준: /home/lab/VTOL_Project_Fianl/simulink/main.slx ZIP/XML을 읽기 전용 조사.
MC 자세 P: simulink/systems/system_486.xml Gain/Quaternion Error Calculator.
FW 고도 P 및 Climb Rate PI: system_1474.xml, system_1512.xml.
FW Airspeed PI 및 추력 변환: system_1618.xml, system_1624.xml.
FW Attitude PID 이득 구조: system_1350.xml.
FW Rate PID 이득 구조: system_861.xml.
연결 설명 및 수식: report/CSCI01_SDD/V3_1/SDD_CSCI01_REVIEWED.md 5.1~5.2.
FW 외부 구조: system_682.xml의 Airspeed Controller(1618), Attitude Controller(788), Attitude Setpoint Generator(1474), Control Allocation(963).

## 검토와 표현 범위
MC는 추력과 모멘트를 별도 할당 입력으로 표시하고 Quaternion 목표 q와 body angular rate omega를 구분했다. FW의 r_sp 명령선과 측정 p/q/r 피드백선을 분리했다. FW L1은 Vg, 속도 PI 및 coordinated turn은 Va를 사용한다. FW의 p/q/r는 각속도이며 MC 그림의 p는 위치, q는 Quaternion이다.
이 그림은 정상 모드의 주요 신호 흐름을 요약한다. Feedforward 상세 배선, 모든 포화·enable/reset, 모드별 선택과 천이 mixing 전체는 생략했다. MC 입력 위치 제한은 Position 블록 안에 요약 표시했다. 별도 Control Allocation은 논리적으로 CSC-04에 속한다.
참고 이미지의 50 Hz/250 Hz/1 kHz를 현재 모델의 주기로 옮기지 않았다. 주기 숫자를 표시하지 않았다.
기존 모델·소스·SDD·인수인계 ZIP을 수정하거나 시뮬레이션하지 않았다.
