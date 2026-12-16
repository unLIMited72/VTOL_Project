# 정천이·역천이 세부 단계 구조도

제작 방식: built-in image_gen. 흰 배경, 연한 파란 블록, 검은 선, 세로 진행. 일반 정상 흐름과 실제 정천이 Abort 분기를 표현했다. 그림의 beta_cmd는 정책 목표각, beta_bar는 전방 좌우 로터의 측정 평균 틸트각이다. 0도는 MC 수직 로터축, 90도는 FW 전방 로터축을 의미한다.

## 정천이
Idle(목표0도) → AccelHold(목표20도) → TiltSweep(목표90도, 증가 제한0.15rad/s) → Complete → FWMode.
Sweep 진입: Va≥14m/s, 평균틸트 목표20도 오차<4도, 좌우차<6도, 수직속도·고도손실 조건,0.5초 유지.
완료: 평균틸트≥88도, 좌우차≤8도, Va≥15m/s,0.5초 유지.
AccelHold 또는 TiltSweep에서 Abort 검출 시 AbortReturn(목표0도, 감소 제한−0.15rad/s) → 평균틸트절댓값≤2도·좌우차≤8도 → AbortComplete → MCMode.

## 역천이
Idle(목표90도) → DecelHold(목표90도, Va목표15m/s) → Va≤16m/s → TiltSweep(목표0도, Va목표8m/s, 감소 제한−0.3rad/s) → 평균틸트≤10도 → MotorBlend(목표0도 유지) → 평균틸트≤2도 → Complete → MCMode.
10도와2도는 상태 진행 판정값이며 목표각이 아니다. 실제 역천이 완료 뒤 ROS2 안정화·Home 접근은 별도의 임무 로직이다. 역천이에 가상의 Abort 상태를 추가하지 않았다.

## 읽기 전용 근거
- /home/lab/VTOL_Project_Fianl/simulink/main.slx
- ZIP 내부 simulink/stateflow/chart_257.xml: ForwardTransitionPhase 상태 및 전이.
- chart_286.xml: BackTransitionPhase 상태 및 전이.
- chart_309.xml: ForwardSweepReadyCondition.
- chart_324.xml: ForwardCompleteCondition.
- chart_337.xml: TransitionTiltPolicyGenerator.
- simulink/systems/system_1882.xml: 역천이 속도·측정평균틸트 비교 조건.
- system_1813.xml: AbortReturn 이후 MC tilt ready 조건.
- /home/lab/VTOL_Project_Fianl/simulink/data/param.sldd, data/chunk0.xml: 저장 각도·속도·slew 파라미터.
- SDD Ver.0.3.1 5.3절 및 표17: 정책·Guard 상세 참조.

## 표현 범위 및 검토
그림에 나타낸 각도는 deg, slew는 rad/s이다. 정천이 증가0.15rad/s는 약8.59deg/s, 역천이 감소0.3rad/s는 약17.19deg/s에 해당하는 명령 제한이며 실제 측정 회전속도나 총 소요시간 보장이 아니다. Entry Guard와 Abort 검출 전체 식은 가독성을 위해 요약했다. Phase 전이의 reset 억제와 Idle 복귀는 하단 설명에 요약했다. Complete와 실제 상위 Flight Mode 전환, 이후 ROS2 안정화를 구별했다. 이미지의 단계순서·각도 목표·판정 부등호·독립 Abort 분기를 육안 확인했다.
소스·모델·설정·기존 SDD는 수정하지 않았으며 새 시험을 실행하지 않았다.
