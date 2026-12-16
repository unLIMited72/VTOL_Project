# Simulink 제어기 그림 목록

43장 사진을 직접 확인하고 MATLAB MCP의 find_system/get_param 및 Stateflow 조회로 현재 main 모델과 대조했습니다. 이미지 내용·해상도는 변경하지 않았습니다. 번호는 원래 촬영 순서이며 보고서 그림 번호는 편집 시 변경해도 됩니다.

FW = 고정익, MC = 멀티콥터, SP = 목표값, NED = North-East-Down. 33·34번은 공통 형태의 PID 구현으로 FW 귀속은 촬영 순서에 따른 분류입니다.

## 보고서용 제목 및 모델 위치

| 번호 | 사진 | 권장 그림 제목 | Simulink 경로 |
|---|---|---|---|
| 01 | [01_VTOL_Control_System_Overview.png](01_VTOL_Control_System_Overview.png) | VTOL 통합 비행제어 시스템 구성 | `main` |
| 02 | [02_State_Estimator_Overview.png](02_State_Estimator_Overview.png) | 센서 입력 및 기체 상태 추정 구성 | `main/Estimator` |
| 03 | [03_Odometry_ENU_to_Local_NED.png](03_Odometry_ENU_to_Local_NED.png) | 오도메트리 기반 로컬 NED 위치·속도 변환 | `main/Estimator/Odometry_State_Conversion` |
| 04 | [04_IMU_Attitude_Frame_Conversion.png](04_IMU_Attitude_Frame_Conversion.png) | IMU 자세·각속도 좌표계 변환 | `main/Estimator/IMU` |
| 05 | [05_Tilt_Compensated_Magnetic_Heading.png](05_Tilt_Compensated_Magnetic_Heading.png) | 자세 보정 기반 자기 방위각 계산 | `main/Estimator/Magnetometer` |
| 06 | [06_Air_Data_Density_and_Airspeed.png](06_Air_Data_Density_and_Airspeed.png) | 기압·온도·차압 기반 공기밀도 및 대기속도 계산 | `main/Estimator/Air_Data_Sensor` |
| 07 | [07_Tilt_and_Control_Surface_Feedback.png](07_Tilt_and_Control_Surface_Feedback.png) | 틸트 및 조종면 각도 피드백 수신 | `main/Estimator/Tilt_&_Surface_Angle_Sensor` |
| 08 | [08_GNSS_LLA_Receiver.png](08_GNSS_LLA_Receiver.png) | 위성항법 위도·경도·고도 수신 | `main/Estimator/Navigation_Satellite` |
| 09 | [09_Control_Authority_and_Command_Selection.png](09_Control_Authority_and_Command_Selection.png) | 수동·임무컴퓨터 제어권 관리 및 명령 선택 | `main/VTOL Command Source Manager` |
| 10 | [10_Joystick_Manual_Command_Generation.png](10_Joystick_Manual_Command_Generation.png) | 조이스틱 기반 수동 비행명령 생성 | `main/VTOL Command Source Manager/Manual Controller` |
| 11 | [11_Mission_Command_Decoding_and_Adaptation.png](11_Mission_Command_Decoding_and_Adaptation.png) | 임무컴퓨터 명령 해석 및 제어 목표 변환 | `main/VTOL Command Source Manager/Mission Computer Command Interface` |
| 12 | [12_Control_Authority_Service_Response.png](12_Control_Authority_Service_Response.png) | 제어권 전환 서비스 응답 처리 | `main/VTOL Command Source Manager/Control Source Response Handler` |
| 13 | [13_VTOL_Flight_Mode_State_Machine.png](13_VTOL_Flight_Mode_State_Machine.png) | VTOL 비행모드 상태 전이도 | `main/VTOL Flight Mode Manager` |
| 14 | [14_Controller_Enable_and_Reset_Flags.png](14_Controller_Enable_and_Reset_Flags.png) | 비행모드별 제어기 활성화·초기화 플래그 관리 | `main/Control Flags Manager` |
| 15 | [15_Battery_Load_and_SOC_Model.png](15_Battery_Load_and_SOC_Model.png) | 모터 부하 기반 배터리 및 SOC 모델 | `main/Battery Model` |
| 16 | [16_Payload_Pose_and_Attitude_Telemetry.png](16_Payload_Pose_and_Attitude_Telemetry.png) | 페이로드용 NED 위치·자세 텔레메트리 송신 | `main/Vehicle State & Telemetry Interface` |
| 17 | [17_Ground_Monitoring_Telemetry.png](17_Ground_Monitoring_Telemetry.png) | 지상 모니터링용 텔레메트리 패킷 생성 및 송신 | `main/Vehicle State & Telemetry Interface` |
| 18 | [18_Mission_Computer_Telemetry.png](18_Mission_Computer_Telemetry.png) | 임무컴퓨터용 27요소 텔레메트리 생성 및 송신 | `main/Vehicle State & Telemetry Interface` |
| 19 | [19_Transition_Manager_Overview.png](19_Transition_Manager_Overview.png) | 천이 조건 감시·단계 관리·출력 정책 구성 | `main/Transition Manager` |
| 20 | [20_Forward_Transition_Condition_Monitor.png](20_Forward_Transition_Condition_Monitor.png) | 전방 천이 틸트 전환·완료 및 복원 조건 판정 | `main/Transition Manager/Forward Transition Condition Monitor` |
| 21 | [21_Transition_Entry_and_Abort_Guards.png](21_Transition_Entry_and_Abort_Guards.png) | 전방·역방향 천이 진입 조건 및 중단 감시 | `main/Transition Manager/Transition Enable & Abort Monitor` |
| 22 | [22_Back_Transition_Condition_Monitor.png](22_Back_Transition_Condition_Monitor.png) | 역천이 감속·틸트·모터 혼합 완료 조건 판정 | `main/Transition Manager/Back Transition Condition Monitor` |
| 23 | [23_Forward_Transition_State_Machine.png](23_Forward_Transition_State_Machine.png) | MC→FW 전방 천이 및 중단 복원 상태 전이도 | `main/Transition Manager/Forward Transition Manager` |
| 24 | [24_Back_Transition_State_Machine.png](24_Back_Transition_State_Machine.png) | FW→MC 역천이 상태 전이도 | `main/Transition Manager/Back Transition Manager` |
| 25 | [25_VTOL_Actuator_Command_Mixing.png](25_VTOL_Actuator_Command_Mixing.png) | 모터 스풀 및 모터·틸트·조종면 명령 혼합 | `main/VTOL Actuator Mixer` |
| 26 | [26_Actuator_ROS2_Command_Interface.png](26_Actuator_ROS2_Command_Interface.png) | 모터·조종면·틸트 명령 ROS2 송신 인터페이스 | `main/VTOL Actuator Interface` |
| 27 | [27_Fixed_Wing_Controller_Overview.png](27_Fixed_Wing_Controller_Overview.png) | 고정익 대기속도·자세 제어 및 제어 할당 구성 | `main/Fixed Wing Controller` |
| 28 | [28_Fixed_Wing_Control_Allocation.png](28_Fixed_Wing_Control_Allocation.png) | 고정익 차등추력·조종면 제어 할당 및 트림 보상 | `main/Fixed Wing Controller/Control Allocation for Fixed Wing` |
| 29 | [29_Fixed_Wing_Airspeed_PI_Control.png](29_Fixed_Wing_Airspeed_PI_Control.png) | 고정익 대기속도 PI 제어 및 추력 명령 생성 | `main/Fixed Wing Controller/Airspeed Controller for Fixed Wing` |
| 30 | [30_Fixed_Wing_Cascaded_Attitude_Rate_Control.png](30_Fixed_Wing_Cascaded_Attitude_Rate_Control.png) | 고정익 자세·각속도 종속 제어 구성 | `main/Fixed Wing Controller/Attitude Controller for Fixed Wing` |
| 31 | [31_Fixed_Wing_L1_and_Altitude_Setpoints.png](31_Fixed_Wing_L1_and_Altitude_Setpoints.png) | L1 횡방향 유도 및 고도·상승률 기반 자세 목표 생성 | `main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing` |
| 32 | [32_Fixed_Wing_Attitude_and_Coordinated_Turn.png](32_Fixed_Wing_Attitude_and_Coordinated_Turn.png) | 고정익 롤·피치 자세 제어 및 협조선회 요 각속도 생성 | `main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller` |
| 33 | [33_Three_Axis_Rate_PID_Anti_Windup.png](33_Three_Axis_Rate_PID_Anti_Windup.png) | 3축 각속도 PID 및 적분 포화 방지 구성 | `main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Rate PID` |
| 34 | [34_Roll_Rate_PID_Anti_Windup_Detail.png](34_Roll_Rate_PID_Anti_Windup_Detail.png) | 롤 각속도 PID의 조건부 적분 및 포화 보상 상세 | `main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Rate PID` |
| 35 | [35_Multicopter_Controller_Overview.png](35_Multicopter_Controller_Overview.png) | 멀티콥터 위치·속도·자세 제어 및 제어 할당 구성 | `main/Multicopter Controller` |
| 36 | [36_Multicopter_Control_Allocation.png](36_Multicopter_Control_Allocation.png) | 멀티콥터 추력·토크 기반 모터 속도 할당 | `main/Multicopter Controller/Control Allocation for Multicopter` |
| 37 | [37_Multicopter_Rotor_Thrust_Mixing.png](37_Multicopter_Rotor_Thrust_Mixing.png) | 멀티콥터 축별 토크 및 총추력의 로터 추력 배분 | `main/Multicopter Controller/Control Allocation for Multicopter/Subsystem` |
| 38 | [38_Multicopter_Cascaded_Attitude_Rate_Control.png](38_Multicopter_Cascaded_Attitude_Rate_Control.png) | 멀티콥터 쿼터니언 자세·각속도 종속 제어 구성 | `main/Multicopter Controller/Attitude Controller for Multicopter` |
| 39 | [39_Quaternion_Attitude_Rate_Setpoint.png](39_Quaternion_Attitude_Rate_Setpoint.png) | 쿼터니언 자세 오차 기반 각속도 목표 생성 | `main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller` |
| 40 | [40_Acceleration_to_Thrust_and_Attitude.png](40_Acceleration_to_Thrust_and_Attitude.png) | 가속도 명령의 추력 및 목표 자세 변환 | `main/Multicopter Controller/Acceleration to Thrust & Attitude` |
| 41 | [41_Thrust_Saturation_and_Priority.png](41_Thrust_Saturation_and_Priority.png) | 수직·수평 추력 제한 및 포화 보상 피드백 | `main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority` |
| 42 | [42_Multicopter_Velocity_PID_Feedforward.png](42_Multicopter_Velocity_PID_Feedforward.png) | 멀티콥터 속도 PID·피드포워드 및 가속도 명령 선택 | `main/Multicopter Controller/Velocity Controller for Multicopter` |
| 43 | [43_Multicopter_Position_Setpoint_and_Velocity.png](43_Multicopter_Position_Setpoint_and_Velocity.png) | 멀티콥터 위치 목표 변화율 제한 및 속도 목표 생성 | `main/Multicopter Controller/Position Controller for Multicopter` |

## 원본 추적 및 무결성

`figure_index.csv`(Excel용 UTF-8 BOM)와 `figure_index.json`에 원본 파일명·새 파일명·제목·모델 경로·판독 참고사항·이미지 SHA-256을 기록했습니다. 원래 이름으로 되돌릴 때 이 대응표를 사용할 수 있습니다.

조회 대상: `../simulink/main.slx`. MCP 조회 시 stopped / Dirty=off. Run·Stop·컴파일·모델 저장·설정 변경 없이 읽기 전용으로 확인했습니다.

작업 시작 시 파일 해시:
- main.slx: `7e8508507725f93b9216e1a73ce2e7c59f328db6eddaea1cc098903cbcb19955`
- param.sldd: `434b724cc6024f551b0f502222ff252312074616b092faefa1da2c035ce0f6bc`

종료 시 확인: main.slx SHA-256은 `8a4f6ff7b784572f2a928257de9e316d44c0473b3ea3d7082a1f86e538751531`로 시작 시와 달랐습니다. 이번 작업에서 모델 쓰기·저장 명령은 실행하지 않았으나, 외부 저장 여부는 확인하지 못했으므로 모델 파일 불변으로 판정하지 않습니다. Dictionary 해시는 동일합니다. 마지막 MCP 상태는 stopped / Dirty=off입니다.
