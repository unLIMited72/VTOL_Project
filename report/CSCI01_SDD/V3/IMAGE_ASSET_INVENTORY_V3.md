# Ver.0.3 이미지 자산 조사

조사 위치: `/home/lab/VTOL_Project_Fianl/picture`. PNG 43개를 실제 렌더링하여 확인하였다. 하위 이미지 디렉터리와 압축파일은 없었다. 모두 Simulink 화면이며 실제 Gazebo 비행·GMS 운용 캡처는 이 폴더에서 발견되지 않았다. 파일명만으로 내용 판정하지 않았으며 qa/picture_sheet_01~08.png의 시각 검토를 병행하였다.

A=원본 화면 패널 사용(9개), B=설계도 참고(32개), C=직접 사용 제외(2개). 화면 촬영 당시의 형상·시각은 확인되지 않으므로 설계 조건과 수치는 최종 소스가 우선한다. CSU는 해당 CSC의 근거대장 연결을 적용하며 사진만으로 단일 함수의 구현 동등성을 선언하지 않는다.

| 원본 경로·파일명 | 크기(px) / 형식 | 실제 내용·기능 | CSC / CSU 연결 | 적용 가능 그림 | 분류·적합성 |
|---|---|---|---|---|---|
| `/home/lab/VTOL_Project_Fianl/picture/01_VTOL_Control_System_Overview.png` | 3614×1855 / PNG | 전체 제어·상태추정·천이·구동기 구조 | CSC-01 / 해당 CSU, CSC-02 / 해당 CSU, CSC-03 / 해당 CSU, CSC-04 / 해당 CSU, CSC-05 / 해당 CSU, CSC-06 / 해당 CSU, CSC-07 / 해당 CSU, CSC-08 / 해당 CSU, CSC-09 / 해당 CSU | 2 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/02_State_Estimator_Overview.png` | 3614×1855 / PNG | Clock/Odometry/IMU/Magnetic/GNSS 상태 추정 | CSC-09 / 해당 CSU | 4 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/03_Odometry_ENU_to_Local_NED.png` | 3614×1855 / PNG | Odometry ENU→NED와 원점 변환 | CSC-09 / 해당 CSU | 4,14 | B · 구조 참고; 원점 진단 연결은 캡처 형상일 수 있어 최종 모델 우선 |
| `/home/lab/VTOL_Project_Fianl/picture/04_IMU_Attitude_Frame_Conversion.png` | 3614×1855 / PNG | IMU Quaternion·Body/NED 자세 변환 | CSC-09 / 해당 CSU | 4 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/05_Tilt_Compensated_Magnetic_Heading.png` | 3614×1855 / PNG | 틸트 보상 자기 Heading | CSC-09 / 해당 CSU | 4 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/06_Air_Data_Density_and_Airspeed.png` | 3614×1855 / PNG | 기압·온도·밀도 및 대기속도 | CSC-09 / 해당 CSU | 4 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/07_Tilt_and_Control_Surface_Feedback.png` | 3614×1855 / PNG | 틸트·제어면 Joint 상태 | CSC-09 / 해당 CSU | 4,11 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/08_GNSS_LLA_Receiver.png` | 3614×1855 / PNG | GNSS 위도·경도·고도 수신 | CSC-09 / 해당 CSU | 4 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/09_Control_Authority_and_Command_Selection.png` | 3614×1855 / PNG | Source 서비스 및 자동·수동 명령 선택 | CSC-08 / 해당 CSU | 17 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/10_Joystick_Manual_Command_Generation.png` | 3614×1855 / PNG | Joystick 축과 수동 목표 생성 | CSC-08 / 해당 CSU | 17 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/11_Mission_Command_Decoding_and_Adaptation.png` | 3614×1855 / PNG | Mission 명령 해석·최근성·목표 변환 | CSC-08 / 해당 CSU | 5,17 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/12_Control_Authority_Service_Response.png` | 3614×1855 / PNG | 제어권 서비스 응답 | CSC-08 / 해당 CSU | 17 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/13_VTOL_Flight_Mode_State_Machine.png` | 3614×1855 / PNG | 6개 상위 Flight Mode Stateflow | CSC-03 / 해당 CSU | 8 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/14_Controller_Enable_and_Reset_Flags.png` | 3614×1855 / PNG | 제어기 Enable·Reset 플래그 | CSC-03 / 해당 CSU | 6,7,9,10 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/15_Battery_Load_and_SOC_Model.png` | 3614×1855 / PNG | 배터리 부하·전압·SOC 모델 | CSC-09 / 해당 CSU | 20 | C · 범위 밖/중복 |
| `/home/lab/VTOL_Project_Fianl/picture/16_Payload_Pose_and_Attitude_Telemetry.png` | 2183×1207 / PNG | Payload 위치·자세 Telemetry | CSC-09 / 해당 CSU | 4 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/17_Ground_Monitoring_Telemetry.png` | 2629×999 / PNG | GMS 유효 길이 12 Telemetry | CSC-09 / 해당 CSU | 19 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/18_Mission_Computer_Telemetry.png` | 2895×1340 / PNG | Mission 유효 길이 27 Telemetry | CSC-09 / 해당 CSU | 19 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/19_Transition_Manager_Overview.png` | 3608×1848 / PNG | 천이 감시·Phase·정책 전체 | CSC-03 / 해당 CSU | 9,10 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/20_Forward_Transition_Condition_Monitor.png` | 3608×1848 / PNG | 전방 Sweep·Complete 조건 | CSC-03 / 해당 CSU | 9 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/21_Transition_Entry_and_Abort_Guards.png` | 3608×1848 / PNG | 전·역천이 Entry 및 Abort Guard | CSC-03 / 해당 CSU | 8,9,10 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/22_Back_Transition_Condition_Monitor.png` | 3608×1848 / PNG | 역천이 감속·틸트·모터 조건 | CSC-03 / 해당 CSU | 10 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/23_Forward_Transition_State_Machine.png` | 3608×1848 / PNG | 전방 Phase Stateflow | CSC-03 / 해당 CSU | 9 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/24_Back_Transition_State_Machine.png` | 3608×1848 / PNG | 역방향 Phase Stateflow | CSC-03 / 해당 CSU | 10 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/25_VTOL_Actuator_Command_Mixing.png` | 3608×1848 / PNG | 모터·틸트·제어면 Mixing | CSC-04 / 해당 CSU | 11 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/26_Actuator_ROS2_Command_Interface.png` | 3608×1848 / PNG | 모터·서보 ROS2 출력 | CSC-04 / 해당 CSU, CSC-09 / 해당 CSU | 5,11 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/27_Fixed_Wing_Controller_Overview.png` | 3608×1848 / PNG | FW 제어기 전체 계층 | CSC-02 / 해당 CSU | 7 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/28_Fixed_Wing_Control_Allocation.png` | 3608×1848 / PNG | FW 추력·모멘트·제어면 할당 | CSC-04 / 해당 CSU | 11 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/29_Fixed_Wing_Airspeed_PI_Control.png` | 3608×1848 / PNG | FW Va PI 및 Anti-windup | CSC-02 / 해당 CSU | 7 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/30_Fixed_Wing_Cascaded_Attitude_Rate_Control.png` | 3608×1848 / PNG | FW 자세·각속도 계층 | CSC-02 / 해당 CSU | 7 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/31_Fixed_Wing_L1_and_Altitude_Setpoints.png` | 3608×1848 / PNG | FW L1·고도·상승률 목표 생성 | CSC-02 / 해당 CSU | 7,15 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/32_Fixed_Wing_Attitude_and_Coordinated_Turn.png` | 3608×1848 / PNG | FW 자세 및 Coordinated Turn | CSC-02 / 해당 CSU | 7 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/33_Three_Axis_Rate_PID_Anti_Windup.png` | 3608×1848 / PNG | 3축 Rate PID 전체 확대 화면 | CSC-01 / 해당 CSU, CSC-02 / 해당 CSU | 6,7 | C · 범위 밖/중복 |
| `/home/lab/VTOL_Project_Fianl/picture/34_Roll_Rate_PID_Anti_Windup_Detail.png` | 2769×1222 / PNG | Roll Rate PID·측정 미분·AW 상세 | CSC-01 / 해당 CSU, CSC-02 / 해당 CSU | 6,7 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/35_Multicopter_Controller_Overview.png` | 3613×1855 / PNG | MC 제어기 전체 계층 | CSC-01 / 해당 CSU | 6 | A · 원본 참고 패널 |
| `/home/lab/VTOL_Project_Fianl/picture/36_Multicopter_Control_Allocation.png` | 3613×1855 / PNG | MC 추력·모멘트 할당 | CSC-04 / 해당 CSU | 11 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/37_Multicopter_Rotor_Thrust_Mixing.png` | 3613×1855 / PNG | MC 로터 추력 혼합 | CSC-04 / 해당 CSU | 11 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/38_Multicopter_Cascaded_Attitude_Rate_Control.png` | 3613×1855 / PNG | MC 자세·각속도 계층 | CSC-01 / 해당 CSU | 6 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/39_Quaternion_Attitude_Rate_Setpoint.png` | 3613×1855 / PNG | Quaternion 자세 오차와 Rate 목표 | CSC-01 / 해당 CSU | 6 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/40_Acceleration_to_Thrust_and_Attitude.png` | 3613×1855 / PNG | 가속도→추력·자세 변환 | CSC-01 / 해당 CSU | 6 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/41_Thrust_Saturation_and_Priority.png` | 3613×1855 / PNG | 추력 Z 우선 제한과 XY 포화 | CSC-01 / 해당 CSU | 6 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/42_Multicopter_Velocity_PID_Feedforward.png` | 3613×1855 / PNG | MC 속도 PID·FF·축 Gate | CSC-01 / 해당 CSU | 6 | B · 구조 참고 |
| `/home/lab/VTOL_Project_Fianl/picture/43_Multicopter_Position_Setpoint_and_Velocity.png` | 3613×1855 / PNG | MC 위치 Rate Limiter·속도 목표 | CSC-01 / 해당 CSU | 6 | B · 구조 참고 |
