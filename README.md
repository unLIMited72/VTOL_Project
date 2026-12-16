# VTOL 최종 E2E 작업공간

틸트로터 VTOL 자율비행(정찰·화재 스캔·복귀·착륙) E2E 시뮬레이션 프로젝트입니다.
Simulink 비행제어기 + ROS2 Humble 임무/GCS 노드 + Gazebo Harmonic(Alpine 지형) 구성입니다.

## 처음 받았을 때 (clone 직후)

```bash
git clone <이 저장소 URL> VTOL_Project
cd VTOL_Project
chmod +x build.sh run.sh     # 실행권한이 빠진 경우
./build.sh                   # ros2_ws/install 생성 + ./run.sh check 자동 실행
```

`ros2_ws/install`, `.runtime`, `logs`, `simulink/slprj`는 저장소에 포함하지 않습니다(빌드/실행 시 자동 생성).
빌드 결과는 빌드한 폴더 경로에 고정되므로, 폴더를 옮기면 `./build.sh`를 다시 실행합니다.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| `ros2_ws/src` | ROS2 패키지 6개 (vtol_mission, vtol_airspeed_bridge, vtol_mission_interface, test_gcs, vtol_gimbal_control, tiltrotor_telemetry_receiver) |
| `simulink` | 비행제어 모델 `main.slx`, Data Dictionary, MATLAB 프로젝트, ROS2 버스 변환 함수 |
| `gazebo`, `exports/terrain_alpine` | Gazebo 월드·기체·착륙패드·화재·지형 자산 |
| `config` | 임무/통신/브리지 설정, 무결성 해시 |
| `scripts` | 실행 관리자, 환경 설정, 런타임 점검 |
| `MY_CSCI` | CSCI-01 비행제어·자율비행 설계 문서 (CSC/CSU 설명서, 그림) |
| `picture` | Simulink 블록 그림 43종 + 인덱스 |
| `report` | SDD 초안·검토본, 제어 구조도, 임무 지도 예시, 발표자료(ppt) |
| `ROS2_AUTONOMOUS_FLIGHT_REPORT.md` | ROS2 자율비행 보고서 |

비행 캡처 영상(mp4/gif), 백업 zip, SDD Windows 배포 패키지 등 대용량 파일은 저장소에서 제외했습니다.

이 폴더의 프로젝트 파일만 사용합니다. 원 개발 폴더는 필요하지 않습니다.
시스템에 설치된 ROS2 Humble, Gazebo Harmonic/ros_gz, MATLAB/Simulink 및 ROS Toolbox는 필요합니다. MATLAB 라이선스와 시스템 프로그램 자체는 이 폴더에 복사하지 않습니다.

## 실행

1. 이 폴더의 터미널에서 `./run.sh` (기존 `./run.sh e2e`도 동일).
2. MATLAB Current Folder를 이 폴더로 바꾸고 `start_controller` 실행. 열린 `main.slx`에서 Run.
3. GUI에서 사각형 지정 → 경로 계산 → 시작.
4. 착륙 후 실제 패드 접촉을 확인하고 GUI의 **착륙 접촉 확인**. EngineOff/COMPLETE 확인.
5. 종료는 Simulink Stop 후 실행 터미널 Ctrl+C. 실행 중인 Mission을 중복으로 시작하지 않습니다.

다른 폴더의 `main` 또는 MATLAB Project가 열려 있으면 사용자 조작으로 먼저 정상 종료/닫고 시작합니다. 모델/Dictionary는 변경하거나 저장하지 않습니다.

## 실행 구성

- `ros2_ws/src`, `ros2_ws/install`: 실행 패키지 6개와 이 위치에서 빌드한 설치본(설치본은 `./build.sh`로 생성).
- `simulink`: 원본과 동일한 모델·Dictionary·MATLAB 프로젝트·ROS 버스 변환 함수.
- `gazebo`, `exports/terrain_alpine`: Alpine 지형, 기체/패드/화재/센서 자산.
- `config/mission.json`: 기본 직사각형 계획 설정. 실제 Home은 시작 후 관측하여 사용합니다.
- `config/fixed_e2e.env`: GMS 192.168.0.13:14550, payload 192.168.137.100 및 짐벌 활성화 설정. payload 세부 포트는 기존 송수신 코드 유지.
- `.runtime`, `logs`: 실행/빌드 중 생성되는 캐시와 새 실행 로그.

ROS Domain25, 직선20m/s·선회16m/s, 순항 World Z290m, MC 이륙80m, 자동 선택 반경81~100m. 카메라는 실제 짐벌 Joint 기반 풋프린트를 회색 투명도70%로 표시합니다. 전체 영상 Coverage를 보장하는 설정은 아닙니다.
수동비행 후 자동 복귀는 RTH이며 재스캔하지 않습니다. MC 상태의 RTH는 MC로 복귀하며 자동 MC→FW 재천이는 포함하지 않습니다.

## 유지관리

`./run.sh check`: 노드/Simulator를 실행하지 않고 설치·자산 무결성 확인.
`./build.sh`: 소스 재빌드. 폴더 이동 또는 소스 변경 후 실행합니다.
`./run.sh gui`: 기존 스택을 유지한 채 닫힌 GUI만 다시 실행합니다. 이미 열린 GUI에 중복 실행하지 않습니다.
`./run.sh status`: 현재 작업공간 실행 상태.
시뮬레이터와 비행은 사용자가 실행합니다. 이전 개발 실험·보고서·원본 비행 로그는 원 작업공간에 보존되어 있고 여기에는 복사하지 않았습니다.

제어기 파일 SHA-256 차이는 경고만 표시하며 실행을 차단하지 않습니다. 원본 기준 해시는 유지됩니다. Terrain 자산 무결성 검사는 계속 실행을 차단하는 검사입니다.
