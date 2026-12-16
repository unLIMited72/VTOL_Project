# 미확인 사항 및 후속 검토

현재 배포본 F가 설계 기준이다. 아래 항목은 발견한 불확실성이지 새 코드 변경 요청이나 완료된 시험이 아니다. 이번 작업에서 모델·소스 변경, 빌드, 시뮬레이션을 수행하지 않았다.

| ID | 관련 CSC | 미확인 내용 | 원인/관측 | 확인 자료 | 후속 조치 |
|---|---|---|---|---|---|
| UV-001 | CSC-01/02/03/09 | 컴파일된 sample time과 실행스케줄 | 정적XML만분석;FWPI명시0.004s와사전0.01s차이 | main.slx system_1512/1624, param.sldd | 승인된 별도 분석 세션에서 유효 sample-time report 확인. 이번 작업에서 모델 실행 금지 준수 |
| UV-002 | CSC-01/02 | 전체 discrete PID/filter 전달함수 | 합산·포화·이득은확인,일부라이브러리전개/필터형식완전수학검증미완 | MC/FW rate/velocity/attitude 하위시스템 | 블록별D/FF/antiwindup의연산순서와적분방법을수학검토;현재단순합산식을전체전달함수로인용금지 |
| UV-003 | CSC-01~09 | 현재 배포 main.slx 해시의 E2E 검증 | 과거O기록은있으나F변경모델동일해시실행근거미확인 | SOURCE_INVENTORY.md, O/logs/20261108_* | 추후 사용자 승인 시험에서 소스·설정·모델 해시를 로그와 연결 |
| UV-004 | CSC-08/09 | 실제 active_source Telemetry | raw27에source필드없음,backendACK만존재 | mission_node.cpp, chart_597/477 | 보고서에UNKNOWN유지;향후schema확장여부검토 |
| UV-005 | CSC-07/08 | 수동 RTH 전체 종료 PASS | 175034기록은TOUCHDOWN뒤수동/MC접근재진입,최종mode2 | O/logs/20261108_175034/manual_rth_live_analysis.json | 사용자보고와기록차이확인;EngineOff/COMPLETE추가근거없으면부분검증유지 |
| UV-006 | CSC-05/06 | Heightmap와실제collision연속정합 | metadata는ImageHeightmap전sample일치이나livecollision미검증,격자spacing차이가능 | exports/terrain_alpine/metadata.json | DARTcollision격자/별도모델/기체원점offset검증은별도시험 |
| UV-007 | CSC-05 | 전체 ROI 촬영 Coverage | 기하평가default false,간격2R로고정 | config/mission.json, coverage.cpp | 100%coverage로보고금지;필요시별도영상/기하평가 |
| UV-008 | CSC-02/05/06 | R81·Va16의운용영역 | bank이론필터와과거한정조건,바람/stall/payload전영역미검증 | coverage.cpp, main.slx FW controller | 반경=고정80이라는표현금지;각속도/바람조건별추종여유검토 |
| UV-009 | CSC-07 | 천이시간·거리의일반화 | 25.90/21.30s등은20261106단일시험계획가정 | recon_config.cpp transition_measurement_basis | 고도·속도·질량·바람조건별범위와reserve검토 |
| UV-010 | CSC-07 | 완전자동Touchdown판정 | 현재사용자접촉확인서비스필요 | supervisor_flight.cpp confirm_touchdown | 자동지면접촉검증완료로기술금지 |
| UV-011 | CSC-09 | 외부GMSfreshness·인증·암호화 | UDP가마지막payload재전송,수신측처리미확인 | telemetry_udp_bridge_node.py | GMS수신측stale처리및네트워크보안별도확인 |
| UV-012 | CSC-09 | 실시간deadline/CPU/RAM/WCET | 설정주기만존재,자원상한측정없음 | manager.py, live_sequence.cpp | 새시험없이성능보장기재금지;추후profiling계획 |
| UV-013 | 전체 | 승인SRS·검토자·승인자 | 확인된승인문서없음 | report/ref.pdf,프로젝트문서 | 도출요구사항검토후ID/승인정보확정 |
| UV-014 | 전체 | 최종/이전모델실행동등성 | UI제외정적비교에서원점진단Goto제거확인,완전의미비교아님 | main.slx system_94.xml,modelDictionary.xml | 사용되지않는진단신호였는지참조끝까지확인;이전시험의무조건승계금지 |
| UV-015 | CSC-02 | L1함수 내부 finite 방어 | chart_246에명시finite검사없음,상위검증의존 | chart_246, command_protocol.py | 이상입력범위의방어정책검토,모델수정은본작업범위밖 |
| UV-016 | CSC-04 | FWtrim포함최종surface포화와물리부호 | 배선·저장값확인이나전체효과식정리추가필요 | system_963 및Gazebojointmapping | servo축/trim가산/포화순서상세검토 |
| UV-017 | 외부CSCI | CSCI-04 직접 연동 | 최종실행부에서RL화재예측→Mission자동수정근거미확인 | scripts/manager.py | 외부담당CSCI의interface정의확인,현행구현으로기재금지 |
| UV-018 | CSC-09 | 소스와install실행물동일성 | 이번작업빌드/실행금지,소스해시기준 | ros2_ws/src, install | 배포빌드manifest와binary/source매칭자료후속확인 |
| UV-019 | 문서 | HWP/PDF 약100페이지 조판 | Markdown만작성,그림제작없음 | SDD_CSCI01_DRAFT.md | 실제서체·여백·표줄바꿈·그림배치후페이지확정 |
| UV-020 | CSC-07 | 모든실패분기의유효command지속 | terrainFWhold는확인,일반fail과stale동작은분기별차이 | supervisor_recon.cpp,live_sequence.cpp | 모든오류에서항상hold유지한다고일반화금지;분기별시험명세필요 |
