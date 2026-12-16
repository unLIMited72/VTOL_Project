from pathlib import Path
import re,json
from PIL import Image
V=Path(__file__).resolve().parent;B=V.parent/'V2';P=Path('/home/lab/VTOL_Project_Fianl/picture')
s=(B/'SDD_CSCI01_DRAFT_V2.md').read_text();original=s
meta=json.loads((V/'figure_metadata.json').read_text());N=meta['names'];T=meta['titles'];U=meta['image_usage']
def write(n,t): (V/n).write_text(t)
def tableblock(text,n): return re.search(r'\*\*표 '+str(n)+r'\. [^\n]+\*\*\n+(?:\|[^\n]*\n)+',text).group()
params=[]
for n in (12,14):
 block=tableblock(s,n);params.append(block)
 rows=[l for l in block.splitlines() if l.startswith('|')]
 # Preserve a representative exact field for each symbol/controller pair; full axes remain in supplement.
 groups={}
 for row in rows[2:]:
  cols=row.split('|');groups.setdefault(cols[1].strip(),[]).append(row)
 reduced=block.split('\n')[0]+'\n\n'+ '\n'.join(rows[:2])+ '\n'+'\n'.join(g[0].rstrip('|')+'; 전체 축·필드는 별도 대응표 참조 |' for g in groups.values())+'\n'
 reduced+='\n표 '+str(n)+'은 기호·제어계층별 대표 필드를 보여준다. 같은 기호가 사용되는 다른 축의 필드와 제한값은 [전체 파라미터 대응표](PARAMETER_MAPPING_V3.md)에 원래 경로 그대로 수록하였다. 축별 이득을 서로 같은 값으로 가정하지 않는다.\n'
 s=s.replace(block,reduced)
write('PARAMETER_MAPPING_V3.md','# Ver.0.3 제어식–데이터 사전 전체 파라미터 대응\n\n기준: 최종 프로젝트 `simulink/param.sldd`. V2 표 12·14의 전체 142개 필드 경로를 보존한다. 아래 표 번호는 SDD 본문 표의 확장 자료를 뜻하며 신규 번호가 아니다. 수치 변경이나 파라미터 조정을 하지 않았다. MC는 CSC-01 / CSU-01-01~04, FW는 CSC-02 / CSU-02-01~04와 연결된다.\n\nP는 오차 비례항, I는 적분 상태, D는 모델의 측정 미분항, FF는 별도 전향보상, AW는 포화 잔차에 의한 적분 보정이다. 제한값은 각 제어계층의 목표·적분·출력 제한을 구분한다. 수식 (1)~(12)의 설명과 함께 사용한다.\n\n'+'\n\n'.join(params))
s=s.replace('버전: **Ver.0.2','버전: **Ver.0.3')
s=s.replace('핵심 그림 7개를 제작하고 나머지 13개는 제작 예정으로 유지한다.','그림 20개를 제작하여 본문에 삽입하였다. 실제 Simulink 캡처 9개는 8개 그림의 구현 참고 패널로 연결하였다.')
s=s.replace('남은 작업은 예정 그림 13개 제작, A4 조판 및 사람 검토·승인이며','그림 20개 제작을 완료하였으며 남은 작업은 A4 조판 및 사람 검토·승인이다. 이번 개정에서는')
s=s.replace('수동→자동 RTH의 마지막 EngineOff 근거가 없는 기록은 통합 검증 완료로 표시하지 않는다.','기존 시험 로그는 해당 수행 시점의 관측 결과를 보존한다. 최종 수동 비행 후 자동 RTH의 정상 수행은 프로젝트 담당자의 완료 확인(EV-OWNER-005)으로 관리하며, EV-TEST-003의 마지막 관측 상태를 변경하지 않는다.')
s=s.replace('바람·stall 여유·payload 동역학에 대한 전 운용영역 검증은 없다.','본 절은 현재 시뮬레이션 조건에서 구현된 운용 제한을 설명한다.')
s=s.replace('코드의 가정 주기는 0.01 초이다. ','')
# Paragraph edits preserve equations, tables and source identifiers.
def para(prefix,new):
 global s
 pat=r'(?m)^'+re.escape(prefix)+r'[^\n]*(?:\n(?!\n)[^\n]*)?'
 # paragraphs in source are single physical lines; no adjacent block is consumed
 pat=r'(?m)^'+re.escape(prefix)+r'[^\n]*$'
 s,c=re.subn(pat,lambda m:new,s)
 if c!=1: print('paragraph match',prefix,c)
para('FWallocator는','FW Control Allocation은 동압에 따른 효율계수, Roll·Pitch 모멘트 및 Trim Lookup을 사용한다. 저장된 동압 상한은 500 Pa이고, Roll과 Pitch 효율계수의 제한 범위는 각각 8~80과 1.5~18이다. Trim 표에서 Va 11~20 m/s에 대응하는 Elevator 각을 보간하며, Surface Enable 정책에 따라 제어면 출력을 선택한다. 제어면 할당과 제한은 현행 모델의 계산 순서를 따른다. 실제 출력을 일률적인 Rudder/Aileron 규약으로 바꾸어 설명하지 않는다.')
para('경로의현재 segment','현재 기체 위치 p를 경로 구간 a–b에 투영한 후, 해당 투영점을 기준으로 경로를 따라 설정된 Lookahead 거리 90 m만큼 전방에 위치한 목표점 q를 계산한다. 경로가 꺾이는 경우 남은 Lookahead 거리를 다음 구간에 이어 적용한다. 마지막 끝점 이후에는 마지막 접선 방향으로 목표점을 연장하여 L1 거리가 0으로 수축하거나 뒤쪽 목표점을 추종하는 것을 방지한다. 경로 완료 여부는 이 가상 연장점이 아니라 실제 경로 끝점을 기준으로 판단한다.')
para('사용자는 사각형지정','사용자는 사각형 지정, 경로 계산, 시작 순서로 임무를 실행한다. GUI는 수동비행, 중단/RTH, 수동 개입 후 자동 RTH 및 착륙 접촉 확인 기능을 제공한다. 기본 운용 화면에서 로그와 고급 설정을 숨기더라도 Backend 진단은 유지한다. Footprint는 실제 짐벌 Joint 상태와 기체 자세를 지형에 투영한 시각 표현이다. GUI 표시와 START 허용 여부는 Backend의 현재 임무 상태에 따른다.')
# Korean spacing: protect code, math and Markdown target strings, adjust prose only.
repls={'직사각형짧은 변':'직사각형의 짧은 변','현재기체':'현재 기체','MC제어기':'MC 제어기','FW제어기':'FW 제어기','Va20 회복':'목표 대기속도 20 m/s 회복','경로의현재':'경로의 현재','FWguidance':'FW 유도','현재route':'현재 경로','현재위치':'현재 위치','속도profile':'속도 Profile','실제 로':'실제로','따라 야한다':'따라야 한다','의현재':'의 현재','및노드':'및 노드','로식별':'로 식별','에한번':'에 한 번','본문의다른':'본문의 다른','모델내':'모델 내','비동기최신값':'비동기 최신값','제어스케줄에따라':'제어 스케줄에 따라','응답시간과기체천이시간':'응답 시간과 기체 천이 시간','목표값초기화나비행강제종료가아니다':'목표값 초기화나 비행 강제 종료가 아니다','pendingevent':'Pending Event','해제이고':'해제이며 ','에기체':'에 기체','그투영점':'그 투영점','값을생성':'값을 생성','조건을만족':'조건을 만족','의저장제한이있다':'의 저장 제한이 있다','그림목차':'그림 목차','가아닌':'가 아닌','와기체':'와 기체','의시각표현':'의 시각 표현','영상획득증거가아니다':'영상 획득 증거가 아니다','전송주기':'전송 주기','명령수신':'명령 수신','수동후자동':'수동 후 자동','수동비행및중단':'수동비행 및 중단','현재설정':'현재 설정','현재상태':'현재 상태','현재구간':'현재 구간','목표고도':'목표 고도','목표속도':'목표 속도','실제속도':'실제 속도','실제기체':'실제 기체','기체위치':'기체 위치','비행모드':'비행모드','최종포화':'최종 포화','모델배선':'모델 배선','실제구현':'실제 구현','구현근거':'구현 근거','자료형':'자료형','기본비활성':'기본 비활성','모든입력':'모든 입력','지형범위':'지형 범위','이후에는':'이후에는','경로가꺾이면':'경로가 꺾이면','남은lookahead':'남은 Lookahead','실제 로':'실제로','수치 field':'수치 필드','단방향상태전송':'단방향 상태 전송','세단계':'세 단계','확인한것은':'확인한 것은','이번정적작업':'이번 정적 작업','검증하지않았다':'검증하지 않았다'}
parts=re.split(r'(`[^`\n]*`|\$\$.*?\$\$|\$[^$\n]+\$|\]\([^\n]*?\))',s,flags=re.S)
for k in range(0,len(parts),2):
 t=parts[k]
 for a,b in repls.items():t=t.replace(a,b)
 # Korean/English boundaries in prose, never code/math paths.
 t=re.sub(r'([가-힣])(?=(?:MC|FW|PID|PI|Va|Vg|World|NED|ENU|Profile|profile|target|segment|route|guidance|source|phase|command|terrain|floor|lookahead|surface|trim|payload|snapshot|cursor|callback|timeout|deadline|ROS2|Topic|Service|Bus)\b)',r'\1 ',t)
 t=re.sub(r'\b(MC|FW|PID|PI|World|NED|ENU|Va|Vg|Profile|profile|target|segment|route|guidance|source|phase|command|terrain|floor|lookahead|surface|trim|payload|snapshot|cursor|ROS2|Topic|Service|Bus)(?=[가-힣]{2})',r'\1 ',t)
 t=re.sub(r'(표 \d+)(?:은)(?= )',r'\1은',t) # number-specific grammar fixed separately
 parts[k]=t
s=''.join(parts)
for a,b in [('표 2은','표 2는'),('표 3은','표 3은'),('표 12은','표 12는'),('표 14은','표 14는')]:s=s.replace(a,b)
# Caption explanations use confirmed architecture, not screenshot-derived numerical claims.
ex={1:'네 개 CSCI는 동일한 시스템 계층에서 책임을 분담한다. Mission Computer는 CSCI-01의 자율비행 기능이며 외부 GMS와 구별된다. CSCI-04에는 확인되지 않은 비행명령 연결을 부여하지 않았다.',2:'CSC는 논리적 책임 단위이며 반드시 독립 프로세스와 일치하지 않는다. 경로와 모드 요청은 ROS2에서 생성하고, 실제 모드 전환과 구동기 출력은 Simulink에서 수행한다.',3:'Planner와 Supervisor는 MissionNode가 사용하는 내부 구현체이다. 서비스 응답, 명령 전달 및 raw27의 실제 모드 관측을 분리하여 표시하였다. 착륙 종료에는 사용자 접촉 확인이 포함된다.',4:'Gazebo 센서 상태는 Bridge를 거쳐 비행제어와 임무 운용에 사용되며, 구동기 명령은 반대 방향으로 전달된다. GMS와 임무장비에는 각각 정의된 상태 인터페이스를 사용한다.',5:'command10은 목표와 운용 명령을, raw27은 기체 상태와 실제 모드를 전달한다. Source Service는 별도의 요청·응답 계약이며 MCCommandBus, FWCommandBus 및 ActuatorCommandBus는 모델 내부 신호 계약이다.',6:'위치·속도·자세·각속도의 계층별 피드백과 목표 신호를 구분하였다. 제어 출력의 제한, Gate 및 Reset은 현행 모델의 역할을 유지하며, 실제 구현 화면은 하단 참고 패널에 수록하였다.',7:'Va 경로는 추력을, 고도와 상승률 경로는 Pitch 목표를, L1/Eta 경로는 Roll 목표를 생성한다. 자세와 각속도 제어의 출력은 Control Allocation 및 모드별 Mixing으로 연결된다.',8:'상위 여섯 Flight Mode와 천이 내부 Phase는 서로 다른 계층이다. 번호가 붙은 상위 전이 조건은 표 16과 대응하며, 정천이 AbortReturn은 내부 Phase로 구분한다.',9:'전방 요청과 Entry Guard 이후 AccelHold, TiltSweep, Complete 순으로 진행한다. AbortReturn과 AbortComplete는 실제 모델에 존재하는 복귀 분기이며 실제 FWMode 관측 후 ROS2가 다음 단계를 진행한다.',10:'Simulink의 DecelHold, TiltSweep, MotorBlend와 ROS2의 MC 안정화 단계를 구분하였다. 역천이 완료 모드 피드백을 확인한 뒤 Home 접근을 진행한다.',11:'MC와 FW의 Control Allocation 결과는 모드·천이 정책에 따라 모터 속도, 틸트 및 제어면 명령으로 선택·혼합된다. 모델의 1-based 채널과 Gazebo의 0-based motorNumber를 구분하여 실제 로터 배치를 표시하였다.',12:'반경 후보 100/95/90/85/81 m별 경로와 진입·복귀 조건을 평가한다. 선택 기준은 평가 가능한 후보의 예상 임무시간이며 전역 최적해 또는 완전 촬영 Coverage를 의미하지 않는다.',13:'Cursor는 현재 Segment의 통과 조건과 진행 방향을 바탕으로 순차 증가한다. 기체가 다른 평행 Lane에 가까워졌다는 이유만으로 해당 Lane을 임의 선택하지 않는다.',14:'식 (23)에 따라 현재 상태에서 수평 목표를 제한된 거리만큼 전진시키고 고도 목표를 함께 갱신한다. 지형 하한과 추종오차 Gate를 적용하며 Home 안정화 후 착륙 및 사용자 접촉 확인으로 이어진다.',15:'Lookahead는 경로를 따라 전방 목표점을 찾는 설정거리이며 실제 L1은 기체와 해당 목표점 사이의 수평거리이다. Eta는 목표 방위와 실제 지상 Course의 차이다. 하단 속도·고도 Profile은 실측 결과가 아닌 형상 설명이다.',16:'상위 임무 단계는 필요한 목표와 모드를 요청한다. 하위 Flight Mode의 실제 관측 결과가 다음 임무 단계의 진행 조건으로 사용되므로 요청 전송만으로 천이 완료를 선언하지 않는다.',17:'Joystick과 Mission Computer의 목표는 ControlAuthorityManager의 선택에 따라 제어기로 전달된다. 수동 개입 후 자동 복귀는 RTH 절차로 연결되며 raw27에 없는 active_source 필드를 추가하지 않는다.',18:'Runtime 노드명과 명령·상태 흐름을 표시하였다. MissionNode는 경로계획과 Supervisor를 포함하며 명령 Relay 및 Telemetry Gateway와 역할을 나눈다. Source Service는 Topic과 별도의 요청·응답 경로이다.',19:'Mission Computer용 raw27과 GMS용 유효 길이 12의 배열은 각각의 Builder에서 생성된다. Gateway의 GUI 상태 변환과 GMS UDP 직렬화를 서로 다른 데이터 흐름으로 표시하였다.',20:'기존 로그의 관측 결과(EV-TEST)와 프로젝트 담당자의 최종 완료 확인(EV-OWNER)을 별도로 연결하였다. 이 그림은 검증 구성과 자료의 관계를 나타내며 새로운 시험이나 합성된 Gazebo 시험 화면을 나타내지 않는다.'}
for i in range(1,21):
 k=str(i);ref=f'![그림 {i}. {T[k]}](figures/fig_{i:02}_{N[k]}.svg)';desc=f'그림 {i}은 ' if i in (1,3,6,7,8,10) else f'그림 {i}는 '
 desc=f'그림 {i}의 설계 의미는 다음과 같다. '+ex[i]
 pat=r'\[그림 예정: 그림 '+str(i)+r'\.[^\n]*\]\n+(?:- [^\n]*\n)*'
 s,c=re.subn(pat,lambda m:ref+'\n\n'+desc+'\n',s)
 if not c:
  pat=r'!\[그림 '+str(i)+r'\.[^\n]*\]\([^\n]+\)'
  s,c=re.subn(pat,lambda m:ref+'\n\n'+desc,s)
 assert c==1,(i,c)
 # Figure-list entry: same caption; not re-numbered.
 s=re.sub(r'(?m)^- 그림 '+str(i)+r'\. [^\n]*$',f'- 그림 {i}. {T[k]} — 제작 완료 / 편집 후 확정',s)
# doc metadata and local references
old=tableblock(s,2)
files=['SDD_CSCI01_DRAFT_V3.md','V3_CHANGELOG.md','IMAGE_ASSET_INVENTORY_V3.md','IMAGE_TO_FIGURE_MAPPING_V3.md','FIGURE_PLAN_V3.md','NUMBERING_REGISTER_V3.md','EVIDENCE_MATRIX_V3.md','PARAMETER_MAPPING_V3.md','VISUAL_QA_V3.md','V3_REVIEW.md']
purposes=['전체 설계 본문·20개 그림','개정 위치와 사유','43개 원본 이미지 조사','원본 이미지–그림 대응','20개 그림의 구현 근거','기존 번호·식별자 보존','구현·요구사항·검증 연결','전체 142개 필드 경로','렌더링·배치 점검','정적 검사·편집 잔여사항']
s=s.replace(old,'**표 2. 본 개정 초안 산출물**\n\n| 파일 | 목적 | 관리 상태 |\n|---|---|---|\n'+''.join(f'| [{f}]({f}) | {p} | Ver.0.3 |\n' for f,p in zip(files,purposes)))
s=s.replace('| 2026-11-09 | 0.2 | 담당자 결정 20건 반영, 제어식·파라미터 연결 정리, 핵심 설계도 7개 제작 | V2_DECISION_LOG.md, V2_CHANGELOG.md |','| 2026-11-09 | 0.2 | 담당자 결정 20건 반영, 제어식·파라미터 연결 정리, 핵심 설계도 7개 제작 | ../V2/V2_DECISION_LOG.md, ../V2/V2_CHANGELOG.md |\n| 2026-11-09 | 0.3 | 그림 20개 완성, 구현 화면 연결, 본문 교열 및 파라미터 표 분리 | V3_CHANGELOG.md, VISUAL_QA_V3.md |')
s=s.replace('EVIDENCE_MATRIX.md','EVIDENCE_MATRIX_V3.md').replace('EVIDENCE_MATRIX_V2.md','EVIDENCE_MATRIX_V3.md')
s=s.replace('기존 UV-001~020의 처리 결과는 V2_DECISION_LOG.md에 기록하였다.','기존 UV-001~020의 확정 처리 결과는 [V2 결정 기록](../V2/V2_DECISION_LOG.md)을 그대로 따른다.')
s=s.replace('그림 7개 실제 제작 / 13개 예정','그림 20개 실제 제작').replace('7개 제작, 13개 예정','20개 제작 완료')
write('SDD_CSCI01_DRAFT_V3.md',s)
# Evidence and register: preserve all original IDs and rows; updated figure titles/status only.
e=(B/'EVIDENCE_MATRIX_V2.md').read_text().replace('Ver.0.2','Ver.0.3')
e+='\n\n## V3 시각자료 연결\n\n사진은 구현 구조를 설명하는 자료이며 EV-TEST의 새 측정자료가 아니다. 20개 그림별 소스·CSC/CSU·설계 ID는 [그림 근거대장](FIGURE_PLAN_V3.md)을 참조한다. 담당자 확인 EV-OWNER와 과거 로그 EV-TEST는 V2와 동일하게 관리한다.\n'
write('EVIDENCE_MATRIX_V3.md',e)
r=(B/'NUMBERING_REGISTER_V2.md').read_text().replace('Ver.0.2','Ver.0.3')
for i in range(1,21):
 r=re.sub(r'(?m)^(?:- )?그림 '+str(i)+r'\. [^\n]*$',f'- 그림 {i}. {T[str(i)]} — 제작 완료',r)
r+='\n\n## V3 정합성\n\n기존 표 1~37, 식 (1)~(27), CSC 9개, CSU·설계 ID 각 35개, 도출 요구사항 29개를 유지한다. 표 12·14의 전체 필드는 PARAMETER_MAPPING_V3.md로 연결한다. 그림 제목의 표현은 V3 본문과 FIGURE_PLAN_V3.md를 기준으로 통일하였다.\n'
write('NUMBERING_REGISTER_V3.md',r)
# Image inventory: content inspected in contact sheets, exact names/dimensions via source.
descriptions=['전체 제어·상태추정·천이·구동기 구조','Clock/Odometry/IMU/Magnetic/GNSS 상태 추정','Odometry ENU→NED와 원점 변환','IMU Quaternion·Body/NED 자세 변환','틸트 보상 자기 Heading','기압·온도·밀도 및 대기속도','틸트·제어면 Joint 상태','GNSS 위도·경도·고도 수신','Source 서비스 및 자동·수동 명령 선택','Joystick 축과 수동 목표 생성','Mission 명령 해석·최근성·목표 변환','제어권 서비스 응답','6개 상위 Flight Mode Stateflow','제어기 Enable·Reset 플래그','배터리 부하·전압·SOC 모델','Payload 위치·자세 Telemetry','GMS 유효 길이 12 Telemetry','Mission 유효 길이 27 Telemetry','천이 감시·Phase·정책 전체','전방 Sweep·Complete 조건','전·역천이 Entry 및 Abort Guard','역천이 감속·틸트·모터 조건','전방 Phase Stateflow','역방향 Phase Stateflow','모터·틸트·제어면 Mixing','모터·서보 ROS2 출력','FW 제어기 전체 계층','FW 추력·모멘트·제어면 할당','FW Va PI 및 Anti-windup','FW 자세·각속도 계층','FW L1·고도·상승률 목표 생성','FW 자세 및 Coordinated Turn','3축 Rate PID 전체 확대 화면','Roll Rate PID·측정 미분·AW 상세','MC 제어기 전체 계층','MC 추력·모멘트 할당','MC 로터 추력 혼합','MC 자세·각속도 계층','Quaternion 자세 오차와 Rate 목표','가속도→추력·자세 변환','추력 Z 우선 제한과 XY 포화','MC 속도 PID·FF·축 Gate','MC 위치 Rate Limiter·속도 목표']
cscs=[list(range(1,10)),[9],[9],[9],[9],[9],[9],[9],[8],[8],[8],[8],[3],[3],[9],[9],[9],[9],[3],[3],[3],[3],[3],[3],[4],[4,9],[2],[4],[2],[2],[2],[2],[1,2],[1,2],[1],[4],[4],[1],[1],[1],[1],[1],[1]]
figs=[[2],[4],[4,14],[4],[4],[4],[4,11],[4],[17],[17],[5,17],[17],[8],[6,7,9,10],[20],[4],[19],[19],[9,10],[9],[8,9,10],[10],[9],[10],[11],[5,11],[7],[11],[7],[7],[7,15],[7],[6,7],[6,7],[6],[11],[11],[6],[6],[6],[6],[6],[6]]
allpics=sorted(P.glob('*.png'));used={j for vals in U.values() for j in vals}
inv='# Ver.0.3 이미지 자산 조사\n\n조사 위치: `/home/lab/VTOL_Project_Fianl/picture`. PNG 43개를 실제 렌더링하여 확인하였다. 하위 이미지 디렉터리와 압축파일은 없었다. 모두 Simulink 화면이며 실제 Gazebo 비행·GMS 운용 캡처는 이 폴더에서 발견되지 않았다. 파일명만으로 내용 판정하지 않았으며 qa/picture_sheet_01~08.png의 시각 검토를 병행하였다.\n\nA=원본 화면 패널 사용(9개), B=설계도 참고(32개), C=직접 사용 제외(2개). 화면 촬영 당시의 형상·시각은 확인되지 않으므로 설계 조건과 수치는 최종 소스가 우선한다. CSU는 해당 CSC의 근거대장 연결을 적용하며 사진만으로 단일 함수의 구현 동등성을 선언하지 않는다.\n\n| 원본 경로·파일명 | 크기(px) / 형식 | 실제 내용·기능 | CSC / CSU 연결 | 적용 가능 그림 | 분류·적합성 |\n|---|---|---|---|---|---|\n'
for idx,p in enumerate(allpics,1):
 size=Image.open(p).size;cat='A · 원본 참고 패널' if idx in used else ('C · 범위 밖/중복' if idx in (15,33) else 'B · 구조 참고')
 if idx==3:cat+='; 원점 진단 연결은 캡처 형상일 수 있어 최종 모델 우선'
 inv+=f'| `{p}` | {size[0]}×{size[1]} / PNG | {descriptions[idx-1]} | '+', '.join(f'CSC-{x:02} / 해당 CSU' for x in cscs[idx-1])+' | '+','.join(map(str,figs[idx-1]))+f' | {cat} |\n'
write('IMAGE_ASSET_INVENTORY_V3.md',inv)
# Reuse original per-figure source descriptions, adding exact design mapping from evidence.
planold=(B/'FIGURE_PLAN_V2.md').read_text()
plan='# Ver.0.3 그림 제작·근거 대장\n\n20개 SVG와 PNG를 제작하고 본문에 삽입하였다. SVG는 편집 원본이며 PNG는 Qt 렌더링 결과이다. 원본 사진은 수정하지 않고 V3/figures/assets에 사본을 보존했다. 그림 1은 동일 계층 CSCI 배치를 개선했고 2·6·7·8·12·15는 V2 도식을 보존했다. 그림 3·4·5·9·10·11·13·14·16·17·18·19·20은 신규 도식이다.\n'
mapping='# 이미지–그림 연결\n\n| 그림 | 제작 목적 | 실제 사용한 이미지 | 방식·신규 필요 | 결과 |\n|---|---|---|---|---|\n'
csfig={1:[5,7,9],2:list(range(1,10)),3:[3,5,6,7,8,9],4:[4,9],5:[1,2,3,4,6,7,8,9],6:[1,4],7:[2,4],8:[3],9:[3,7],10:[3,7],11:[4],12:[5],13:[5,6],14:[6,7],15:[2,6],16:[3,7],17:[8,7],18:[9],19:[9],20:list(range(1,10))}
for i in range(1,21):
 k=str(i);name=f'fig_{i:02}_{N[k]}';photos=[allpics[j-1] for j in U.get(k,[])]
 body=re.search(r'## 그림 '+str(i)+r'\.[^\n]*\n(.*?)(?=\n## 그림|\Z)',planold,re.S).group(1)
 body=re.sub(r'- 상태:[^\n]*','',body);body=re.sub(r'- 벡터:[^\n]*','',body)
 ids=[]
 for line in e.splitlines():
  if any(line.startswith(f'| CSC-{c:02} |') for c in csfig[i]):
   cols=line.split('|');ids.append(cols[2].strip()+' / '+cols[3].strip())
 plan+=f'\n## 그림 {i}. {T[k]}\n\n- 상태: 제작 완료 / 본문 삽입 완료\n- 파일: [SVG](figures/{name}.svg) / [PNG](figures/{name}.png)\n- 관련 단위: '+', '.join(ids)+'\n- 실제 사용 이미지: '+('; '.join('`'+str(p)+'`' for p in photos) or '없음; 소스·모델 기반 벡터 도식')+'\n- 본문 설명: '+ex[i]+'\n'+body+'\n- 권장 편집: '+('구조도와 원본 캡처 패널을 각각 확대 배치; 같은 그림의 (a)/(b)/(c) 유지.' if photos else ('가로 A4 또는 전면 너비 배치.' if i in (3,18) else 'A4 본문 너비 160~170 mm 기준으로 배치.'))+'\n'
 mapping+=f'| {i}. {T[k]} | {ex[i]} | '+('<br>'.join(p.name for p in photos) or '없음')+' | '+('벡터 + 실제 구현 캡처' if photos else '벡터 도식')+f' | [SVG](figures/{name}.svg) · 본문 삽입 |\n'
write('FIGURE_PLAN_V3.md',plan);write('IMAGE_TO_FIGURE_MAPPING_V3.md',mapping)
write('V3_CHANGELOG.md','# Ver.0.3 개정 이력\n\nV2를 기반으로 교열·그림 확충·표 재배치하였다. 소스·모델·V1·V2는 읽기 전용으로 유지하였다. UV-001~020의 확정 방침과 EV-OWNER 수용 결과는 변경하지 않았다.\n\n| 위치 | 기존 내용 | V3 개정 | 사유·영향 |\n|---|---|---|---|\n| 표지·관리·목차 | Ver.0.2 / 7개 그림 | Ver.0.3 / 20개 그림 및 10개 관리문서 | 번호 유지 |\n| 1~7장·부록 | 붙어 있는 한국어·영문 표현 | 코드·수식 보호 후 용어·띄어쓰기 교열 | 계산 의미 보존 |\n| 3.2.6, 3.5.2 | 범위 밖 운용영역·샘플시간 설명 | 현행 제한 및 최근성 처리 중심 | UV-001/008 유지 |\n| 4장 | 내부·외부·실행 시퀀스 그림 예정 | 그림 3~5 삽입 | 논리 책임과 실제 실행체 구분 |\n| 5.1·5.2 표 12·14 | 전체 142개 필드 열거 | 대표 기호 표 + 전체 대응표 분리 | 원래 필드 경로 손실 없음 |\n| 5.3·5.4 | 천이·할당 그림 예정 | 그림 9~11 및 실제 캡처 연결 | 로터 번호·Phase 구분 |\n| 5.4.4 | Trim 추가 배선 검토 요구 | 현행 할당·보간·제한 설명 | UV-016과 일치 |\n| 5.5~5.7 | 진행·MC 접근·FSM 예정 | 그림 13·14·16 삽입 | 11페이지 편집 목표 유지 |\n| 5.6.4 | Lookahead 설명 붙임 표현 | 투영·경로상 목표·실제 L1 관계 교열 | 식 번호·계산식 유지 |\n| 5.8~5.10 | 제어권·노드·Telemetry 예정 | 그림 17~19 및 데이터 계약 구분 | raw27에 필드 추가 없음 |\n| 6.1.3·6.2 | 과거 미기록과 완료 표현 혼재 | EV-TEST 기록 보존 / EV-OWNER 완료 수용 | 표 26 측정값 유지 |\n| 6.2.3 | 13개 그림 제작 잔여 | 조판·사람 검토만 잔여 | 신규 시험 요구 없음 |\n\n본문 문자 수: V2 '+str(len(original))+' → V3 '+str(len(s))+'. 감소분에는 전체 파라미터 표의 보조자료 이동이 포함된다. 편집 페이지 수는 확정하지 않았다.\n')
print('documents created',len(s),'characters; full parameter fields',len(set(re.findall(r'`((?:mc|fw)_param\.[^`]+)`',''.join(params)))))
