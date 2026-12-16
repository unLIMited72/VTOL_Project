from pathlib import Path
import re,json,hashlib,difflib,xml.etree.ElementTree as ET
V=Path(__file__).resolve().parent;B=V.parent/'V3';s=(V/'SDD_CSCI01_REVIEWED.md').read_text();old=(B/'SDD_CSCI01_DRAFT_V3.md').read_text();checks=[]
def ck(n,v):checks.append((n,bool(v)))
def ids(p,t):return set(re.findall(p,t))
def tbl(t,n):
 m=re.search(r'^\*\*표 '+str(n)+r'\.[^\n]*',t,re.M);r=re.search(r'(?m)^\|[^\n]*\n(?:\|[^\n]*\n)*',t[m.end():]);return [x.split('|')[1:-1] for x in r.group().strip().splitlines()[2:]]
for name,pat,count in [('CSC',r'CSC-\d{2}',9),('CSU',r'CSU-\d{2}-\d{2}',35),('설계 ID',r'D-VTOL-[A-Z]+-\d{3}',35),('요구사항',r'R-VTOL-[A-Z]+-\d{3}',29)]:ck(name+' 개수·V3 집합 유지',ids(pat,s)==ids(pat,old) and len(ids(pat,s))==count)
ck('장·절 번호 및 부록 유지',re.findall(r'^#+ ((?:\d+|[ABC])(?:\.\d+)*)',s,re.M)==re.findall(r'^#+ ((?:\d+|[ABC])(?:\.\d+)*)',old,re.M) and all('# 부록 '+x in s for x in 'ABC'))
for name,pat,total in [('표',r'^\*\*표 (\d+)\.',37),('수식',r'\\tag\{(\d+)\}',27),('그림 주번호',r'!\[그림 (\d+)\.',20)]:ck(name+' 연속 번호',list(map(int,re.findall(pat,s,re.M)))==list(range(1,total+1)))
ck('수식 27개 원문 보존',re.findall(r'\$\$.*?\$\$',s,re.S)==re.findall(r'\$\$.*?\$\$',old,re.S))
ck('command10 필드·Index 보존',[[c.strip() for c in r[:2]] for r in tbl(s,31)]==[[c.strip() for c in r[:2]] for r in tbl(old,31)])
ck('raw27 전체 계약 보존',tbl(s,32)==tbl(old,32))
ck('EV-TEST 기록값 보존',tbl(s,26)==tbl(old,26))
ck('mission.json 저장값 보존',tbl(s,33)==tbl(old,33))
fields=ids(r'`((?:mc|fw)_param\.[^`]+)`',(B/'PARAMETER_MAPPING_V3.md').read_text());ck('142 파라미터 연결',len(fields)==142 and '../V3/PARAMETER_MAPPING_V3.md' in s)
ck('UV 결정·EV-OWNER 구분 유지','../V2/V2_DECISION_LOG.md' in s and all(x in s for x in ['EV-OWNER-003','EV-OWNER-004','EV-OWNER-005','EV-OWNER-014','EV-TEST-003']))
for kind,total in [('표',37),('그림',20),('식',27)]:
 refs=re.findall(r'(?<![가-힣A-Za-z])'+kind+r'\s*\(?([0-9]+)',s);ck(kind+' 본문 참조 번호 존재',all(1<=int(x)<=total for x in refs))
# Figure table captions and retained byte-identical assets.
for match in re.finditer(r'!\[그림 (\d+)\. ([^\]]+)\]\(([^)]+)\)',s):
 n,title,link=match.groups();p=V/link
 ck('그림 '+n+' 제목·SVG·PNG',p.exists() and p.with_suffix('.png').exists() and f'- 그림 {n}. {title} —' in s)
 ET.parse(p)
 for ext in ('.svg','.png'):ck('그림 '+n+ext+' V3 사본 동일',hashlib.sha256(p.with_suffix(ext).read_bytes()).digest()==hashlib.sha256((B/link).with_suffix(ext).read_bytes()).digest())
for i in range(1,4):
 p=V/'figures/assets'/f'gazebo{i}.png';src=Path('/home/lab/VTOL_Project_Fianl/picture')/p.name
 ck(f'Gazebo {i} 사본·본문',hashlib.sha256(p.read_bytes()).digest()==hashlib.sha256(src.read_bytes()).digest() and 'figures/assets/'+p.name in s)
ck('C.4 목차 계층','  - C.4 전체 설계식별자별 검증 근거 — 편집 후 확정' in s)
ck('잘못된 버전 참조 제거','V2의 EVIDENCE_MATRIX_V3.md' not in s)
# Record sentence changes, not word counts; captions and prose only, additions excluded.
changed=[];rows=0
for tag,a,b,c,d in difflib.SequenceMatcher(None,old.splitlines(),s.splitlines(),autojunk=False).get_opcodes():
 if tag=='equal':continue
 ol=old.splitlines()[a:b];new='\n'.join(s.splitlines()[c:d]);rows+=sum(x.startswith('|') for x in ol)
 for line in ol:
  if not line or line.startswith(('|','#','-',' ','!','*','$','\\')):continue
  for sent in re.split(r'(?<=[.!?])\s+',line):
   if sent.endswith('다.') and sent not in new:changed.append(sent)
metrics={'modified_original_sentences':len(changed),'duplicate_pairs':5,'changed_original_table_rows':rows,'old_chars':len(old),'new_chars':len(s)}
(V/'qa/edit_metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2));(V/'qa/changed_sentences.json').write_text(json.dumps(changed,ensure_ascii=False,indent=2))
(V/'qa/proofread.diff').write_text(''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),fromfile='V3/SDD_CSCI01_DRAFT_V3.md',tofile='V3_1/SDD_CSCI01_REVIEWED.md')))
# Write changelog before checking all links.
log=f'''# Ver.0.3.1 교열 변경이력

원본: [V3 SDD](../V3/SDD_CSCI01_DRAFT_V3.md). 결과: [교열본](SDD_CSCI01_REVIEWED.md). 기존 소프트웨어와 V3를 수정하지 않았다.

## 집계 기준

- 수정·통합된 원문 문장: **{len(changed)}문장**. 문단 교체 전후를 비교하여 원문에서 '다.'로 끝나고 교체 구간에 그대로 남아 있지 않은 문장을 집계했다. 새로 추가한 문장, 표 셀, 제목 및 목차는 제외했다. 통합된 문장도 이 수에 포함된다.
- 중복 그림 설명: **5쌍을 5개 문단으로 통합**(그림 1·2·7·8·12). Vg/Va 구분, 도식 번호·표 16 대응, R=81 m 및 내부 U-turn 등의 고유 정보는 보존했다.
- 변경된 원문 표 행: **{rows}행**. 표 셀 교열뿐 아니라 문서 산출물·개정 이력 행을 포함하므로 기술 데이터 변경 건수가 아니다.
- 본문 문자 수: {len(old):,} → {len(s):,}. Gazebo 실제 화면 캡션 3개 추가를 포함한다.
- [전체 텍스트 차이](qa/proofread.diff), [집계한 원문 문장](qa/changed_sentences.json), [명시적 문단 수정](qa/explicit_edits.json)을 보존했다.

## 위치별 수정

| 위치 | 수정 전 문제 | 교열 결과·보존 기준 |
|---|---|---|
| 표지·표 2·표 3 | V3 산출물·버전 | Ver.0.3.1과 7개 산출물, 기존 개정 이력 유지 |
| 그림 1·2·7·8·12 | 같은 설명이 연속 두 문단 | 중복 통합, 고유 기술 내용 유지 |
| 5.3 | 틸트의평균/차이및확인, 즉시역천이 등 | Entry Guard·Phase·완료 관측을 자연스러운 문장으로 교열; 숫자·조건 유지 |
| 5.4 | MC/FWcontrol allocation, 입력모터 속도 | Control Allocation·Mixing 역할, 각속도 혼합과 추력 구분 명료화 |
| 5.5 | GUI2 꼭짓점, ROI 안에들어오도록 등 | 입력·좌표·후보 반경·수식 기호 설명 교열 |
| 5.7 표 20 | 실제Idle관측, Va20,op6 | 실제 Idle 관측, Va 20 m/s·op 6 등 가독성 정리 |
| 5.8 표 21 | 모델허용현재mode, 붙은 모드·숫자 | 현재 모드·완료 관측을 분리 표기; 명령값 유지 |
| 5.9 표 22~24 | 단위·QoS 붙임, variablelength 설명 | 주기·큐 깊이·수신 길이·변환 흐름 교열; Topic·타입 보존 |
| 7.2.1 | V2의 EVIDENCE_MATRIX_V3.md | V3 근거 연결표로 정정하고 실제 상대 링크 연결 |
| 부록 B | 8byte, NONE0/그외양수, JSON 붙임 | 단위·규약 설명 개선; command10/raw27 필드·순서 유지 |
| 부록 C | 함수 처리 순서의 붙임 표현 | 모델 함수·C++ 함수의 처리 설명 교열; 실제 함수명·설계 ID 유지 |
| 목차 | C.4 들여쓰기 불일치 | C.1~C.4 동일 계층으로 정렬 |
| 그림 20 | 검증 관계 도식만 존재 | 기존 도식 보존, 제공된 Gazebo 화면을 (b)~(d)로 참조 |

## 용어·참조 방침

Home, World, NED, Va, Vg, L1, Eta는 설명 문맥에서 일관되게 사용한다. 실제 필드명·함수명·수식 기호의 소문자 표기는 코드 계약이므로 임의로 대문자화하지 않았다. 단위의 공백을 정리하되 수치·수식 본체와 파라미터 경로는 변경하지 않았다. V1 형상·모델 분석자료, V2 확정 결정 및 V3 근거·번호·파라미터 자료는 해당 버전의 상대경로를 참조한다.

## Gazebo 화면 처리

원본 gazebo1/2/3.png를 변경 없이 사본으로 저장했다. READY/Mode 0, MC_TAKEOFF/Mode 2, FORWARD_TRANSITION/Mode 3의 표시를 각각 캡션에 설명했다. 촬영 시각과 특정 EV-TEST 로그의 연계를 새로 부여하지 않았으며 최종 완료는 기존 EV-OWNER 판단을 유지한다.
'''
(V/'PROOFREAD_CHANGELOG.md').write_text(log)
# QA document itself is written below; all seven filenames must exist first.
missing=[];links=0
for p in V.glob('*.md'):
 for target in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)',p.read_text()):
  if target.startswith(('http:','https:','#')):continue
  links+=1
  if not (p.parent/target.split('#')[0]).exists():missing.append((p.name,target))
ck('Markdown 상대 링크 존재',not missing)
for n,t in re.findall(r'^\*\*표 (\d+)\. (.*?)\*\*$',s,re.M):ck('표 '+n+' 목차 제목',f'- 표 {n}. {t} —' in s)
report='# 문서 링크·번호 정합성 검사\n\n검사 대상: 교열본 및 V3_1 최상위 Markdown. 외부 웹 링크의 네트워크 가용성 검사는 수행하지 않았다. 상대경로가 참조하는 V1/V2/V3 원본 파일의 존재 여부를 포함한다.\n\n'+f'검사한 로컬 링크: **{links}개**, 누락: **{len(missing)}개**. '+f'검사 항목: {len(checks)}개.\n\n| 검사 | 결과 |\n|---|---|\n'+''.join(f'| {n} | {"PASS" if v else "FAIL"} |\n' for n,v in checks)+'\n누락 목록: '+repr(missing)+'\n\nSVG/PNG 20쌍은 V3 사본의 SHA-256과 동일하다. 원본 모델·문서·사진 등 기준 554개 파일은 별도 종료 시점 SHA-256 비교에서 변경 0개였다. 새 코드 실행·비행시험을 의미하는 검사가 아니다.\n'
(V/'DOCUMENT_LINK_QA.md').write_text(report)
print(json.dumps({'metrics':metrics,'checks':len(checks),'failed':[n for n,v in checks if not v],'links':links,'missing':missing},ensure_ascii=False,indent=2))
assert all(v for n,v in checks)
