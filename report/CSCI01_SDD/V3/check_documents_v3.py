from pathlib import Path
import re,json,hashlib,xml.etree.ElementTree as ET
from PIL import Image
V=Path(__file__).resolve().parent;B=V.parent/'V2';s=(V/'SDD_CSCI01_DRAFT_V3.md').read_text();b=(B/'SDD_CSCI01_DRAFT_V2.md').read_text();m=json.loads((V/'figure_metadata.json').read_text());checks=[]
def ck(name,value):
 checks.append((name,bool(value)))
def table(t,n):return re.search(r'\*\*표 '+str(n)+r'\.[^\n]+\*\*\n+(?:\|[^\n]*\n)+',t).group()
for name,pat,count in [('CSU',r'CSU-\d{2}-\d{2}',35),('설계 ID',r'D-VTOL-[A-Z]+-\d{3}',35),('요구사항',r'R-VTOL-[A-Z]+-\d{3}',29)]:
 a=set(re.findall(pat,s));old=set(re.findall(pat,b));ck(name+' 개수 및 V2 집합 유지',len(a)==count and a==old)
ck('9 CSC 유지',set(re.findall(r'CSC-\d{2}',s))=={f'CSC-{x:02}' for x in range(1,10)})
ck('모든 장·절 번호 유지',re.findall(r'^#+ (\d+(?:\.\d+)*)',s,re.M)==re.findall(r'^#+ (\d+(?:\.\d+)*)',b,re.M))
ck('부록 A/B/C 유지',all(re.search(r'^# 부록 '+c,s,re.M) for c in 'ABC'))
for name,pat,n in [('표',r'^\*\*표 (\d+)\.',37),('수식',r'\\tag\{(\d+)\}',27),('그림',r'!\[그림 (\d+)\.',20)]:
 a=[int(x) for x in re.findall(pat,s,re.M)];ck(name+' 연속 번호·중복 없음',a==list(range(1,n+1)))
ck('수식 본체 V2 보존',re.findall(r'\$\$.*?\$\$',s,re.S)==re.findall(r'\$\$.*?\$\$',b,re.S))
ck('과거 시험 표 26 그대로 보존',table(s,26)==table(b,26))
ck('command10 / raw27 계약 표 보존',table(s,30)==table(b,30) and table(s,31)==table(b,31))
fields=lambda t:set(re.findall(r'`((?:mc|fw)_param\.[^`]+)`',t))
ck('142 파라미터 필드 보존',fields((V/'PARAMETER_MAPPING_V3.md').read_text())==fields(table(b,12)+table(b,14)) and len(fields(table(b,12)+table(b,14)))==142)
ck('그림 예정 블록 없음','[그림 예정:' not in s)
for i in range(1,21):
 k=str(i);f=V/'figures'/f'fig_{i:02}_{m["names"][k]}.svg';root=ET.parse(f).getroot();png=f.with_suffix('.png')
 ck(f'그림 {i} SVG/PNG/제목/본문',root.tag.endswith('svg') and png.exists() and f'![그림 {i}. {m["titles"][k]}](figures/{f.name})' in s and f'- 그림 {i}. {m["titles"][k]} —' in s)
missing=[]
for md in V.glob('*.md'):
 for link in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)',md.read_text()):
  if not link.startswith(('http:','https:','#')) and not (md.parent/link.split('#')[0]).exists():missing.append((md.name,link))
ck('Markdown 상대 링크',not missing)
assets=list((V/'figures/assets').glob('*.png'));src=Path('/home/lab/VTOL_Project_Fianl/picture')
ck('사용한 9개 원본 이미지 사본 바이트 보존',len(assets)==9 and all(hashlib.sha256(p.read_bytes()).digest()==hashlib.sha256((src/p.name).read_bytes()).digest() for p in assets))
report='# Ver.0.3 정적 문서 검사\n\n| 검사 | 결과 |\n|---|---|\n'+''.join(f'| {name} | {"PASS" if val else "FAIL"} |\n' for name,val in checks)
report+='\n누락 링크: '+repr(missing)+'\n'
(V/'qa/STATIC_QA.md').write_text(report)
print(report)
assert all(v for _,v in checks),'Document checks failed'
