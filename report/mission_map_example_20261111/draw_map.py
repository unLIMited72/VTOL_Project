from pathlib import Path
import ast,json,hashlib
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager,patheffects
from matplotlib.patches import Rectangle
B=Path('/home/lab/VTOL_Project_Fianl');D=B/'report/mission_map_example_20261111'
font_manager.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'svg.fonttype':'path'})
source=B/'ros2_ws/src/test_gcs/test_gcs/gcs_2d_map_node.py'
# Execute only pure terrain rendering functions, never GUI/ROS entrypoints.
names={'load_and_tile_texture','smoothstep','make_hillshade','make_visual_terrain_map'}
tree=ast.parse(source.read_text());nodes=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in names]
with np.load(B/'exports/terrain_alpine/terrain_height_grid.npz') as z:height=np.flipud(z['z_world_m']).copy()
tex=B/'gazebo/materials/textures'
g={'np':np,'Image':Image,'MAP_SIZE_X':2000.,'MAP_SIZE_Y':2000.,'MAP_SIZE_Z':400.,'HEIGHTMAP_PATH':None,'SAND_PATH':tex/'Sand_Albedo.png','GRASS_PATH':tex/'Grass_Albedo.png','ROCK_PATH':tex/'Rock_Albedo.png','load_heightmap':lambda _: (height/400.,height)}
exec(compile(ast.Module(body=nodes,type_ignores=[]),str(source),'exec'),g)
rgb,h=g['make_visual_terrain_map']()
config=json.loads((B/'config/mission.json').read_text());home=np.array(config['home_world'][:2])
def line(a,b,n=60):return np.linspace(a,b,n)
def arc(c,r,a,b,n=100):
 t=np.deg2rad(np.linspace(a,b,n));return np.c_[c[0]+r*np.cos(t),c[1]+r*np.sin(t)]
# An explicitly constructed geometric illustration, not mission planner output.
forward=line(home,[350,800]);runout=line([350,800],[150,800])
entry=np.vstack([line([150,800],[-550,800]),arc([-550,575],225,90,270)])
lanes=[];turns=[]
for i in range(6):
 y=350-i*200;lanes.append(line([-550,y],[250,y]) if i%2==0 else line([250,y],[-550,y]))
 if i<5:turns.append(arc([250 if i%2==0 else -550,y-100],100,90,-90 if i%2==0 else 270))
return_path=np.vstack([line([-550,-650],[-800,-650]),arc([-800,-550],100,270,180),line([-900,-550],[-900,800]),arc([-800,800],100,180,90),line([-800,900],[500,900])])
reverse=line([500,900],[700,900]);brake=line([700,900],[750,900]);mc_home=line([750,900],home)
colors={'scan':'#ffe600','depart':'#00ddff','runout':'#82e9ff','entry':'#00e1b6','return':'#ffad38','reverse':'#ff5edb','mc':'#d6c1ff'}
fig=plt.figure(figsize=(16,11),facecolor='white');ax=fig.add_axes([.055,.12,.64,.79]);info=fig.add_axes([.73,.12,.25,.79]);info.axis('off');info.set_xlim(0,1);info.set_ylim(0,1)
ax.imshow(rgb,origin='lower',extent=[-1000,1000,-1000,1000],interpolation='bilinear')
# Subtle dark overlay improves line contrast without changing terrain geometry.
ax.add_patch(Rectangle((-1000,-1000),2000,2000,color='black',alpha=.15,zorder=1))
ax.add_patch(Rectangle((-750,-750),1200,1200,fill=False,edgecolor='white',linestyle=(0,(6,4)),linewidth=2,zorder=3))
outline=[patheffects.Stroke(linewidth=5,foreground='#19251e',alpha=.85),patheffects.Normal()]
def path(p,c,width=2.7,arrow=True):
 l,=ax.plot(p[:,0],p[:,1],color=c,lw=width,zorder=5);l.set_path_effects(outline)
 if arrow:
  j=len(p)//2; k=min(j+max(4,len(p)//8),len(p)-1)
  ax.annotate('',xy=p[k],xytext=p[j],arrowprops={'arrowstyle':'-|>','color':c,'lw':2,'mutation_scale':17},zorder=7)
path(forward,colors['depart']);path(runout,colors['runout']);path(entry,colors['entry'])
for p in lanes:path(p,colors['scan'])
for p in turns:path(p,colors['scan'],arrow=False)
path(return_path,colors['return']);path(reverse,colors['reverse']);path(brake,colors['mc'],arrow=False);path(mc_home,colors['mc'])
def label(x,y,t,c='white',size=11):ax.text(x,y,t,color=c,fontsize=size,weight='bold',zorder=10,ha='center',va='center',path_effects=[patheffects.withStroke(linewidth=3,foreground='#1a2822')])
ax.scatter(*home,s=140,marker='s',facecolor='white',edgecolor='#22362d',lw=2,zorder=10)
label(820,720,'HOME\n(800, 800)',size=11)
ax.scatter(-550,350,s=155,c='#3ed631',edgecolor='white',lw=2,zorder=10);label(-550,410,'입구',size=12)
ax.scatter(-550,-650,s=155,c='#ff4949',edgecolor='white',lw=2,zorder=10);label(-540,-710,'출구',size=12)
label(-140,505,'예시 ROI · 1.2 × 1.2 km',size=12)
label(550,745,'① 정천이',colors['depart']);label(240,745,'② 안정화',colors['runout'],9)
label(-60,950,'⑤ FW 복귀',colors['return']);label(600,955,'⑥ 역천이',colors['reverse'],10)
label(60,400,'④ 스캔',colors['scan'],11)
label(-470,710,'③ FW 진입',colors['entry'],10)
ax.annotate('N',xy=(920,500),xytext=(920,330),ha='center',color='white',fontsize=13,weight='bold',arrowprops={'arrowstyle':'-|>','color':'white','lw':2})
ax.plot([-850,-350],[-900,-900],color='white',lw=4,zorder=8);label(-600,-950,'500 m',size=10)
ax.set(xlim=(-1000,1000),ylim=(-1000,1000),xlabel='World East X [m]',ylabel='World North Y [m]');ax.set_xticks([-1000,-500,0,500,1000]);ax.set_yticks([-1000,-500,0,500,1000]);ax.tick_params(labelsize=10)
fig.suptitle('실제 Alpine 지형 위의 VTOL 임무 경로 예시',fontsize=22,weight='bold',y=.97)
info.text(0,1,'경로 / 운용 구간',fontsize=18,weight='bold',va='top')
items=[('① 정천이 MC → FW',colors['depart'],'Home에서 서쪽으로 450 m 예약'),('② FW 안정화 / Runout',colors['runout'],'200 m 계획 구간'),('③ ROI 진입',colors['entry'],'고정익 연결 경로 · 입구로 접근'),('④ Lawn-mowing 스캔',colors['scan'],'직선 20 m/s · 선회 16 m/s\n반경 100 m · 선간 간격 200 m\n6개 평행 Lane · ROI 안쪽 U-turn'),('⑤ 고정익 복귀',colors['return'],'ROI 서쪽 외곽 → 북쪽 복귀 직선'),('⑥ 역천이 FW → MC',colors['reverse'],'200 m 예약 · 실제 모드는 Guard로 전환'),('⑦ 감속 / MC Home 접근',colors['mc'],'50 m 감속 예약 후 Home으로 복귀')]
y=.91
for title,c,desc in items:
 info.plot([0,.1],[y,y],color=c,lw=4,transform=info.transAxes)
 info.text(.14,y,title,transform=info.transAxes,fontsize=12,weight='bold',va='center')
 info.text(.14,y-.035,desc,transform=info.transAxes,fontsize=10,va='top',linespacing=1.7)
 y-=.117 if '④' not in title else .155
info.text(0,.025,'● 입구',color='#31a928',fontsize=11,transform=info.transAxes);info.text(.3,.025,'● 출구',color='#ee3838',fontsize=11,transform=info.transAxes);info.text(.6,.025,'□ Home',fontsize=11,transform=info.transAxes);info.text(0,0,'흰 점선: 예시 ROI 경계',fontsize=10,transform=info.transAxes)
fig.text(.055,.035,'배경: 배포 GCS와 동일한 Alpine 높이 격자·텍스처 렌더링  |  Home: 배포 설정값\nROI·연결 경로는 설명용으로 구성한 예시이며, 플래너 계산 결과 또는 비행 실측 궤적이 아닙니다.',fontsize=10,color='#45534a')
fig.savefig(D/'alpine_mission_route_example.png',dpi=220,facecolor='white')
fig.savefig(D/'alpine_mission_route_example.svg',facecolor='white')
phases={'forward_transition_reserve':forward,'fw_runout':runout,'entry_connector':entry,'return_connector':return_path,'back_transition_reserve':reverse,'braking_reserve':brake,'mc_home':mc_home}
phases.update({f'scan_lane_{i+1}':p for i,p in enumerate(lanes)});phases.update({f'scan_turn_{i+1}':p for i,p in enumerate(turns)})
data={'kind':'illustrative_geometry_not_planner_output','terrain':'alpine','home_world':config['home_world'],'roi_world_xy':[[-750,-750],[450,-750],[450,450],[-750,450]],'scan_turn_radius_m':100,'scan_lane_spacing_m':200,'segments':{k:v.tolist() for k,v in phases.items()}}
(D/'example_geometry.json').write_text(json.dumps(data,indent=2))
assert all(np.all((p[:,0]>=-750)&(p[:,0]<=450)&(p[:,1]>=-750)&(p[:,1]<=450)) for p in lanes+turns)
assert all(np.max(np.abs(p))<=1000 for p in phases.values())
(D/'README.md').write_text('''# Alpine 실제 지형 기반 임무 경로 예시

alpine_mission_route_example.png / svg: 보고서용 지도. 배포 GCS의 네 가지 순수 지형 렌더링 함수를 AST로 분리하여 그대로 사용했다. GUI·ROS·Gazebo는 실행하지 않았다. 지형 격자는 exports/terrain_alpine/terrain_height_grid.npz, 텍스처는 gazebo/materials/textures의 Sand/Grass/Rock_Albedo.png이다. World East/North 좌표를 사용하고 북쪽이 위이다.

Home은 config/mission.json의 [800,800,43.188901]을 사용했다. 현재 실행 세션의 위치를 측정한 것은 아니다. 지형은 위성 항공사진이 아니라 실제 GCS가 표현하는 Alpine 텍스처 지형이다.

ROI는 [-750,-750]~[450,450]의 1200m 직사각형이다. Lane 6개, y=350,150,-50,-250,-450,-650; 직선 x=-550~250. 선회반경100m, 간격200m이며 모든 스캔 선회는 ROI 안쪽이다. 입구(-550,350), 출구(-550,-650). 지도 전체 범위는 [-1000,1000]이다.

정천이450m·안정화200m·역천이200m·감속50m는 배포 mission.json의 계획 예약값을 이용했다. 해당 선분의 끝에서 실제 모드 전환이 반드시 완료된다는 뜻이 아니다. mode Guard와 실제 모드 피드백이 완료를 결정한다. 이후 MC Home 접근은 별도 선분이다. 이 도식은 수평투영이며 고도 상승·하강 프로파일은 그리지 않았다.

사용자가 임의 ROI 선정을 허용한 데 따라 보고서용 연결 경로를 기하학적으로 구성했다. 운영 플래너를 실행하여 최소시간 후보를 선택한 결과가 아니며, 실측 비행 궤적이나 실행 가능한 승인 임무로 표시하지 않는다. 실제 terrain 충돌·고도 여유·모드 완료 위치는 새로 검증하지 않았다. 스캔/선회가 ROI 내부인지, 전체 연결점이 지도 범위 내부인지 정적 검사를 통과했다.

기존 소스·config·모델·문서·로그를 변경하지 않았다. draw_map.py는 보고서 그림을 재생성하는 스크립트이고 example_geometry.json은 모든 표시 점의 World 좌표이다. PNG 3520×2420, SVG는 선과 문자가 벡터이며 배경만 지형 래스터이다.
''')
print('Saved',D)
