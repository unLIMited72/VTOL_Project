"""Terrain mission preview using the C++ planner (no flight commands).

The operational APPLY/START controls remain unavailable until the supervisor
owns a validated route. This editor never treats local GUI state as a mission.
"""
import json
import os
from pathlib import Path
from .terrain_assets import terrain_assets
import tempfile
import time
import numpy as np
from PyQt5.QtCore import QProcess, QTimer, Qt, QPointF
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
    QDoubleSpinBox, QPushButton, QLabel, QTabWidget, QPlainTextEdit, QGridLayout, QFileDialog, QMessageBox)
from PyQt5.QtGui import QPainterPath, QColor, QBrush, QPen
from PyQt5.QtWidgets import QGraphicsPathItem
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.tri import Triangulation
import pyqtgraph as pg
from matplotlib.figure import Figure
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg


class MissionPanel(QWidget):
    def __init__(self, project_root, parent=None, ros_node=None, map_widget=None):
        super().__init__(parent)
        self.root = Path(project_root)
        self.ros_node = ros_node
        self.start_after_apply = False
        self.start_apply_deadline = 0.
        self.fixed_auto_preview = os.environ.get("VTOL_FIXED_SCAN")=="1"
        self.mission_locked = False
        self.terrain_mismatch = False
        self.latest_status = {}
        self.pending_snapshot = None
        self.operation_result = None
        self.process = None
        self.last_plan = None
        self.editor_revision = 0
        self.preview_revision = None
        self.edit_enabled = False
        self.rectangle_mode = True
        self.roi = None
        self.points = []
        self.trajectory_points = []
        self.route_points = None
        self.render_ticks = 0
        self.temp = tempfile.TemporaryDirectory(prefix='vtol_mission_preview_')
        self.terrain_profile,terrain_dir=terrain_assets(self.root)
        grid = np.load(terrain_dir / 'terrain_height_grid.npz')
        self.x, self.y, self.z = (grid[k] for k in ('x_world_m', 'y_world_m', 'z_world_m'))
        scene_file=terrain_dir/'scene_placement.json'
        self.scene_objects=json.loads(scene_file.read_text()).get('objects',{}) if scene_file.exists() else {}
        contour_file=terrain_dir/'contours_world_xy.json'
        self.terrain_contours=json.loads(contour_file.read_text()).get('features',[]) if contour_file.exists() else []
        layout = QVBoxLayout(self)
        self.setMaximumWidth(400)
        layout.setAlignment(Qt.AlignTop)
        self.notice = QLabel('경로 Preview — 아직 비행 적용되지 않음. 좌표·충돌면·카메라 자세 검증 필요')
        self.notice.setWordWrap(True)
        self.notice.setMaximumHeight(100)
        layout.setContentsMargins(0,0,0,0);layout.setSpacing(6)
        layout.addWidget(self.notice)
        form = QFormLayout()
        self.fields = {}
        for key, title, value, low, high in [
            ('takeoff_agl_m', '이륙 AGL (m)', 50, 1, 500),
            ('scan_agl_m', 'Scan AGL (m)', 30, 1, 500),
            ('transit_agl_m', '이동 구간 AGL (m)', 30, 1, 500),
            ('airspeed_mps', '기본/선회 Va (m/s)', 20, 1, 50),
            ('turn_radius_m', '선회 반경 (m)', 150, 10, 1000),
            ('hfov_deg', 'HFOV (deg)', 59.9887, 1, 170),
            ('vfov_deg', 'VFOV (deg)', 59.9887, 1, 170),
            ('camera_pitch_deg', '기체 전방에서 하향 Pitch (deg)', 30, 1, 89),
            ('overlap', '측면 중첩률', .05, 0, .95),
        ]:
            w = QDoubleSpinBox(); w.setRange(low, high); w.setDecimals(3); w.setValue(value)
            self.fields[key] = w; form.addRow(title, w)
        self.parameter_panel=QWidget();self.parameter_panel.setLayout(form);layout.addWidget(self.parameter_panel);self.parameter_panel.hide()
        self.tabs = QTabWidget(); layout.addWidget(self.tabs, 1)
        self.map = map_widget.plot_item if map_widget is not None else pg.PlotWidget(); self.map.setAspectLocked(True)
        self.map.setLabel('bottom', 'World East', units='m'); self.map.setLabel('left', 'World North', units='m')
        self.tabs.addTab(map_widget if map_widget is not None else self.map, '2D 지도')
        im = pg.ImageItem(self.z, axisOrder='row-major')
        from PyQt5.QtCore import QRectF
        im.setRect(QRectF(self.x[0], self.y[0], self.x[-1]-self.x[0], self.y[-1]-self.y[0]))
        im.setLookupTable(pg.colormap.get('CET-L17').getLookupTable())
        im.setZValue(-100); self.map.addItem(im); self.map.setRange(xRange=(-1000,1000), yRange=(-1000,1000))
        for feature in self.terrain_contours:
            xy=np.asarray(feature['geometry']['coordinates'])
            self.map.plot(xy[:,0],xy[:,1],pen=pg.mkPen((30,30,30,110),width=1))
        for name,pos in self.scene_objects.items():
            if name=='aircraft_spawn' or map_widget is not None:continue
            color='r' if name=='fire' else 'w'
            self.map.plot([pos[0]],[pos[1]],pen=None,symbol='s',symbolBrush=color,symbolSize=10)
            label=pg.TextItem(name,color=color,anchor=(0,1));label.setPos(pos[0],pos[1]);self.map.addItem(label)
        self.line = self.map.plot(pen=pg.mkPen('c', width=2))
        self.route = self.map.plot(pen=pg.mkPen('y', width=2))
        self.scan_overlay=self.map.plot(pen=pg.mkPen('g',width=3),connect='finite')
        self.return_overlay=self.map.plot(pen=pg.mkPen('m',width=2),connect='finite')
        self.transition_overlay=self.map.plot(pen=pg.mkPen('#55aaff',width=2,style=Qt.DashLine),connect='finite')
        self.home_marker=self.map.plot(pen=None,symbol='s',symbolBrush='w',symbolSize=12)
        self.entry_marker=self.map.plot(pen=None,symbol='o',symbolBrush='g',symbolSize=10)
        self.exit_marker=self.map.plot(pen=None,symbol='o',symbolBrush='m',symbolSize=10)
        self.footprint=QGraphicsPathItem()
        self.footprint.setPen(QPen(Qt.NoPen))
        self.footprint.setBrush(QBrush(QColor(210,210,210,77)))
        self.footprint.setZValue(-1)
        self.map.addItem(self.footprint)
        self.aircraft = self.map.plot(pen=None, symbol='t', symbolSize=12, symbolBrush='w')
        self.trajectory = self.map.plot(pen=pg.mkPen('w', width=1))
        self.missing = self.map.plot(pen=None, symbol='o', symbolSize=3, symbolBrush='r')
        self.map.scene().sigMouseClicked.connect(self.clicked)
        self.figure = Figure(); self.canvas = FigureCanvasQTAgg(self.figure)
        self.tabs.addTab(self.canvas, '3D Terrain / Route')
        self.canvas.mpl_connect('scroll_event',self.zoom3d)
        self.wgs = QPlainTextEdit(); self.wgs.setPlaceholderText('WGS84 Polygon JSON: [[latitude, longitude, altitude], ...]')
        self.advanced=QTabWidget();self.advanced.addTab(self.wgs,'WGS84')
        row = QGridLayout(); self.editor_panel=QWidget();self.editor_panel.setLayout(row);layout.addWidget(self.editor_panel);self.editor_panel.hide()
        for label, callback in [('Polygon 편집', self.toggle_edit), ('마지막 꼭짓점 삭제', self.remove_last), ('Polygon 닫기', self.close_polygon), ('초기화', self.clear),
                                ('PREVIEW', lambda: self.preview(False)),
                                ('WGS84 PREVIEW', lambda: self.preview(True)), ('설정 JSON 불러오기', lambda: self.load_config()), ('구간별 속도/고도', lambda: self.load_config(str(self.root/'config/mission.json')))]:
            b=QPushButton(label); b.clicked.connect(callback); row.addWidget(b,row.count()//2,row.count()%2)
        self.qualify = QPlainTextEdit()
        self.qualify.setPlainText(json.dumps({"forward_reserve_m":None,"reverse_reserve_m":None,"braking_reserve_m":None,"margin_m":None},indent=2))
        self.planning_options=QPlainTextEdit('{"maximum_scan_agl_m": 65, "auto_departure_heading": true, "auto_entry_corridor": true, "scan_strategy": "auto", "minimum_geometric_coverage": 0.95}');self.advanced.addTab(self.planning_options,'경로 설정');self.planning_options.textChanged.connect(self.invalidate_preview)
        self.advanced.addTab(self.qualify,'천이 준비거리');self.advanced.setMaximumHeight(200);self.advanced.hide()
        simple=QHBoxLayout();layout.addLayout(simple)
        self.rectangle_button=QPushButton('사각형 지정');self.rectangle_button.clicked.connect(self.begin_rectangle);simple.addWidget(self.rectangle_button)
        self.calculate_button=QPushButton('경로 계산');self.calculate_button.clicked.connect(lambda:self.preview(False));simple.addWidget(self.calculate_button)
        controls=QGridLayout();layout.addLayout(controls);self.buttons={}
        for label,action in [('APPLY MISSION',self.apply_mission),('START',self.start_clicked),
                             ('MANUAL',lambda:self.service('manual')),('CONTINUE SCAN',lambda:self.service('continue_scan')),
                             ('RETURN TO BASE',lambda:self.service('return_to_base'))]:
            b=QPushButton(label);b.clicked.connect(action);controls.addWidget(b,controls.count()//2,controls.count()%2);self.buttons[label]=b
        for button in self.buttons.values():controls.removeWidget(button)
        controls.addWidget(self.buttons['START'],0,0);controls.addWidget(self.buttons['MANUAL'],0,1);controls.addWidget(self.buttons['RETURN TO BASE'],1,0,1,2)
        self.buttons['APPLY MISSION'].hide();self.buttons['CONTINUE SCAN'].hide()
        self.buttons['START'].setText('시작');self.buttons['MANUAL'].setText('수동비행');self.buttons['RETURN TO BASE'].setText('중단 / RTH')
        self.touchdown_button=QPushButton('착륙 접촉 확인');self.touchdown_button.clicked.connect(lambda:self.service('confirm_touchdown'));self.touchdown_button.setEnabled(False);layout.addWidget(self.touchdown_button)
        self.live_status=QLabel('ROS2 Mission 연결 대기');self.live_status.setWordWrap(True);layout.addWidget(self.live_status);self.live_status.hide()
        if ros_node is not None:
            from std_msgs.msg import String
            from std_srvs.srv import Trigger,SetBool
            from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
            self.config_pub=ros_node.create_publisher(String,'/tiltrotor/mission/configure',1)
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
            self.plan_sub=ros_node.create_subscription(String,'/tiltrotor/mission/plan',self.receive_plan,qos)
            self.status_sub=ros_node.create_subscription(String,'/tiltrotor/mission/supervisor_status',self.receive_status,10)
            self.clients={key:ros_node.create_client(Trigger,'/tiltrotor/mission/'+key) for key in ['start','continue_scan','return_to_base','confirm_touchdown']}
            self.clients['manual']=ros_node.create_client(SetBool,'/tiltrotor/control/request_source')
        self.poll=QTimer(self);self.poll.timeout.connect(self.update_ros);self.poll.start(100)
        for widget in self.fields.values():
            widget.valueChanged.connect(self.invalidate_preview)
        self.wgs.textChanged.connect(self.invalidate_preview)
        self.qualify.textChanged.connect(self.invalidate_preview)
        self.render3d()
        if self.fixed_auto_preview:self.load_config(str(self.root/'config/mission.json'))
        self.fixed_auto_preview=False

    def start_clicked(self):
        if self.ros_node is None or not self.last_plan:return
        if self.last_plan.get('state')=='OFFLINE_AUDIT':return
        cfg=self.last_plan['config']
        question=('자동 이륙 → 고정 구역 Scan → RTB → 착륙을 시작합니까?\n'
          '계획 %.2fkm / 최고/고정 World Z %sm / 직선/선회 Va %sm/s / R%sm\n'
          '역천이 전 마지막 직선에서는 20m/s. 선택 반경의 실제 추종은 시험 결과와 구분합니다.\n'
          '착륙 후 지면 접촉 확인이 필요합니다.' %
          (float(self.last_plan['distance_m'])/1000,cfg.get('fixed_altitude_world_z',cfg.get('cruise_world_z','Terrain')),str(cfg.get('straight_airspeed_mps',cfg['airspeed_mps']))+'/'+str(cfg['airspeed_mps']),cfg['turn_radius_m']))
        if QMessageBox.question(self,'자동 E2E 비행 시작',question,QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:return
        if self.mission_locked:self.service('start')
        else:
            self.start_after_apply=True;self.start_apply_deadline=time.monotonic()+30
            self.apply_mission()

    def load_config(self, filename=None):
        if self.mission_locked or self.process is not None:return
        try:
            if filename is None:
                filename,_=QFileDialog.getOpenFileName(self,'Mission 설정 불러오기',str(self.root/'config'),'JSON (*.json)')
            if not filename:return
            cfg=json.loads(Path(filename).read_text());camera=cfg['camera']
            if cfg.get('terrain_profile','mountain')!=self.terrain_profile:raise ValueError('World/Terrain 선택 불일치 — VTOL_TERRAIN_PROFILE을 맞춰 GUI를 다시 실행하세요')
            values={k:float(cfg[k]) for k in ('takeoff_agl_m','scan_agl_m','airspeed_mps','turn_radius_m')}
            values.update(hfov_deg=float(np.rad2deg(float(camera['hfov_rad']))),vfov_deg=float(np.rad2deg(float(camera['vfov_rad']))),camera_pitch_deg=float(np.rad2deg(float(camera['pitch_down_rad']))),overlap=float(camera['side_overlap']))
            for k,v in values.items():
                if not np.isfinite(v) or not self.fields[k].minimum()<=v<=self.fields[k].maximum():raise ValueError('설정 범위 오류: '+k)
            frame=cfg.get('polygon_frame','wgs84');polygon=np.asarray(cfg.get('polygon',cfg.get('polygon_wgs84')),float)
            if frame not in ('world','wgs84') or polygon.ndim!=2 or polygon.shape[0]<3 or polygon.shape[1]!=3 or not np.isfinite(polygon).all():raise ValueError('Polygon 형식 오류')
            reserve={k:float(cfg['transition'][k]) for k in ('forward_reserve_m','reverse_reserve_m','braking_reserve_m','margin_m')}
            if any(not np.isfinite(v) or v<=0 for v in reserve.values()):raise ValueError('천이 준비거리 오류')
            options={k:cfg[k] for k in self.profile_option_keys if k in cfg}
            if 'fixed_altitude_world_z' not in options and 'cruise_world_z' not in options:options.setdefault('maximum_scan_agl_m',65)
            self.clear()
            self.rectangle_mode=options.get('scan_strategy')=='rectangle'
            for k,v in values.items():self.fields[k].setValue(v)
            self.qualify.setPlainText(json.dumps(reserve,indent=2));self.planning_options.setPlainText(json.dumps(options,indent=2))
            if frame=='world':self.points=polygon[:,:2].tolist();self.close_polygon()
            else:self.wgs.setPlainText(json.dumps(polygon.tolist(),indent=2))
            self.notice.setText('설정만 불러옴 — '+('PREVIEW' if frame=='world' else 'WGS84 PREVIEW')+'로 현재 Home에서 재계산하세요. APPLY/START 미실행')
        except Exception as exc:self.notice.setText(str(exc))

    profile_option_keys=('auto_rectangle_radius','roi_margin_m','return_corridor_world_headings','transition_runout_m','cruise_world_z','return_agl_m','straight_airspeed_mps','speed_slew_mps2','evaluate_geometric_coverage','fixed_altitude_world_z','fixed_lane_spacing_m','auto_entry_corridor','terrain_boundary_margin_m','auto_departure_heading','entry_corridor_world_headings','terrain_profile','scan_strategy','contour_interval_m','contour_grid_m','offline_audit','minimum_geometric_coverage','terrain_connector_weight_m_per_m','maximum_scan_agl_m','scan_row_direction','scan_lane_order','altitude_slew_mps','minimum_agl_m','tracking_clearance_margin_m','transit_agl_m','return_via_entry','allow_climb_circles','departure_heading_ned_deg','scan_direction_deg','profile_response_s','entry_staging_world_heading')

    def begin_rectangle(self):
        if self.mission_locked or self.process is not None:return
        self.clear();self.rectangle_mode=True;self.edit_enabled=True
        self.notice.setText('대각선 두 점 선택: 짧은 변≥600m, 긴 변≥800m, 각 변≤2000m. 이후 경로 계산.')

    def region_points(self):
        if self.roi is None:return self.points
        if isinstance(self.roi,pg.RectROI):
            size=self.roi.size()
            points=[self.roi.mapToParent(QPointF(x,y)) for x,y in [(0,0),(size.x(),0),(size.x(),size.y()),(0,size.y())]]
            return [[p.x(),p.y()] for p in points]
        offset=self.roi.pos()
        return [[p.x()+offset.x(),p.y()+offset.y()] for _,p in self.roi.getLocalHandlePositions()]

    def toggle_edit(self):
        if not self.mission_locked:self.edit_enabled=not self.edit_enabled
        self.notice.setText('Polygon 편집 '+('ON' if self.edit_enabled else 'OFF'))

    def remove_last(self):
        if self.mission_locked:return
        if self.roi is not None:
            self.points=self.region_points()
            self.map.removeItem(self.roi);self.roi=None
        if self.points:self.points.pop()
        self.invalidate_preview();self.line.setData(np.array(self.points) if self.points else [])

    def invalidate_preview(self, *_args):
        if self.mission_locked:
            return
        self.editor_revision += 1
        self.last_plan = None
        self.route.setData([], [])
        self.missing.setData([], [])
        self.buttons['APPLY MISSION'].setEnabled(False)
        self.notice.setText('입력이 변경되었습니다. 경로 Preview를 다시 계산해 주세요.')

    def clicked(self, event):
        if not self.edit_enabled or self.mission_locked or self.roi is not None or self.process is not None or event.button() != 1:
            return
        p = (self.map.plotItem.vb if hasattr(self.map,"plotItem") else self.map.vb).mapSceneToView(event.scenePos())
        if self.x[0] <= p.x() <= self.x[-1] and self.y[0] <= p.y() <= self.y[-1]:
            self.invalidate_preview()
            self.points.append([p.x(), p.y()]); self.line.setData(np.array(self.points))
            if self.rectangle_mode and len(self.points)==2:
                a,b=np.minimum(self.points[0],self.points[1]),np.maximum(self.points[0],self.points[1])
                if np.any(b-a<1):self.points=[];self.notice.setText('사각형 폭과 높이가 필요합니다');return
                self.points=[[a[0],a[1]],[b[0],a[1]],[b[0],b[1]],[a[0],b[1]]]
                self.close_polygon();self.edit_enabled=False

    def close_polygon(self):
        if not self.mission_locked and self.roi is None and len(self.points) >= 3:
            if self.rectangle_mode:
                a=np.min(self.points,axis=0);b=np.max(self.points,axis=0)
                self.roi=pg.RectROI(a,b-a,pen='c',rotatable=False)
            else:self.roi = pg.PolyLineROI(self.points, closed=True, pen='c')
            self.roi.sigRegionChanged.connect(self.invalidate_preview)
            self.map.addItem(self.roi); self.line.setData([], [])

    def clear(self):
        if self.mission_locked or self.process is not None:
            return
        if self.roi is not None:
            self.map.removeItem(self.roi)
        self.invalidate_preview()
        self.roi=None; self.points=[]; self.last_plan=None
        self.line.setData([], []); self.route.setData([], []); self.missing.setData([], [])

    def preview(self, wgs84=False):
        if self.mission_locked or self.process is not None:
            return
        try:
            if wgs84:
                polygon=json.loads(self.wgs.toPlainText())
            else:
                points = self.region_points()
                polygon=[[p[0],p[1],0] for p in points]
            if self.rectangle_mode and not wgs84 and len(polygon)==4:
                q=np.asarray(polygon,float)[:,:2];edges=[np.linalg.norm(q[1]-q[0]),np.linalg.norm(q[2]-q[1])]
                if min(edges)<600 or max(edges)<800 or max(edges)>2000:raise ValueError('사각형: 짧은 변600m 이상 · 긴 변800m 이상 · 각 변 최대2000m. 지형/복귀 조건 추가 검사.')
            if len(polygon)<3:
                raise ValueError('Polygon 꼭짓점이 최소 3개 필요합니다')
            self.last_plan = None
            self.preview_revision = self.editor_revision
            f={k:w.value() for k,w in self.fields.items()}
            origin=self.latest_status.get('ned_origin_world')
            home=self.latest_status.get('world_position')
            if origin is None or home is None or self.latest_status.get('flight_mode') != 0:
                raise ValueError('EngineOff 상태의 실제 World/NED 원점과 Home 관측이 필요합니다')
            reserve=json.loads(self.qualify.toPlainText())
            if set(reserve)!={'forward_reserve_m','reverse_reserve_m','braking_reserve_m','margin_m'} or any(not isinstance(v,(int,float)) or not np.isfinite(v) or v<=0 for v in reserve.values()):
                raise ValueError('천이/감속 시험 프로파일의 양의 준비거리 4개를 입력해 주세요')
            cfg=dict(mission_id='preview',full_mission=True,polygon=polygon,polygon_frame='wgs84' if wgs84 else 'world',
                ned_origin_world=origin,home_world=home,takeoff_agl_m=f['takeoff_agl_m'],scan_agl_m=f['scan_agl_m'],
                airspeed_mps=f['airspeed_mps'],turn_radius_m=f['turn_radius_m'],altitude_slew_mps=1.,
                minimum_agl_m=min(20.,f['scan_agl_m']-5.),tracking_clearance_margin_m=5.,transit_agl_m=f['transit_agl_m'],
                return_via_entry=False,allow_climb_circles=False,transition=reserve,
                camera=dict(spacing_reference='center',hfov_rad=float(np.deg2rad(f['hfov_deg'])),vfov_rad=float(np.deg2rad(f['vfov_deg'])),
                    pitch_down_rad=float(np.deg2rad(f['camera_pitch_deg'])),side_overlap=f['overlap']))
            options=json.loads(self.planning_options.toPlainText())
            if not isinstance(options,dict) or set(options)-set(self.profile_option_keys):raise ValueError('지원하지 않는 경로 설정')
            if self.rectangle_mode:
                options.update(scan_strategy='rectangle',auto_rectangle_radius=True,roi_margin_m=60,
                    straight_airspeed_mps=20,cruise_world_z=290,return_agl_m=55)
                options.pop('scan_direction_deg',None)
                options.pop('scan_row_direction',None)
                options.pop('scan_lane_order',None)
                cfg.update(airspeed_mps=16,turn_radius_m=100)
            cfg.update(options)
            if cfg.get('terrain_profile',self.terrain_profile)!=self.terrain_profile:raise ValueError('World/Terrain 선택 불일치')
            cfg['terrain_profile']=self.terrain_profile
            # C++ planner validates all values; current Home/origin cannot be overridden.
            file=Path(self.temp.name)/'preview.json'; file.write_text(json.dumps(cfg))
            from ament_index_python.packages import get_package_prefix
            executable=Path(get_package_prefix('vtol_mission'))/'lib/vtol_mission/mission_plan'
            self.process=QProcess(self); self.process.finished.connect(self.finished)
            self.process.errorOccurred.connect(self.process_error)
            self.notice.setText('진입·스캔·복귀 후보 비교 중 — 예상 임무시간 최소 경로 선택')
            self.process.start(str(executable),[str(self.root),str(file)])
        except Exception as exc:
            self.notice.setText(str(exc))

    def process_error(self, error):
        if self.process is not None:
            self.notice.setText(self.process.errorString()); self.process=None

    def finished(self, code, _status):
        proc=self.process
        if proc is None:
            return
        self.process=None
        try:
            if self.preview_revision != self.editor_revision:
                raise ValueError('계산 중 입력이 변경되어 결과를 폐기했습니다. Preview를 다시 실행하세요.')
            if code:
                raise ValueError(bytes(proc.readAllStandardError()).decode())
            self.last_plan=json.loads(bytes(proc.readAllStandardOutput()).decode())
            route=np.array([p['world'] for p in self.last_plan['route']],dtype=float)
            self.route_points=route
            self.route.setData(route[:,0],route[:,1]);self.fit_route()
            missing=np.array(self.last_plan['uncovered_samples'] or [],dtype=float)
            if missing.size:
                self.missing.setData(missing[:,0],missing[:,1])
            else:
                self.missing.setData([],[])
            self.wgs.blockSignals(True)
            self.wgs.setPlainText(json.dumps(self.last_plan['config']['polygon_wgs84'],indent=2,ensure_ascii=False))
            self.wgs.blockSignals(False)
            agls=[float(q['planned_agl_m']) for q in self.last_plan['route']]
            scan_agls=[float(q['planned_agl_m']) for q in self.last_plan['route'] if str(q.get('scan')).lower()=='true']
            ranges='\n전체 FW AGL %.1f–%.1f m'%(min(agls),max(agls)) if agls else ''
            if self.last_plan.get('altitude_mode')=='STAGED_FW_CLIMB_DESCENT':ranges+='\nFW 상승/하강 · 직선 %s / 선회 %s m/s · 실비행 검증 필요'%(self.last_plan['config'].get('straight_airspeed_mps'),self.last_plan['config']['airspeed_mps'])
            if self.last_plan.get('altitude_mode')=='CONSTANT_WORLD_Z':ranges+='\n일정 World Z %.1fm · 직선/선회 동일 속도 · Coverage 보장 없음'%float(self.last_plan['config']['fixed_altitude_world_z'])
            if scan_agls:ranges+=' | Scan %.1f–%.1f m'%(min(scan_agls),max(scan_agls))
            coverage=float(self.last_plan['planned_sampled_coverage'])
            coverage_label='미평가 (완전 촬영 보장 없음)' if coverage<0 else '%.2f%%'%(100*coverage)
            self.notice.setText(self.terrain_profile+' | Preview %.1fm | 기하 Coverage %s | 미촬영 표본 %d' %
                (float(self.last_plan['distance_m']),coverage_label,len(missing))+
                ranges+'\n카메라 설정 자세 기준·실제 영상 미검증'+('\nOFFLINE 전용: '+self.last_plan.get('feasibility_issues','') if self.last_plan.get('state')=='OFFLINE_AUDIT' else ''))
            if self.last_plan['config'].get('scan_strategy')=='rectangle':
                c=self.last_plan['config']
                self.notice.setText('경로 %.2fkm · R%sm / Lane %sm\n직선20 / 선회16m/s · 순항 World Z%sm\n이륙80m → FW 상승·하강 → 복귀55m\n완전 촬영 보장 없음 · Entry/복귀는 ROI 밖 허용'%(float(self.last_plan['distance_m'])/1000,c['turn_radius_m'],self.last_plan['lane_spacing_m'],c['cruise_world_z']))
            if 'estimated_mission_time_s' in self.last_plan:
                seconds=float(self.last_plan['estimated_mission_time_s'])
                self.notice.setText(self.notice.text()+'\n예상 임무 %d분 %02d초 · 후보 중 최소시간'%(seconds//60,seconds%60))
                self.notice.setToolTip('무풍·계획 상승/하강률 및 천이시간 가정. 실제 시간 보장 아님. 접촉 확인 대기 제외.')
            self.overlays(self.last_plan);self.render3d(route)
        except Exception as exc:
            self.notice.setText(str(exc))
        proc.deleteLater()

    def overlays(self,plan):
        route=plan['route'];xyz=np.array([p['world'] for p in route],float)
        mask=np.array([str(p.get('scan')).lower()=='true' for p in route])
        a=xyz.copy();a[~mask]=np.nan;self.scan_overlay.setData(a[:,0],a[:,1])
        b=xyz.copy();b[[p.get('route_kind')!='RETURN' for p in route]]=np.nan;self.return_overlay.setData(b[:,0],b[:,1])
        home=plan.get('home_world');
        if home:
            self.home_marker.setData([float(home[0])],[float(home[1])])
            corridor=np.asarray((plan.get('departure_corridor_world') or [home,xyz[0]])+[[np.nan]*3]+(plan.get('return_corridor_world') or [xyz[-1],home]),float);self.transition_overlay.setData(corridor[:,0],corridor[:,1])
        scan=xyz[mask]
        if len(scan):self.entry_marker.setData([scan[0,0]],[scan[0,1]]);self.exit_marker.setData([scan[-1,0]],[scan[-1,1]])

    def zoom3d(self,event):
        if not self.figure.axes:return
        ax=self.figure.axes[0];factor=.85 if event.button=='up' else 1/.85
        for get,setter in ((ax.get_xlim3d,ax.set_xlim3d),(ax.get_ylim3d,ax.set_ylim3d),(ax.get_zlim3d,ax.set_zlim3d)):
            lo,hi=get();mid=(lo+hi)/2;half=(hi-lo)*factor/2;setter(mid-half,mid+half)
        self.canvas.draw_idle()

    def fit_route(self):
        if self.route_points is None or not len(self.route_points):return
        xy=self.route_points[:,:2]
        home=(self.last_plan or {}).get('home_world')
        if home is not None:xy=np.vstack((xy,np.asarray(home,float)[:2]))
        self.map.setRange(xRange=(float(xy[:,0].min()),float(xy[:,0].max())),yRange=(float(xy[:,1].min()),float(xy[:,1].max())),padding=.08)

    def render3d(self, route=None):
        if route is None:route=self.route_points
        # Keep the terrain mesh and axes alive: telemetry must not reset the user's view.
        if not hasattr(self,'terrain_axes'):
            self.figure.set_facecolor('#18212c')
            ax=self.figure.add_subplot(111,projection='3d');self.terrain_axes=ax
            ax.set_facecolor('#e8eef2')
            x,y=np.meshgrid(self.x[::4],self.y[::4])
            self.terrain_surface=ax.plot_surface(x,y,self.z[::4,::4],cmap='terrain',alpha=.95,rcount=100,ccount=100)
            for name,pos in self.scene_objects.items():
                if name=='aircraft_spawn':continue
                ax.scatter(*pos[:3],color='red' if name=='fire' else 'black',marker='s');ax.text(*pos[:3],name)
            ax.set(xlabel='World East (m)',ylabel='World North (m)',zlabel='World Z (m)',
                   title=self.terrain_profile+' | Drag: rotate / Right drag or wheel: zoom')
            ax.title.set_color('#e5edf5')
            self.figure.subplots_adjust(left=.04,right=.96,bottom=.06,top=.95)
            ax.set_xlim(self.x[0],self.x[-1]);ax.set_ylim(self.y[0],self.y[-1]);ax.set_zlim(float(self.z.min()),float(self.z.max())+60)
            ax.set_box_aspect((2000,2000,max(1,float(self.z.max()-self.z.min())+60)))
            ax.view_init(35,-60)
            self._route3d,=ax.plot([],[],[],color='#d13b31',linewidth=1.5)
            self._track3d,=ax.plot([],[],[],color='#202fff',linewidth=1.5)
            self._aircraft3d,=ax.plot([],[],[],marker='^',color='blue',markersize=8)
            self._footprint3d=Poly3DCollection([],facecolors=[(210/255,210/255,210/255,.30)],edgecolors='none',linewidths=0)
            ax.add_collection3d(self._footprint3d)
            self._missing3d,=ax.plot([],[],[],linestyle='',marker='.',color='red',markersize=2)
            self._home3d,=ax.plot([],[],[],marker='s',color='black')
            self._corridor3d,=ax.plot([],[],[],color='blue',linestyle='--')
        def update(line,points):
            q=np.asarray(points,dtype=float)
            if not q.size:line.set_data_3d([],[],[])
            else:line.set_data_3d(q[:,0],q[:,1],q[:,2])
        new_route=route is not None and getattr(self,'_rendered_route_id',None)!=id(route)
        update(self._route3d,route if route is not None else [])
        if new_route:
            self._rendered_route_id=id(route)
            self.terrain_axes.set_zlim(min(float(self.z.min()),float(route[:,2].min())),max(float(self.z.max())+20,float(route[:,2].max())+20))
        update(self._track3d,self.trajectory_points)
        update(self._aircraft3d,self.trajectory_points[-1:])
        self._footprint3d.set_verts(self.footprint_fill_triangles(self.latest_status))
        plan=self.last_plan or {};update(self._missing3d,plan.get('uncovered_samples') or [])
        h=plan.get('home_world');update(self._home3d,[h] if h else [])
        update(self._corridor3d,(plan.get('departure_corridor_world',[])+[[np.nan]*3]+plan.get('return_corridor_world',[])) if plan.get('departure_corridor_world') else ([route[0],h,route[-1]] if h and route is not None and len(route) else []))
        self.canvas.draw_idle()

    def receive_status(self, message):
        try:
            self.latest_status=json.loads(message.data)
        except (ValueError,TypeError):
            pass

    def receive_plan(self, message):
        try:
            self.pending_snapshot=json.loads(message.data)
        except (ValueError,TypeError):
            pass

    def whole_route_progress(self):
        """Planned FW distance estimate, not image coverage or touchdown progress."""
        s=self.latest_status;plan=self.last_plan
        if not plan or not self.mission_locked:return None
        phase=s.get('phase','')
        after={'BACK_TRANSITION_PREPARE','BACK_TRANSITION','MC_STABILIZE_AFTER_BACK',
               'MC_HOME_APPROACH','MC_LANDING','TOUCHDOWN_CONFIRM','FLIGHT_STOP','ENGINE_STOP','COMPLETE'}
        if phase in after:return 100.0
        before={'READY','AUTHORITY_PREPARE','AUTHORITY_ACQUIRE','ENGINE_START','FLIGHT_START',
                'MC_TAKEOFF','MC_STABILIZE','STAGE2_COMPLETE','FORWARD_TRANSITION_PREPARE','FORWARD_TRANSITION','FW_STABILIZE'}
        if phase in before:return 0.0
        if phase not in {'FW_ENTRY','SURVEY','FW_RETURN'}:return None
        try:
            total=float(plan['distance_m']);remaining=float(s['recon_remaining_m'])
            if total<=0 or not np.isfinite(remaining) or remaining<0:return None
            if phase!='FW_RETURN':
                # The supervisor reports only its active entry/scan route until
                # normal Scan completion appends the already planned Return.
                r=plan['route'];first=next(i for i,p in enumerate(r) if p.get('route_kind')=='RETURN')
                xyz=np.asarray([p['world'][:2] for p in r[max(0,first-1):]],float)
                remaining+=float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum())
                if float(s.get('scan_route_progress_pct',0))==0 and float(s['recon_remaining_m'])==0:return 0.0
            return max(0.0,min(100.0,100.0*(1.0-remaining/total)))
        except (KeyError,ValueError,TypeError,StopIteration):return None

    def update_ros(self):
        if self.start_after_apply and time.monotonic()>self.start_apply_deadline:
            self.start_after_apply=False;self.operation_result='시작 준비 시간 초과 — 자동 재시도 없음'
        if self.terrain_mismatch:
            self.start_after_apply=False
            self.notice.setText('현재 Mission과 GUI Terrain이 다릅니다. 올바른 VTOL_TERRAIN_PROFILE로 다시 실행하세요')
            for button in self.buttons.values():button.setEnabled(False)
            return
        if self.pending_snapshot is not None:
            snapshot=self.pending_snapshot;self.pending_snapshot=None
            if snapshot.get('state')=='CONFIGURED' and snapshot.get('config',{}).get('terrain_profile','mountain')!=self.terrain_profile:
                self.terrain_mismatch=True
            if snapshot.get('state')=='CONFIGURED' and not self.terrain_mismatch:
                self.mission_locked=True
                route=np.array([r['world'] for r in snapshot['route']],dtype=float)
                self.route_points=route
                self.last_plan=snapshot
                self.route.setData(route[:,0],route[:,1]);self.overlays(snapshot);self.fit_route();self.render3d(route)
                self.notice.setText('비행 계획 적용됨 · 영역 변경 잠금')
                config=snapshot['config'];camera=config.get('camera',{})
                for key,widget in self.fields.items():
                    value=config.get(key)
                    if key in ('hfov_deg','vfov_deg'):value=np.rad2deg(float(camera.get(key.replace('_deg','_rad'),np.deg2rad(widget.value()))))
                    elif key=='camera_pitch_deg':value=np.rad2deg(float(camera.get('pitch_down_rad',np.deg2rad(widget.value()))))
                    elif key=='overlap':value=camera.get('side_overlap',widget.value())
                    if value is not None:widget.setValue(float(value))
                self.qualify.setPlainText(json.dumps(config.get('transition',{}),indent=2))
                polygon=snapshot.get('polygon_world',config.get('polygon_world'))
                if polygon:
                    if self.roi is not None:self.map.removeItem(self.roi);self.roi=None
                    self.points=[[float(p[0]),float(p[1])] for p in polygon]
                    boundary=np.asarray(self.points+[self.points[0]]);self.line.setData(boundary[:,0],boundary[:,1])
                self.wgs.setPlainText(json.dumps(config['polygon_wgs84'],indent=2))
                for w in self.fields.values():w.setEnabled(False)
                self.qualify.setReadOnly(True);self.wgs.setReadOnly(True)
                if self.roi is not None:
                    self.roi.setAcceptedMouseButtons(Qt.NoButton)
                    for handle in self.roi.getHandles():handle.setAcceptedMouseButtons(Qt.NoButton)
            else:
                self.start_after_apply=False
                self.notice.setText(str(snapshot.get('reason',snapshot)))
        s=self.latest_status
        if self.fixed_auto_preview and not self.mission_locked and s.get('flight_mode')==0 and s.get('ned_origin_world') is not None and s.get('world_position') is not None:
            self.fixed_auto_preview=False;self.preview()
        self.touchdown_button.setEnabled(self.ros_node is not None and s.get('phase')=='TOUCHDOWN_CONFIRM')
        if self.start_after_apply and self.mission_locked and s.get('mission_ready_for_start',False):
            self.start_after_apply=False;self.service('start')
        world=s.get('world_position')
        if isinstance(world,list) and len(world)==3 and np.all(np.isfinite(world)):
            self.aircraft.setData([world[0]],[world[1]])
            if not self.trajectory_points or np.linalg.norm(np.array(world)-self.trajectory_points[-1])>.2:
                self.trajectory_points.append(world)
                self.trajectory_points=self.trajectory_points[-10000:]
                points=np.array(self.trajectory_points)
                self.trajectory.setData(points[:,0],points[:,1])
        else:
            self.aircraft.setData([],[])
        self.render_ticks+=1
        if self.render_ticks%10==0 and self.tabs.currentWidget() is self.canvas:self.render3d()
        self.footprint.setPath(self.footprint_fill_path(s))
        mode=s.get('flight_mode');paused=s.get('phase')=='MANUAL_PAUSED'
        self.buttons['APPLY MISSION'].setEnabled(self.ros_node is not None and not self.mission_locked and bool(self.last_plan) and self.last_plan.get('state')!='OFFLINE_AUDIT')
        self.buttons['START'].setEnabled(self.ros_node is not None and not self.start_after_apply and ((self.mission_locked and s.get('mission_ready_for_start',False)) or (not self.mission_locked and self.last_plan is not None and self.last_plan.get('state')!='OFFLINE_AUDIT' and s.get('flight_mode')==0 and s.get('telemetry_fresh',False))))
        self.buttons['MANUAL'].setEnabled(self.mission_locked and mode in (2,4) and not s.get('transition_lock',True))
        self.buttons['CONTINUE SCAN'].setEnabled(False)
        rtb_phase=paused or s.get('phase') in ('SURVEY','FW_ENTRY','MC_TAKEOFF','MC_STABILIZE')
        self.buttons['RETURN TO BASE'].setEnabled(self.mission_locked and rtb_phase and mode in (2,4) and not s.get('transition_lock',True))
        self.buttons['RETURN TO BASE'].setText('자동 복귀 (RTH)' if paused else '중단 / RTH')
        self.rectangle_button.setEnabled(not self.mission_locked and self.process is None)
        self.calculate_button.setEnabled(not self.mission_locked and self.process is None)
        summary=('Scan 경로=%s%% | AGL=%s / Target=%s m | Phase=%s | Mode=%s | Source=%s / ACK=%s | Segment=%s | Remaining=%s m | %s' %
          (s.get('scan_route_progress_pct','UNKNOWN'),s.get('terrain_agl_m','UNKNOWN'),s.get('target_agl_m','UNKNOWN'),s.get('phase','UNKNOWN'),mode,s.get('actual_active_source','UNKNOWN'),s.get('backend_acknowledged_source','UNKNOWN'),
           s.get('recon_segment','UNKNOWN'),s.get('recon_remaining_m','UNKNOWN'),s.get('live_error') or self.operation_result or ''))
        origin=s.get('ned_origin_world');home=(self.last_plan or {}).get('home_world')
        if world is not None and origin is not None:
            ned=[float(world[1])-float(origin[1]),float(world[0])-float(origin[0]),float(origin[2])-float(world[2])]
            summary+='\nN/E/D: %.1f / %.1f / %.1f m'%tuple(ned)
        if world is not None and home is not None:
            summary+=' | Home %.1f m'%np.hypot(float(world[0])-float(home[0]),float(world[1])-float(home[1]))
        summary+='\nVa: %s / %s m/s'%(s.get('airspeed_mps','UNKNOWN'),s.get('fw_airspeed_command_mps','UNKNOWN'))
        scan_agls=[float(q['planned_agl_m']) for q in (self.last_plan or {}).get('route',[]) if str(q.get('scan')).lower()=='true' and q.get('planned_agl_m') is not None]
        if scan_agls:summary+=' | 계획 Scan AGL %.1f–%.1f m'%(min(scan_agls),max(scan_agls))
        self.live_status.setToolTip(summary)
        self.live_status.setText('단계: %s | Mode: %s\nScan: %s%% | AGL: %sm\nVa: %s / 목표 %sm/s\n%s'%(s.get('phase','연결 대기'),s.get('flight_mode','—'),s.get('scan_route_progress_pct','—'),s.get('terrain_agl_m','—'),s.get('airspeed_mps','—'),s.get('fw_airspeed_command_mps','—'),s.get('live_error') or self.operation_result or ''))


    @staticmethod
    def footprint_loops(status):
        if status.get('telemetry_fresh') is False or status.get('world_position') is None:return []
        full=status.get('camera_footprint_world')
        if full:
            q=np.asarray(full,float)
            return [q] if q.ndim==2 and q.shape[1]==3 and len(q)>=3 and np.isfinite(q).all() else []
        # Stitch only closed boundaries; never fill across a missing/open segment.
        edges={};coords={}
        for segment in status.get('camera_footprint_segments_world',[]):
            q=np.asarray(segment,float)
            if q.shape!=(2,3) or not np.isfinite(q).all():continue
            a,b=[tuple(np.round(v,6)) for v in q]
            if a==b:continue
            coords[a]=q[0];coords[b]=q[1];edges.setdefault(a,[]).append(b)
        loops=[]
        while edges:
            start=next(iter(edges));cur=start;chain=[]
            for _ in range(sum(map(len,edges.values()))+1):
                chain.append(coords[cur]);out=edges.get(cur)
                if not out:break
                nxt=out.pop()
                if not out:del edges[cur]
                cur=nxt
                if cur==start:
                    if len(chain)>=3:loops.append(np.asarray(chain))
                    break
        return loops

    @staticmethod
    def footprint_fill_path(status):
        path=QPainterPath();path.setFillRule(Qt.OddEvenFill)
        for q in MissionPanel.footprint_loops(status):
            path.moveTo(float(q[0,0]),float(q[0,1]))
            for v in q[1:]:path.lineTo(float(v[0]),float(v[1]))
            path.closeSubpath()
        return path

    @staticmethod
    def footprint_fill_triangles(status):
        loops=MissionPanel.footprint_loops(status)
        if not loops:return []
        q=np.concatenate(loops);_,idx=np.unique(q[:,:2],axis=0,return_index=True);q=q[idx]
        if len(q)<3:return []
        path=MissionPanel.footprint_fill_path(status)
        try:triangles=Triangulation(q[:,0],q[:,1]).triangles
        except (ValueError,RuntimeError):return []
        result=[]
        for ids in triangles:
            t=q[ids];triangle=QPainterPath();triangle.moveTo(float(t[0,0]),float(t[0,1]))
            for v in t[1:]:triangle.lineTo(float(v[0]),float(v[1]))
            triangle.closeSubpath()
            if triangle.subtracted(path).isEmpty():result.append(t)
        return result

    @staticmethod
    def footprint_display_points(status):
        # Never retain an old footprint when current telemetry/geometry is absent.
        if status.get('telemetry_fresh') is False or status.get('world_position') is None:
            return np.empty((0,3))
        points=[]
        full=status.get('camera_footprint_world')
        segments=[full+[full[0]]] if full else status.get('camera_footprint_segments_world',[])
        for segment in segments:
            q=np.asarray(segment,dtype=float)
            if q.ndim==2 and q.shape[1]==3 and len(q)>=2 and np.all(np.isfinite(q)):
                points.extend(q.tolist()+[[np.nan]*3])
        return np.asarray(points,dtype=float).reshape(-1,3)

    def apply_mission(self):
        if self.ros_node is None or self.mission_locked or self.last_plan is None or self.last_plan.get('state')=='OFFLINE_AUDIT':
            return
        try:
            from std_msgs.msg import String
            import uuid
            # Publish the exact full-planner preview configuration, no second GUI planner.
            config=dict(self.last_plan['config']);config['mission_id']=str(uuid.uuid4())
            self.config_pub.publish(String(data=json.dumps(config)))
            self.notice.setText('ROS2 Mission 계획·적용 응답 대기')
        except Exception as exc:
            self.notice.setText(str(exc))

    def service(self, action):
        if self.ros_node is None:
            return
        if action=='return_to_base' and QMessageBox.question(self,'Home 복귀','Scan을 중단하고 자동으로 Home 복귀를 요청합니까? 재스캔하지 않습니다.',QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:return
        from std_srvs.srv import Trigger,SetBool
        client=self.clients[action]
        if not client.service_is_ready():
            self.operation_result=action+': service unavailable';return
        req=SetBool.Request(data=False) if action=='manual' else Trigger.Request()
        future=client.call_async(req)
        def received(f):
            try:
                r=f.result();self.operation_result=action+': '+str(r.success)+' '+r.message
            except Exception as exc:
                self.operation_result=action+': '+str(exc)
        future.add_done_callback(received)
