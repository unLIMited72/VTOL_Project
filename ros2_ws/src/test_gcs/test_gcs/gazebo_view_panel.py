"""Gazebo observation only: no flight command publishers or control services."""
import json
import math
import threading
import time
from collections import deque
import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (QWidget, QVBoxLayout, QLabel, QPushButton, QComboBox,
                             QCheckBox, QDoubleSpinBox, QGroupBox, QApplication)
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import Odometry

VIEWS = {'후방 사선': (-.8, -.5, .4), '후방': (-1, 0, .2),
         '측면': (0, -1, .25), '정면': (1, 0, .2), '상부': (-.08, 0, 1)}

def view_offset(name, distance):
    """CameraTrack offsets are in the target model frame, not world/NED.

    Gazebo applies the complete model attitude; rotating by odometry yaw here
    would apply yaw twice. +X is forward and +Z is above the aircraft.
    """
    v = np.array(VIEWS[name], dtype=float)
    v *= distance / np.linalg.norm(v)
    return tuple(v)

def plan_points(plan):
    route = [list(map(float, q['world'])) for q in plan.get('route', [])]
    parts = [plan.get('departure_corridor_world', []), route,
             plan.get('return_corridor_world', [])]
    result = []
    for part in parts:
        arr = np.asarray(part, dtype=float)
        if arr.size == 0: continue
        if arr.ndim != 2 or arr.shape[1] != 3 or not np.isfinite(arr).all():
            raise ValueError('유효하지 않은 경로 좌표')
        if len(arr) > 20000: raise ValueError('경로가 너무 큽니다')
        result.append(arr)
    return result

def trim_trail(points, length):
    """Retain recent travelled length, not nearest points from other lanes."""
    if len(points) < 2: return points
    distance = 0.
    for i in range(len(points)-1, 0, -1):
        distance += math.dist(points[i], points[i-1])
        if distance >= length: return points[i-1:]
    return points

class GazeboViewPanel(QWidget):
    def __init__(self, node, mission_panel, parent=None):
        super().__init__(parent)
        self.node, self.mission_panel = node, mission_panel
        self.lock = threading.Lock(); self.stop_event = threading.Event()
        self.position = None; self.yaw = 0.; self.received = 0.; self.stamp = None
        self.trail = deque(maxlen=2000); self.plan = None; self.plan_revision = 0
        self.settings = dict(follow=False, view='후방 사선', distance=5., cycle=False,
                             plan=False, trail=False, length=200., overview=False)
        self.message = '관찰 대기'; self.preview_signature = None
        self._build_ui()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subs = [node.create_subscription(Odometry, '/tiltrotor/odom', self._odom, qos),
                     node.create_subscription(String, '/tiltrotor/mission/plan', self._plan,
                       QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL))]
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()
        self.timer = QTimer(self); self.timer.timeout.connect(self._tick); self.timer.start(250)
        QApplication.instance().aboutToQuit.connect(self.shutdown)

    def _build_ui(self):
        self.setMinimumWidth(215); self.setMaximumWidth(260)
        layout = QVBoxLayout(self); layout.setContentsMargins(8,8,8,8)
        info = QLabel('Gazebo 화면만 조작합니다.\n비행 명령은 변경하지 않습니다.'); info.setWordWrap(True); layout.addWidget(info)
        group = QGroupBox('카메라'); box = QVBoxLayout(group)
        self.follow = QCheckBox('기체 따라가기'); box.addWidget(self.follow)
        self.view = QComboBox(); self.view.addItems(VIEWS); box.addWidget(self.view)
        self.view.setToolTip('기체 좌표계 기준: 전방은 기수 앞, 후방은 꼬리 뒤에서 바라봅니다. 기체 자세를 따라갑니다.')
        box.addWidget(QLabel('기체와의 거리 (m)'))
        self.distance = QDoubleSpinBox(); self.distance.setRange(2.,80.); self.distance.setValue(5.); self.distance.setSingleStep(1.); box.addWidget(self.distance)
        for title, factor in [('확대 ＋', .8), ('축소 －', 1.25)]:
            b = QPushButton(title); b.clicked.connect(lambda checked=False, f=factor: self.distance.setValue(self.distance.value()*f)); box.addWidget(b)
        self.cycle = QCheckBox('자동 시점 전환 (6초)'); box.addWidget(self.cycle)
        full = QPushButton('전체 경로 보기'); box.addWidget(full); full.clicked.connect(self._overview)
        layout.addWidget(group)
        group = QGroupBox('3D 경로 · 궤적'); box = QVBoxLayout(group)
        self.show_plan = QCheckBox('계획 경로 · 노란 점선'); box.addWidget(self.show_plan)
        self.show_trail = QCheckBox('실제 궤적 · 청록 실선'); box.addWidget(self.show_trail)
        box.addWidget(QLabel('최근 궤적 표시 길이 (m)'))
        self.length = QDoubleSpinBox(); self.length.setRange(20,1000); self.length.setValue(200); self.length.setSingleStep(50); box.addWidget(self.length)
        clear = QPushButton('실제 궤적 지우기'); clear.clicked.connect(self._clear); box.addWidget(clear)
        self.plan_label = QLabel('계획 미수신'); self.plan_label.setWordWrap(True); box.addWidget(self.plan_label)
        layout.addWidget(group)
        self.status = QLabel('Gazebo 연결 확인 중'); self.status.setWordWrap(True); layout.addWidget(self.status)
        layout.addStretch()
        for control in [self.follow, self.cycle, self.show_plan, self.show_trail]:control.toggled.connect(self._settings)
        self.view.currentTextChanged.connect(self._settings)
        self.view.activated.connect(lambda *_: self.follow.setChecked(True))
        self.cycle.toggled.connect(lambda checked: self.follow.setChecked(True) if checked else None)
        self.distance.valueChanged.connect(self._settings); self.length.valueChanged.connect(self._settings)

    def _settings(self, *_):
        with self.lock:
            self.settings.update(follow=self.follow.isChecked(), view=self.view.currentText(),
                distance=self.distance.value(), cycle=self.cycle.isChecked(),
                plan=self.show_plan.isChecked(), trail=self.show_trail.isChecked(), length=self.length.value())

    def _overview(self):
        self.follow.setChecked(False); self.cycle.setChecked(False)
        with self.lock: self.settings['overview'] = True

    def _clear(self):
        with self.lock: self.trail.clear()

    def _odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        point = (p.x,p.y,p.z); stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if not all(math.isfinite(x) for x in (*point,q.x,q.y,q.z,q.w)): return
        with self.lock:
            if self.stamp is not None and stamp < self.stamp - .1:
                self.trail.clear(); self.plan = None; self.plan_revision += 1
            self.stamp = stamp; self.position = point; self.received = time.monotonic()
            self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            if not self.trail or math.dist(point,self.trail[-1]) >= .3: self.trail.append(point)

    def _plan(self, msg):
        try:
            p = json.loads(msg.data)
            if p.get('state') != 'CONFIGURED': return
            plan_points(p)
            with self.lock: self.plan = p; self.plan_revision += 1
        except (ValueError, KeyError, TypeError): pass

    def _tick(self):
        # Preview belongs to GUI memory until START applies the mission.
        preview = self.mission_panel.last_plan
        signature = id(preview) if preview else None
        with self.lock:
            if signature != self.preview_signature:
                self.preview_signature = signature
                if not self.mission_panel.mission_locked:
                    try:
                        if preview: plan_points(preview)
                        self.plan = preview; self.plan_revision += 1
                    except (ValueError, KeyError, TypeError): self.message = '미리보기 경로를 읽을 수 없습니다'
            label = '적용된 계획' if self.mission_panel.mission_locked else '미리보기 계획 (비행 적용 전)'
            self.plan_label.setText(label if self.plan else '경로 계산 후 표시 가능합니다')
            self.status.setText(self.message)

    def shutdown(self):
        self.timer.stop(); self.stop_event.set(); self.worker.join(timeout=1.5)

    def _work(self):
        try:
            from gz.transport13 import Node
            from gz.msgs10.cameratrack_pb2 import CameraTrack
            from gz.msgs10.marker_pb2 import Marker
            from gz.msgs10.marker_v_pb2 import Marker_V
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.pose_pb2 import Pose
            node = Node(); camera = node.advertise('/gui/track', CameraTrack)
        except Exception as exc:
            with self.lock:self.message = 'Gazebo 관찰 모듈 사용 불가: '+str(exc)
            return
        namespace = 'vtol_gcs_observer'; active = False; last_marker = 0.; last_plan = -1; plan_sent_at = 0.
        plan_visible = trail_visible = False; last_overview = False
        def delete(arr, ident):
            m=arr.marker.add();m.ns=namespace;m.id=ident;m.action=Marker.DELETE_MARKER
        def draw(arr, ident, parts, color, dashed):
            m=arr.marker.add();m.ns=namespace;m.id=ident;m.type=Marker.LINE_LIST if dashed else Marker.LINE_STRIP
            m.visibility=Marker.GUI;m.pose.orientation.w=1;m.scale.x=m.scale.y=m.scale.z=1
            for c in [m.material.ambient,m.material.diffuse,m.material.emissive]:c.r,c.g,c.b,c.a=(*color,1.)
            for part in parts:
                if dashed:
                    for a,b in zip(part,part[1:]):
                        d=math.dist(a,b)
                        if d<1e-6:continue
                        for t in np.arange(0,d,5.):
                            for f in (t/d,min(t+3,d)/d):
                                v=np.asarray(a)+(np.asarray(b)-a)*f;p=m.point.add();p.x,p.y,p.z=map(float,v)
                else:
                    for v in part:p=m.point.add();p.x,p.y,p.z=map(float,v)
        try:
            while not self.stop_event.wait(.1):
                now=time.monotonic()
                with self.lock:
                    cfg=dict(self.settings);self.settings['overview']=False
                    pos=self.position;yaw=self.yaw;fresh=now-self.received<1.;plan=self.plan;rev=self.plan_revision;trail=list(self.trail)
                enabled=cfg['follow'] and fresh
                if enabled:
                    view=list(VIEWS)[int(now/6)%len(VIEWS)] if cfg['cycle'] else cfg['view']
                    offset=view_offset(view,cfg['distance'])
                    m=CameraTrack();m.track_mode=CameraTrack.FOLLOW_LOOK_AT
                    m.follow_target.name=m.track_target.name='tiltrotor'
                    m.follow_offset.x,m.follow_offset.y,m.follow_offset.z=map(float,offset)
                    m.follow_pgain=m.track_pgain=1.;camera.publish(m)
                elif active or cfg['overview']:
                    m=CameraTrack();m.track_mode=CameraTrack.NONE;camera.publish(m)
                active=enabled
                if cfg['overview']:
                    parts=plan_points(plan) if plan else []
                    if parts:
                        pts=np.concatenate(parts);lo=pts.min(axis=0);hi=pts.max(axis=0);center=(lo+hi)/2
                        distance=max(100.,float(np.linalg.norm(hi-lo))*1.3)
                        pose=Pose();pose.position.x=float(center[0]);pose.position.y=float(center[1]-distance*.7);pose.position.z=float(center[2]+distance*.7)
                        # Gazebo camera forward +X: yaw +90deg, pitch downward +45deg.
                        pitch=math.pi/4;yaw0=math.pi/2
                        pose.orientation.w=math.cos(pitch/2)*math.cos(yaw0/2)
                        pose.orientation.x=-math.sin(pitch/2)*math.sin(yaw0/2)
                        pose.orientation.y=math.sin(pitch/2)*math.cos(yaw0/2)
                        pose.orientation.z=math.cos(pitch/2)*math.sin(yaw0/2)
                        ok,res=node.request('/gui/move_to/pose',pose,Pose,Boolean,300)
                        with self.lock:self.message='전체 경로 시점 요청 완료' if ok and res.data else 'Gazebo 카메라 서비스 연결 대기'
                    else:
                        with self.lock:self.message='먼저 경로를 계산해 주세요'
                if now-last_marker < .2:continue
                last_marker=now;arr=Marker_V()
                if cfg['plan'] and plan:
                    if rev!=last_plan or not plan_visible or now-plan_sent_at>2.:draw(arr,1,plan_points(plan),(1.,.8,0.),True)
                elif plan_visible:delete(arr,1)
                points=trim_trail(trail,cfg['length'])
                if cfg['trail'] and len(points)>1:draw(arr,2,[points],(0.,1.,1.),False)
                elif trail_visible:delete(arr,2)
                if arr.marker:
                    ok,res=node.request('/marker_array',arr,Marker_V,Boolean,200)
                    success=bool(ok and res.data)
                    if success:
                        plan_visible=bool(cfg['plan'] and plan);trail_visible=bool(cfg['trail'] and len(points)>1);last_plan=rev
                        if any(m.id==1 for m in arr.marker):plan_sent_at=now
                    else:last_plan=-1
                    with self.lock:self.message=('3D 마커 표시 중' if fresh else '위치 수신 대기 · 기존 궤적 유지') if success else 'Marker Manager 연결 대기\nGazebo 재실행 또는 플러그인 추가'
                elif cfg['follow']:
                    with self.lock:self.message='기체 기준 시점 추적 중' if fresh else '위치 수신 대기 · 추적 중지'
        except Exception as exc:
            with self.lock:self.message='관찰 기능 오류: '+str(exc)
        finally:
            arr=Marker_V();delete(arr,1);delete(arr,2)
            try:
                node.request('/marker_array',arr,Marker_V,Boolean,200)
                if active:
                    m=CameraTrack();m.track_mode=CameraTrack.NONE;camera.publish(m)
            except Exception:pass
