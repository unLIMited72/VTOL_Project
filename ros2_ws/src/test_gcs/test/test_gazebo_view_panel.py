import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from PyQt5.QtWidgets import QApplication
from nav_msgs.msg import Odometry
from test_gcs.gazebo_view_panel import GazeboViewPanel, view_offset, plan_points, trim_trail

class ObservationTests(unittest.TestCase):
    def test_worker_real_messages(self):
        # Real installed protobufs; fake transport avoids changing a live camera.
        import threading
        import time
        from gz.msgs10.boolean_pb2 import Boolean
        calls=[]
        class Transport:
            def advertise(self,*args):return self
            def publish(self,msg):calls.append(msg)
            def request(self,*args):calls.append(args[1]);return True,Boolean(data=True)
        panel=SimpleNamespace(lock=threading.Lock(),stop_event=threading.Event(),
            settings=dict(follow=True,cycle=False,view='후방',distance=5.,overview=True,plan=True,trail=True,length=200.),
            position=(0,0,0),yaw=0.,received=time.monotonic(),
            plan={'route':[{'world':[0,0,0]},{'world':[20,0,0]}]},plan_revision=1,
            trail=[(0,0,0),(1,0,0)],message='')
        with patch('gz.transport13.Node',Transport):
            worker=threading.Thread(target=GazeboViewPanel._work,args=(panel,))
            worker.start();time.sleep(.45);panel.stop_event.set();worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertNotIn('오류',panel.message)
        self.assertNotIn('불가',panel.message)
        self.assertTrue(any(type(c).__name__=='CameraTrack' for c in calls))
        tracking=next(c for c in calls if type(c).__name__=='CameraTrack')
        self.assertAlmostEqual(tracking.follow_offset.x,view_offset('후방',5)[0])
        self.assertTrue(any(type(c).__name__=='Marker_V' for c in calls))
        self.assertTrue(any(type(c).__name__=='Pose' for c in calls))

    def test_body_relative_camera(self):
        # Transport receives model-local offsets. Gazebo applies orientation once.
        rear=np.asarray(view_offset('후방',5));front=np.asarray(view_offset('정면',5))
        self.assertLess(rear[0],0);self.assertGreater(front[0],0)
        self.assertGreater(view_offset('상부',5)[2],0)
        self.assertLess(view_offset('후방 사선',5)[0],0)
        for yaw in (0,math.pi/2,math.pi,-math.pi/2):
            c,s=math.cos(yaw),math.sin(yaw)
            rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
            forward=rotation @ np.array([1.,0,0])
            self.assertLess(np.dot(rotation @ rear,forward),0)
            self.assertGreater(np.dot(rotation @ front,forward),0)
            self.assertAlmostEqual(np.linalg.norm(rotation @ rear),5)
    def test_route_validation(self):
        self.assertEqual(len(plan_points({'route':[{'world':['1','2','3']},{'world':[2,3,4]}]})),1)
        with self.assertRaises(ValueError):plan_points({'route':[{'world':[1,float('nan'),3]}]})
    def test_trail_length(self):
        result=trim_trail([(x,0,0) for x in range(100)],20)
        self.assertEqual(result[0],(79,0,0));self.assertEqual(result[-1],(99,0,0))
    def test_panel_reset_and_width(self):
        app=QApplication.instance() or QApplication([])
        node=SimpleNamespace(create_subscription=lambda *a: object())
        mission=SimpleNamespace(last_plan=None,mission_locked=False)
        with patch.object(GazeboViewPanel,'_work',lambda *_:None):panel=GazeboViewPanel(node,mission)
        msg=Odometry();msg.pose.pose.orientation.w=1.;msg.header.stamp.sec=10
        panel._odom(msg);msg.pose.pose.position.x=2.;msg.header.stamp.sec=11;panel._odom(msg)
        self.assertEqual(len(panel.trail),2)
        panel.plan={'route':[]};msg.header.stamp.sec=1;panel._odom(msg)
        self.assertEqual(len(panel.trail),1);self.assertIsNone(panel.plan)
        panel._clear();self.assertEqual(len(panel.trail),0)
        mission.last_plan={'route':[{'world':[0,0,0]},{'world':[20,0,0]}]};panel._tick()
        self.assertIs(panel.plan,mission.last_plan)
        self.assertLessEqual(panel.maximumWidth(),260)
        panel.resize(250,850);panel.show();app.processEvents()
        panel.grab().save('/home/lab/VTOL_Project_Fianl/report/gazebo_panel_20261112/panel_preview.png')
        panel.shutdown();panel.close()

if __name__=='__main__':unittest.main()
