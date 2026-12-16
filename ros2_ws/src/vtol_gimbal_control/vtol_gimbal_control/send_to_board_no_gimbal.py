import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import Pose
import numpy as np
import cv2
import sys
import socket
import json
import threading 

class GazeboToJetsonStreamer(Node):
    def __init__(self):
        super().__init__('gazebo_to_jetson_streamer')
        
        self.target_ip = "192.168.137.100"
        self.target_port_RGB = 5000
        self.target_port_thermal = 5001
        self.target_port_loc = 5005

        self.fps = 30.0
        self.RGB_width = 640
        self.RGB_height = 640  
        self.IR_width = 320
        self.IR_height = 320   

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.latest_range = 0.0
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        self.drone_pose = {
            "position": {"x": 0.0, "y": 0.0, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}
            }

        gst_pipeline_RGB = (
            "appsrc ! "
            "video/x-raw, format=BGR ! "
            "queue !" 
            "videoconvert ! "
            "video/x-raw, format=I420, width=640, height=640, framerate=30/1 ! "
            "x264enc tune=zerolatency bitrate=4000 speed-preset=ultrafast key-int-max=15 byte-stream=true ! "
            "h264parse ! "
            "rtph264pay mtu=1400 config-interval=1 pt=96 aggregate-mode=none ! "
            f"udpsink host={self.target_ip} port={self.target_port_RGB} buffer-size=1000000 sync=false"
        )

        gst_pipeline_IR = (
            "appsrc ! "
            "video/x-raw, format=BGR ! "
            "queue !" 
            "videoconvert ! "
            "video/x-raw, format=I420, width=320, height=320, framerate=30/1 ! "
            "x264enc tune=zerolatency bitrate=4000 speed-preset=ultrafast key-int-max=15 byte-stream=true ! "
            "h264parse ! "
            "rtph264pay mtu=1400 config-interval=1 pt=96 aggregate-mode=none ! "
            f"udpsink host={self.target_ip} port={self.target_port_thermal} buffer-size=1000000 sync=false"
        )
        
        self.out = cv2.VideoWriter(gst_pipeline_RGB, cv2.CAP_GSTREAMER, 0, self.fps, (self.RGB_width, self.RGB_height))
        self.out_ir = cv2.VideoWriter(gst_pipeline_IR, cv2.CAP_GSTREAMER, 0, self.fps, (self.IR_width, self.IR_height))
        self.timer = self.create_timer(0.1, self.send_to_jetson)
        
        if not self.out.isOpened():
            self.get_logger().error("RGB Pipeline failed to open.\n")
            sys.exit(1)

        if not self.out_ir.isOpened():
            self.get_logger().error("Thermal Pipeline failed to open.")
            sys.exit(1)

        self.sub_RGB = self.create_subscription(Image, '/rgb_camera', self.RGB_callback, 10)
        self.sub_IR = self.create_subscription(Image, '/thermal_camera', self.IR_callback, 10)
        
        #subscription for GPS and Range
        self.sub_joints = self.create_subscription(JointState, '/tiltrotor/joint_states', self.joint_callback, 10)
        self.sub_range = self.create_subscription(LaserScan, '/range', self.range_callback, 10)
        self.sub_pose = self.create_subscription(Pose, '/tiltrotor/local_pose_ned', self.drone_position_callback, 10)


        self.get_logger().info(f"@@ start streaming to Jetson...@@ -> {self.target_ip}\n")

    def drone_position_callback(self, msg):
        self.drone_pose["position"]["x"] = msg.position.x
        self.drone_pose["position"]["y"] = msg.position.y
        self.drone_pose["position"]["z"] = msg.position.z
        self.drone_pose["orientation"]["x"] = msg.orientation.x
        self.drone_pose["orientation"]["y"] = msg.orientation.y
        self.drone_pose["orientation"]["z"] = msg.orientation.z
        self.drone_pose["orientation"]["w"] = msg.orientation.w

    def joint_callback(self, msg):
        try:
            if 'gimbal_yaw_joint' in msg.name:
                yaw_idx = msg.name.index('gimbal_yaw_joint')
                self.current_yaw = msg.position[yaw_idx]

            if 'gimbal_pitch_joint' in msg.name:
                pitch_idx = msg.name.index('gimbal_pitch_joint')
                self.current_pitch = msg.position[pitch_idx]

        except (ValueError, IndexError) as e:
            pass 

    def range_callback(self, msg):
        if len(msg.ranges) > 0:
            self.latest_range = msg.ranges[0]
            if math.isinf(self.latest_range):
                pass # 너무 자주 찍힐까봐 print 생략
            elif math.isnan(self.latest_range):
                pass
            else:
                pass 

    def RGB_callback(self, msg):
        try:
            frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)

            if msg.encoding == 'rgb8':
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            elif msg.encoding == 'rgba8': 
                frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
            elif msg.encoding == 'bgra8':
                frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

            if frame.shape[1] != self.RGB_width or frame.shape[0] != self.RGB_height:
                frame = cv2.resize(frame, (self.RGB_width, self.RGB_height))

            self.out.write(frame)
    
        except Exception as e:
            self.get_logger().error(f" !!!parsing error!!! : {e}\n")

    def IR_callback(self, msg):
        try:
            frame_ir = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)

            if frame_ir.shape[1] != self.IR_width or frame_ir.shape[0] != self.IR_height:
                frame_ir = cv2.resize(frame_ir, (self.IR_width, self.IR_height))
        
            if frame_ir.shape[2] == 1: 
                frame_ir = frame_ir.squeeze() 
                frame_ir = cv2.cvtColor(frame_ir, cv2.COLOR_GRAY2BGR)
            
            self.out_ir.write(frame_ir)

        except Exception as e:
            self.get_logger().error(f"파싱 오류: {e}")

    def send_to_jetson(self):
        if math.isinf(self.latest_range) or self.latest_range <= 0:
            #self.get_logger().info(f"Error : @@ No valid range data. Skipping target position update. @@")
            target_pos = {
                "position": {"x": 0.0, "y": 0.0, "z": 0.0}, 
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}, 
                "R": 0.0, 
                "pitch": 0.0, 
                "yaw": 0.0
                }
        else:
            R = self.latest_range
            pitch = self.current_pitch
            yaw = self.current_yaw

            target_pos = {
                "position": self.drone_pose["position"].copy(),
                "orientation": self.drone_pose["orientation"].copy(),   
                "R": R,
                "pitch": pitch,
                "yaw": yaw
            }
            #self.get_logger().info(f"Valid range data received. Updating target position: {target_pos}")

        try:
            json_data = json.dumps(target_pos)
            self.sock.sendto(json_data.encode(), (self.target_ip, self.target_port_loc))
            
        except Exception as e:
            self.get_logger().error(f"UDP Send Error: {e}")

    def __del__(self):
        if hasattr(self, 'out'):
            self.out.release()
        if hasattr(self, 'out_ir'):
            self.out_ir.release()

def main(args=None):
    rclpy.init(args=args)
    node = GazeboToJetsonStreamer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()