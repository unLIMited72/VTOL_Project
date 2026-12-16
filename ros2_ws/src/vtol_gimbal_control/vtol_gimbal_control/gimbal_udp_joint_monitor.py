#!/usr/bin/env python3

import json
import math
import socket
import threading
import time
from threading import Lock

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Bool


def parse_bool(value):
    """
    UDP JSON에서 들어온 detection_flag를 bool로 변환.
    true/false, 1/0, "true"/"false" 모두 처리.
    """
    if isinstance(value, bool):
        return value

    if isinstance(value, (int, float)):
        return value != 0

    if isinstance(value, str):
        value = value.strip().lower()
        return value in ["true", "1", "yes", "y", "on"]

    return False


class GimbalUdpJointMonitor(Node):
    def __init__(self):
        super().__init__('gimbal_udp_joint_monitor')

        # =========================
        # Parameters
        # =========================
        self.declare_parameter('joint_topic', '/tiltrotor/joint_states')
        self.declare_parameter('udp_bind_ip', '0.0.0.0')
        self.declare_parameter('udp_port', 5006)

        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('print_rate_hz', 2.0)
        self.declare_parameter('target_timeout_sec', 0.5)

        self.joint_topic = self.get_parameter('joint_topic').value
        self.udp_bind_ip = self.get_parameter('udp_bind_ip').value
        self.udp_port = int(self.get_parameter('udp_port').value)

        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.print_rate_hz = float(self.get_parameter('print_rate_hz').value)
        self.target_timeout_sec = float(self.get_parameter('target_timeout_sec').value)

        # =========================
        # Shared data
        # =========================
        self.lock = Lock()

        # UDP data
        self.x_diff = 0.0
        self.y_diff = 0.0
        self.detection_flag = False
        self.has_udp_data = False
        self.last_udp_time = 0.0

        # JointState data
        self.yaw_rad = 0.0
        self.pitch_rad = 0.0
        self.yaw_vel = 0.0
        self.pitch_vel = 0.0
        self.has_joint_state = False

        self.warned_missing_joint = False
        self.running = True

        # =========================
        # ROS subscriber
        # =========================
        self.joint_sub = self.create_subscription(
            JointState,
            self.joint_topic,
            self.joint_state_callback,
            10
        )

        # =========================
        # ROS publishers for tracking controller
        # =========================
        self.x_diff_pub = self.create_publisher(Float64, '/gimbal/x_diff', 10)
        self.y_diff_pub = self.create_publisher(Float64, '/gimbal/y_diff', 10)
        self.detected_pub = self.create_publisher(Bool, '/gimbal/is_detected', 10)

        self.current_yaw_pub = self.create_publisher(Float64, '/gimbal/current_yaw', 10)
        self.current_pitch_pub = self.create_publisher(Float64, '/gimbal/current_pitch', 10)

        self.current_yaw_vel_pub = self.create_publisher(Float64, '/gimbal/current_yaw_vel', 10)
        self.current_pitch_vel_pub = self.create_publisher(Float64, '/gimbal/current_pitch_vel', 10)

        # =========================
        # UDP receiver
        # =========================
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.bind((self.udp_bind_ip, self.udp_port))
        self.udp_sock.settimeout(0.5)

        self.udp_thread = threading.Thread(
            target=self.udp_receive_loop,
            daemon=True
        )
        self.udp_thread.start()

        # =========================
        # Timers
        # =========================
        publish_period = 1.0 / self.publish_rate_hz
        self.publish_timer = self.create_timer(publish_period, self.publish_state)

        print_period = 1.0 / self.print_rate_hz
        self.print_timer = self.create_timer(print_period, self.print_state)

        self.get_logger().info('Gimbal UDP + JointState monitor started')
        self.get_logger().info(f'Subscribing joint topic: {self.joint_topic}')
        self.get_logger().info(f'Listening UDP: {self.udp_bind_ip}:{self.udp_port}')
        self.get_logger().info('Publishing tracking inputs:')
        self.get_logger().info('  /gimbal/x_diff')
        self.get_logger().info('  /gimbal/y_diff')
        self.get_logger().info('  /gimbal/is_detected')
        self.get_logger().info('  /gimbal/current_yaw')
        self.get_logger().info('  /gimbal/current_pitch')
        self.get_logger().info(
            'Expected UDP JSON: {"xDiff": 12.3, "yDiff": -5.2, "detection_flag": true}'
        )

    # =====================================================
    # JointState callback
    # =====================================================
    def joint_state_callback(self, msg: JointState):
        try:
            yaw_index = msg.name.index('gimbal_yaw_joint')
            pitch_index = msg.name.index('gimbal_pitch_joint')
        except ValueError:
            if not self.warned_missing_joint:
                self.get_logger().warn(
                    'gimbal_yaw_joint or gimbal_pitch_joint not found in JointState'
                )
                self.warned_missing_joint = True
            return

        if yaw_index >= len(msg.position) or pitch_index >= len(msg.position):
            self.get_logger().warn('JointState position array is too short')
            return

        yaw_rad = msg.position[yaw_index]
        pitch_rad = msg.position[pitch_index]

        yaw_vel = 0.0
        pitch_vel = 0.0

        if yaw_index < len(msg.velocity):
            yaw_vel = msg.velocity[yaw_index]

        if pitch_index < len(msg.velocity):
            pitch_vel = msg.velocity[pitch_index]

        with self.lock:
            self.yaw_rad = float(yaw_rad)
            self.pitch_rad = float(pitch_rad)
            self.yaw_vel = float(yaw_vel)
            self.pitch_vel = float(pitch_vel)
            self.has_joint_state = True

    # =====================================================
    # UDP receive loop
    # =====================================================
    def udp_receive_loop(self):
        self.get_logger().info('UDP receive thread started')

        while self.running:
            try:
                data, addr = self.udp_sock.recvfrom(1024)
                text = data.decode('utf-8').strip()

                recv_data = json.loads(text)

                x_diff = float(recv_data.get('xDiff', 0.0))
                y_diff = float(recv_data.get('yDiff', 0.0))

                # Jetson에서 보내는 detection_flag 사용
                detection_flag = parse_bool(recv_data.get('detection_flag', False))

                with self.lock:
                    self.x_diff = x_diff
                    self.y_diff = y_diff
                    self.detection_flag = detection_flag
                    self.has_udp_data = True
                    self.last_udp_time = time.time()

            except socket.timeout:
                continue

            except json.JSONDecodeError:
                self.get_logger().warn('Invalid UDP JSON received')

            except Exception as e:
                if self.running:
                    self.get_logger().error(f'UDP receive error: {e}')

    # =====================================================
    # Publish state to tracking controller
    # =====================================================
    def publish_state(self):
        now = time.time()

        with self.lock:
            x_diff = self.x_diff
            y_diff = self.y_diff
            detection_flag = self.detection_flag
            last_udp_time = self.last_udp_time

            yaw_rad = self.yaw_rad
            pitch_rad = self.pitch_rad
            yaw_vel = self.yaw_vel
            pitch_vel = self.pitch_vel

            has_udp_data = self.has_udp_data
            has_joint_state = self.has_joint_state

        # 핵심:
        # Jetson의 detection_flag가 True이고,
        # UDP 데이터가 최근 target_timeout_sec 안에 들어왔을 때만 detected=True
        is_fresh = has_udp_data and ((now - last_udp_time) <= self.target_timeout_sec)
        is_detected = bool(detection_flag and is_fresh)

        # xDiff / yDiff / detection flag publish
        x_msg = Float64()
        y_msg = Float64()
        detected_msg = Bool()

        x_msg.data = float(x_diff)
        y_msg.data = float(y_diff)
        detected_msg.data = bool(is_detected)

        self.x_diff_pub.publish(x_msg)
        self.y_diff_pub.publish(y_msg)
        self.detected_pub.publish(detected_msg)

        # 현재 짐벌 각도 publish
        if has_joint_state:
            yaw_msg = Float64()
            pitch_msg = Float64()
            yaw_vel_msg = Float64()
            pitch_vel_msg = Float64()

            yaw_msg.data = float(yaw_rad)
            pitch_msg.data = float(pitch_rad)
            yaw_vel_msg.data = float(yaw_vel)
            pitch_vel_msg.data = float(pitch_vel)

            self.current_yaw_pub.publish(yaw_msg)
            self.current_pitch_pub.publish(pitch_msg)
            self.current_yaw_vel_pub.publish(yaw_vel_msg)
            self.current_pitch_vel_pub.publish(pitch_vel_msg)

    # =====================================================
    # Print state
    # =====================================================
    def print_state(self):
        now = time.time()

        with self.lock:
            x_diff = self.x_diff
            y_diff = self.y_diff
            detection_flag = self.detection_flag
            has_udp_data = self.has_udp_data
            last_udp_time = self.last_udp_time

            yaw_rad = self.yaw_rad
            pitch_rad = self.pitch_rad
            yaw_vel = self.yaw_vel
            pitch_vel = self.pitch_vel
            has_joint_state = self.has_joint_state

        is_fresh = has_udp_data and ((now - last_udp_time) <= self.target_timeout_sec)
        is_detected = bool(detection_flag and is_fresh)

        if not has_joint_state and not has_udp_data:
            self.get_logger().info('Waiting for joint_states and UDP xDiff/yDiff/detection_flag...')
            return

        if not has_joint_state:
            self.get_logger().info('Waiting for /tiltrotor/joint_states...')
            return

        if not has_udp_data:
            self.get_logger().info('Waiting for UDP xDiff/yDiff/detection_flag...')
            return

        yaw_deg = math.degrees(yaw_rad)
        pitch_deg = math.degrees(pitch_rad)

        self.get_logger().info(
            f'detected_flag: {detection_flag}, '
            f'fresh: {is_fresh}, '
            f'published_detected: {is_detected} | '
            f'xDiff: {x_diff:.3f}, yDiff: {y_diff:.3f} | '
            f'yaw: {yaw_rad:.4f} rad ({yaw_deg:.2f} deg), '
            f'pitch: {pitch_rad:.4f} rad ({pitch_deg:.2f} deg), '
            f'yaw_vel: {yaw_vel:.4f} rad/s, '
            f'pitch_vel: {pitch_vel:.4f} rad/s'
        )

    # =====================================================
    # Clean shutdown
    # =====================================================
    def destroy_node(self):
        self.running = False

        try:
            self.udp_sock.close()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = GimbalUdpJointMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()