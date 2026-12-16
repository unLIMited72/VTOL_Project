#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Bool
from sensor_msgs.msg import Imu
import math


class GimbalTrackingController(Node):
    def __init__(self):
        super().__init__('gimbal_tracking_controller')

        # =================================================
        # Original UDP_Control_Thread constants
        # =================================================
        self.DEADBAND_PIXEL = 10.0
        self.RADIAN_PER_PIXEL = 1.57 / 640.0

        # /cmd_yaw, /cmd_pitch publish rate
        self.control_rate_hz = 1000.0

        # normal position: yaw 0 rad, pitch 0.52 rad, roll 0 rad
        self.neutral_yaw = 0.0
        self.neutral_pitch = 0.52
        self.neutral_roll = 0.0

        # gimbal command limit
        self.yaw_min = -1.0
        self.yaw_max = 1.0
        self.pitch_min = 0.0
        self.pitch_max = 1.22
        self.roll_min = -0.78
        self.roll_max = 0.78

        # =================================================
        # State variables
        # =================================================
        self.x_diff = 0.0
        self.y_diff = 0.0
        self.is_detected = False

        self.current_yaw_angle = 0.0
        self.current_pitch_angle = 0.52
        self.current_roll_angle = 0.0
        self.body_quat = (0.0, 0.0, 0.0, 1.0)
        self.has_imu = False
        self.target_lock = False

        self.LOST_HOLD_SEC = 0.5
        self.last_detected_time = None
        self.last_cmd_yaw = self.neutral_yaw
        self.last_cmd_pitch = self.neutral_pitch
        self.last_cmd_roll = self.neutral_roll
        self.MSG_TIMEOUT_SEC = 0.5
        self.last_msg_time = None

        # 로그는 너무 자주 찍지 않기 위한 카운터
        self.loop_count = 0
        self.debug_print_interval = int(self.control_rate_hz / 10.0)  # 10 Hz 정도 출력

        # =================================================
        # ROS subscribers
        # gimbal_udp_joint_monitor가 publish하는 값
        # =================================================
        self.create_subscription(
            Float64,
            '/gimbal/x_diff',
            self.x_diff_callback,
            10
        )

        self.create_subscription(
            Float64,
            '/gimbal/y_diff',
            self.y_diff_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/gimbal/is_detected',
            self.detected_callback,
            10
        )

        self.create_subscription(
            Float64,
            '/gimbal/current_yaw',
            self.current_yaw_callback,
            10
        )

        self.create_subscription(
            Float64,
            '/gimbal/current_pitch',
            self.current_pitch_callback,
            10
        )

        self.create_subscription(
            Imu,
            '/tiltrotor/imu',
            self.imu_callback,
            10
        )

        # =================================================
        # ROS publishers
        # Gazebo JointPositionController로 들어갈 명령
        # =================================================
        self.yaw_cmd_pub = self.create_publisher(Float64, '/cmd_yaw', 10)
        self.pitch_cmd_pub = self.create_publisher(Float64, '/cmd_pitch', 10)
        self.roll_cmd_pub = self.create_publisher(Float64, '/cmd_roll', 10)
        self.lock_pub = self.create_publisher(Bool, '/gimbal/target_lock', 10)

        # =================================================
        # Initial command publish
        # flag false 상태와 동일하게 neutral command publish
        # =================================================
        self.publish_command(self.neutral_yaw, self.neutral_pitch, self.neutral_roll, False)

        # =================================================
        # Control loop timer
        # =================================================
        timer_period = 1.0 / self.control_rate_hz
        self.timer = self.create_timer(timer_period, self.control_loop)

        self.get_logger().info('@@ gimbal_tracking_controller started @@')
        self.get_logger().info('Mode: flag based gimbal tracking controller')
        self.get_logger().info('flag=True  -> apply xDiff/yDiff')
        self.get_logger().info('flag=False -> yaw=0.0, pitch=0.52 fixed')
        self.get_logger().info(f'DEADBAND_PIXEL: {self.DEADBAND_PIXEL}')
        self.get_logger().info(f'RADIAN_PER_PIXEL: {self.RADIAN_PER_PIXEL}')
        self.get_logger().info(f'control_rate_hz: {self.control_rate_hz}')
        self.get_logger().info(f'neutral yaw/pitch: {self.neutral_yaw}, {self.neutral_pitch}')
        self.get_logger().info(f'yaw limit: {self.yaw_min} ~ {self.yaw_max}')
        self.get_logger().info(f'pitch limit: {self.pitch_min} ~ {self.pitch_max}')
        self.get_logger().info(f'roll limit: {self.roll_min} ~ {self.roll_max}')
    # =====================================================
    # Subscriber callbacks
    # =====================================================
    def x_diff_callback(self, msg):
        self.x_diff = float(msg.data)

    def y_diff_callback(self, msg):
        self.y_diff = float(msg.data)

    def detected_callback(self, msg):
        self.is_detected = bool(msg.data)
        self.last_msg_time = self.now_sec()
        if self.is_detected:
            self.last_detected_time = self.now_sec()

    def current_yaw_callback(self, msg):
        self.current_yaw_angle = float(msg.data)

    def current_pitch_callback(self, msg):
        self.current_pitch_angle = float(msg.data)

    def current_roll_callback(self, msg):
        self.current_roll_angle = float(msg.data)

    def imu_callback(self, msg):
        q = msg.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)

        # orientation_covariance[0] == -1 이면 orientation 미제공 (REP-145)
        if norm < 1e-6 or msg.orientation_covariance[0] == -1.0:
            return

        self.body_quat = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
        self.has_imu = True


    # =====================================================
    # Utility
    # =====================================================
    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9
    
    @staticmethod
    def clamp(value, min_value, max_value):
        return max(min_value, min(max_value, value))
    
    @staticmethod
    def quat_to_rotmat(q):
        x, y, z, w = q
        return [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    
    @staticmethod
    def euler_zyx_to_rotmat(yaw, pitch, roll):
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)
        return [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]

    def stabilized_neutral(self):
        # R_body: world -> base_link
        R_b = self.quat_to_rotmat(self.body_quat)
        body_yaw = math.atan2(R_b[1][0], R_b[0][0])

        # 원하는 카메라 자세 (world 기준): 기수 방향 + neutral pitch, 수평 유지
        R_des = self.euler_zyx_to_rotmat(
            body_yaw + self.neutral_yaw, self.neutral_pitch, self.neutral_roll)

        # R_rel = R_bᵀ · R_des  (base_link 기준 카메라 자세)
        R = [[sum(R_b[k][i] * R_des[k][j] for k in range(3)) for j in range(3)]
             for i in range(3)]

        # 짐벌 yaw(z) -> pitch(y) -> roll(x) 순서 = ZYX 분해
        yaw = math.atan2(R[1][0], R[0][0])
        pitch = math.asin(self.clamp(-R[2][0], -1.0, 1.0))
        roll = math.atan2(R[2][1], R[2][2])
        return yaw, pitch, roll
    
    def publish_command(self, yaw, pitch, roll,lock):
        yaw_msg = Float64()
        pitch_msg = Float64()
        roll_msg = Float64()
        lock_msg = Bool()

        yaw_msg.data = float(round(yaw, 4))
        pitch_msg.data = float(round(pitch, 4))
        roll_msg.data = float(round(roll, 4))
        lock_msg.data = bool(lock)

        self.yaw_cmd_pub.publish(yaw_msg)
        self.pitch_cmd_pub.publish(pitch_msg)
        self.roll_cmd_pub.publish(roll_msg)
        self.lock_pub.publish(lock_msg)

    # =====================================================
    # Main control loop
    # =====================================================
    def control_loop(self):
        self.loop_count += 1

        now = self.now_sec()
        if self.last_msg_time is None or now - self.last_msg_time > self.MSG_TIMEOUT_SEC:
            self.is_detected = False

        holding = (
            not self.is_detected
            and self.last_detected_time is not None
            and (now - self.last_detected_time) < self.LOST_HOLD_SEC
        )

        # =================================================
        # Case 1: detection_flag == True
        # xDiff / yDiff를 실제 짐벌 명령 계산에 사용
        # =================================================
        if self.is_detected:
            dx = self.x_diff
            dy = self.y_diff

            # Deadband
            if abs(dx) < self.DEADBAND_PIXEL:
                dx = 0.0

            if abs(dy) < self.DEADBAND_PIXEL:
                dy = 0.0

            # 기존 UDP_Control_Thread 방식 유지
            # 주의: dx 또는 dy 중 하나라도 0이면 lock=True
            self.target_lock = (dx == 0.0 and dy == 0.0)


            # Pixel error -> angle correction
            error_yaw = dx * self.RADIAN_PER_PIXEL * -0.2
            error_pitch = dy * self.RADIAN_PER_PIXEL * 0.2

            # 현재 짐벌 각도 기준으로 다음 목표각 계산
            next_yaw = self.current_yaw_angle + error_yaw
            next_pitch = self.current_pitch_angle + error_pitch
            next_roll = self.neutral_roll  # roll은 현재 각도 유지

        # =================================================
        # Case 2: detection_flag == False
        # xDiff / yDiff를 완전히 무시하고 neutral position 고정
        # =================================================
        elif holding:
            dx = dy = 0.0
            error_yaw = error_pitch = 0.0
            next_yaw = self.last_cmd_yaw
            next_pitch = self.last_cmd_pitch
            next_roll = self.last_cmd_roll
            self.target_lock = False

        else:
            dx = 0.0
            dy = 0.0
            error_yaw = 0.0
            error_pitch = 0.0
            if self.has_imu:
                next_yaw, next_pitch, next_roll = self.stabilized_neutral()
            else:
                next_yaw = self.neutral_yaw
                next_pitch = self.neutral_pitch
                next_roll = self.neutral_roll   
            self.target_lock = False

        # =================================================
        # Saturation
        # =================================================
        next_yaw = self.clamp(next_yaw, self.yaw_min, self.yaw_max)
        next_pitch = self.clamp(next_pitch, self.pitch_min, self.pitch_max)
        next_roll = self.clamp(next_roll, self.roll_min, self.roll_max)

        self.last_cmd_yaw = next_yaw
        self.last_cmd_pitch = next_pitch
        self.last_cmd_roll = next_roll

        # =================================================
        # Publish command
        # =================================================
        self.publish_command(next_yaw, next_pitch, next_roll, self.target_lock)

        # =================================================
        # Debug print
        # 제어는 400Hz로 해도 로그는 약 10Hz로만 출력
        # =================================================
        if self.loop_count % self.debug_print_interval == 0:
            self.get_logger().info(
                f'flag={self.is_detected}, '
                f'dx={dx:.1f}, dy={dy:.1f}, '
                f'error_yaw={error_yaw:.4f}, error_pitch={error_pitch:.4f}, '
                f'current_yaw={self.current_yaw_angle:.4f}, '
                f'current_pitch={self.current_pitch_angle:.4f}, '
                f'cmd_yaw={float(round(next_yaw, 4)):.4f}, '
                f'cmd_pitch={float(round(next_pitch, 4)):.4f}, '
                f'cmd_roll={float(round(next_roll, 4)):.4f}, '
                f'lock={self.target_lock}'
            )


def main(args=None):
    rclpy.init(args=args)

    node = GimbalTrackingController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()