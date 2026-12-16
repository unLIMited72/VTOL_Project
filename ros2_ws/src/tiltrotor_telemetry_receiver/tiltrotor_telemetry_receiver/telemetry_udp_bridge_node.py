import json
import socket

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray


class TelemetryUdpBridgeNode(Node):
    """
    ROS 2 Float64MultiArray telemetry receiver
    -> JSON compact format
    -> UDP send to GCS backend

    Input topic data index map:

        data[0]  = simTime
        data[1]  = latitude
        data[2]  = longitude
        data[3]  = altitude
        data[4]  = relative_altitude
        data[5]  = Va
        data[6]  = heading_deg_360
        data[7]  = arm_flags
        data[8]  = flight_enable
        data[9]  = V_pack
        data[10] = SOC_pack
        data[11] = vehicle_status_code

    vehicle_status_code map:

        0 = DISARMED
        1 = ARMED
        2 = MC_MODE_FLYING
        3 = FW_MODE_FLYING
        4 = TRANSITION
        5 = BACKTRANSITION
        6 = INVALID_STATE
    """

    def __init__(self):
        super().__init__('telemetry_udp_bridge_node')

        # ---------------------------------------------------------
        # ROS parameters
        # ---------------------------------------------------------
        self.declare_parameter('topic_name', '/tiltrotor/telemetry_to_gms')
        self.declare_parameter('udp_host', '127.0.0.1')
        self.declare_parameter('udp_port', 14550)
        self.declare_parameter('send_hz', 20.0)
        self.declare_parameter('print_debug', False)

        # Node 내부 drone ID
        # Simulink topic에서 받지 않고 ROS 2 parameter로 관리
        self.declare_parameter('drone_id', 1)

        self.topic_name = self.get_parameter('topic_name').value
        self.udp_host = self.get_parameter('udp_host').value
        self.udp_port = int(self.get_parameter('udp_port').value)
        self.send_hz = float(self.get_parameter('send_hz').value)
        self.print_debug = bool(self.get_parameter('print_debug').value)
        self.drone_id = int(self.get_parameter('drone_id').value)

        if self.drone_id < 0:
            self.get_logger().warn('drone_id must be unsigned. Set to 0.')
            self.drone_id = 0

        if self.drone_id > 0xFFFFFFFF:
            self.get_logger().warn('drone_id exceeds uint32 range. Clamped to 4294967295.')
            self.drone_id = 0xFFFFFFFF

        if self.send_hz <= 0.0:
            self.get_logger().warn('send_hz must be positive. Set to 20.0 Hz.')
            self.send_hz = 20.0

        # ---------------------------------------------------------
        # UDP socket
        # ---------------------------------------------------------
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Latest JSON payload
        self.latest_payload = None

        # ---------------------------------------------------------
        # ROS 2 subscriber
        # ---------------------------------------------------------
        self.sub = self.create_subscription(
            Float64MultiArray,
            self.topic_name,
            self.telemetry_callback,
            10
        )

        # ---------------------------------------------------------
        # UDP send timer
        # ---------------------------------------------------------
        timer_period = 1.0 / self.send_hz
        self.timer = self.create_timer(timer_period, self.send_latest_payload)

        self.get_logger().info(f'Subscribing telemetry topic: {self.topic_name}')
        self.get_logger().info(
            f'UDP target: {self.udp_host}:{self.udp_port}, send_hz={self.send_hz:.1f}'
        )

    def telemetry_callback(self, msg: Float64MultiArray):
        data = msg.data

        # vehicle_status_code까지 포함해서 최소 12개 필요
        if len(data) < 12:
            self.get_logger().warn(f'Telemetry length too short: {len(data)}')
            return

        # ---------------------------------------------------------
        # Parse Float64MultiArray
        # ---------------------------------------------------------
        simtime = float(data[0])

        lat = float(data[1])
        lon = float(data[2])
        alt = float(data[3])

        # Simulink에서 들어온 relative_altitude 부호 반전
        # 예: -30.33 -> +30.33
        relative_altitude = -float(data[4])

        va = float(data[5])
        heading = float(data[6])

        arm_flags = int(round(data[7]))
        flight_enable = bool(int(round(data[8])))

        voltage = float(data[9])
        soc = float(data[10])

        # ---------------------------------------------------------
        # Vehicle status
        # ---------------------------------------------------------
        vehicle_status_code = int(round(data[11]))
        vehicle_status = self.decode_vehicle_status_code(vehicle_status_code)

        # ---------------------------------------------------------
        # JSON payload
        # ---------------------------------------------------------
        # payload 구조는 기존과 동일하게 유지한다.
        # vehicle_status 값만 Simulink에서 받은 code 기반 문자열로 변경한다.
        # ---------------------------------------------------------
        payload = {
            'simtime': simtime,
            'drone_id': self.drone_id,
            'lla': [lat, lon, alt],
            'relative_altitude': relative_altitude,
            'va': va,
            'heading': heading,
            'battery': {
                'soc': soc,
                'voltage': voltage
            },
            'vehicle_status': vehicle_status
        }

        self.latest_payload = payload

        if self.print_debug:
            self.get_logger().info(
                f'status_code={vehicle_status_code}, vehicle_status={vehicle_status}'
            )

    def decode_vehicle_status_code(self, status_code: int) -> str:
        """
        Simulink에서 생성한 vehicle_status_code를
        GMS로 보낼 문자열 vehicle_status로 변환한다.

        Code map:
            0 -> DISARMED
            1 -> ARMED
            2 -> MC_MODE_FLYING
            3 -> FW_MODE_FLYING
            4 -> TRANSITION
            5 -> BACKTRANSITION
            6 -> INVALID_STATE
        """

        status_map = {
            0: 'DISARMED',
            1: 'ARMED',
            2: 'MC_MODE_FLYING',
            3: 'FW_MODE_FLYING',
            4: 'TRANSITION',
            5: 'BACKTRANSITION',
            6: 'INVALID_STATE'
        }

        if status_code not in status_map:
            self.get_logger().warn(
                f'Unknown vehicle_status_code: {status_code}. Set to INVALID_STATE.'
            )
            return 'INVALID_STATE'

        return status_map[status_code]

    def send_latest_payload(self):
        if self.latest_payload is None:
            return

        try:
            # compact JSON:
            # 공백 제거해서 UDP packet 크기를 줄임
            json_str = json.dumps(
                self.latest_payload,
                separators=(',', ':')
            )

            # 실제 UDP로 나가는 것은 UTF-8 bytes
            packet = json_str.encode('utf-8')

            self.sock.sendto(
                packet,
                (self.udp_host, self.udp_port)
            )

            if self.print_debug:
                self.get_logger().info(json_str)

        except OSError as e:
            self.get_logger().error(f'UDP send failed: {e}')

    def destroy_node(self):
        try:
            self.sock.close()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = TelemetryUdpBridgeNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info(
            'Keyboard interrupt received. Shutting down UDP bridge...'
        )

    except ExternalShutdownException:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()