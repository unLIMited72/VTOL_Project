"""One valid input callback produces exactly one output publish call."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Float64MultiArray

from .command_protocol import INPUT_TOPIC, OUTPUT_TOPIC, validate_command


def command_qos():
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


class MissionCommandInterfaceNode(Node):
    def __init__(self, **kwargs):
        super().__init__('mission_command_interface_node', **kwargs)
        self.output = self.create_publisher(Float64MultiArray, OUTPUT_TOPIC, command_qos())
        self.input = self.create_subscription(
            Float64MultiArray, INPUT_TOPIC, self.on_command, command_qos())

    def on_command(self, message):
        try:
            validate_command(message.data)
        except ValueError as exc:
            self.get_logger().error(f'Rejected mission command: {exc}')
            return
        # Preserve the entire valid message, including data and layout.
        self.output.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = MissionCommandInterfaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
