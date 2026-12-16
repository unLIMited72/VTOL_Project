"""Receive-only V7 telemetry adapter with monotonic freshness diagnostics."""
import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
import math

MODES = {0: 'EngineOff', 1: 'Idle', 2: 'MCMode', 3: 'FWTransition',
         4: 'FWMode', 5: 'MCTransition'}
FORWARD = {0: 'Idle', 1: 'AccelHold', 2: 'TiltSweep', 3: 'AbortReturn',
           4: 'Complete', 5: 'AbortComplete'}
BACK = {0: 'Idle', 1: 'DecelHold', 2: 'TiltSweep', 3: 'MotorBlend', 4: 'Complete'}
STATUS = {0: 0, 1: 1, 2: 2, 3: 4, 4: 3, 5: 5}
STATUS_NAMES = {0: 'DISARMED', 1: 'ARMED', 2: 'MC_MODE_FLYING',
                3: 'FW_MODE_FLYING', 4: 'TRANSITION', 5: 'BACKTRANSITION'}

def decode(values):
    """Validate exactly 27 wire values and build documented output contracts."""
    if len(values) != 27:
        raise ValueError(f'expected V7 length 27, received {len(values)}')
    d = [float(x) for x in values]
    if not all(math.isfinite(x) for x in d):
        raise ValueError('non-finite input')
    for i, choices in ((23, {0, 1}), (24, MODES), (25, FORWARD), (26, BACK)):
        if d[i] != int(d[i]) or int(d[i]) not in choices:
            raise ValueError(f'invalid enum/flag at index {i}: {d[i]}')
    if not (-90 <= d[4] <= 90 and -180 <= d[5] <= 180):
        raise ValueError('invalid latitude/longitude')
    if not (0 <= d[19] <= 1 and 0 <= d[20] <= 1):
        raise ValueError('SOC outside [0,1]')
    mode, fw, back = map(int, d[24:27])
    t, nan = d[0], float('nan')
    heading = d[16] % 360
    # Wire tilt values are radians: direct JointState position, no conversion
    # before the builder, despite its *_deg argument names and port annotation.
    fl, fr = math.degrees(d[17]), math.degrees(d[18])
    return {
        'navigation': [t] + d[1:7] + [d[10], d[11], (heading+180)%360-180,
                                    heading, math.radians(heading)],
        'velocity': [t] + d[7:10] + [nan]*3 + [d[10], d[12]],
        'attitude': [t] + [nan]*3 + d[13:16] + [nan]*4,
        'actuator': [t, fr, fl] + [nan]*4,
        'battery': [t, d[19], 1-d[19], d[22], d[21]],
        # Slots 3,6,7 are unavailable legacy semantics. The V7 GCS adapter
        # accepts NaN flag_mode; raw V7 enum is on the explicit v7 topic.
        'mode': [t, float(mode == 3), float(fw), nan,
                 float(mode == 5), float(back), nan, nan, float(STATUS[mode])],
        'status': STATUS_NAMES[STATUS[mode]],
        'v7': d,
        'labels': {'flight_mode': MODES[mode], 'forward_phase': FORWARD[fw],
                   'back_phase': BACK[back]},
    }


class TelemetryGateway(Node):
    def __init__(self):
        super().__init__('telemetry_gateway')
        self.declare_parameter('input_topic', '/tiltrotor/telemetry_to_missionComputer')
        self.declare_parameter('stale_timeout_s', 2.0)
        self.valid = self.invalid = 0
        self.last_valid = None
        self.last_error = ''
        self.last_state = None
        self.outputs = {k: self.create_publisher(Float64MultiArray,
            '/tiltrotor/state/' + k, 10) for k in
            ('navigation', 'velocity', 'attitude', 'actuator', 'battery', 'mode')}
        self.raw = self.create_publisher(Float64MultiArray, '/tiltrotor/v7/vehicle_state', 10)
        self.status = self.create_publisher(String, '/tiltrotor/state/vehicle_status', 10)
        self.health = self.create_publisher(String, '/tiltrotor/v7/gateway_health', 10)
        self.labels = self.create_publisher(String, '/tiltrotor/v7/mode_labels', 10)
        self.sub = self.create_subscription(Float64MultiArray,
            self.get_parameter('input_topic').value, self.receive, 10)
        self.create_timer(1.0, self.report_health)
        self.get_logger().info('V7 gateway ready; awaiting a valid 27-field packet')

    def receive(self, msg):
        try:
            result = decode(msg.data)
        except (ValueError, TypeError, OverflowError) as exc:
            self.invalid += 1
            self.last_error = str(exc)
            if self.invalid == 1 or self.invalid % 100 == 0:
                self.get_logger().warning(self.last_error)
            return
        self.valid += 1
        self.last_valid = time.monotonic()
        for key, publisher in self.outputs.items():
            publisher.publish(Float64MultiArray(data=result[key]))
        self.raw.publish(Float64MultiArray(data=result['v7']))
        self.status.publish(String(data=result['status']))
        self.labels.publish(String(data=json.dumps(result['labels'])))
        if self.valid == 1:
            self.get_logger().info('First valid V7 packet received and published')

    def report_health(self):
        age = None if self.last_valid is None else time.monotonic()-self.last_valid
        state = 'WAITING' if age is None else (
            'VALID' if age < self.get_parameter('stale_timeout_s').value else 'STALE')
        self.health.publish(String(data=json.dumps(dict(state=state, age_s=age,
            valid_packets=self.valid, invalid_packets=self.invalid, last_error=self.last_error))))
        if state != self.last_state:
            self.get_logger().info('Telemetry health: ' + state)
            self.last_state = state

def main(args=None):
    rclpy.init(args=args)
    node = TelemetryGateway()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
