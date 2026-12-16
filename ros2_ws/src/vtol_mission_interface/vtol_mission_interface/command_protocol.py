"""Fixed Float64MultiArray wire protocol. Python indices are zero based.

No ID allocation/history: callers own increasing new IDs across relay restarts.
"""
from enum import IntEnum
import math
from numbers import Real

COMMAND_LENGTH = 10
MAX_REQUEST_ID = 4294967295
INPUT_TOPIC = '/tiltrotor/mission/command_input'
OUTPUT_TOPIC = '/tiltrotor/mission/command'


class CommandIndex(IntEnum):
    REQUEST_ID = 0
    MODE_REQUEST = 1
    POS_N = 2
    POS_E = 3
    POS_D = 4
    YAW_SP = 5
    AIRSPEED_SP = 6
    ALTITUDE_SP = 7
    L1_DIST = 8
    L1_ETA = 9


class ModeRequest(IntEnum):
    NONE = 0
    ENGINE_START = 1
    ENGINE_STOP = 2
    FLIGHT_START = 3
    FLIGHT_STOP = 4
    REQUEST_FW = 5
    REQUEST_MC = 6
    CANCEL_PENDING = 7


def validate_command(values):
    """Return a validated float list, or raise ValueError. Never clamp values."""
    try:
        data = list(values)
    except TypeError as exc:
        raise ValueError('command must be an iterable of 10 real numbers') from exc
    if len(data) != COMMAND_LENGTH:
        raise ValueError(f'expected 10 values, got {len(data)}')
    result = []
    for index, value in enumerate(data):
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError(f'index {index} must be a real number (not bool)')
        try:
            number = float(value)
        except (ValueError, OverflowError) as exc:
            raise ValueError(f'index {index} is not representable as Float64') from exc
        if not math.isfinite(number):
            raise ValueError(f'index {index} must be finite')
        result.append(number)
    request_id, mode = result[:2]
    if not request_id.is_integer() or not 0 <= request_id <= MAX_REQUEST_ID:
        raise ValueError('request_id must be an integer in 0..4294967295')
    if not mode.is_integer() or not 0 <= mode <= 7:
        raise ValueError('mode_request must be an integer in 0..7')
    if (mode == ModeRequest.NONE) != (request_id == 0):
        raise ValueError('NONE requires ID 0; non-NONE requires a positive ID')
    return result


def build_command(request_id, mode_request, north_m, east_m, down_m,
                  yaw_rad, airspeed_mps, altitude_m, l1_distance_m, l1_eta_rad):
    """Build the 10-field NED command array without changing setpoints."""
    return validate_command([request_id, mode_request, north_m, east_m, down_m,
                             yaw_rad, airspeed_mps, altitude_m,
                             l1_distance_m, l1_eta_rad])


def build_message(*args, **kwargs):
    """Build a ROS message; importing the array helpers does not require ROS."""
    from std_msgs.msg import Float64MultiArray
    return Float64MultiArray(data=build_command(*args, **kwargs))
