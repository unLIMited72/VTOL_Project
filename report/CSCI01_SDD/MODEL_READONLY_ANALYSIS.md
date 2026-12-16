# Simulink 읽기 전용 분석 근거

원본 main.slx/param.sldd ZIP/XML을 메모리에서 해석했다. MATLAB 로드/실행/저장 없음. 이 파일은 SDD의 코드·블록 근거 부록이며 제어 소스를 재작성한 실행 프로그램이 아니다.

- main SHA256 `8a4f6ff7b784572f2a928257de9e316d44c0473b3ea3d7082a1f86e538751531`
- dictionary SHA256 `434b724cc6024f551b0f502222ff252312074616b092faefa1da2c035ce0f6bc`

## chart_32: main/Estimator/Magnetometer/MATLAB Function

ZIP member: `simulink/stateflow/chart_32.xml`

```matlab
function [heading_deg_180, heading_deg_360, heading_rad, mx_h, my_h, mag_norm] = MagHeading_TiltComp(pitch, roll, mx, my, mz)
%#codegen
%
% Inputs:
%   roll  : roll angle [rad]
%   pitch : pitch angle [rad]
%   mx    : converted magnetic x, mx = mag_x
%   my    : converted magnetic y, my = -mag_y
%   mz    : converted magnetic z, mz = -mag_z
%
% Outputs:
%   heading_deg_180 : heading [deg], range [-180, 180]
%   heading_deg_360 : heading [deg], range [0, 360)
%   heading_rad     : heading [rad], range [-pi, pi]
%   mx_h            : tilt-compensated horizontal magnetic x
%   my_h            : tilt-compensated horizontal magnetic y
%   mag_norm        : scaled magnetic field norm

% ---------------------------------------------------------
% 0. Heading correction settings
% ---------------------------------------------------------
% Magnetic declination correction:
%   true_heading = magnetic_heading + magnetic_declination
%
% Convention:
%   East declination  : positive
%   West declination  : negative
%
% 우선 테스트용 값이다.
% 실제 위치/시뮬레이션 자기장 기준에 따라 -9 또는 +9로 테스트한다.
MAG_DECLINATION_DEG = 0.0;

% Sensor / model fixed offset.
% 자기편각 외에 센서 장착 방향, 모델 nose 방향 차이가 있으면 여기에 넣는다.
% 처음에는 0으로 두고 테스트한다.
HEADING_INSTALL_OFFSET_DEG = 7.708;

MAG_DECLINATION_RAD = MAG_DECLINATION_DEG * pi / 180.0;
HEADING_INSTALL_OFFSET_RAD = HEADING_INSTALL_OFFSET_DEG * pi / 180.0;

% ---------------------------------------------------------
% 1. Scale factor
% ---------------------------------------------------------
SCALE = 100.0;

mx_s = SCALE * mx;
my_s = SCALE * my;
mz_s = SCALE * mz;

% ---------------------------------------------------------
% 2. Magnetic vector norm
% ---------------------------------------------------------
mag_norm = sqrt(mx_s*mx_s + my_s*my_s + mz_s*mz_s);

if mag_norm < 1.0e-9
    heading_rad = 0.0;
    heading_deg_180 = 0.0;
    heading_deg_360 = 0.0;
    mx_h = 0.0;
    my_h = 0.0;
    return;
end

% ---------------------------------------------------------
% 3. Roll / Pitch
% ---------------------------------------------------------
cr = cos(roll);
sr = sin(roll);

cp = cos(pitch);
sp = sin(pitch);

% ---------------------------------------------------------
% 4. Tilt compensation
% ---------------------------------------------------------
mx_h = mx_s*cp + my_s*sr*sp + mz_s*cr*sp;
my_h = my_s*cr - mz_s*sr;

% ---------------------------------------------------------
% 5. Magnetic heading calculation
% ---------------------------------------------------------
% FRD / NED 기준 magnetic heading
heading_mag_rad = atan2(-my_h, mx_h);

% ---------------------------------------------------------
% 6. Heading correction
% ---------------------------------------------------------
% magnetic heading -> corrected heading
heading_rad = heading_mag_rad + MAG_DECLINATION_RAD + HEADING_INSTALL_OFFSET_RAD;

% [-pi, pi] normalization
heading_rad = atan2(sin(heading_rad), cos(heading_rad));

% ---------------------------------------------------------
% 7. rad -> deg
% ---------------------------------------------------------
heading_raw_deg = heading_rad * 180.0 / pi;

% ---------------------------------------------------------
% 8. [-180, 180] 표현
% ---------------------------------------------------------
heading_deg_180 = mod(heading_raw_deg + 180.0, 360.0) - 180.0;

% ---------------------------------------------------------
% 9. [0, 360) 표현
% ---------------------------------------------------------
heading_deg_360 = mod(heading_raw_deg + 360.0, 360.0);

end
```

## chart_48: main/Estimator/Odometry_State_Conversion/MATLAB Function

ZIP member: `simulink/stateflow/chart_48.xml`

```matlab
function [pos_ned_local, origin_valid, origin_enu] = odom_origin_to_local_ned( ...
    odom_is_new, x_enu, y_enu, z_enu)
%#codegen
%
% Gazebo absolute ENU position -> Local NED position
%
% x_enu, y_enu, z_enu : Gazebo odometry position
% odom_is_new          : /tiltrotor/odom 메시지 새로 수신 여부
%
% pos_ned_local        : Local NED position [N; E; D]
% origin_valid         : 원점 설정 완료 여부

persistent x0 y0 z0 is_origin_set

% Persistent 변수 초기화
if isempty(is_origin_set)
    x0 = 0.0;
    y0 = 0.0;
    z0 = 0.0;
    is_origin_set = false;
end

% 최초 odometry 수신 시 현재 ENU 위치를 원점으로 저장
if odom_is_new && ~is_origin_set
    x0 = x_enu;
    y0 = y_enu;
    z0 = z_enu;
    is_origin_set = true;
end

if is_origin_set
    % Absolute ENU -> Relative ENU
    dx = x_enu - x0;
    dy = y_enu - y0;
    dz = z_enu - z0;

    % Relative ENU -> Local NED
    pos_ned_local = [dy; dx; -dz];
else
    % 최초 odometry 수신 전
    pos_ned_local = [0.0; 0.0; 0.0];
end

origin_valid = is_origin_set; origin_enu=[x0;y0;z0];

end
```

## chart_60: main/Multicopter Controller/Position Controller for Multicopter/MATLAB Function

ZIP member: `simulink/stateflow/chart_60.xml`

```matlab
function [pos_sp_next, vel_ff] = PositionSetpointRateLimiter( ...
    pos_sp_prev, pos_target, ...
    Vxy_ff_max, Vz_up_max, Vz_down_max, ...
    Ts, reset, ff_enable, pos_actual)
%#codegen
%
% ============================================================
% PositionSetpointRateLimiter
%
% Purpose:
%   XYZ position target에 rate limit을 적용하여
%   shaped position setpoint와 velocity feedforward를 생성한다.
%
% Coordinate:
%   NED
%
% XY:
%   수평 이동 속도를 Vxy_ff_max로 제한
%
% Z:
%   z 증가  = 하강
%   z 감소  = 상승
%   vz > 0 = 하강
%   vz < 0 = 상승
%
% Inputs:
%   pos_target   : [3x1] final target position [m]
%   pos_sp_prev  : [3x1] previous shaped position setpoint [m]
%   pos_actual   : [3x1] current actual position [m]
%
%   Vxy_ff_max   : horizontal max feedforward speed [m/s]
%   Vz_up_max    : maximum climb speed magnitude [m/s]
%   Vz_down_max  : maximum descent speed magnitude [m/s]
%   Ts           : sample time [s]
%   reset        : common position SP reset flag
%   ff_enable    : common velocity feedforward enable flag
%
% Outputs:
%   pos_sp_next  : [3x1] shaped position setpoint [m]
%   vel_ff       : [3x1] velocity feedforward [m/s]
%
% ============================================================

    % --------------------------------------------------------
    % Input shape
    % --------------------------------------------------------
    pos_target  = reshape(pos_target,  [3,1]);
    pos_sp_prev = reshape(pos_sp_prev, [3,1]);
    pos_actual  = reshape(pos_actual,  [3,1]);

    % --------------------------------------------------------
    % Default outputs
    % --------------------------------------------------------
    pos_sp_next = pos_sp_prev;
    vel_ff      = zeros(3,1);

    % --------------------------------------------------------
    % Invalid sample time
    % --------------------------------------------------------
    if Ts <= 0
        return;
    end

    % --------------------------------------------------------
    % Common reset
    % --------------------------------------------------------
    % Position control 초기화 시 현재 위치에서 다시 시작
    if reset ~= 0
        pos_sp_next = pos_actual;
        vel_ff      = zeros(3,1);
        return;
    end

    % ========================================================
    % XY setpoint rate limit
    % ========================================================

    % Remaining horizontal position error
    delta_xy = pos_target(1:2) - pos_sp_prev(1:2);

    % Distance to target in XY plane
    dist_xy = sqrt(delta_xy(1)^2 + delta_xy(2)^2);

    % Maximum horizontal position step
    max_step_xy = max(Vxy_ff_max, 0) * Ts;

    if dist_xy > max_step_xy && dist_xy > 1e-6
        delta_xy_limited = delta_xy * (max_step_xy / dist_xy);
    else
        delta_xy_limited = delta_xy;
    end

    % Updated XY position setpoint
    pos_sp_next(1:2) = ...
        pos_sp_prev(1:2) + delta_xy_limited;

    % ========================================================
    % Z setpoint rate limit
    % ========================================================

    delta_z = pos_target(3) - pos_sp_prev(3);

    % Ensure positive speed magnitudes
    Vz_up_max   = max(Vz_up_max, 0);
    Vz_down_max = max(Vz_down_max, 0);

    if delta_z > 0
        % ----------------------------------------------------
        % Descent
        % NED: z increases, vz > 0
        % ----------------------------------------------------
        max_step_z = Vz_down_max * Ts;
        delta_z_limited = min(delta_z, max_step_z);

    else
        % ----------------------------------------------------
        % Climb
        % NED: z decreases, vz < 0
        % ----------------------------------------------------
        max_step_z = Vz_up_max * Ts;
        delta_z_limited = max(delta_z, -max_step_z);
    end

    % Updated Z position setpoint
    pos_sp_next(3) = ...
        pos_sp_prev(3) + delta_z_limited;

    % ========================================================
    % Velocity feedforward
    % ========================================================

    if ff_enable ~= 0
        vel_ff(1:2) = delta_xy_limited / Ts;
        vel_ff(3)   = delta_z_limited  / Ts;
    else
        vel_ff = zeros(3,1);
    end

end
```

## chart_76: main/Multicopter Controller/Position Controller for Multicopter/MATLAB Function1

ZIP member: `simulink/stateflow/chart_76.xml`

```matlab
function v_out = VecNorm2(v_max, v_in)
%#codegen
% v_in  : [2x1] raw velocity command [m/s]
% v_max : scalar max norm [m/s]
% v_out : [2x1] limited velocity command [m/s]

    v = reshape(v_in, [2,1]);

    n = sqrt(v(1)^2 + v(2)^2);

    if v_max <= 0
        v_out = zeros(2,1);
        return;
    end

    if n > v_max && n > 1e-6
        v_out = v * (v_max / n);
    else
        v_out = v;
    end
end
```

## chart_84: main/Multicopter Controller/Velocity Controller for Multicopter/MATLAB Function

ZIP member: `simulink/stateflow/chart_84.xml`

```matlab
function Accel_XYZ_cmd = AccelXYZSelector(Accel_XYZ_cmd_raw, accel_gate)
%#codegen
%
% ============================================================
% AccelXYZSelector
%
% Purpose:
%   MC Velocity Controller의 최종 3축 acceleration command에
%   현재 MC accel gate 상태를 적용한다.
%
% Input:
%   Accel_XYZ_cmd_raw : 3x1
%       [ax_cmd; ay_cmd; az_cmd]
%
%   accel_gate : MCAccelGateBus
%       .mc_accel_enable
%       .xy_accel_enable
%       .z_accel_enable
%
% Output:
%   Accel_XYZ_cmd : 3x1
%
% Operation:
%   mc_accel_enable = 0
%       -> [0; 0; 0]
%
%   mc_accel_enable = 1
%   xy_accel_enable = 1
%   z_accel_enable  = 1
%       -> [ax; ay; az]
%
%   mc_accel_enable = 1
%   xy_accel_enable = 0
%   z_accel_enable  = 1
%       -> [0; 0; az]
% ============================================================

    % --------------------------------------------------------
    % Boolean conversion
    % --------------------------------------------------------
    mc_b = (accel_gate.mc_accel_enable ~= 0);
    xy_b = (accel_gate.xy_accel_enable ~= 0);
    z_b  = (accel_gate.z_accel_enable ~= 0);

    % --------------------------------------------------------
    % Default output
    % --------------------------------------------------------
    Accel_XYZ_cmd = zeros(3,1);

    % --------------------------------------------------------
    % Acceleration command gating
    % --------------------------------------------------------
    if mc_b

        % XY axes
        if xy_b
            Accel_XYZ_cmd(1) = Accel_XYZ_cmd_raw(1);
            Accel_XYZ_cmd(2) = Accel_XYZ_cmd_raw(2);
        end

        % Z axis
        if z_b
            Accel_XYZ_cmd(3) = Accel_XYZ_cmd_raw(3);
        end

    end

end
```

## chart_92: main/Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function

ZIP member: `simulink/stateflow/chart_92.xml`

```matlab
function norm_u = VecNorm3(u)

u = reshape(u, [3, 1]);

x = u(1);
y = u(2);
z = u(3);

norm_u = sqrt(x*x + y*y + z*z);
end
```

## chart_99: main/Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function1

ZIP member: `simulink/stateflow/chart_99.xml`

```matlab
function norm_u = VecNorm3(u)

u = reshape(u, [3, 1]);

x = u(1);
y = u(2);
z = u(3);

norm_u = sqrt(x*x + y*y + z*z);
end
```

## chart_106: main/Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function2

ZIP member: `simulink/stateflow/chart_106.xml`

```matlab
function RotM = YawAndBodyZToRotM(body_z_in, yaw_sp)
%#codegen
% body_z_in : 3x1, desired body z-axis in NED
% yaw_sp    : scalar, desired yaw angle [rad]
%
% RotM      : 3x3, desired body rotation matrix
%             columns = [body_x, body_y, body_z]

    eps_val = 1e-6;

    % 1) Normalize desired body z-axis
    body_z = body_z_in;
    n = norm(body_z);

    if n < eps_val
        body_z = [0; 0; 1];
    else
        body_z = body_z / n;
    end

    % 2) PX4-style yaw reference vector
    y_C = [-sin(yaw_sp);
            cos(yaw_sp);
            0];

    % 3) Desired body x-axis
    body_x = cross(y_C, body_z);

    % Keep nose to front while inverted
    if body_z(3) < 0
        body_x = -body_x;
    end

    % Special case: thrust in XY plane
    if abs(body_z(3)) < eps_val
        body_x = [0; 0; 1];
    end

    % Normalize body x-axis
    nx = norm(body_x);

    if nx < eps_val
        body_x = [1; 0; 0];
    else
        body_x = body_x / nx;
    end

    % 4) Desired body y-axis
    body_y = cross(body_z, body_x);

    % 5) Construct rotation matrix
    RotM = [body_x, body_y, body_z];

end
```

## chart_114: main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint/MATLAB Function

ZIP member: `simulink/stateflow/chart_114.xml`

```matlab
function norm_u = VecNorm3(u)

u = reshape(u, [3, 1]);

x = u(1);
y = u(2);
z = u(3);

norm_u = sqrt(x*x + y*y + z*z);
end
```

## chart_121: main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint/MATLAB Function1

ZIP member: `simulink/stateflow/chart_121.xml`

```matlab
function [body_z_limited, body_z_limited_z] = TiltLimit(body_z_raw, tilt_max)
%#codegen
% body_z_raw       : 3x1, desired body z-axis in NED
% tilt_max         : scalar, maximum tilt angle [rad]
%
% output 1
% body_z_limited   : 3x1, tilt-limited body z-axis in NED
%
% output 2
% body_z_limited_z : scalar, z-axis component of body_z_limited

    world_z = [0; 0; 1];
    eps_val = 1e-6;

    % 1) safety normalize
    n = norm(body_z_raw);
    if n < eps_val
        body_unit = world_z;
    else
        body_unit = body_z_raw / n;
    end

    % 2) dot clamp
    dot_product_unit = body_unit' * world_z;

    if dot_product_unit > 1.0
        dot_product_unit = 1.0;
    elseif dot_product_unit < -1.0
        dot_product_unit = -1.0;
    end

    % 3) current tilt angle
    angle = acos(dot_product_unit);

    % 4) apply limit
    if angle > tilt_max
        angle = tilt_max;
    end

    % 5) rejection component
    rejection = body_unit - dot_product_unit * world_z;

    % corner case: exactly parallel vectors
    if (rejection' * rejection) < eps_val
        rejection = [1; 0; 0];
    else
        rejection = rejection / norm(rejection);
    end

    % 6) reconstruct limited vector
    body_z_limited = ...
        cos(angle) * world_z + ...
        sin(angle) * rejection;

    % 7) final normalize for safety
    body_z_limited = body_z_limited / norm(body_z_limited);

    % 8) output z-axis component
    body_z_limited_z = body_z_limited(3);

end
```

## chart_130: main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/MATLAB Function

ZIP member: `simulink/stateflow/chart_130.xml`

```matlab
function norm_u = VecNorm2(u)

u = reshape(u, [2, 1]);

x = u(1);
y = u(2);

norm_u = sqrt(x*x + y*y);
end
```

## chart_137: main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem/MATLAB Function1

ZIP member: `simulink/stateflow/chart_137.xml`

```matlab
function q_out = canonicalize(q_in)

q_out = q_in;

if q_in(1) < 0
    q_out = -q_in;
end
```

## chart_144: main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem1/MATLAB Function1

ZIP member: `simulink/stateflow/chart_144.xml`

```matlab
function q_out = canonicalize(q_in)

q_out = q_in;

if q_in(1) < 0
    q_out = -q_in;
end
```

## chart_151: main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem2/MATLAB Function1

ZIP member: `simulink/stateflow/chart_151.xml`

```matlab
function q_out = canonicalize(q_in)

q_out = q_in;

if q_in(1) < 0
    q_out = -q_in;
end
```

## chart_158: main/VTOL Flight Mode Manager

ZIP member: `simulink/stateflow/chart_158.xml`

| 구분 | SSID | label / data |
|---|---|---|
| state | 1 | EngineOff<br>entry:<br>    flight_mode = VTOLFlightMode.EngineOff; |
| state | 8 | Idle<br>entry:<br>    flight_mode = VTOLFlightMode.Idle; |
| state | 5 | MCMode<br>entry:<br>    flight_mode = VTOLFlightMode.MCMode; |
| state | 6 | FWTransition<br>entry:<br>    flight_mode = VTOLFlightMode.FWTransition; |
| state | 3 | MCTransition<br>entry:<br>    flight_mode = VTOLFlightMode.MCTransition; |
| state | 4 | FWMode<br>entry:<br>    flight_mode = VTOLFlightMode.FWMode; |
| transition | 2 |  [src:None dst:1] |
| transition | 13 | [VTOLModeCommand.flight_start_cmd && ...<br> VTOLModeGuard.mc_idle_entry_ready && ...<br> ~VTOLModeCommand.flight_stop_cmd && ...<br> ~VTOLModeCommand.engine_stop_cmd] [src:8 dst:5] |
| transition | 15 | [VTOLTransitionStatus.fw_transition_abort_complete] [src:6 dst:5] |
| transition | 9 | [VTOLModeCommand.engine_start_cmd && ...<br> VTOLModeGuard.system_ready && ...<br> ~VTOLModeCommand.engine_stop_cmd] [src:1 dst:8] |
| transition | 16 | [VTOLModeCommand.mode_to_fw_cmd && ...<br> VTOLModeGuard.fw_transition_entry_ready] [src:5 dst:6] |
| transition | 23 | [VTOLModeCommand.engine_stop_cmd] [src:8 dst:1] |
| transition | 25 | [VTOLModeCommand.flight_stop_cmd && ...<br> VTOLModeGuard.mc_idle_entry_ready] [src:5 dst:8] |
| transition | 20 | [VTOLTransitionStatus.mc_transition_complete] [src:3 dst:5] |
| transition | 17 | [VTOLTransitionStatus.fw_transition_complete] [src:6 dst:4] |
| transition | 18 | [VTOLModeCommand.mode_to_mc_cmd && ...<br> VTOLModeGuard.mc_transition_entry_ready] [src:4 dst:3] |
| data | 21 | flight_mode OUTPUT_DATA |
| data | 22 | VTOLModeCommand INPUT_DATA |
| data | 24 | VTOLModeGuard INPUT_DATA |
| data | 26 | VTOLTransitionStatus INPUT_DATA |

## chart_180: main/Transition Manager/MC_IDLE Entry Guard/MATLAB Function1

ZIP member: `simulink/stateflow/chart_180.xml`

```matlab
function norm_u = VecNorm3(u)

u = reshape(u, [3, 1]);

x = u(1);
y = u(2);
z = u(3);

norm_u = sqrt(x*x + y*y + z*z);
end
```

## chart_187: main/Transition Manager/MC_IDLE Entry Guard/MATLAB Function

ZIP member: `simulink/stateflow/chart_187.xml`

```matlab
function vehicle_stationary = StationaryHold( ...
    stationary_raw, simulation_time_s, system_param)
%#codegen
%
% stationary_raw:
%   |Ve| <= stationary_speed_limit_mps
%
% vehicle_stationary:
%   stationary_raw가 일정 시간 연속 유지되면 true

persistent hold_active
persistent hold_start_time

if isempty(hold_active)
    hold_active = false;
    hold_start_time = 0.0;
end

hold_time_s = system_param.mode_guard.idle_entry_hold_time_s;

if stationary_raw

    % 조건이 처음 true가 된 순간
    if ~hold_active
        hold_active = true;
        hold_start_time = double(simulation_time_s);
    end

    % 연속 유지 시간 확인
    vehicle_stationary = ...
        (double(simulation_time_s) - hold_start_time) >= hold_time_s;

else

    % 한번이라도 조건을 벗어나면 다시 처음부터
    hold_active = false;
    hold_start_time = double(simulation_time_s);

    vehicle_stationary = false;

end

end
```

## chart_196: main/Transition Manager/Transition Enable & Abort Monitor/MATLAB Function

ZIP member: `simulink/stateflow/chart_196.xml`

```matlab
function fw_transition_entry_ready = ForwardTransitionEntryGuard( ...
    Ve, Euler, tilt_fr_rad, tilt_fl_rad, simulation_time_s, reset, system_param)
%#codegen
%
% ============================================================
% ForwardTransitionEntryGuard
%
% Purpose:
%   MCMode -> FWTransition 진입 가능 여부 판단
%
% Inputs:
%   Ve                : NED velocity [3x1] [m/s]
%   Euler             : [roll; pitch; yaw] [3x1] [rad]
%   tilt_fr_rad       : front-right tilt angle [rad]
%   tilt_fl_rad       : front-left tilt angle [rad]
%   simulation_time_s : simulation time [s]
%   reset             : guard reset
%   system_param      : parameter structure
%
% Output:
%   fw_transition_entry_ready : boolean
% ============================================================

% ------------------------------------------------------------
% Persistent state
% ------------------------------------------------------------
persistent initialized
persistent prev_sim_time_s
persistent last_bad_time_s

if isempty(initialized)
    initialized = true;
    prev_sim_time_s = double(simulation_time_s);
    last_bad_time_s = double(simulation_time_s);
end

% ------------------------------------------------------------
% Input conversion
% ------------------------------------------------------------
Ve = double(Ve);
Euler = double(Euler);

tilt_fr_rad = double(tilt_fr_rad);
tilt_fl_rad = double(tilt_fl_rad);
simulation_time_s = double(simulation_time_s);

reset_b = (reset ~= 0);

% ------------------------------------------------------------
% Parameters
% ------------------------------------------------------------
vz_abs_max_mps = ...
    system_param.mode_guard.fw_transition.vz_abs_max_mps;

roll_abs_max_rad = ...
    system_param.mode_guard.fw_transition.roll_abs_max_rad;

pitch_abs_max_rad = ...
    system_param.mode_guard.fw_transition.pitch_abs_max_rad;

tilt_avg_abs_max_rad = ...
    system_param.mode_guard.fw_transition.tilt_avg_abs_max_rad;

tilt_diff_max_rad = ...
    system_param.mode_guard.fw_transition.tilt_diff_max_rad;

confirm_time_s = ...
    system_param.mode_guard.fw_transition.confirm_time_s;

% ------------------------------------------------------------
% Simulation-time reset detection
% ------------------------------------------------------------
time_reset = simulation_time_s < prev_sim_time_s;

if reset_b || time_reset
    last_bad_time_s = simulation_time_s;
end

% ------------------------------------------------------------
% State extraction
% ------------------------------------------------------------
vz_mps = Ve(3);

roll_rad  = Euler(1);
pitch_rad = Euler(2);

tilt_avg_rad = 0.5 * (tilt_fr_rad + tilt_fl_rad);
tilt_diff_rad = abs(tilt_fr_rad - tilt_fl_rad);

% ------------------------------------------------------------
% Entry conditions
% ------------------------------------------------------------
vz_ok = ...
    abs(vz_mps) < vz_abs_max_mps;

roll_ok = ...
    abs(roll_rad) < roll_abs_max_rad;

pitch_ok = ...
    abs(pitch_rad) < pitch_abs_max_rad;

tilt_avg_ok = ...
    abs(tilt_avg_rad) < tilt_avg_abs_max_rad;

tilt_diff_ok = ...
    tilt_diff_rad < tilt_diff_max_rad;

raw_ready = ...
       vz_ok ...
    && roll_ok ...
    && pitch_ok ...
    && tilt_avg_ok ...
    && tilt_diff_ok;

% ------------------------------------------------------------
% Confirmation / debounce
% ------------------------------------------------------------
if reset_b || time_reset

    fw_transition_entry_ready = false;
    last_bad_time_s = simulation_time_s;

elseif raw_ready

    good_duration_s = ...
        simulation_time_s - last_bad_time_s;

    if good_duration_s < 0.0
        good_duration_s = 0.0;
    end

    fw_transition_entry_ready = ...
        good_duration_s >= confirm_time_s;

else

    last_bad_time_s = simulation_time_s;
    fw_transition_entry_ready = false;

end

% ------------------------------------------------------------
% State update
% ------------------------------------------------------------
prev_sim_time_s = simulation_time_s;

end
```

## chart_209: main/Transition Manager/Transition Enable & Abort Monitor/MATLAB Function1

ZIP member: `simulink/stateflow/chart_209.xml`

```matlab
function mc_transition_entry_ready = BackTransitionEntryGuard( ...
    Va_mps, Ve, Euler, tilt_fr_rad, tilt_fl_rad, ...
    simulation_time_s, reset, system_param)
%#codegen
%
% ============================================================
% BackTransitionEntryGuard
%
% Purpose:
%   FWMode -> MCTransition 진입 가능 여부 판단
%
% Inputs:
%   Va_mps            : airspeed [m/s]
%   Ve                : NED velocity [3x1] [m/s]
%   Euler             : [roll; pitch; yaw] [3x1] [rad]
%   tilt_fr_rad       : front-right tilt angle [rad]
%   tilt_fl_rad       : front-left tilt angle [rad]
%   simulation_time_s : simulation time [s]
%   reset             : guard reset
%   system_param      : parameter structure
%
% Output:
%   mc_transition_entry_ready : boolean
% ============================================================

% ------------------------------------------------------------
% Persistent state
% ------------------------------------------------------------
persistent initialized
persistent prev_sim_time_s
persistent prev_yaw_rad
persistent last_bad_time_s

if isempty(initialized)
    initialized = true;
    prev_sim_time_s = double(simulation_time_s);
    prev_yaw_rad = double(Euler(3));
    last_bad_time_s = double(simulation_time_s);
end

% ------------------------------------------------------------
% Input conversion
% ------------------------------------------------------------
Va_mps = double(Va_mps);
Ve = double(Ve);
Euler = double(Euler);

tilt_fr_rad = double(tilt_fr_rad);
tilt_fl_rad = double(tilt_fl_rad);
simulation_time_s = double(simulation_time_s);

reset_b = (reset ~= 0);

% ------------------------------------------------------------
% Parameters
% ------------------------------------------------------------
airspeed_min_mps = ...
    system_param.mode_guard.mc_transition.airspeed_min_mps;

vz_abs_max_mps = ...
    system_param.mode_guard.mc_transition.vz_abs_max_mps;

roll_abs_max_rad = ...
    system_param.mode_guard.mc_transition.roll_abs_max_rad;

yaw_rate_abs_max_rad_s = ...
    system_param.mode_guard.mc_transition.yaw_rate_abs_max_rad_s;

tilt_min_rad = ...
    system_param.mode_guard.mc_transition.tilt_min_rad;

tilt_diff_max_rad = ...
    system_param.mode_guard.mc_transition.tilt_diff_max_rad;

confirm_time_s = ...
    system_param.mode_guard.mc_transition.confirm_time_s;

% ------------------------------------------------------------
% State extraction
% ------------------------------------------------------------
vz_mps = Ve(3);

roll_rad = Euler(1);
yaw_rad  = Euler(3);

% ------------------------------------------------------------
% Time / yaw-rate calculation
% ------------------------------------------------------------
time_reset = simulation_time_s < prev_sim_time_s;

dt_s = simulation_time_s - prev_sim_time_s;

if reset_b || time_reset || dt_s <= 0.0

    yaw_rate_rad_s = 0.0;

else

    % Wrap-safe yaw difference [-pi, pi]
    yaw_diff_rad = atan2( ...
        sin(yaw_rad - prev_yaw_rad), ...
        cos(yaw_rad - prev_yaw_rad));

    yaw_rate_rad_s = yaw_diff_rad / dt_s;

end

if reset_b || time_reset
    last_bad_time_s = simulation_time_s;
end

% ------------------------------------------------------------
% Tilt calculation
% ------------------------------------------------------------
tilt_diff_rad = abs(tilt_fr_rad - tilt_fl_rad);

% ------------------------------------------------------------
% Entry conditions
% ------------------------------------------------------------
airspeed_ok = ...
    Va_mps >= airspeed_min_mps;

vz_ok = ...
    abs(vz_mps) < vz_abs_max_mps;

roll_ok = ...
    abs(roll_rad) < roll_abs_max_rad;

yaw_rate_ok = ...
    abs(yaw_rate_rad_s) < yaw_rate_abs_max_rad_s;

tilt_position_ok = ...
       tilt_fr_rad >= tilt_min_rad ...
    && tilt_fl_rad >= tilt_min_rad;

tilt_diff_ok = ...
    tilt_diff_rad < tilt_diff_max_rad;

raw_ready = ...
       airspeed_ok ...
    && vz_ok ...
    && roll_ok ...
    && yaw_rate_ok ...
    && tilt_position_ok ...
    && tilt_diff_ok;

% ------------------------------------------------------------
% Confirmation / debounce
% ------------------------------------------------------------
if reset_b || time_reset

    mc_transition_entry_ready = false;
    last_bad_time_s = simulation_time_s;

elseif raw_ready

    good_duration_s = ...
        simulation_time_s - last_bad_time_s;

    if good_duration_s < 0.0
        good_duration_s = 0.0;
    end

    mc_transition_entry_ready = ...
        good_duration_s >= confirm_time_s;

else

    last_bad_time_s = simulation_time_s;
    mc_transition_entry_ready = false;

end

% ------------------------------------------------------------
% State update
% ------------------------------------------------------------
prev_sim_time_s = simulation_time_s;
prev_yaw_rad = yaw_rad;

end
```

## chart_223: main/Transition Manager/Transition Enable & Abort Monitor/MATLAB Function2

ZIP member: `simulink/stateflow/chart_223.xml`

```matlab
function fw_transition_abort_detected = ...
    ForwardTransitionAbortDetector( ...
        Ve, Euler, tilt_fr_rad, tilt_fl_rad, ...
        simulation_time_s, reset, system_param)
%#codegen
%
% ============================================================
% ForwardTransitionAbortDetector
%
% Purpose:
%   MC -> FW Transition 진행 중 위험 상태를 감지한다.
%
% Inputs:
%   Ve                : NED velocity [3x1] [m/s]
%   Euler             : [roll; pitch; yaw] [3x1] [rad]
%   tilt_fr_rad       : front-right tilt angle [rad]
%   tilt_fl_rad       : front-left tilt angle [rad]
%   simulation_time_s : simulation time [s]
%   reset             : detector reset [boolean]
%   system_param      : parameter structure from param.sldd
%
% Output:
%   fw_transition_abort_detected
%       : confirmed abort rising-edge pulse [boolean]
% ============================================================

% ------------------------------------------------------------
% Persistent states
% ------------------------------------------------------------
persistent initialized
persistent prev_simulation_time_s
persistent last_abort_clear_time_s
persistent prev_abort_confirmed

if isempty(initialized)
    initialized = true;

    prev_simulation_time_s = double(simulation_time_s);
    last_abort_clear_time_s = double(simulation_time_s);

    prev_abort_confirmed = false;
end

% ------------------------------------------------------------
% Input conversion
% ------------------------------------------------------------
Ve = double(Ve);
Euler = double(Euler);

tilt_fr_rad = double(tilt_fr_rad);
tilt_fl_rad = double(tilt_fl_rad);

simulation_time_s = double(simulation_time_s);

reset_b = (reset ~= 0);

% ------------------------------------------------------------
% State extraction
% ------------------------------------------------------------
vz_mps = Ve(3);

roll_rad  = Euler(1);
pitch_rad = Euler(2);

tilt_avg_rad  = 0.5 * (tilt_fr_rad + tilt_fl_rad);
tilt_diff_rad = abs(tilt_fr_rad - tilt_fl_rad);

% ------------------------------------------------------------
% Parameters from param.sldd
% ------------------------------------------------------------
vz_descent_max_mps = ...
    system_param.transition.fw_abort.vz_descent_max_mps;

vz_climb_abs_max_mps = ...
    system_param.transition.fw_abort.vz_climb_abs_max_mps;

roll_abs_max_rad = ...
    system_param.transition.fw_abort.roll_abs_max_rad;

pitch_abs_max_rad = ...
    system_param.transition.fw_abort.pitch_abs_max_rad;

tilt_diff_max_rad = ...
    system_param.transition.fw_abort.tilt_diff_max_rad;

tilt_min_rad = ...
    system_param.transition.fw_abort.tilt_min_rad;

tilt_max_rad = ...
    system_param.transition.fw_abort.tilt_max_rad;

confirm_time_s = ...
    system_param.transition.fw_abort.confirm_time_s;

% ------------------------------------------------------------
% Simulation-time rewind detection
% ------------------------------------------------------------
time_reset = simulation_time_s < prev_simulation_time_s;

% ------------------------------------------------------------
% Raw abort conditions
%
% NED:
%   Vz > 0 : descending
%   Vz < 0 : climbing
% ------------------------------------------------------------
descent_fail = ...
    vz_mps > vz_descent_max_mps;

climb_fail = ...
    vz_mps < -vz_climb_abs_max_mps;

roll_fail = ...
    abs(roll_rad) > roll_abs_max_rad;

pitch_fail = ...
    abs(pitch_rad) > pitch_abs_max_rad;

tilt_diff_fail = ...
    tilt_diff_rad > tilt_diff_max_rad;

tilt_range_fail = ...
       (tilt_avg_rad < tilt_min_rad) ...
    || (tilt_avg_rad > tilt_max_rad);

abort_raw = ...
       descent_fail ...
    || climb_fail ...
    || roll_fail ...
    || pitch_fail ...
    || tilt_diff_fail ...
    || tilt_range_fail;

% ------------------------------------------------------------
% Persistence / confirmation
% ------------------------------------------------------------
if reset_b || time_reset

    last_abort_clear_time_s = simulation_time_s;

    abort_confirmed = false;
    fw_transition_abort_detected = false;

elseif abort_raw

    abort_duration_s = ...
        simulation_time_s - last_abort_clear_time_s;

    if abort_duration_s < 0.0
        abort_duration_s = 0.0;
    end

    abort_confirmed = ...
        abort_duration_s >= confirm_time_s;

    % Rising-edge pulse only
    fw_transition_abort_detected = ...
        abort_confirmed && ~prev_abort_confirmed;

else

    last_abort_clear_time_s = simulation_time_s;

    abort_confirmed = false;
    fw_transition_abort_detected = false;

end

% ------------------------------------------------------------
% Persistent state update
% ------------------------------------------------------------
prev_abort_confirmed = abort_confirmed;
prev_simulation_time_s = simulation_time_s;

end
```

## chart_236: main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller/MATLAB Function

ZIP member: `simulink/stateflow/chart_236.xml`

```matlab
function r_sp_rad_s = CoordinatedTurn_Rsp_Generator(roll_pitch_rad, va, fw_param, vehicle_param)
%#codegen

roll_rad  = double(roll_pitch_rad(1));
pitch_rad = double(roll_pitch_rad(2));
va        = double(va);

% =========================
% Parameters from param.sldd
% =========================
g = vehicle_param.gravity_mps2;

Ts = fw_param.sample_time.rate_control_s;

K_ct = fw_param.coordinated_turn.gain;

Va_min = fw_param.coordinated_turn.min_airspeed_mps;

r_sp_limit = fw_param.coordinated_turn.yaw_rate_limit_rad_s;

r_sp_rate_limit = ...
    fw_param.coordinated_turn.yaw_rate_slew_limit_rad_s2;

% =========================
% Persistent variable
% =========================
persistent r_sp_prev

if isempty(r_sp_prev)
    r_sp_prev = 0.0;
end

% =========================
% Airspeed protection
% =========================
Va_eff = max(va, Va_min);

% =========================
% Coordinated turn
% =========================
r_sp_cmd = K_ct * g / Va_eff ...
         * sin(roll_rad) ...
         * cos(pitch_rad);

% =========================
% Saturation
% =========================
r_sp_cmd = min(max(r_sp_cmd, -r_sp_limit), r_sp_limit);

% =========================
% Rate limit
% =========================
delta = r_sp_cmd - r_sp_prev;
max_delta = r_sp_rate_limit * Ts;

if delta > max_delta
    r_sp_rad_s = r_sp_prev + max_delta;
elseif delta < -max_delta
    r_sp_rad_s = r_sp_prev - max_delta;
else
    r_sp_rad_s = r_sp_cmd;
end

r_sp_prev = r_sp_rad_s;

end
```

## chart_246: main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing/MATLAB Function

ZIP member: `simulink/stateflow/chart_246.xml`

```matlab
function roll_sp_rad = L1_RollSP_FromEta( ...
    L1_dist_m, eta_rad, fw_param, vehicle_param, Vg_mps)
%#codegen

% =========================
% Parameters
% =========================
Ts = fw_param.sample_time.l1_guidance_s;
g  = vehicle_param.gravity_mps2;

L1_gain = fw_param.l1_guidance.gain;

Vg_min = fw_param.l1_guidance.min_ground_speed_mps;
L1_min = fw_param.l1_guidance.min_distance_m;

roll_limit = fw_param.l1_guidance.roll_limit_rad;
roll_rate_limit = fw_param.l1_guidance.roll_rate_limit_rad_s;

% Derived parameter
a_lat_limit = g * tan(roll_limit);

% =========================
% Persistent state
% =========================
persistent roll_sp_prev

if isempty(roll_sp_prev)
    roll_sp_prev = 0.0;
end

% =========================
% Input protection
% =========================
Vg_eff = double(Vg_mps);

if Vg_eff < Vg_min
    Vg_eff = Vg_min;
end

L1_eff = double(L1_dist_m);

if L1_eff < L1_min
    L1_eff = L1_min;
end

eta = double(eta_rad);

% =========================
% Eta wrap [-pi, pi]
% =========================
while eta > pi
    eta = eta - 2.0*pi;
end

while eta < -pi
    eta = eta + 2.0*pi;
end

% =========================
% L1 lateral acceleration
% =========================
a_lat_sp = L1_gain ...
         * 2.0 * Vg_eff * Vg_eff / L1_eff ...
         * sin(eta);

% =========================
% Lateral acceleration limit
% =========================
if a_lat_sp > a_lat_limit
    a_lat_sp = a_lat_limit;

elseif a_lat_sp < -a_lat_limit
    a_lat_sp = -a_lat_limit;
end

% =========================
% Lateral acceleration -> roll SP
% =========================
roll_cmd = atan(a_lat_sp / g);

% =========================
% Roll limit
% =========================
if roll_cmd > roll_limit
    roll_cmd = roll_limit;

elseif roll_cmd < -roll_limit
    roll_cmd = -roll_limit;
end

% =========================
% Roll SP rate limit
% =========================
d_roll = roll_cmd - roll_sp_prev;
max_d_roll = roll_rate_limit * Ts;

if d_roll > max_d_roll
    roll_sp_rad = roll_sp_prev + max_d_roll;

elseif d_roll < -max_d_roll
    roll_sp_rad = roll_sp_prev - max_d_roll;

else
    roll_sp_rad = roll_cmd;
end

% =========================
% State update
% =========================
roll_sp_prev = roll_sp_rad;

end
```

## chart_257: main/Transition Manager/Forward Transition Manager

ZIP member: `simulink/stateflow/chart_257.xml`

| 구분 | SSID | label / data |
|---|---|---|
| state | 3 | AccelHold<br>during:<br>    forward_transition_phase = ForwardTransitionPhase.AccelHold;<br>    fw_transition_complete = false;<br>    fw_transition_abort_complete = false; |
| state | 1 | Idle<br>during:<br>    forward_transition_phase = ForwardTransitionPhase.Idle;<br>    fw_transition_complete = false;<br>    fw_transition_abort_complete = false; |
| state | 4 | TiltSweep<br>during:<br>    forward_transition_phase = ForwardTransitionPhase.TiltSweep;<br>    fw_transition_complete = false;<br>    fw_transition_abort_complete = false; |
| state | 6 | Complete<br>during:<br>    forward_transition_phase = ForwardTransitionPhase.Complete;<br>    fw_transition_complete = true;<br>    fw_transition_abort_complete = false; |
| state | 7 | AbortComplete<br>during:<br>    forward_transition_phase = ForwardTransitionPhase.AbortComplete;<br>    fw_transition_complete = false;<br>    fw_transition_abort_complete = true; |
| state | 5 | AbortReturn<br>during:<br>    forward_transition_phase = ForwardTransitionPhase.AbortReturn;<br>    fw_transition_complete = false;<br>    fw_transition_abort_complete = false; |
| transition | 21 | [reset] [src:6 dst:1] |
| transition | 18 | [reset] [src:4 dst:1] |
| transition | 2 |  [src:None dst:1] |
| transition | 8 | [manager_enable && ~reset] [src:1 dst:3] |
| transition | 13 | [tilt_sweep_ready && ~reset] [src:3 dst:4] |
| transition | 17 | [reset] [src:3 dst:1] |
| transition | 14 | [fw_transition_abort_detected && ~reset] [src:4 dst:5] |
| transition | 15 | [fw_complete_condition && ~reset] [src:4 dst:6] |
| transition | 19 | [reset] [src:7 dst:1] |
| transition | 20 | [reset] [src:5 dst:1] |
| transition | 11 | [fw_transition_abort_detected && ~reset] [src:3 dst:5] |
| transition | 16 | [tilt_mc_ready && ~reset] [src:5 dst:7] |
| data | 22 | manager_enable INPUT_DATA |
| data | 23 | tilt_sweep_ready INPUT_DATA |
| data | 24 | fw_transition_abort_detected INPUT_DATA |
| data | 25 | fw_complete_condition INPUT_DATA |
| data | 26 | tilt_mc_ready INPUT_DATA |
| data | 27 | reset INPUT_DATA |
| data | 28 | forward_transition_phase OUTPUT_DATA |
| data | 29 | fw_transition_complete OUTPUT_DATA |
| data | 30 | fw_transition_abort_complete OUTPUT_DATA |

## chart_286: main/Transition Manager/Back Transition Manager

ZIP member: `simulink/stateflow/chart_286.xml`

| 구분 | SSID | label / data |
|---|---|---|
| state | 1 | Idle<br>during:<br>    back_transition_phase = BackTransitionPhase.Idle;<br>    mc_transition_complete = false; |
| state | 3 | DecelHold<br>during:<br>    back_transition_phase = BackTransitionPhase.DecelHold;<br>    mc_transition_complete = false; |
| state | 4 | TiltSweep<br>during:<br>    back_transition_phase = BackTransitionPhase.TiltSweep;<br>    mc_transition_complete = false; |
| state | 5 | MotorBlend<br>during:<br>    back_transition_phase = BackTransitionPhase.MotorBlend;<br>    mc_transition_complete = false; |
| state | 6 | Complete<br>during:<br>    back_transition_phase = BackTransitionPhase.Complete;<br>    mc_transition_complete = true; |
| transition | 2 |  [src:None dst:1] |
| transition | 7 | [manager_enable && ~reset] [src:1 dst:3] |
| transition | 19 | [reset] [src:3 dst:1] |
| transition | 16 | [decel_complete && ~reset] [src:3 dst:4] |
| transition | 22 | [reset] [src:6 dst:1] |
| transition | 21 | [reset] [src:5 dst:1] |
| transition | 20 | [reset] [src:4 dst:1] |
| transition | 17 | [tilt_sweep_complete && ~reset] [src:4 dst:5] |
| transition | 18 | [motor_blend_complete && ~reset] [src:5 dst:6] |
| data | 23 | manager_enable INPUT_DATA |
| data | 24 | decel_complete INPUT_DATA |
| data | 25 | tilt_sweep_complete INPUT_DATA |
| data | 26 | motor_blend_complete INPUT_DATA |
| data | 27 | reset INPUT_DATA |
| data | 28 | back_transition_phase OUTPUT_DATA |
| data | 29 | mc_transition_complete OUTPUT_DATA |

## chart_309: main/Transition Manager/Forward Transition Condition Monitor/MATLAB Function

ZIP member: `simulink/stateflow/chart_309.xml`

```matlab
function tilt_sweep_ready = ForwardSweepReadyCondition( ...
    Va_mps, Ve, Xe, tilt_fr_rad, tilt_fl_rad, ...
    simulation_time_s, manager_enable, reset, system_param)
%#codegen
%
% ============================================================
% ForwardSweepReadyCondition
%
% Purpose:
%   Forward Transition의 ACCEL_HOLD 상태에서
%   TILT_SWEEP으로 진행 가능한지 판단한다.
%
% Ready conditions:
%
%   1. Forward Transition manager active
%   2. Airspeed >= minimum
%   3. Average tilt near AccelHold target
%   4. Left/right tilt difference within limit
%   5. Vertical speed within climb/descent limits
%   6. Altitude loss from valid transition reference < limit
%   7. All conditions continuously satisfied for confirm_time_s
%
%
% Important lifecycle:
%
%   Altitude reference는 단순 manager rising edge가 아니라,
%
%       manager_enable == true
%       reset          == false
%       ref_valid      == false
%
%   를 최초로 만족하는 sample에서 capture한다.
%
%   따라서 flight_mode와 reset 사이에 1-sample delay가 있어도
%   altitude reference가 reset에 의해 소실되지 않는다.
% ============================================================


% ============================================================
% Persistent states
% ============================================================

persistent initialized
persistent prev_sim_time_s

persistent z_ref_m
persistent ref_valid

persistent last_bad_time_s


if isempty(initialized)

    initialized = true;

    prev_sim_time_s = ...
        double(simulation_time_s);

    z_ref_m = ...
        0.0;

    ref_valid = ...
        false;

    last_bad_time_s = ...
        double(simulation_time_s);

end


% ============================================================
% Input normalization
% ============================================================

Va_mps = ...
    double(Va_mps);

Ve = ...
    reshape(double(Ve), 3, 1);

Xe = ...
    reshape(double(Xe), 3, 1);

tilt_fr_rad = ...
    double(tilt_fr_rad);

tilt_fl_rad = ...
    double(tilt_fl_rad);

simulation_time_s = ...
    double(simulation_time_s);

manager_enable_b = ...
    (manager_enable ~= 0);

reset_b = ...
    (reset ~= 0);


% ============================================================
% Detect simulation-time rollback / restart
% ============================================================

time_reset = ...
    simulation_time_s < prev_sim_time_s;


% ============================================================
% Parameters
% ============================================================

tilt_target_rad = ...
    system_param.transition.fw.accel_hold_tilt_target_rad;

airspeed_min_mps = ...
    system_param.transition.fw.sweep_ready_airspeed_min_mps;

tilt_tolerance_rad = ...
    system_param.transition.fw.sweep_ready_tilt_tolerance_rad;

tilt_diff_max_rad = ...
    system_param.transition.fw.sweep_ready_tilt_diff_max_rad;

vz_descent_max_mps = ...
    system_param.transition.fw.sweep_ready_vz_descent_max_mps;

vz_climb_abs_max_mps = ...
    system_param.transition.fw.sweep_ready_vz_climb_abs_max_mps;

altitude_loss_max_m = ...
    system_param.transition.fw.sweep_ready_altitude_loss_max_m;

confirm_time_s = ...
    system_param.transition.fw.sweep_ready_confirm_time_s;


% ============================================================
% Default output
% ============================================================

tilt_sweep_ready = ...
    false;


% ============================================================
% Reset / inactive lifecycle
% ============================================================

if reset_b || time_reset || ~manager_enable_b

    % --------------------------------------------------------
    % Transition이 아직 활성화되지 않았거나 reset 상태이면
    % 이전 transition의 altitude reference를 무효화한다.
    % --------------------------------------------------------

    ref_valid = ...
        false;

    last_bad_time_s = ...
        simulation_time_s;


else

    % ========================================================
    % Active Forward Transition
    % ========================================================


    % --------------------------------------------------------
    % Capture altitude reference
    %
    % manager_enable이 이미 올라온 상태라도,
    % reset이 늦게 해제될 수 있으므로 ref_valid를 기준으로
    % 최초 유효 sample에서 reference를 capture한다.
    %
    % NED:
    %   Xe(3) positive = Down
    % --------------------------------------------------------

    if ~ref_valid

        z_ref_m = ...
            Xe(3);

        ref_valid = ...
            true;

        % Reference를 새로 잡은 sample부터 persistence 시작
        last_bad_time_s = ...
            simulation_time_s;

    end


    % ========================================================
    % Readiness conditions
    % ========================================================

    vz_mps = ...
        Ve(3);

    tilt_avg_rad = ...
        0.5 * ...
        (tilt_fr_rad + tilt_fl_rad);

    tilt_diff_rad = ...
        abs(tilt_fr_rad - tilt_fl_rad);


    % --------------------------------------------------------
    % Airspeed
    % --------------------------------------------------------

    airspeed_ok = ...
        Va_mps >= airspeed_min_mps;


    % --------------------------------------------------------
    % Tilt average position
    % --------------------------------------------------------

    tilt_position_ok = ...
        abs(tilt_avg_rad - tilt_target_rad) < ...
        tilt_tolerance_rad;


    % --------------------------------------------------------
    % Left/right tilt synchronization
    % --------------------------------------------------------

    tilt_diff_ok = ...
        tilt_diff_rad < tilt_diff_max_rad;


    % --------------------------------------------------------
    % Vertical velocity
    %
    % NED:
    %   Ve(3) > 0 : descending
    %   Ve(3) < 0 : climbing
    % --------------------------------------------------------

    vz_ok = ...
           (vz_mps < vz_descent_max_mps) ...
        && (vz_mps > -vz_climb_abs_max_mps);


    % --------------------------------------------------------
    % Altitude-loss guard
    %
    % NED:
    %
    %   Xe(3) - z_ref > 0
    %       -> descent / altitude loss
    %
    %   Xe(3) - z_ref < 0
    %       -> climb
    %
    % Only excessive altitude loss is limited here.
    % --------------------------------------------------------

    altitude_loss_m = ...
        Xe(3) - z_ref_m;

    altitude_ok = ...
        altitude_loss_m < altitude_loss_max_m;


    % --------------------------------------------------------
    % Combined instantaneous readiness
    % --------------------------------------------------------

    raw_ready = ...
           airspeed_ok ...
        && tilt_position_ok ...
        && tilt_diff_ok ...
        && vz_ok ...
        && altitude_ok;


    % ========================================================
    % Continuous confirmation / persistence
    % ========================================================

    if raw_ready

        good_duration_s = ...
            simulation_time_s - last_bad_time_s;

        if good_duration_s < 0.0

            good_duration_s = ...
                0.0;

        end

        tilt_sweep_ready = ...
            good_duration_s >= confirm_time_s;


    else

        % Any failed condition restarts the persistence timer.
        last_bad_time_s = ...
            simulation_time_s;

        tilt_sweep_ready = ...
            false;

    end

end


% ============================================================
% State update
% ============================================================

prev_sim_time_s = ...
    simulation_time_s;

end
```

## chart_324: main/Transition Manager/Forward Transition Condition Monitor/MATLAB Function1

ZIP member: `simulink/stateflow/chart_324.xml`

```matlab
function fw_complete_condition = ForwardCompleteCondition( ...
    Va_mps, tilt_fr_rad, tilt_fl_rad, ...
    simulation_time_s, tilt_sweep_active, reset, system_param)
%#codegen

persistent initialized
persistent prev_sim_time_s
persistent last_bad_time_s

if isempty(initialized)
    initialized = true;
    prev_sim_time_s = double(simulation_time_s);
    last_bad_time_s = double(simulation_time_s);
end

Va_mps = double(Va_mps);
tilt_fr_rad = double(tilt_fr_rad);
tilt_fl_rad = double(tilt_fl_rad);
simulation_time_s = double(simulation_time_s);

active_b = (tilt_sweep_active ~= 0);
reset_b = (reset ~= 0);

time_reset = simulation_time_s < prev_sim_time_s;

% Parameters
tilt_min_rad = ...
    system_param.transition.fw.complete_tilt_min_rad;

tilt_diff_max_rad = ...
    system_param.transition.fw.complete_tilt_diff_max_rad;

airspeed_min_mps = ...
    system_param.transition.fw.complete_airspeed_min_mps;

hold_time_s = ...
    system_param.transition.fw.complete_hold_time_s;

% Tilt
tilt_avg_rad = 0.5 * (tilt_fr_rad + tilt_fl_rad);
tilt_diff_rad = abs(tilt_fr_rad - tilt_fl_rad);

tilt_position_ok = tilt_avg_rad >= tilt_min_rad;
tilt_diff_ok = tilt_diff_rad <= tilt_diff_max_rad;
airspeed_ok = Va_mps >= airspeed_min_mps;

raw_complete = ...
       active_b ...
    && tilt_position_ok ...
    && tilt_diff_ok ...
    && airspeed_ok;

% Hold
if reset_b || time_reset || ~active_b

    fw_complete_condition = false;
    last_bad_time_s = simulation_time_s;

elseif raw_complete

    good_duration_s = simulation_time_s - last_bad_time_s;

    if good_duration_s < 0.0
        good_duration_s = 0.0;
    end

    fw_complete_condition = ...
        good_duration_s >= hold_time_s;

else

    last_bad_time_s = simulation_time_s;
    fw_complete_condition = false;

end

prev_sim_time_s = simulation_time_s;

end
```

## chart_337: main/Transition Manager/MATLAB Function

ZIP member: `simulink/stateflow/chart_337.xml`

```matlab
function [tilt_slew_rate_up_rad_s, ...
          tilt_target_rad, ...
          tilt_slew_rate_down_rad_s] = ...
    TransitionTiltPolicyGenerator( ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase, ...
        system_param)
%#codegen
%
% ============================================================
% TransitionTiltPolicyGenerator
%
% Purpose:
%   현재 VTOL flight mode와 Forward / Back Transition phase를
%   기반으로 tilt rotor의 목표각 및 slew-rate policy를 생성한다.
%
%   Transition뿐만 아니라 MC/FW normal mode에서도 target을
%   정의하여 외부 Dynamic Rate Limiter의 내부 상태가 현재
%   aircraft configuration과 계속 동기화되도록 한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   forward_transition_phase
%       : Enum: ForwardTransitionPhase
%
%   back_transition_phase
%       : Enum: BackTransitionPhase
%
%   system_param
%       : parameter structure from param.sldd
%
% Outputs:
%   tilt_slew_rate_up_rad_s
%       : positive/rising slew-rate limit [rad/s]
%
%   tilt_target_rad
%       : common front tilt target [rad]
%
%   tilt_slew_rate_down_rad_s
%       : negative/falling slew-rate limit [rad/s]
% ============================================================


% ============================================================
% Deterministic default
% ============================================================

tilt_target_rad = 0.0;

tilt_slew_rate_up_rad_s = ...
    system_param.transition.fw.tilt_slew_rate_up_rad_s;

tilt_slew_rate_down_rad_s = ...
    system_param.transition.fw.tilt_slew_rate_down_rad_s;


% ============================================================
% Engine Off
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    % MC-side safe configuration
    tilt_target_rad = 0.0;

    tilt_slew_rate_up_rad_s = ...
        system_param.transition.back.tilt_slew_rate_up_rad_s;

    tilt_slew_rate_down_rad_s = ...
        system_param.transition.back.tilt_slew_rate_down_rad_s;


% ============================================================
% Idle
% ============================================================

elseif flight_mode == VTOLFlightMode.Idle

    % Idle uses MC tilt configuration
    tilt_target_rad = 0.0;

    tilt_slew_rate_up_rad_s = ...
        system_param.transition.back.tilt_slew_rate_up_rad_s;

    tilt_slew_rate_down_rad_s = ...
        system_param.transition.back.tilt_slew_rate_down_rad_s;


% ============================================================
% MC Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.MCMode

    % Normal multicopter configuration
    tilt_target_rad = 0.0;

    tilt_slew_rate_up_rad_s = ...
        system_param.transition.back.tilt_slew_rate_up_rad_s;

    tilt_slew_rate_down_rad_s = ...
        system_param.transition.back.tilt_slew_rate_down_rad_s;


% ============================================================
% Forward Transition
% MC -> FW
% ============================================================

elseif flight_mode == VTOLFlightMode.FWTransition

    tilt_slew_rate_up_rad_s = ...
        system_param.transition.fw.tilt_slew_rate_up_rad_s;

    tilt_slew_rate_down_rad_s = ...
        system_param.transition.fw.tilt_slew_rate_down_rad_s;


    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if forward_transition_phase == ForwardTransitionPhase.Idle

        tilt_target_rad = 0.0;


    % --------------------------------------------------------
    % AccelHold
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AccelHold

        % V4: 20 deg
        tilt_target_rad = ...
            system_param.transition.fw.accel_hold_tilt_target_rad;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.TiltSweep

        % V4: 90 deg
        tilt_target_rad = ...
            system_param.transition.fw.tilt_sweep_target_rad;


    % --------------------------------------------------------
    % AbortReturn
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortReturn

        % Return to MC configuration
        tilt_target_rad = 0.0;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.Complete

        % FWMode handoff continuity
        tilt_target_rad = ...
            system_param.transition.fw.tilt_sweep_target_rad;


    % --------------------------------------------------------
    % AbortComplete
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortComplete

        % MCMode handoff continuity
        tilt_target_rad = 0.0;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        tilt_target_rad = 0.0;

    end


% ============================================================
% FW Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.FWMode

    % Normal fixed-wing configuration.
    %
    % IMPORTANT:
    % Dynamic Rate Limiter 내부 상태가 FWMode 동안에도
    % 90 deg configuration과 동기화되도록 한다.
    tilt_target_rad = ...
        system_param.transition.fw.tilt_sweep_target_rad;

    tilt_slew_rate_up_rad_s = ...
        system_param.transition.fw.tilt_slew_rate_up_rad_s;

    tilt_slew_rate_down_rad_s = ...
        system_param.transition.fw.tilt_slew_rate_down_rad_s;


% ============================================================
% Back Transition
% FW -> MC
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    tilt_slew_rate_up_rad_s = ...
        system_param.transition.back.tilt_slew_rate_up_rad_s;

    tilt_slew_rate_down_rad_s = ...
        system_param.transition.back.tilt_slew_rate_down_rad_s;


    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if back_transition_phase == BackTransitionPhase.Idle

        % FWMode -> MCTransition handoff continuity
        tilt_target_rad = ...
            system_param.transition.back.decel_tilt_target_rad;


    % --------------------------------------------------------
    % DecelHold
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.DecelHold

        % V4: 90 deg
        tilt_target_rad = ...
            system_param.transition.back.decel_tilt_target_rad;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.TiltSweep

        % V4: 0 deg
        tilt_target_rad = ...
            system_param.transition.back.sweep_tilt_target_rad;


    % --------------------------------------------------------
    % MotorBlend
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.MotorBlend

        tilt_target_rad = ...
            system_param.transition.back.sweep_tilt_target_rad;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.Complete

        % MCMode handoff continuity
        tilt_target_rad = ...
            system_param.transition.back.sweep_tilt_target_rad;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        tilt_target_rad = ...
            system_param.transition.back.sweep_tilt_target_rad;

    end

end

end
```

## chart_349: main/Transition Manager/MATLAB Function1

ZIP member: `simulink/stateflow/chart_349.xml`

```matlab
function [transition_va_override_enable, ...
          transition_va_sp_mps] = ...
    TransitionVaCommandGenerator( ...
        flight_mode, ...
        back_transition_phase, ...
        system_param)
%#codegen
%
% ============================================================
% TransitionVaCommandGenerator
%
% Purpose:
%   Back Transition(FW -> MC) 동안 현재 transition phase에 따라
%   Airspeed Controller에 사용할 임시 airspeed setpoint policy를
%   생성한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   back_transition_phase
%       : Enum: BackTransitionPhase
%
%   system_param
%       : parameter structure from param.sldd
%
% Outputs:
%   transition_va_override_enable
%       : 기존 airspeed setpoint 대신 transition Va setpoint를
%         사용할지 여부 [boolean]
%
%   transition_va_sp_mps
%       : Back Transition용 airspeed setpoint [m/s]
%
% V4 behavior:
%   DecelHold  -> override ON,  Va SP = 15 m/s
%   TiltSweep  -> override ON,  Va SP =  8 m/s
%   MotorBlend -> override ON,  Va SP =  8 m/s
%   Complete   -> override OFF
%
%   Forward Transition에서는 Va override를 사용하지 않는다.
% ============================================================


% ============================================================
% Default outputs
% ============================================================
%
% Transition Va override는 기본적으로 비활성화한다.
%
transition_va_override_enable = false;
transition_va_sp_mps = 0.0;


% ============================================================
% Back Transition
% FW -> MC
% ============================================================
if flight_mode == VTOLFlightMode.MCTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if back_transition_phase == BackTransitionPhase.Idle

        % 아직 Back Transition phase가 시작되지 않은 상태
        transition_va_override_enable = false;
        transition_va_sp_mps = 0.0;


    % --------------------------------------------------------
    % DecelHold
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.DecelHold

        % FW configuration을 유지하면서 감속
        %
        % V4:
        % Va SP = 15 m/s
        transition_va_override_enable = true;

        transition_va_sp_mps = ...
            system_param.transition.back.decel_airspeed_target_mps;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.TiltSweep

        % Tilt를 MC 방향으로 sweep하는 동안
        % 더 낮은 airspeed target 사용
        %
        % V4:
        % Va SP = 8 m/s
        transition_va_override_enable = true;

        transition_va_sp_mps = ...
            system_param.transition.back.sweep_airspeed_target_mps;


    % --------------------------------------------------------
    % MotorBlend
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.MotorBlend

        % MC motor fade-in 과정에서도
        % TiltSweep과 동일한 Va target 유지
        %
        % V4:
        % Va SP = 8 m/s
        transition_va_override_enable = true;

        transition_va_sp_mps = ...
            system_param.transition.back.sweep_airspeed_target_mps;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.Complete

        % MCMode handoff 단계
        %
        % 더 이상 FW Airspeed Controller용 transition override를
        % 사용하지 않는다.
        transition_va_override_enable = false;
        transition_va_sp_mps = 0.0;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        % 예상하지 못한 phase에서는 override를 해제한다.
        transition_va_override_enable = false;
        transition_va_sp_mps = 0.0;

    end

end

end
```

## chart_359: main/Transition Manager/MATLAB Function2

ZIP member: `simulink/stateflow/chart_359.xml`

```matlab
function transition_surface_fw_enable = ...
    TransitionSurfacePolicyGenerator( ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase)
%#codegen
%
% ============================================================
% TransitionSurfacePolicyGenerator
%
% Purpose:
%   현재 VTOL flight mode와 Forward / Back Transition phase를
%   기반으로 transition 동안 Fixed-Wing aerodynamic surface를
%   사용할지 여부를 결정한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   forward_transition_phase
%       : Enum: ForwardTransitionPhase
%
%   back_transition_phase
%       : Enum: BackTransitionPhase
%
% Output:
%   transition_surface_fw_enable
%       : true  -> FW surface command 사용
%       : false -> transition surface command는 zero
%
% Notes:
%   - 실제 surface command의 선택/혼합은 이 함수에서 하지 않는다.
%   - 후단 Actuator/Mixing subsystem이 이 flag와 flight_mode를
%     이용하여 최종 surface_angle_rad를 결정한다.
% ============================================================


% ============================================================
% Default
% ============================================================

transition_surface_fw_enable = false;


% ============================================================
% Forward Transition
% MC -> FW
% ============================================================

if flight_mode == VTOLFlightMode.FWTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if forward_transition_phase == ForwardTransitionPhase.Idle

        transition_surface_fw_enable = false;


    % --------------------------------------------------------
    % AccelHold
    % --------------------------------------------------------
    elseif forward_transition_phase == ForwardTransitionPhase.AccelHold

        % V4:
        % 아직 FW aerodynamic surface를 사용하지 않음
        transition_surface_fw_enable = false;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif forward_transition_phase == ForwardTransitionPhase.TiltSweep

        % V4:
        % TiltSweep부터 FW surface 활성
        transition_surface_fw_enable = true;


    % --------------------------------------------------------
    % AbortReturn
    % --------------------------------------------------------
    elseif forward_transition_phase == ForwardTransitionPhase.AbortReturn

        % MC configuration으로 복귀
        transition_surface_fw_enable = false;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif forward_transition_phase == ForwardTransitionPhase.Complete

        % FWMode handoff 전까지 FW surface 유지
        transition_surface_fw_enable = true;


    % --------------------------------------------------------
    % AbortComplete
    % --------------------------------------------------------
    elseif forward_transition_phase == ForwardTransitionPhase.AbortComplete

        % MCMode handoff 전 surface 비활성
        transition_surface_fw_enable = false;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        transition_surface_fw_enable = false;

    end


% ============================================================
% Back Transition
% FW -> MC
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if back_transition_phase == BackTransitionPhase.Idle

        % FWMode -> MCTransition handoff continuity:
        % DecelHold 진입 전까지 FW surface 유지
        transition_surface_fw_enable = true;


    % --------------------------------------------------------
    % DecelHold
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.DecelHold

        transition_surface_fw_enable = true;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.TiltSweep

        transition_surface_fw_enable = true;


    % --------------------------------------------------------
    % MotorBlend
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.MotorBlend

        % MC motor blending 중에도 FW surface 유지
        transition_surface_fw_enable = true;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif back_transition_phase == BackTransitionPhase.Complete

        % MCMode handoff 전 surface zero
        transition_surface_fw_enable = false;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        transition_surface_fw_enable = false;

    end

end

end
```

## chart_368: main/Transition Manager/MATLAB Function3

ZIP member: `simulink/stateflow/chart_368.xml`

```matlab
function [ ...
    transition_mc_controller_enable, ...
    transition_fw_controller_enable, ...
    transition_mc_accel_xy_enable, ...
    transition_mc_accel_z_enable] = ...
    TransitionControllerCoordinator( ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase)
%#codegen
%
% ============================================================
% TransitionControllerCoordinator
%
% Purpose:
%   현재 VTOL flight mode와 Forward / Back Transition phase를
%   기반으로 transition 중 사용할 controller policy를 생성한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   forward_transition_phase
%       : Enum: ForwardTransitionPhase
%
%   back_transition_phase
%       : Enum: BackTransitionPhase
%
% Outputs:
%   transition_mc_controller_enable
%       : MC controller 사용 여부
%
%   transition_fw_controller_enable
%       : FW controller 사용 여부
%
%   transition_mc_accel_xy_enable
%       : MC acceleration XY-axis command 사용 여부
%
%   transition_mc_accel_z_enable
%       : MC acceleration Z-axis command 사용 여부
%
% Notes:
%   - 이 함수는 enable policy만 생성한다.
%   - reset policy는 여기서 생성하지 않는다.
%   - 실제 controller별 세부 enable/reset 변환은
%     이후 별도 계층에서 처리한다.
% ============================================================


% ============================================================
% Default policy
% ============================================================

transition_mc_controller_enable = false;
transition_fw_controller_enable = false;

transition_mc_accel_xy_enable = false;
transition_mc_accel_z_enable  = false;


% ============================================================
% Forward Transition
% MC -> FW
% ============================================================

if flight_mode == VTOLFlightMode.FWTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if forward_transition_phase == ForwardTransitionPhase.Idle

        % MCMode -> FWTransition handoff continuity
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = true;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % AccelHold
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AccelHold

        % V4:
        % MC controller 유지
        % FW controller 비활성
        % MC acceleration은 Z axis만 사용
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.TiltSweep

        % V4:
        % MC + FW controller 동시 사용
        % MC acceleration은 Z axis만 유지
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = true;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % AbortReturn
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortReturn

        % Forward abort:
        % MC controller 복구
        % FW controller 비활성
        % MC acceleration XYZ 복구
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = true;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.Complete

        % FWMode handoff policy
        transition_mc_controller_enable = false;
        transition_fw_controller_enable = true;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = false;


    % --------------------------------------------------------
    % AbortComplete
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortComplete

        % MCMode handoff policy
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = true;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        transition_mc_controller_enable = false;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = false;

    end


% ============================================================
% Back Transition
% FW -> MC
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if back_transition_phase == BackTransitionPhase.Idle

        % FWMode -> MCTransition handoff continuity
        transition_mc_controller_enable = false;
        transition_fw_controller_enable = true;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = false;


    % --------------------------------------------------------
    % DecelHold
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.DecelHold

        % V4:
        % FW controller only
        transition_mc_controller_enable = false;
        transition_fw_controller_enable = true;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = false;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.TiltSweep

        % V4:
        % FW controller only
        transition_mc_controller_enable = false;
        transition_fw_controller_enable = true;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = false;


    % --------------------------------------------------------
    % MotorBlend
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.MotorBlend

        % V4:
        % MC + FW controller 동시 사용
        % MC acceleration은 Z axis만 사용
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = true;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.Complete

        % MCMode handoff policy
        transition_mc_controller_enable = true;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = true;
        transition_mc_accel_z_enable  = true;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        transition_mc_controller_enable = false;
        transition_fw_controller_enable = false;

        transition_mc_accel_xy_enable = false;
        transition_mc_accel_z_enable  = false;

    end

end

end
```

## chart_380: main/Transition Manager/MATLAB Function4

ZIP member: `simulink/stateflow/chart_380.xml`

```matlab
function [ ...
    front_mc_weight, ...
    front_fw_weight, ...
    rear_mc_weight] = ...
    TransitionMotorMixingPolicyGenerator( ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase, ...
        tilt_angle_fr_rad, ...
        tilt_angle_fl_rad, ...
        system_param)
%#codegen
%
% ============================================================
% TransitionMotorMixingPolicyGenerator
%
% Purpose:
%   VTOL flight mode, transition phase 및 현재 tilt feedback을
%   기반으로 motor mixing weight를 생성한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   forward_transition_phase
%       : Enum: ForwardTransitionPhase
%
%   back_transition_phase
%       : Enum: BackTransitionPhase
%
%   tilt_angle_fr_rad
%       : Front-right tilt feedback [rad]
%
%   tilt_angle_fl_rad
%       : Front-left tilt feedback [rad]
%
%   system_param
%       : parameter structure from param.sldd
%
% Outputs:
%   front_mc_weight
%       : Front motors에 적용할 MC command weight [0..1]
%
%   front_fw_weight
%       : Front motors에 적용할 FW command weight [0..1]
%
%   rear_mc_weight
%       : Rear motors에 적용할 MC command weight [0..1]
%
% Notes:
%   - 실제 motor command는 여기서 계산하지 않는다.
%   - 이 함수는 mixing policy/weight만 생성한다.
%   - 실제 MC/FW motor command 조합은 후단 actuator
%     mixing subsystem에서 수행한다.
% ============================================================


% ============================================================
% Tilt average
% ============================================================

tilt_avg_rad = 0.5 * ...
    (tilt_angle_fr_rad + tilt_angle_fl_rad);


% ============================================================
% Default
% ============================================================
%
% Transition 외에서는 이 policy가 선택되지 않는 것을 전제로
% 모든 weight를 zero로 둔다.
%
front_mc_weight = 0.0;
front_fw_weight = 0.0;
rear_mc_weight  = 0.0;


% ============================================================
% Forward Transition
% MC -> FW
% ============================================================

if flight_mode == VTOLFlightMode.FWTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if forward_transition_phase == ForwardTransitionPhase.Idle

        % MCMode -> FWTransition handoff continuity
        front_mc_weight = 1.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 1.0;


    % --------------------------------------------------------
    % AccelHold
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AccelHold

        % V4:
        % 모든 motor를 MC command로 사용
        front_mc_weight = 1.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 1.0;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.TiltSweep

        % ====================================================
        % Front MC -> FW blending
        % ====================================================

        front_blend = ...
            (tilt_avg_rad - ...
             system_param.transition.fw.motor.front_blend_start_rad) / ...
            (system_param.transition.fw.motor.front_blend_end_rad - ...
             system_param.transition.fw.motor.front_blend_start_rad);

        % Saturation [0, 1]
        front_blend = min(max(front_blend, 0.0), 1.0);

        % V4 full-FW deadband
        if tilt_avg_rad >= ...
                system_param.transition.fw.motor.front_full_fw_min_rad

            front_blend = 1.0;

        end

        front_mc_weight = 1.0 - front_blend;
        front_fw_weight = front_blend;


        % ====================================================
        % Rear MC motor fade-out
        % ====================================================

        rear_progress = ...
            (tilt_avg_rad - ...
             system_param.transition.fw.motor.rear_fade_start_rad) / ...
            (system_param.transition.fw.motor.rear_fade_end_rad - ...
             system_param.transition.fw.motor.rear_fade_start_rad);

        rear_progress = min(max(rear_progress, 0.0), 1.0);

        rear_mc_weight = 1.0 - rear_progress;

        % V4 forced-zero region
        if tilt_avg_rad >= ...
                system_param.transition.fw.motor.rear_zero_min_rad

            rear_mc_weight = 0.0;

        end


    % --------------------------------------------------------
    % AbortReturn
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortReturn

        % ====================================================
        % Same V4 equations are used during reverse tilt motion.
        %
        % Tilt decreases:
        %   front FW -> MC
        %   rear zero -> MC
        % ====================================================

        front_blend = ...
            (tilt_avg_rad - ...
             system_param.transition.fw.motor.front_blend_start_rad) / ...
            (system_param.transition.fw.motor.front_blend_end_rad - ...
             system_param.transition.fw.motor.front_blend_start_rad);

        front_blend = min(max(front_blend, 0.0), 1.0);

        if tilt_avg_rad >= ...
                system_param.transition.fw.motor.front_full_fw_min_rad

            front_blend = 1.0;

        end

        front_mc_weight = 1.0 - front_blend;
        front_fw_weight = front_blend;


        rear_progress = ...
            (tilt_avg_rad - ...
             system_param.transition.fw.motor.rear_fade_start_rad) / ...
            (system_param.transition.fw.motor.rear_fade_end_rad - ...
             system_param.transition.fw.motor.rear_fade_start_rad);

        rear_progress = min(max(rear_progress, 0.0), 1.0);

        rear_mc_weight = 1.0 - rear_progress;

        if tilt_avg_rad >= ...
                system_param.transition.fw.motor.rear_zero_min_rad

            rear_mc_weight = 0.0;

        end


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.Complete

        % FWMode handoff policy
        front_mc_weight = 0.0;
        front_fw_weight = 1.0;
        rear_mc_weight  = 0.0;


    % --------------------------------------------------------
    % AbortComplete
    % --------------------------------------------------------
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortComplete

        % MCMode handoff policy
        front_mc_weight = 1.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 1.0;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        front_mc_weight = 0.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 0.0;

    end


% ============================================================
% Back Transition
% FW -> MC
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    % --------------------------------------------------------
    % Idle
    % --------------------------------------------------------
    if back_transition_phase == BackTransitionPhase.Idle

        % FWMode -> MCTransition handoff continuity
        front_mc_weight = 0.0;
        front_fw_weight = 1.0;
        rear_mc_weight  = 0.0;


    % --------------------------------------------------------
    % DecelHold
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.DecelHold

        % V4:
        % Front FW motor 유지
        % Rear motor zero
        front_mc_weight = 0.0;
        front_fw_weight = 1.0;
        rear_mc_weight  = 0.0;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.TiltSweep

        % V4:
        % Front propulsion zero
        % Rear MC motor도 아직 zero
        front_mc_weight = 0.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 0.0;


    % --------------------------------------------------------
    % MotorBlend
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.MotorBlend

        % ====================================================
        % MC motor fade-in
        %
        % 10 deg -> weight 0
        %  2 deg -> weight 1
        % ====================================================

        mc_progress = ...
            (system_param.transition.back.motor.mc_blend_start_rad - ...
             tilt_avg_rad) / ...
            (system_param.transition.back.motor.mc_blend_start_rad - ...
             system_param.transition.back.motor.mc_blend_complete_rad);

        mc_progress = min(max(mc_progress, 0.0), 1.0);

        % FW motor is no longer used in MotorBlend
        front_mc_weight = mc_progress;
        front_fw_weight = 0.0;

        % Front / Rear MC motors use same progress
        rear_mc_weight = mc_progress;


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------
    elseif back_transition_phase == ...
            BackTransitionPhase.Complete

        % MCMode handoff policy
        front_mc_weight = 1.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 1.0;


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------
    else

        front_mc_weight = 0.0;
        front_fw_weight = 0.0;
        rear_mc_weight  = 0.0;

    end

end

end
```

## chart_394: main/Transition Manager/MATLAB Function5

ZIP member: `simulink/stateflow/chart_394.xml`

```matlab
function transition_reset = TransitionResetManager(flight_mode)
%#codegen
%
% ============================================================
% TransitionResetManager
%
% Purpose:
%   현재 VTOL flight mode를 기반으로 Forward / Back Transition
%   관련 guard, monitor 및 phase manager의 lifecycle reset을
%   생성한다.
%
% Input:
%   flight_mode
%       : Enum: VTOLFlightMode
%
% Output:
%   transition_reset
%       : Bus: VTOLTransitionResetBus
%
% Bus Elements:
%   fw_entry_guard_reset
%   fw_transition_reset
%   mc_entry_guard_reset
%   mc_transition_reset
%
% Reset convention:
%   true  -> 해당 logic reset / inactive
%   false -> 해당 logic active
%
% Notes:
%   - 별도의 persistent state를 사용하지 않는다.
%   - reset은 현재 flight_mode로부터 순수하게 결정된다.
%   - Transition subsystem 외부에서 reset command를 받을
%     필요가 없다.
% ============================================================


% ============================================================
% Forward Transition Entry Guard
%
% Forward Transition 진입 조건은 MCMode에서만 활성화한다.
% ============================================================

transition_reset.fw_entry_guard_reset = ...
    flight_mode ~= VTOLFlightMode.MCMode;


% ============================================================
% Forward Transition Runtime Logic
%
% Forward Stateflow, abort detector, sweep-ready timer,
% complete-condition timer 등은 FWTransition에서만 활성화한다.
% ============================================================

transition_reset.fw_transition_reset = ...
    flight_mode ~= VTOLFlightMode.FWTransition;


% ============================================================
% Back Transition Entry Guard
%
% Back Transition 진입 조건은 FWMode에서만 활성화한다.
% ============================================================

transition_reset.mc_entry_guard_reset = ...
    flight_mode ~= VTOLFlightMode.FWMode;


% ============================================================
% Back Transition Runtime Logic
%
% Back Transition Stateflow 및 stateful runtime logic은
% MCTransition에서만 활성화한다.
% ============================================================

transition_reset.mc_transition_reset = ...
    flight_mode ~= VTOLFlightMode.MCTransition;

end
```

## chart_401: main/VTOL Actuator Mixer/MATLAB Function

ZIP member: `simulink/stateflow/chart_401.xml`

```matlab
function motor_speed_rad_s = ...
    MotorCommandMixer( ...
        motor_speed_mc_rad_s, ...
        motor_speed_fw_rad_s, ...
        ActuatorMixing)
%#codegen
%
% ============================================================
% MotorCommandMixer
%
% Purpose:
%   현재 VTOL flight mode와 transition motor mixing policy를
%   기반으로 최종 4개 motor speed command를 생성한다.
%
% Inputs:
%   motor_speed_mc_rad_s
%       : Multicopter motor speed command [4x1], rad/s
%
%   motor_speed_fw_rad_s
%       : Fixed-Wing motor speed command [4x1], rad/s
%
%   ActuatorMixing
%       : Bus: ActuatorMixingBus
%
%       Required elements:
%         ActuatorMixing.flight_mode
%
%         ActuatorMixing.MotorPolicy.front_mc_weight
%         ActuatorMixing.MotorPolicy.front_fw_weight
%         ActuatorMixing.MotorPolicy.rear_mc_weight
%
% Output:
%   motor_speed_rad_s
%       : Final motor speed command [4x1], rad/s
%
%
% Motor ordering:
%
%   MATLAB index     Physical group
%   --------------------------------
%        1           Front
%        2           Rear
%        3           Front
%        4           Rear
%
%
% Transition mixing:
%
%   Front motors:
%
%     u_front =
%         front_mc_weight * u_mc
%       + front_fw_weight * u_fw
%
%   Rear motors:
%
%     u_rear =
%         rear_mc_weight * u_mc
%
%
% Notes:
%   - Motor mixing weight 계산은 이 함수에서 하지 않는다.
%   - TransitionMotorMixingPolicyGenerator가 weight를 생성한다.
%   - Actuator saturation / physical limits는 별도 actuator
%     interface 계층에서 처리한다.
% ============================================================


% ============================================================
% Default safe command
% ============================================================

motor_speed_rad_s = zeros(4,1);


% ============================================================
% Current flight mode
% ============================================================

flight_mode = ActuatorMixing.flightMode;


% ============================================================
% Engine Off
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    % EngineOff에서는 모든 motor 정지
    motor_speed_rad_s = zeros(4,1);


% ============================================================
% Idle
% ============================================================

elseif flight_mode == VTOLFlightMode.Idle

    % Idle thrust / spool policy는 upstream MC command에서
    % 생성된다고 가정한다.
    motor_speed_rad_s = motor_speed_mc_rad_s;


% ============================================================
% Multicopter Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.MCMode

    % 모든 motor는 MC command 사용
    motor_speed_rad_s = motor_speed_mc_rad_s;


% ============================================================
% Forward Transition
% MC -> FW
% ============================================================

elseif flight_mode == VTOLFlightMode.FWTransition

    % --------------------------------------------------------
    % Read transition motor mixing policy
    % --------------------------------------------------------

    front_mc_weight = ...
        ActuatorMixing.MotorPolicy.front_mc_weight;

    front_fw_weight = ...
        ActuatorMixing.MotorPolicy.front_fw_weight;

    rear_mc_weight = ...
        ActuatorMixing.MotorPolicy.rear_mc_weight;


    % --------------------------------------------------------
    % Defensive weight saturation
    % --------------------------------------------------------

    front_mc_weight = ...
        min(max(front_mc_weight, 0.0), 1.0);

    front_fw_weight = ...
        min(max(front_fw_weight, 0.0), 1.0);

    rear_mc_weight = ...
        min(max(rear_mc_weight, 0.0), 1.0);


    % --------------------------------------------------------
    % Front motors: indices 1 and 3
    %
    % MC -> FW blending
    % --------------------------------------------------------

    motor_speed_rad_s(1) = ...
        front_mc_weight * motor_speed_mc_rad_s(1) + ...
        front_fw_weight * motor_speed_fw_rad_s(1);

    motor_speed_rad_s(3) = ...
        front_mc_weight * motor_speed_mc_rad_s(3) + ...
        front_fw_weight * motor_speed_fw_rad_s(3);


    % --------------------------------------------------------
    % Rear motors: indices 2 and 4
    %
    % MC fade-out
    % --------------------------------------------------------

    motor_speed_rad_s(2) = ...
        rear_mc_weight * motor_speed_mc_rad_s(2);

    motor_speed_rad_s(4) = ...
        rear_mc_weight * motor_speed_mc_rad_s(4);


% ============================================================
% Fixed-Wing Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.FWMode

    % Front motors use FW command.
    %
    % Rear motors are explicitly forced to zero so that the
    % actuator contract does not depend on the unused rear
    % elements of motor_speed_fw_rad_s.

    motor_speed_rad_s(1) = motor_speed_fw_rad_s(1);
    motor_speed_rad_s(2) = 0.0;

    motor_speed_rad_s(3) = motor_speed_fw_rad_s(3);
    motor_speed_rad_s(4) = 0.0;


% ============================================================
% Back Transition
% FW -> MC
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    % --------------------------------------------------------
    % Read transition motor mixing policy
    % --------------------------------------------------------

    front_mc_weight = ...
        ActuatorMixing.MotorPolicy.front_mc_weight;

    front_fw_weight = ...
        ActuatorMixing.MotorPolicy.front_fw_weight;

    rear_mc_weight = ...
        ActuatorMixing.MotorPolicy.rear_mc_weight;


    % --------------------------------------------------------
    % Defensive weight saturation
    % --------------------------------------------------------

    front_mc_weight = ...
        min(max(front_mc_weight, 0.0), 1.0);

    front_fw_weight = ...
        min(max(front_fw_weight, 0.0), 1.0);

    rear_mc_weight = ...
        min(max(rear_mc_weight, 0.0), 1.0);


    % --------------------------------------------------------
    % Front motors: indices 1 and 3
    %
    % Depending on BackTransitionPhase, MotorPolicy gives:
    %
    % DecelHold:
    %   MC = 0, FW = 1
    %
    % TiltSweep:
    %   MC = 0, FW = 0
    %
    % MotorBlend:
    %   MC = 0 -> 1, FW = 0
    %
    % Complete:
    %   MC = 1, FW = 0
    % --------------------------------------------------------

    motor_speed_rad_s(1) = ...
        front_mc_weight * motor_speed_mc_rad_s(1) + ...
        front_fw_weight * motor_speed_fw_rad_s(1);

    motor_speed_rad_s(3) = ...
        front_mc_weight * motor_speed_mc_rad_s(3) + ...
        front_fw_weight * motor_speed_fw_rad_s(3);


    % --------------------------------------------------------
    % Rear motors
    % --------------------------------------------------------

    motor_speed_rad_s(2) = ...
        rear_mc_weight * motor_speed_mc_rad_s(2);

    motor_speed_rad_s(4) = ...
        rear_mc_weight * motor_speed_mc_rad_s(4);


% ============================================================
% Defensive fallback
% ============================================================

else

    motor_speed_rad_s = zeros(4,1);

end

end
```

## chart_410: main/VTOL Actuator Mixer/MATLAB Function1

ZIP member: `simulink/stateflow/chart_410.xml`

```matlab
function tilt_angle_rad = ...
    TiltCommandMixer(ActuatorMixing)
%#codegen
%
% ============================================================
% TiltCommandMixer
%
% Purpose:
%   Actuator mixing policy에서 생성된 공통 tilt command를
%   Front-Right / Front-Left tilt actuator command로 확장한다.
%
% Input:
%   ActuatorMixing
%       : Bus: ActuatorMixingBus
%
%       Required element:
%         ActuatorMixing.TiltPolicy.candidate_rad
%
% Output:
%   tilt_angle_rad
%       : Final tilt actuator command [2x1], rad
%
% Tilt ordering:
%   1 : Front-Right
%   2 : Front-Left
%
% Notes:
%   - flight mode / transition phase 판단은 이 함수에서 하지 않는다.
%   - TiltPolicy.candidate_rad는 upstream Tilt Policy Generator가
%     이미 현재 flight mode와 transition phase를 반영하여 생성한다.
% ============================================================


% ============================================================
% Common tilt command
% ============================================================

tilt_candidate_rad = ...
    ActuatorMixing.TiltPolicy.candidate_rad;


% ============================================================
% FR / FL actuator command
% ============================================================

tilt_angle_rad = [ ...
    tilt_candidate_rad;
    tilt_candidate_rad];

end
```

## chart_417: main/VTOL Actuator Mixer/MATLAB Function2

ZIP member: `simulink/stateflow/chart_417.xml`

```matlab
function surface_angle_rad = ...
    SurfaceCommandMixer( ...
        surface_angle_fw_rad, ...
        ActuatorMixing)
%#codegen
%
% ============================================================
% SurfaceCommandMixer
%
% Purpose:
%   현재 VTOL flight mode와 transition surface policy를
%   기반으로 최종 aerodynamic surface command를 생성한다.
%
% Inputs:
%   surface_angle_fw_rad
%       : Fixed-Wing surface command [3x1], rad
%
%   ActuatorMixing
%       : Bus: ActuatorMixingBus
%
%       Required elements:
%         ActuatorMixing.flight_mode
%         ActuatorMixing.SurfacePolicy.fw_enable
%
% Output:
%   surface_angle_rad
%       : Final surface actuator command [3x1], rad
%
% Policy:
%   EngineOff     -> zero
%   Idle          -> zero
%   MCMode        -> zero
%
%   FWTransition  ->
%       SurfacePolicy.fw_enable == true  : FW surface
%       SurfacePolicy.fw_enable == false : zero
%
%   FWMode        -> FW surface
%
%   MCTransition  ->
%       SurfacePolicy.fw_enable == true  : FW surface
%       SurfacePolicy.fw_enable == false : zero
%
% Notes:
%   - transition phase 판단은 여기서 다시 하지 않는다.
%   - phase별 surface 활성화 여부는 upstream
%     TransitionSurfacePolicyGenerator가 결정한다.
%   - physical saturation은 별도 Actuator Interface에서
%     수행한다.
% ============================================================


% ============================================================
% Default safe command
% ============================================================

surface_angle_rad = zeros(3,1);


% ============================================================
% Current flight mode
% ============================================================

flight_mode = ActuatorMixing.flightMode;


% ============================================================
% Engine Off
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    surface_angle_rad = zeros(3,1);


% ============================================================
% Idle
% ============================================================

elseif flight_mode == VTOLFlightMode.Idle

    surface_angle_rad = zeros(3,1);


% ============================================================
% Multicopter Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.MCMode

    surface_angle_rad = zeros(3,1);


% ============================================================
% Forward Transition
% ============================================================

elseif flight_mode == VTOLFlightMode.FWTransition

    if ActuatorMixing.SurfacePolicy.fw_enable
        surface_angle_rad = surface_angle_fw_rad;
    else
        surface_angle_rad = zeros(3,1);
    end


% ============================================================
% Fixed-Wing Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.FWMode

    % Normal FW mode always uses FW aerodynamic surfaces.
    surface_angle_rad = surface_angle_fw_rad;


% ============================================================
% Back Transition
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    if ActuatorMixing.SurfacePolicy.fw_enable
        surface_angle_rad = surface_angle_fw_rad;
    else
        surface_angle_rad = zeros(3,1);
    end


% ============================================================
% Defensive fallback
% ============================================================

else

    surface_angle_rad = zeros(3,1);

end

end
```

## chart_425: main/Control Flags Manager/MATLAB Function

ZIP member: `simulink/stateflow/chart_425.xml`

```matlab
function ControllerFlags = ...
    ControllerFlagCoordinator( ...
        flight_mode, ...
        transition_mc_enable, ...
        transition_fw_enable, ...
        transition_mc_accel_xy_enable, ...
        transition_mc_accel_z_enable, ...
        xy_use_vel_cmd, ...
        z_use_vel_cmd)
%#codegen
%
% ============================================================
% ControllerFlagCoordinator
%
% Purpose:
%   현재 VTOL flight mode와 Transition controller policy를
%   기반으로 MC/FW controller의 상세 enable/reset flag를
%   생성한다.
%
% Key concept:
%
%   Controller participation
%       !=
%   Acceleration-axis participation
%
% Example:
%   Forward AccelHold / TiltSweep
%
%       MC controller     : ON
%       MC XY accel       : OFF
%       MC Z accel        : ON
%
%       X/Y Velocity I_enable : ON
%       X/Y Velocity I_reset  : ON
%
%       Z Velocity I_enable   : ON
%       Z Velocity I_reset    : OFF
%
% Inputs:
%
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   transition_mc_enable
%       : Transition 중 MC controller participation
%
%   transition_fw_enable
%       : Transition 중 FW controller participation
%
%   transition_mc_accel_xy_enable
%       : Transition 중 MC acceleration XY 사용 여부
%
%   transition_mc_accel_z_enable
%       : Transition 중 MC acceleration Z 사용 여부
%
%   xy_use_vel_cmd
%       : MC Position Controller XY command-source selector
%
%   z_use_vel_cmd
%       : MC Position Controller Z command-source selector
%
% Output:
%
%   ControllerFlags
%       : Bus: ControllerFlagsBus
%
% Notes:
%   - Motor EngineOff / Idle / spool 처리는 별도 계층에서 수행.
%   - Va setpoint override도 별도 Airspeed Policy에서 수행.
%   - Bus field assignment 순서는 ControllerFlagsBus 정의와
%     동일하게 유지한다.
% ============================================================


% ============================================================
% 1. Boolean input normalization
% ============================================================

transition_mc_b = ...
    (transition_mc_enable ~= 0);

transition_fw_b = ...
    (transition_fw_enable ~= 0);

transition_xy_b = ...
    (transition_mc_accel_xy_enable ~= 0);

transition_z_b = ...
    (transition_mc_accel_z_enable ~= 0);

xy_use_vel_cmd_b = ...
    (xy_use_vel_cmd ~= 0);

z_use_vel_cmd_b = ...
    (z_use_vel_cmd ~= 0);


% ============================================================
% 2. High-level default policy
% ============================================================

mc_enable = false;
fw_enable = false;

mc_accel_xy_enable = false;
mc_accel_z_enable  = false;


% ============================================================
% 3. Flight mode -> controller participation
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    % --------------------------------------------------------
    % V4 behavior:
    %
    % MC controller remains active.
    % Motor hard-stop is handled separately.
    % --------------------------------------------------------

    mc_enable = true;
    fw_enable = false;

    mc_accel_xy_enable = true;
    mc_accel_z_enable  = true;


elseif flight_mode == VTOLFlightMode.Idle

    % --------------------------------------------------------
    % V4 behavior:
    %
    % MC controller continues computing.
    % Motor output is restricted by idle/spool logic.
    % --------------------------------------------------------

    mc_enable = true;
    fw_enable = false;

    mc_accel_xy_enable = true;
    mc_accel_z_enable  = true;


elseif flight_mode == VTOLFlightMode.MCMode

    % --------------------------------------------------------
    % Normal MC mode
    % --------------------------------------------------------

    mc_enable = true;
    fw_enable = false;

    mc_accel_xy_enable = true;
    mc_accel_z_enable  = true;


elseif flight_mode == VTOLFlightMode.FWTransition

    % --------------------------------------------------------
    % Forward Transition
    %
    % Detailed policy is generated by Transition Manager.
    % --------------------------------------------------------

    mc_enable = transition_mc_b;
    fw_enable = transition_fw_b;

    mc_accel_xy_enable = transition_xy_b;
    mc_accel_z_enable  = transition_z_b;


elseif flight_mode == VTOLFlightMode.FWMode

    % --------------------------------------------------------
    % Normal Fixed-Wing mode
    % --------------------------------------------------------

    mc_enable = false;
    fw_enable = true;

    mc_accel_xy_enable = false;
    mc_accel_z_enable  = false;


elseif flight_mode == VTOLFlightMode.MCTransition

    % --------------------------------------------------------
    % Back Transition
    %
    % Detailed policy is generated by Transition Manager.
    % --------------------------------------------------------

    mc_enable = transition_mc_b;
    fw_enable = transition_fw_b;

    mc_accel_xy_enable = transition_xy_b;
    mc_accel_z_enable  = transition_z_b;

end


% ============================================================
% 4. Defensive axis participation
%
% MC controller가 OFF이면 acceleration axis도 강제로 OFF.
% ============================================================

mc_accel_xy_active = ...
    mc_enable && mc_accel_xy_enable;

mc_accel_z_active = ...
    mc_enable && mc_accel_z_enable;


% ============================================================
% 5. MC.AccelGate
%
% Bus element order:
%
%   mc_accel_enable
%   xy_accel_enable
%   z_accel_enable
% ============================================================

ControllerFlags.MC.AccelGate.mc_accel_enable = ...
    mc_enable;

ControllerFlags.MC.AccelGate.xy_accel_enable = ...
    mc_accel_xy_active;

ControllerFlags.MC.AccelGate.z_accel_enable = ...
    mc_accel_z_active;


% ============================================================
% 6. MC.AttRate
%
% Bus element order:
%
%   FF_enable
%   I_enable
%   I_reset
%   diff_reset
% ============================================================

ControllerFlags.MC.AttRate.FF_enable = ...
    mc_enable;

ControllerFlags.MC.AttRate.I_enable = ...
    mc_enable;

ControllerFlags.MC.AttRate.I_reset = ...
    ~mc_enable;

ControllerFlags.MC.AttRate.diff_reset = ...
    ~mc_enable;


% ============================================================
% 7. MC.Velocity
%
% Bus element order:
%
%   FF_enable
%   diff_reset
%   diff_sp_reset
%   X_I_enable
%   X_I_reset
%   Y_I_enable
%   Y_I_reset
%   Z_I_enable
%   Z_I_reset
%
%
% Important:
%
% Forward AccelHold / TiltSweep:
%
%   X/Y I_enable = true
%   X/Y I_reset  = true
%
%   Z I_enable   = true
%   Z I_reset    = false
%
% 즉 controller-level enable과 axis-state reset은
% 서로 다른 개념이다.
% ============================================================

ControllerFlags.MC.Velocity.FF_enable = ...
    mc_enable;

ControllerFlags.MC.Velocity.diff_reset = ...
    ~mc_enable;

ControllerFlags.MC.Velocity.diff_sp_reset = ...
    ~mc_enable;


% ------------------------------------------------------------
% X axis
% ------------------------------------------------------------

ControllerFlags.MC.Velocity.X_I_enable = ...
    mc_enable;

ControllerFlags.MC.Velocity.X_I_reset = ...
    ~mc_accel_xy_active;


% ------------------------------------------------------------
% Y axis
% ------------------------------------------------------------

ControllerFlags.MC.Velocity.Y_I_enable = ...
    mc_enable;

ControllerFlags.MC.Velocity.Y_I_reset = ...
    ~mc_accel_xy_active;


% ------------------------------------------------------------
% Z axis
% ------------------------------------------------------------

ControllerFlags.MC.Velocity.Z_I_enable = ...
    mc_enable;

ControllerFlags.MC.Velocity.Z_I_reset = ...
    ~mc_accel_z_active;


% ============================================================
% 8. MC.Position
%
% Bus element order:
%
%   xy_use_vel_cmd
%   z_use_vel_cmd
%   FF_enable
%   FF_SP_reset
%
% Command-source selection은 controller participation에서
% 파생하지 않고 외부 Command/Setpoint Coordinator 결과를
% 그대로 사용한다.
% ============================================================

ControllerFlags.MC.Position.xy_use_vel_cmd = ...
    xy_use_vel_cmd_b;

ControllerFlags.MC.Position.z_use_vel_cmd = ...
    z_use_vel_cmd_b;

ControllerFlags.MC.Position.FF_enable = ...
    mc_enable;

ControllerFlags.MC.Position.FF_SP_reset = ...
    ~mc_enable;


% ============================================================
% 9. FW.AttRate
%
% Bus element order:
%
%   FF_enable
%   I_enable
%   I_reset
%   diff_reset
% ============================================================

ControllerFlags.FW.AttRate.FF_enable = ...
    fw_enable;

ControllerFlags.FW.AttRate.I_enable = ...
    fw_enable;

ControllerFlags.FW.AttRate.I_reset = ...
    ~fw_enable;

ControllerFlags.FW.AttRate.diff_reset = ...
    ~fw_enable;


% ============================================================
% 10. FW.Attitude
%
% Bus element order:
%
%   I_enable
%   I_reset
%   d_filter_reset
% ============================================================

ControllerFlags.FW.Attitude.I_enable = ...
    fw_enable;

ControllerFlags.FW.Attitude.I_reset = ...
    ~fw_enable;

ControllerFlags.FW.Attitude.d_filter_reset = ...
    ~fw_enable;


% ============================================================
% 11. FW.Va
%
% Bus element order:
%
%   I_enable
%   I_reset
%
% Va controller participation과 Va setpoint override는
% 서로 독립적이다.
% ============================================================

ControllerFlags.FW.Va.I_enable = ...
    fw_enable;

ControllerFlags.FW.Va.I_reset = ...
    ~fw_enable;


% ============================================================
% 12. FW.ClimbRate
%
% Bus element order:
%
%   I_enable
%   I_reset
% ============================================================

ControllerFlags.FW.ClimbRate.I_enable = ...
    fw_enable;

ControllerFlags.FW.ClimbRate.I_reset = ...
    ~fw_enable;

end
```

## chart_438: main/VTOL Actuator Mixer/MATLAB Function3

ZIP member: `simulink/stateflow/chart_438.xml`

```matlab
function motor_speed_mc_spooled_rad_s = ...
    MCMotorSpoolManager( ...
        flight_mode, ...
        motor_speed_mc_raw_rad_s, ...
        mc_param, ...
        actuator_param, ...
        system_param)
%#codegen
%
% ============================================================
% MCMotorSpoolManager
%
% Purpose:
%   flight_mode에 따라 MC motor command의
%   EngineOff / Idle / Flight spool 상태를 관리한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   motor_speed_mc_raw_rad_s
%       : Raw MC motor speed command [4x1], rad/s
%
% Parameters:
%   mc_param
%       : parameter structure from param.sldd
%
%   actuator_param
%       : parameter structure from param.sldd
%
%   system_param
%       : parameter structure from param.sldd
%
% Output:
%   motor_speed_mc_spooled_rad_s
%       : Spool-conditioned MC motor speed [4x1], rad/s
%
%
% Mode policy:
%
%   EngineOff
%       -> immediate motor hard zero
%       -> internal gamma = 0
%
%   Idle
%       -> gamma target = 0
%       -> idle thrust command
%
%   MCMode
%   FWTransition
%   FWMode
%   MCTransition
%       -> gamma target = 1
%       -> full MC command available
%
%
% Mixing:
%
%   F_spooled =
%       (1-gamma)*F_idle
%       + gamma*F_mc_raw
%
%   omega_spooled =
%       sqrt(F_spooled / motor_constant)
%
% Notes:
%   - gamma는 persistent internal state로만 관리한다.
%   - transition motor blending은 여기서 하지 않는다.
%   - MC/FW blending은 후단 MotorCommandMixer가 담당한다.
%   - EngineOff hard zero를 여기서 한 번 보장한다.
% ============================================================


% ============================================================
% Persistent spool state
% ============================================================

persistent gamma_mem

if isempty(gamma_mem)
    gamma_mem = 0.0;
end


% ============================================================
% Parameters
% ============================================================

Ts = ...
    system_param.sample_time.transition_manager_s;

spool_up_time_s = ...
    mc_param.motor_spool.spool_up_time_s;

spool_down_time_s = ...
    mc_param.motor_spool.spool_down_time_s;

idle_thrust_n = ...
    mc_param.motor_spool.idle_thrust_n;

motor_constant = ...
    actuator_param.motor_constant;


% ============================================================
% Defensive parameter handling
% ============================================================

Ts = max(Ts, 1.0e-6);

spool_up_time_s = ...
    max(spool_up_time_s, Ts);

spool_down_time_s = ...
    max(spool_down_time_s, Ts);

motor_constant = ...
    max(motor_constant, 1.0e-12);

idle_thrust_n = ...
    max(idle_thrust_n, 0.0);

motor_speed_mc_raw_rad_s = ...
    max(motor_speed_mc_raw_rad_s, 0.0);


% ============================================================
% EngineOff
%
% Hard stop:
%   motor = 0 immediately
%   internal gamma state reset to zero
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    gamma_mem = 0.0;

    motor_speed_mc_spooled_rad_s = ...
        zeros(4,1);

    return
end


% ============================================================
% Determine spool target
% ============================================================

if flight_mode == VTOLFlightMode.Idle

    % Idle:
    % full-control contribution을 제거하고
    % idle thrust 쪽으로 내려간다.
    gamma_target = 0.0;

else

    % MCMode / FWTransition / FWMode / MCTransition
    %
    % 비행 상태에서는 full spool availability를 유지한다.
    gamma_target = 1.0;

end


% ============================================================
% Gamma slew
% ============================================================

if gamma_target > gamma_mem

    % --------------------------------------------------------
    % Spool-up
    % --------------------------------------------------------

    gamma_step = ...
        Ts / spool_up_time_s;

    gamma_mem = ...
        min(gamma_mem + gamma_step, gamma_target);


elseif gamma_target < gamma_mem

    % --------------------------------------------------------
    % Spool-down
    % --------------------------------------------------------

    gamma_step = ...
        Ts / spool_down_time_s;

    gamma_mem = ...
        max(gamma_mem - gamma_step, gamma_target);

end


% ============================================================
% Clamp internal gamma state
% ============================================================

gamma_mem = ...
    min(max(gamma_mem, 0.0), 1.0);


% ============================================================
% Raw MC motor speed -> thrust
%
% F = k * omega^2
% ============================================================

mc_thrust_raw_n = ...
    motor_constant .* ...
    (motor_speed_mc_raw_rad_s .^ 2);


% ============================================================
% Idle <-> Full-control blending
% ============================================================

motor_thrust_spooled_n = ...
    (1.0 - gamma_mem) .* idle_thrust_n + ...
    gamma_mem .* mc_thrust_raw_n;


% ============================================================
% Ensure non-negative thrust
% ============================================================

motor_thrust_spooled_n = ...
    max(motor_thrust_spooled_n, 0.0);


% ============================================================
% Thrust -> motor speed
% ============================================================

motor_speed_mc_spooled_rad_s = ...
    sqrt(motor_thrust_spooled_n ./ motor_constant);

end
```

## chart_449: main/Battery Model/MATLAB Function

ZIP member: `simulink/stateflow/chart_449.xml`

```matlab
function [SOC_cells, ...
          SOC_pack, ...
          DOD_pack, ...
          SOC_op, ...
          DOD_op, ...
          low_cell_idx, ...
          low_batt] = ...
    calc_pack_soc(q_C, battery_param)
%#codegen
%
% ============================================================
% calc_pack_soc
%
% Purpose:
%   12-series battery pack의 개별 cell remaining charge를
%   이용하여 physical / operational SOC 및 DOD를 계산한다.
%
% Input:
%   q_C
%       : remaining charge of each cell [C]
%         size = [12x1]
%
% Parameter:
%   battery_param
%       : parameter structure from param.sldd
%
% Outputs:
%   SOC_cells
%       : individual cell physical SOC [0..1]
%
%   SOC_pack
%       : pack physical SOC [0..1]
%         minimum-cell SOC 기준
%
%   DOD_pack
%       : physical depth of discharge [0..1]
%
%   SOC_op
%       : operational SOC [0..1]
%
%   DOD_op
%       : operational depth of discharge [0..1]
%
%   low_cell_idx
%       : lowest-SOC cell index
%
%   low_batt
%       : physical SOC <= reserve ratio
% ============================================================


% ============================================================
% Parameters
% ============================================================

C_Ah = ...
    battery_param.cell.capacity_ah;

reserve_ratio = ...
    battery_param.soc.reserve_ratio;


% ============================================================
% Ah -> Coulomb
% ============================================================

C_C = C_Ah * 3600.0;


% ============================================================
% Individual cell SOC
% ============================================================

SOC_cells = zeros(12,1);

for i = 1:12

    SOC_cells(i) = ...
        q_C(i) / C_C;

    if SOC_cells(i) > 1.0

        SOC_cells(i) = 1.0;

    elseif SOC_cells(i) < 0.0

        SOC_cells(i) = 0.0;

    end

end


% ============================================================
% Pack SOC
%
% Conservative definition:
%   pack SOC = minimum cell SOC
% ============================================================

[SOC_pack, idx] = ...
    min(SOC_cells);

low_cell_idx = ...
    uint8(idx);


% ============================================================
% Physical DOD
% ============================================================

DOD_pack = ...
    1.0 - SOC_pack;


% ============================================================
% Operational SOC
%
% Example:
%   reserve_ratio = 0.20
%
%   physical SOC = 1.00 -> operational SOC = 1.00
%   physical SOC = 0.20 -> operational SOC = 0.00
% ============================================================

SOC_op = ...
    (SOC_pack - reserve_ratio) / ...
    (1.0 - reserve_ratio);


% ============================================================
% Clamp operational SOC
% ============================================================

if SOC_op > 1.0

    SOC_op = 1.0;

elseif SOC_op < 0.0

    SOC_op = 0.0;

end


% ============================================================
% Operational DOD
% ============================================================

DOD_op = ...
    1.0 - SOC_op;


% ============================================================
% Low battery
% ============================================================

low_batt = ...
    SOC_pack <= reserve_ratio;

end
```

## chart_463: main/Vehicle State & Telemetry Interface/MATLAB Function

ZIP member: `simulink/stateflow/chart_463.xml`

```matlab
function data128 = ...
    TelemetryPacketBuilder( ...
        simulation_time_s, ...
        LLA, ...
        Xe, ...
        Va_mps, ...
        heading_deg_360, ...
        pack_voltage_v, ...
        soc_pack, ...
        flight_mode)
%#codegen
%
% ============================================================
% TelemetryPacketBuilder
%
% Purpose:
%   V7 Vehicle States, Battery Status, VTOLFlightMode를
%   이용하여 기존 GMS telemetry protocol과 동일한 의미의
%   12개 데이터를 생성하고 Float64MultiArray용
%   128x1 double vector로 packing한다.
%
% Inputs:
%
%   simulation_time_s
%       : simulation time [s]
%
%   LLA
%       : [3x1]
%         LLA(1) = latitude
%         LLA(2) = longitude
%         LLA(3) = altitude
%
%   Xe
%       : [3x1] NED position [m]
%
%         Xe(1) = North
%         Xe(2) = East
%         Xe(3) = Down
%
%   Va_mps
%       : airspeed [m/s]
%
%   heading_deg_360
%       : heading [deg], 0~360
%
%   pack_voltage_v
%       : battery pack voltage [V]
%
%   soc_pack
%       : physical battery pack SOC [0~1]
%
%   flight_mode
%       : Enum: VTOLFlightMode
%
% Output:
%
%   data128
%       : [128x1] double
%
%
% GMS telemetry mapping:
%
%   ROS/GMS index     MATLAB index
%   ---------------------------------------------
%   data[0]           data128(1)   simulation time
%   data[1]           data128(2)   latitude
%   data[2]           data128(3)   longitude
%   data[3]           data128(4)   altitude
%   data[4]           data128(5)   relative altitude
%   data[5]           data128(6)   Va
%   data[6]           data128(7)   heading deg
%   data[7]           data128(8)   arm flag
%   data[8]           data128(9)   flight enable
%   data[9]           data128(10)  pack voltage
%   data[10]          data128(11)  pack SOC
%   data[11]          data128(12)  vehicle status code
%
%
% Vehicle status code:
%
%   0 = DISARMED
%   1 = ARMED
%   2 = MC_MODE_FLYING
%   3 = FW_MODE_FLYING
%   4 = TRANSITION
%   5 = BACKTRANSITION
%   6 = INVALID_STATE
%
% ============================================================


% ============================================================
% 1. Fixed output allocation
% ============================================================

data128 = zeros(128,1);


% ============================================================
% 2. Vehicle-state extraction
% ============================================================

latitude  = LLA(1);
longitude = LLA(2);
altitude  = LLA(3);


% ------------------------------------------------------------
% Relative altitude
%
% Xe uses NED coordinates:
%   +Z = Down
%
% 따라서 takeoff/local-origin 기준 상대 고도는 -Xe(3).
% ------------------------------------------------------------

relative_altitude_m = ...
    -Xe(3);


% ============================================================
% 3. Telemetry status defaults
% ============================================================

arm_flag = false;
flight_enable = false;

vehicle_status_code = uint8(6);


% ============================================================
% 4. V7 flight mode -> legacy GMS telemetry meaning
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    % DISARMED
    arm_flag = false;
    flight_enable = false;

    vehicle_status_code = uint8(0);


elseif flight_mode == VTOLFlightMode.Idle

    % ARMED / IDLE
    arm_flag = true;
    flight_enable = false;

    vehicle_status_code = uint8(1);


elseif flight_mode == VTOLFlightMode.MCMode

    % MC MODE FLYING
    arm_flag = true;
    flight_enable = true;

    vehicle_status_code = uint8(2);


elseif flight_mode == VTOLFlightMode.FWTransition

    % FORWARD TRANSITION
    arm_flag = true;
    flight_enable = true;

    vehicle_status_code = uint8(4);


elseif flight_mode == VTOLFlightMode.FWMode

    % FW MODE FLYING
    arm_flag = true;
    flight_enable = true;

    vehicle_status_code = uint8(3);


elseif flight_mode == VTOLFlightMode.MCTransition

    % BACK TRANSITION
    arm_flag = true;
    flight_enable = true;

    vehicle_status_code = uint8(5);

end


% ============================================================
% 5. Pack telemetry payload
% ============================================================

data128(1) = ...
    double(simulation_time_s);

data128(2) = ...
    double(latitude);

data128(3) = ...
    double(longitude);

data128(4) = ...
    double(altitude);

data128(5) = ...
    double(relative_altitude_m);

data128(6) = ...
    double(Va_mps);

data128(7) = ...
    double(heading_deg_360);

data128(8) = ...
    double(arm_flag);

data128(9) = ...
    double(flight_enable);

data128(10) = ...
    double(pack_voltage_v);

data128(11) = ...
    double(soc_pack);

data128(12) = ...
    double(vehicle_status_code);


% ============================================================
% data128(13:128) remain zero.
% ============================================================

end
```

## chart_477: main/Vehicle State & Telemetry Interface/MATLAB Function1

ZIP member: `simulink/stateflow/chart_477.xml`

```matlab
function data128 = ...
    MissionComputerTelemetryBuilder( ...
        simulation_time_s, ...
        Xe, ...
        LLA, ...
        Ve, ...
        ground_speed_mps, ...
        course_rad, ...
        Va_mps, ...
        euler_rad, ...
        heading_deg_360, ...
        tilt_angle_fl_deg, ...
        tilt_angle_fr_deg, ...
        soc_pack, ...
        soc_operational, ...
        pack_voltage_v, ...
        pack_current_a, ...
        low_batt, ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase)
%#codegen
%
% ============================================================
% MissionComputerTelemetryBuilder
%
% Purpose:
%   Mission Computer가 경로 계획, 상위 명령, VTOL mode 관리,
%   energy management 등에 사용할 vehicle-state 정보를
%   std_msgs/Float64MultiArray용 [128x1] double vector로
%   packing한다.
%
% Output:
%   data128 : [128x1] double
%
%   data128(1:27)   = valid mission telemetry
%   data128(28:128) = zero padding
%
%
% IMPORTANT:
%   MATLAB indexing starts from 1.
%
%   ROS/Python:
%       data[0]
%
%   corresponds to:
%       data128(1)
%
% ============================================================


% ============================================================
% Fixed output allocation
% ============================================================

data128 = zeros(128,1);


% ============================================================
% Navigation / Time
% ============================================================

% data[0] : Simulation time [s]
data128(1) = ...
    double(simulation_time_s);


% ------------------------------------------------------------
% Local NED position [m]
% ------------------------------------------------------------

% data[1] : North
data128(2) = ...
    double(Xe(1));

% data[2] : East
data128(3) = ...
    double(Xe(2));

% data[3] : Down
data128(4) = ...
    double(Xe(3));


% ------------------------------------------------------------
% Global position
%
% LLA:
%   1 = latitude
%   2 = longitude
%   3 = altitude
% ------------------------------------------------------------

% data[4]
data128(5) = ...
    double(LLA(1));

% data[5]
data128(6) = ...
    double(LLA(2));

% data[6]
data128(7) = ...
    double(LLA(3));


% ============================================================
% Velocity / Navigation
% ============================================================

% ------------------------------------------------------------
% Earth-frame velocity [m/s]
% ------------------------------------------------------------

% data[7] : V_N
data128(8) = ...
    double(Ve(1));

% data[8] : V_E
data128(9) = ...
    double(Ve(2));

% data[9] : V_D
data128(10) = ...
    double(Ve(3));


% data[10] : Ground speed [m/s]
data128(11) = ...
    double(ground_speed_mps);


% data[11] : Course [rad]
data128(12) = ...
    double(course_rad);


% data[12] : Airspeed Va [m/s]
data128(13) = ...
    double(Va_mps);


% ============================================================
% Attitude
% ============================================================

% ------------------------------------------------------------
% Euler angle [rad]
%
% euler_rad:
%   1 = roll
%   2 = pitch
%   3 = yaw
% ------------------------------------------------------------

% data[13] : roll
data128(14) = ...
    double(euler_rad(1));

% data[14] : pitch
data128(15) = ...
    double(euler_rad(2));

% data[15] : yaw
data128(16) = ...
    double(euler_rad(3));


% data[16] : heading [deg, 0~360]
data128(17) = ...
    double(heading_deg_360);


% ============================================================
% VTOL Configuration
% ============================================================

% data[17] : Front-left tilt angle [deg]
data128(18) = ...
    double(tilt_angle_fl_deg);


% data[18] : Front-right tilt angle [deg]
data128(19) = ...
    double(tilt_angle_fr_deg);


% ============================================================
% Battery / Energy
% ============================================================

% data[19] : Physical pack SOC [0~1]
data128(20) = ...
    double(soc_pack);


% data[20] : Operational SOC [0~1]
data128(21) = ...
    double(soc_operational);


% data[21] : Pack voltage [V]
data128(22) = ...
    double(pack_voltage_v);


% data[22] : Pack current [A]
data128(23) = ...
    double(pack_current_a);


% data[23] : Low-battery flag
%             0 = normal
%             1 = low battery
data128(24) = ...
    double(low_batt);


% ============================================================
% VTOL Mode / Transition State
% ============================================================

% ------------------------------------------------------------
% flight_mode
%
% VTOLFlightMode:
%   EngineOff
%   Idle
%   MCMode
%   FWTransition
%   FWMode
%   MCTransition
% ------------------------------------------------------------

% data[24]
data128(25) = ...
    double(uint8(flight_mode));


% ------------------------------------------------------------
% Forward Transition Phase
%
% ForwardTransitionPhase:
%   Idle
%   AccelHold
%   TiltSweep
%   AbortReturn
%   Complete
%   AbortComplete
% ------------------------------------------------------------

% data[25]
data128(26) = ...
    double(uint8(forward_transition_phase));


% ------------------------------------------------------------
% Back Transition Phase
%
% BackTransitionPhase:
%   Idle
%   DecelHold
%   TiltSweep
%   MotorBlend
%   Complete
% ------------------------------------------------------------

% data[26]
data128(27) = ...
    double(uint8(back_transition_phase));


% ============================================================
% data128(28:128) remain zero.
% ============================================================

end
```

## chart_502: main/VTOL Command Source Manager/Manual Controller/MATLAB Function

ZIP member: `simulink/stateflow/chart_502.xml`

```matlab
function [axis_yaw_raw, ...
          axis_z_raw, ...
          axis_lat_raw, ...
          axis_fwd_raw, ...
          button_A, ...
          button_B, ...
          button_X, ...
          button_Y] = ...
    JoyDecode(axes, buttons)
%#codegen
%
% ============================================================
% JoyDecode
%
% ROS2 sensor_msgs/Joy mapping
%
% ROS index        Simulink index       Meaning
% ------------------------------------------------------------
% axes[0]          axes(1)              yaw
% axes[1]          axes(2)              vertical / Z
% axes[2]          axes(3)              lateral
% axes[3]          axes(4)              forward
%
% buttons[0]       buttons(1)           A
% buttons[1]       buttons(2)           B
% buttons[2]       buttons(3)           X
% buttons[3]       buttons(4)           Y
% ============================================================

axes = reshape(axes, [], 1);
buttons = reshape(buttons, [], 1);

axis_yaw_raw = getAxis(axes, 1);
axis_z_raw   = getAxis(axes, 2);
axis_lat_raw = getAxis(axes, 3);
axis_fwd_raw = getAxis(axes, 4);

button_A = getButton(buttons, 1);
button_B = getButton(buttons, 2);
button_X = getButton(buttons, 3);
button_Y = getButton(buttons, 4);

end


function y = getAxis(axes, idx)
%#codegen

if idx <= length(axes)
    y = axes(idx);
else
    y = 0.0;
end

end


function y = getButton(buttons, idx)
%#codegen

if idx <= length(buttons)
    y = (buttons(idx) ~= 0);
else
    y = false;
end

end
```

## chart_517: main/VTOL Command Source Manager/Manual Controller/MATLAB Function1

ZIP member: `simulink/stateflow/chart_517.xml`

```matlab
function VTOLModeCommand = ...
    ManualModeCommandGenerator( ...
        A_pressed, ...
        B_pressed, ...
        X_pressed, ...
        Y_pressed, ...
        flight_mode)
%#codegen
%
% ============================================================
% ManualModeCommandGenerator
%
% Purpose:
%   Manual joystick button rising-edge pulse와 현재 flight_mode를
%   기반으로 VTOL Mode Manager에 전달할 one-shot mode command를
%   생성한다.
%
% Inputs:
%   flight_mode
%       : Enum: VTOLFlightMode
%
%   A_pressed
%       : A button rising-edge pulse
%
%   B_pressed
%       : B button rising-edge pulse
%
%   X_pressed
%       : X button rising-edge pulse
%
%   Y_pressed
%       : Y button rising-edge pulse
%
% Output:
%   VTOLModeCommand
%       : Bus: VTOLModeCommandBus
%
%
% Button policy:
%
%   A:
%       EngineOff -> engine_start_cmd
%       Idle      -> engine_stop_cmd
%
%   B:
%       Idle      -> flight_start_cmd
%       MCMode    -> flight_stop_cmd
%
%   X:
%       MCMode    -> mode_to_fw_cmd
%
%   Y:
%       FWMode    -> mode_to_mc_cmd
%
%
% Notes:
%   - 모든 output command는 one-sample event이다.
%   - 이 함수 내부에는 toggle/persistent state를 두지 않는다.
%   - 실제 상태의 유일한 소유자는 VTOL Mode Manager이다.
% ============================================================


% ============================================================
% Boolean normalization
% ============================================================

A = (A_pressed ~= 0);
B = (B_pressed ~= 0);
X = (X_pressed ~= 0);
Y = (Y_pressed ~= 0);


% ============================================================
% Default commands
%
% IMPORTANT:
% VTOLModeCommandBus element declaration order와 동일하게
% 최초 assignment 순서를 유지한다.
% ============================================================

VTOLModeCommand.engine_start_cmd = false;
VTOLModeCommand.engine_stop_cmd  = false;

VTOLModeCommand.flight_start_cmd = false;
VTOLModeCommand.flight_stop_cmd  = false;

VTOLModeCommand.mode_to_fw_cmd   = false;
VTOLModeCommand.mode_to_mc_cmd   = false;


% ============================================================
% EngineOff
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff

    % A button:
    % EngineOff -> Idle 요청
    if A
        VTOLModeCommand.engine_start_cmd = true;
    end


% ============================================================
% Idle
% ============================================================

elseif flight_mode == VTOLFlightMode.Idle

    % A:
    % Idle -> EngineOff
    if A
        VTOLModeCommand.engine_stop_cmd = true;
    end

    % B:
    % Idle -> MCMode
    if B
        VTOLModeCommand.flight_start_cmd = true;
    end


% ============================================================
% MC Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.MCMode

    % B:
    % MCMode -> Idle
    if B
        VTOLModeCommand.flight_stop_cmd = true;
    end

    % X:
    % MCMode -> FWTransition
    if X
        VTOLModeCommand.mode_to_fw_cmd = true;
    end


% ============================================================
% Forward Transition
% ============================================================

elseif flight_mode == VTOLFlightMode.FWTransition

    % Transition 진행 중에는 manual mode-change button을
    % 추가로 소비하지 않는다.
    %
    % 모든 command = false


% ============================================================
% FW Mode
% ============================================================

elseif flight_mode == VTOLFlightMode.FWMode

    % Y:
    % FWMode -> MCTransition
    if Y
        VTOLModeCommand.mode_to_mc_cmd = true;
    end


% ============================================================
% MC Transition
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    % Back Transition 진행 중에는 추가 mode-change request를
    % 소비하지 않는다.
    %
    % 모든 command = false

end

end
```

## chart_528: main/VTOL Command Source Manager/Manual Controller/MATLAB Function2

ZIP member: `simulink/stateflow/chart_528.xml`

```matlab
function [axis_z, ...
          axis_lat, ...
          axis_fwd] = ...
    ManualAxisShaper( ...
        axis_z_raw, ...
        axis_lat_raw, ...
        axis_fwd_raw, ...
        mc_param)
%#codegen
%
% ============================================================
% ManualAxisShaper
%
% Purpose:
%   Manual joystick의 Z / lateral / forward 3개 축에
%   deadzone + expo shaping을 적용한다.
%
% Inputs:
%   axis_z_raw
%       : raw vertical stick [-1, 1]
%
%   axis_lat_raw
%       : raw lateral stick [-1, 1]
%
%   axis_fwd_raw
%       : raw forward stick [-1, 1]
%
% Parameter:
%   mc_param
%       : parameter structure from param.sldd
%
% Outputs:
%   axis_z
%       : shaped vertical stick [-1, 1]
%
%   axis_lat
%       : shaped lateral stick [-1, 1]
%
%   axis_fwd
%       : shaped forward stick [-1, 1]
%
%
% Shaping:
%
%   u_norm =
%       clamp((abs(u)-deadzone)/(1-deadzone), 0, 1)
%
%   y =
%       sign(u) *
%       ((1-expo)*u_norm + expo*u_norm^3)
%
% ============================================================


% ============================================================
% Type normalization
% ============================================================

axis_z_raw   = double(axis_z_raw);
axis_lat_raw = double(axis_lat_raw);
axis_fwd_raw = double(axis_fwd_raw);


% ============================================================
% Parameters
% ============================================================

z_deadzone = ...
    mc_param.manual_control.z_stick_deadband;

z_expo = ...
    mc_param.manual_control.z_stick_expo;

xy_deadzone = ...
    mc_param.manual_control.xy_stick_deadband;

xy_expo = ...
    mc_param.manual_control.xy_stick_expo;


% ============================================================
% Defensive parameter clamp
% ============================================================

z_deadzone = ...
    min(max(double(z_deadzone), 0.0), 0.99);

z_expo = ...
    min(max(double(z_expo), 0.0), 1.0);

xy_deadzone = ...
    min(max(double(xy_deadzone), 0.0), 0.99);

xy_expo = ...
    min(max(double(xy_expo), 0.0), 1.0);


% ============================================================
% Axis shaping
% ============================================================

axis_z = ...
    shapeOneAxis(axis_z_raw, ...
                 z_deadzone, ...
                 z_expo);

axis_lat = ...
    shapeOneAxis(axis_lat_raw, ...
                 xy_deadzone, ...
                 xy_expo);

axis_fwd = ...
    shapeOneAxis(axis_fwd_raw, ...
                 xy_deadzone, ...
                 xy_expo);

end


% ============================================================
% Local helper
% ============================================================

function y = shapeOneAxis(u, deadzone, expo)
%#codegen

% Default output
y = 0.0;


% ------------------------------------------------------------
% Saturate raw joystick input
% ------------------------------------------------------------

u = min(max(u, -1.0), 1.0);


% ------------------------------------------------------------
% Deadzone
% ------------------------------------------------------------

if abs(u) < deadzone

    y = 0.0;
    return;

end


% ------------------------------------------------------------
% Normalize outside deadzone
% ------------------------------------------------------------

u_abs = ...
    (abs(u) - deadzone) / ...
    (1.0 - deadzone);

u_abs = ...
    min(max(u_abs, 0.0), 1.0);


% ------------------------------------------------------------
% Expo shaping
% ------------------------------------------------------------

y_lin = ...
    u_abs;

y_cubic = ...
    u_abs^3;

y_abs = ...
    (1.0 - expo) * y_lin + ...
    expo * y_cubic;


% ------------------------------------------------------------
% Restore sign
% ------------------------------------------------------------

y = ...
    sign(u) * y_abs;

end
```

## chart_540: main/VTOL Command Source Manager/Manual Controller/MATLAB Function3

ZIP member: `simulink/stateflow/chart_540.xml`

```matlab
function [xy_active, ...
          z_active, ...
          vx_body_cmd, ...
          vy_body_cmd, ...
          vz_ned_cmd, ...
          yaw_rate_cmd, ...
          yaw_active] = ...
    JoystickCommandGenerator( ...
        axis_yaw_raw, ...
        axis_z, ...
        axis_lat, ...
        axis_fwd, ...
        mc_param)
%#codegen
%
% ============================================================
% JoystickCommandGenerator
%
% Purpose:
%   Shaped manual joystick axes를 MC 조종 의도로 변환한다.
%
% Inputs:
%   axis_yaw_raw
%       : raw yaw stick [-1, 1]
%
%   axis_z
%       : shaped vertical stick [-1, 1]
%
%   axis_lat
%       : shaped lateral stick [-1, 1]
%
%   axis_fwd
%       : shaped forward stick [-1, 1]
%
% Parameter:
%   mc_param
%       : parameter structure from param.sldd
%
% Outputs:
%   yaw_rate_cmd
%       : yaw-rate command [rad/s]
%
%   vx_body_cmd
%       : body-forward velocity command [m/s]
%
%   vy_body_cmd
%       : body-lateral velocity command [m/s]
%
%   vz_ned_cmd
%       : NED vertical velocity command [m/s]
%
%   yaw_active
%       : yaw stick active flag
%
%   xy_active
%       : horizontal stick active flag
%
%   z_active
%       : vertical stick active flag
%
%
% Coordinate convention:
%
%   Body frame = FRD
%       +X : forward
%       +Y : right
%       +Z : down
%
%   Navigation frame = NED
%       +Z : down
%
% ============================================================


% ============================================================
% 1. Type normalization
% ============================================================

axis_yaw_raw = double(axis_yaw_raw);
axis_z       = double(axis_z);
axis_lat     = double(axis_lat);
axis_fwd     = double(axis_fwd);


% ============================================================
% 2. Defensive input saturation
% ============================================================

axis_yaw_raw = ...
    min(max(axis_yaw_raw, -1.0), 1.0);

axis_z = ...
    min(max(axis_z, -1.0), 1.0);

axis_lat = ...
    min(max(axis_lat, -1.0), 1.0);

axis_fwd = ...
    min(max(axis_fwd, -1.0), 1.0);


% ============================================================
% 3. Parameters
% ============================================================

yaw_on_threshold = ...
    double(mc_param.manual_control.yaw_on_threshold);

yaw_off_threshold = ...
    double(mc_param.manual_control.yaw_off_threshold);

max_yaw_rate_rad_s = ...
    double(mc_param.manual_control.max_yaw_rate_rad_s);

max_xy_velocity_mps = ...
    double(mc_param.manual_control.max_xy_velocity_mps);

max_climb_rate_mps = ...
    double(mc_param.manual_control.max_climb_rate_mps);

max_descent_rate_mps = ...
    double(mc_param.manual_control.max_descent_rate_mps);

active_epsilon = ...
    double(mc_param.manual_control.active_epsilon);


% ============================================================
% 4. Defensive parameter handling
% ============================================================

yaw_on_threshold = ...
    min(max(yaw_on_threshold, 0.0), 1.0);

yaw_off_threshold = ...
    min(max(yaw_off_threshold, 0.0), yaw_on_threshold);

max_yaw_rate_rad_s = ...
    max(max_yaw_rate_rad_s, 0.0);

max_xy_velocity_mps = ...
    max(max_xy_velocity_mps, 0.0);

max_climb_rate_mps = ...
    max(max_climb_rate_mps, 0.0);

max_descent_rate_mps = ...
    max(max_descent_rate_mps, 0.0);

active_epsilon = ...
    max(active_epsilon, 0.0);


% ============================================================
% 5. Persistent yaw hysteresis state
%
% yaw_dir:
%   -1 : left yaw
%    0 : neutral
%   +1 : right yaw
% ============================================================

persistent yaw_dir

if isempty(yaw_dir)
    yaw_dir = int8(0);
end


% ============================================================
% 6. Yaw-rate command
%
% V4 behavior:
%
%   positive raw yaw -> left yaw
%   negative raw yaw -> right yaw
%
% Hysteresis:
%
%   |axis| > ON threshold
%       -> yaw direction active
%
%   |axis| < OFF threshold
%       -> yaw direction neutral
%
%   OFF <= |axis| <= ON
%       -> previous yaw direction retained
% ============================================================

if axis_yaw_raw > yaw_on_threshold

    yaw_dir = int8(-1);

elseif axis_yaw_raw < -yaw_on_threshold

    yaw_dir = int8(1);

elseif abs(axis_yaw_raw) < yaw_off_threshold

    yaw_dir = int8(0);

end


yaw_rate_cmd = ...
    double(yaw_dir) * max_yaw_rate_rad_s;

yaw_active = ...
    (yaw_dir ~= 0);


% ============================================================
% 7. Body forward velocity command
%
% axis_fwd > 0
%   -> forward
%   -> FRD body X positive
% ============================================================

vx_body_cmd = ...
    max_xy_velocity_mps * axis_fwd;


% ============================================================
% 8. Body lateral velocity command
%
% axis_lat > 0
%   -> pilot requests left movement
%
% FRD body Y positive = right
% therefore left command = negative body Y
% ============================================================

vy_body_cmd = ...
    -max_xy_velocity_mps * axis_lat;


% ============================================================
% 9. NED vertical velocity command
%
% axis_z > 0
%   -> climb
%   -> NED Z velocity negative
%
% axis_z < 0
%   -> descend
%   -> NED Z velocity positive
% ============================================================

if axis_z >= 0.0

    vz_ned_cmd = ...
        -max_climb_rate_mps * axis_z;

else

    vz_ned_cmd = ...
        -max_descent_rate_mps * axis_z;

end


% ============================================================
% 10. Stick active flags
%
% axis_z/lat/fwd는 이미 ManualAxisShaper에서 deadzone을
% 적용했으므로 neutral 부근은 정확히 zero에 가깝다.
% ============================================================

xy_active = ...
    (abs(axis_fwd) > active_epsilon) || ...
    (abs(axis_lat) > active_epsilon);

z_active = ...
    abs(axis_z) > active_epsilon;

end
```

## chart_557: main/VTOL Command Source Manager/Manual Controller/MATLAB Function4

ZIP member: `simulink/stateflow/chart_557.xml`

```matlab
function vel_cmd_ned = ...
    BodyVelocityToNED( ...
        vx_body_cmd, ...
        vy_body_cmd, ...
        vz_ned_cmd, ...
        euler_rad)
%#codegen
%
% ============================================================
% BodyVelocityToNED
%
% Purpose:
%   Manual joystick으로 생성된 horizontal body-frame
%   velocity command를 현재 yaw angle을 이용하여
%   NED-frame velocity command로 변환한다.
%
% Inputs:
%   vx_body_cmd
%       : Body X velocity command [m/s]
%         FRD body X positive = Forward
%
%   vy_body_cmd
%       : Body Y velocity command [m/s]
%         FRD body Y positive = Right
%
%   vz_ned_cmd
%       : NED vertical velocity command [m/s]
%         NED Z positive = Down
%
%   euler_rad
%       : Current Euler angles [3x1], rad
%
%         euler_rad(1) = roll
%         euler_rad(2) = pitch
%         euler_rad(3) = yaw
%
% Output:
%   vel_cmd_ned
%       : NED velocity command [3x1], m/s
%
%         vel_cmd_ned(1) = North velocity command
%         vel_cmd_ned(2) = East velocity command
%         vel_cmd_ned(3) = Down velocity command
%
%
% Horizontal transformation:
%
%   [Vn]   [ cos(yaw)  -sin(yaw)] [Vx_body]
%   [Ve] = [ sin(yaw)   cos(yaw)] [Vy_body]
%
% Vertical command is already expressed in NED:
%
%   Vd = vz_ned_cmd
%
% Notes:
%   - Roll/Pitch are not used in this manual horizontal
%     velocity transformation.
%   - No persistent state is used.
%   - No calibration parameter is required.
% ============================================================


% ============================================================
% Type / dimension normalization
% ============================================================

vx_body_cmd = double(vx_body_cmd);
vy_body_cmd = double(vy_body_cmd);
vz_ned_cmd  = double(vz_ned_cmd);

euler_rad = reshape(double(euler_rad), 3, 1);


% ============================================================
% Current yaw
% ============================================================

yaw_current_rad = ...
    euler_rad(3);


% ============================================================
% Horizontal Body -> NED rotation
% ============================================================

c_yaw = cos(yaw_current_rad);
s_yaw = sin(yaw_current_rad);

vn_cmd = ...
    c_yaw * vx_body_cmd - ...
    s_yaw * vy_body_cmd;

ve_cmd = ...
    s_yaw * vx_body_cmd + ...
    c_yaw * vy_body_cmd;


% ============================================================
% Vertical NED command
% ============================================================

vd_cmd = ...
    vz_ned_cmd;


% ============================================================
% Output
% ============================================================

vel_cmd_ned = [ ...
    vn_cmd;
    ve_cmd;
    vd_cmd];

end
```

## chart_567: main/VTOL Command Source Manager/Manual Controller/MATLAB Function5

ZIP member: `simulink/stateflow/chart_567.xml`

```matlab

function yaw_sp = ...
    ManualYawSetpointManager( ...
        yaw_rate_cmd, ...
        yaw_active, ...
        simulation_time_s, ...
        euler_rad, ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase, ...
        mc_param, ...
        active_source)
%#codegen
%
% ============================================================
% ManualYawSetpointManager
%
% Purpose:
%   Manual Joystick yaw-rate command를 MC yaw setpoint로
%   변환하고, Flight Mode 및 Transition Phase에 따라
%   yaw hold / tracking을 수행한다.
%
% Added:
%   Mission Computer -> Manual 전환 시
%   현재 기체 Yaw를 새로운 Manual Yaw SP로 저장한다.
%
% active_source:
%   0 = Manual
%   1 = Mission Computer
%
% 기존 Flight Mode / Transition 정책 유지
% ============================================================


% ============================================================
% 1. Input normalization
% ============================================================

yaw_rate_cmd = double(yaw_rate_cmd);

yaw_active_b = (yaw_active ~= 0);

simulation_time_s = double(simulation_time_s);

euler_rad = reshape(double(euler_rad), 3, 1);

yaw_current_rad = wrapPiLocal(euler_rad(3));

current_source = uint8(active_source);


% ============================================================
% 2. Parameter
% ============================================================

yaw_dt_max_s = ...
    double(mc_param.manual_control.yaw_dt_max_s);

yaw_dt_max_s = max(yaw_dt_max_s, 0.0);


% ============================================================
% 3. Persistent states
% ============================================================

persistent yaw_sp_p
persistent prev_time_s

persistent prev_flight_mode_u8
persistent prev_forward_phase_u8
persistent prev_back_phase_u8

% 신규: 이전 제어권 기억
persistent prev_source_u8

persistent initialized


if isempty(initialized)

    yaw_sp_p = yaw_current_rad;

    prev_time_s = simulation_time_s;

    prev_flight_mode_u8 = uint8(flight_mode);

    prev_forward_phase_u8 = ...
        uint8(forward_transition_phase);

    prev_back_phase_u8 = ...
        uint8(back_transition_phase);

    % 현재 제어권으로 초기화
    prev_source_u8 = current_source;

    initialized = true;

end


% ============================================================
% 4. Mission -> Manual detection
% ============================================================

manual_takeover = ...
    (prev_source_u8 == uint8(1)) && ...
    (current_source == uint8(0));


% ============================================================
% 5. Current enum values
% ============================================================

flight_mode_u8 = uint8(flight_mode);

forward_phase_u8 = ...
    uint8(forward_transition_phase);

back_phase_u8 = ...
    uint8(back_transition_phase);


% ============================================================
% 6. Entry-event detection
% ============================================================

% MCMode entry
enter_mc_mode = ...
    (flight_mode == VTOLFlightMode.MCMode) && ...
    (prev_flight_mode_u8 ~= ...
        uint8(VTOLFlightMode.MCMode));


% Forward Transition entry
enter_fw_transition = ...
    (flight_mode == VTOLFlightMode.FWTransition) && ...
    (prev_flight_mode_u8 ~= ...
        uint8(VTOLFlightMode.FWTransition));


% Forward AbortReturn entry
enter_abort_return = ...
    (flight_mode == VTOLFlightMode.FWTransition) && ...
    (forward_transition_phase == ...
        ForwardTransitionPhase.AbortReturn) && ...
    (prev_forward_phase_u8 ~= ...
        uint8(ForwardTransitionPhase.AbortReturn));


% Back MotorBlend entry
enter_back_motor_blend = ...
    (flight_mode == VTOLFlightMode.MCTransition) && ...
    (back_transition_phase == ...
        BackTransitionPhase.MotorBlend) && ...
    (prev_back_phase_u8 ~= ...
        uint8(BackTransitionPhase.MotorBlend));


% Back Complete entry
enter_back_complete = ...
    (flight_mode == VTOLFlightMode.MCTransition) && ...
    (back_transition_phase == ...
        BackTransitionPhase.Complete) && ...
    (prev_back_phase_u8 ~= ...
        uint8(BackTransitionPhase.Complete));


% ============================================================
% 7. Integration time step
% ============================================================

dt = simulation_time_s - prev_time_s;

if dt < 0.0

    dt = 0.0;

elseif dt > yaw_dt_max_s

    dt = yaw_dt_max_s;

end


% ============================================================
% 8. Main yaw-setpoint policy
% ============================================================


% ------------------------------------------------------------
% EngineOff / Idle
%
% 현재 Yaw Tracking
% ------------------------------------------------------------

if flight_mode == VTOLFlightMode.EngineOff || ...
   flight_mode == VTOLFlightMode.Idle

    yaw_sp_p = yaw_current_rad;


% ------------------------------------------------------------
% Normal MCMode
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.MCMode

    % ========================================================
    % Mission -> Manual Takeover
    %
    % 전환 순간:
    %   현재 기체의 Yaw를 새로운 목표로 저장한다.
    %
    % 기존 MCMode 진입 처리와 동일하게
    % 첫 주기에는 Joystick Yaw 입력을 적분하지 않는다.
    % ========================================================

    if manual_takeover

        yaw_sp_p = yaw_current_rad;


    % --------------------------------------------------------
    % 기존 MCMode entry 처리
    % --------------------------------------------------------

    elseif enter_mc_mode

        yaw_sp_p = yaw_current_rad;


    % --------------------------------------------------------
    % 기존 Manual Joystick Yaw 제어
    % --------------------------------------------------------

    else

        % Yaw stick active:
        % yaw-rate command 적분
        if yaw_active_b

            yaw_sp_p = ...
                yaw_sp_p + yaw_rate_cmd * dt;

        end

        % Yaw stick neutral:
        % 기존 yaw_sp_p를 그대로 유지

    end


% ------------------------------------------------------------
% Forward Transition
%
% 기존 정방향 천이 Yaw 정책 유지
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.FWTransition

    % Forward Transition 최초 진입:
    % 현재 Yaw 저장
    if enter_fw_transition

        yaw_sp_p = yaw_current_rad;

    end


    % AbortReturn 진입:
    % 현재 Yaw 다시 저장
    if enter_abort_return

        yaw_sp_p = yaw_current_rad;

    end

    % AccelHold / TiltSweep / AbortReturn /
    % Complete / AbortComplete에서는
    % 기존 yaw_sp_p 유지
    %
    % Joystick Yaw 입력 적분하지 않음


% ------------------------------------------------------------
% Normal FWMode
%
% MC Yaw Controller가 사용되지 않는 동안
% 현재 Yaw를 계속 추적
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.FWMode

    yaw_sp_p = yaw_current_rad;


% ------------------------------------------------------------
% MCTransition
%
% 기존 역천이 Yaw 정책 유지
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.MCTransition


    % --------------------------------------------------------
    % DecelHold
    % --------------------------------------------------------

    if back_transition_phase == ...
            BackTransitionPhase.DecelHold

        yaw_sp_p = yaw_current_rad;


    % --------------------------------------------------------
    % TiltSweep
    % --------------------------------------------------------

    elseif back_transition_phase == ...
            BackTransitionPhase.TiltSweep

        yaw_sp_p = yaw_current_rad;


    % --------------------------------------------------------
    % MotorBlend
    %
    % 진입 순간 Yaw 저장
    % --------------------------------------------------------

    elseif back_transition_phase == ...
            BackTransitionPhase.MotorBlend

        if enter_back_motor_blend

            yaw_sp_p = yaw_current_rad;

        end

        % MotorBlend 중 Joystick Yaw 입력 무시


    % --------------------------------------------------------
    % Complete
    % --------------------------------------------------------

    elseif back_transition_phase == ...
            BackTransitionPhase.Complete

        if enter_back_complete

            yaw_sp_p = yaw_current_rad;

        else

            % 기존 정책:
            % Complete 상태에서 Manual Yaw 입력 허용
            if yaw_active_b

                yaw_sp_p = ...
                    yaw_sp_p + yaw_rate_cmd * dt;

            end

        end


    % --------------------------------------------------------
    % Defensive fallback
    % --------------------------------------------------------

    else

        yaw_sp_p = yaw_current_rad;

    end


% ------------------------------------------------------------
% Defensive fallback
% ------------------------------------------------------------

else

    yaw_sp_p = yaw_current_rad;

end


% ============================================================
% 9. Wrap final yaw setpoint
% ============================================================

yaw_sp_p = wrapPiLocal(yaw_sp_p);

yaw_sp = yaw_sp_p;


% ============================================================
% 10. Persistent-state update
% ============================================================

prev_time_s = simulation_time_s;

prev_flight_mode_u8 = flight_mode_u8;

prev_forward_phase_u8 = forward_phase_u8;

prev_back_phase_u8 = back_phase_u8;

% 신규: 이번 실행의 제어권 기억
prev_source_u8 = current_source;

end


% ============================================================
% Local helper
% ============================================================

function y = wrapPiLocal(x)
%#codegen

y = mod(x + pi, 2.0*pi) - pi;

end

```

## chart_582: main/VTOL Command Source Manager/Manual Controller/MATLAB Function6

ZIP member: `simulink/stateflow/chart_582.xml`

```matlab

function [pos_hold_sp_ned, ...
          xy_use_vel_cmd, ...
          z_use_vel_cmd] = ...
    ManualVelocityHoldManager( ...
        active_source, ...
        pos_current_ned, ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase, ...
        xy_active, ...
        z_active)
%#codegen
%
% Manual MC Position / Velocity Hold Manager
%
% active_source:
%   0 = Manual
%   1 = Mission Computer
%
% Mission -> Manual:
%   현재 NED 위치를 Manual Position Hold 목표로 초기화
%
% 기존 MC/FW Transition 정책 유지


% ============================================================
% 1. Input normalization
% ============================================================

pos_current_ned = ...
    reshape(double(pos_current_ned), 3, 1);

xy_active_b = (xy_active ~= 0);
z_active_b  = (z_active ~= 0);

current_source = uint8(active_source);


% ============================================================
% 2. Persistent states
% ============================================================

persistent pos_hold_p

persistent prev_xy_active
persistent prev_z_active

persistent prev_flight_mode_u8
persistent prev_forward_phase_u8
persistent prev_back_phase_u8

persistent prev_source_u8

persistent initialized


if isempty(initialized)

    pos_hold_p = pos_current_ned;

    prev_xy_active = false;
    prev_z_active  = false;

    prev_flight_mode_u8 = uint8(flight_mode);

    prev_forward_phase_u8 = ...
        uint8(forward_transition_phase);

    prev_back_phase_u8 = ...
        uint8(back_transition_phase);

    prev_source_u8 = current_source;

    initialized = true;

end


% ============================================================
% 3. Mission -> Manual detection
% ============================================================

manual_takeover = ...
    (prev_source_u8 == uint8(1)) && ...
    (current_source == uint8(0));


% ============================================================
% 4. Current enum values
% ============================================================

flight_mode_u8 = uint8(flight_mode);

forward_phase_u8 = ...
    uint8(forward_transition_phase);

back_phase_u8 = ...
    uint8(back_transition_phase);


% ============================================================
% 5. Entry-event detection
% ============================================================

enter_mc_mode = ...
    (flight_mode == VTOLFlightMode.MCMode) && ...
    (prev_flight_mode_u8 ~= ...
        uint8(VTOLFlightMode.MCMode));

enter_fw_transition = ...
    (flight_mode == VTOLFlightMode.FWTransition) && ...
    (prev_flight_mode_u8 ~= ...
        uint8(VTOLFlightMode.FWTransition));

enter_abort_return = ...
    (flight_mode == VTOLFlightMode.FWTransition) && ...
    (forward_transition_phase == ...
        ForwardTransitionPhase.AbortReturn) && ...
    (prev_forward_phase_u8 ~= ...
        uint8(ForwardTransitionPhase.AbortReturn));

enter_abort_complete = ...
    (flight_mode == VTOLFlightMode.FWTransition) && ...
    (forward_transition_phase == ...
        ForwardTransitionPhase.AbortComplete) && ...
    (prev_forward_phase_u8 ~= ...
        uint8(ForwardTransitionPhase.AbortComplete));

enter_back_motor_blend = ...
    (flight_mode == VTOLFlightMode.MCTransition) && ...
    (back_transition_phase == ...
        BackTransitionPhase.MotorBlend) && ...
    (prev_back_phase_u8 ~= ...
        uint8(BackTransitionPhase.MotorBlend));

enter_back_complete = ...
    (flight_mode == VTOLFlightMode.MCTransition) && ...
    (back_transition_phase == ...
        BackTransitionPhase.Complete) && ...
    (prev_back_phase_u8 ~= ...
        uint8(BackTransitionPhase.Complete));


% ============================================================
% 6. Default control flags
% ============================================================

xy_use_vel_cmd = false;
z_use_vel_cmd  = false;


% ============================================================
% 7. Main control logic
% ============================================================

% ------------------------------------------------------------
% EngineOff / Idle
% ------------------------------------------------------------

if flight_mode == VTOLFlightMode.EngineOff || ...
   flight_mode == VTOLFlightMode.Idle

    pos_hold_p = pos_current_ned;

    xy_use_vel_cmd = false;
    z_use_vel_cmd  = false;


% ------------------------------------------------------------
% MCMode
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.MCMode

    % ========================================================
    % Mission -> Manual Takeover
    %
    % 전환 순간 현재 위치로 Position Hold 초기화
    % 첫 주기에는 위치 Hold를 우선 적용
    % 다음 주기부터 기존 Joystick 조종 허용
    % ========================================================

    if manual_takeover

        pos_hold_p = pos_current_ned;

        xy_use_vel_cmd = false;
        z_use_vel_cmd  = false;

    else

        % ----------------------------------------------------
        % 기존 MCMode entry 처리
        % ----------------------------------------------------

        if enter_mc_mode

            if (prev_flight_mode_u8 ~= ...
                    uint8(VTOLFlightMode.MCTransition)) && ...
               (prev_flight_mode_u8 ~= ...
                    uint8(VTOLFlightMode.FWTransition))

                pos_hold_p = pos_current_ned;

            end

        end


        % ----------------------------------------------------
        % 기존 Joystick velocity-source selection
        % ----------------------------------------------------

        xy_use_vel_cmd = xy_active_b;
        z_use_vel_cmd  = z_active_b;


        % ----------------------------------------------------
        % XY Position Hold
        % ----------------------------------------------------

        if xy_active_b

            pos_hold_p(1) = pos_current_ned(1);
            pos_hold_p(2) = pos_current_ned(2);

        elseif prev_xy_active

            pos_hold_p(1) = pos_current_ned(1);
            pos_hold_p(2) = pos_current_ned(2);

        end


        % ----------------------------------------------------
        % Z Position Hold
        % ----------------------------------------------------

        if z_active_b

            pos_hold_p(3) = pos_current_ned(3);

        elseif prev_z_active

            pos_hold_p(3) = pos_current_ned(3);

        end

    end


% ------------------------------------------------------------
% FWTransition
%
% 기존 Forward Transition 로직 유지
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.FWTransition

    xy_use_vel_cmd = false;
    z_use_vel_cmd  = false;


    % Forward Transition entry
    if enter_fw_transition

        pos_hold_p(3) = pos_current_ned(3);

    end


    % AccelHold / TiltSweep
    if forward_transition_phase == ...
            ForwardTransitionPhase.Idle || ...
       forward_transition_phase == ...
            ForwardTransitionPhase.AccelHold || ...
       forward_transition_phase == ...
            ForwardTransitionPhase.TiltSweep

        pos_hold_p(1) = pos_current_ned(1);
        pos_hold_p(2) = pos_current_ned(2);

        % Z는 transition entry 기준 유지


    % AbortReturn
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortReturn

        if enter_abort_return

            pos_hold_p = pos_current_ned;

        end


    % Complete
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.Complete

        pos_hold_p = pos_current_ned;


    % AbortComplete
    elseif forward_transition_phase == ...
            ForwardTransitionPhase.AbortComplete

        if enter_abort_complete

            pos_hold_p = pos_current_ned;

        end


    % Fallback
    else

        pos_hold_p = pos_current_ned;

    end


% ------------------------------------------------------------
% FWMode
%
% MC Position Hold 후보를 현재 위치로 Tracking
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.FWMode

    pos_hold_p = pos_current_ned;

    xy_use_vel_cmd = false;
    z_use_vel_cmd  = false;


% ------------------------------------------------------------
% MCTransition
%
% 기존 Back Transition 로직 유지
% ------------------------------------------------------------

elseif flight_mode == VTOLFlightMode.MCTransition

    xy_use_vel_cmd = false;
    z_use_vel_cmd  = false;


    % Idle / DecelHold / TiltSweep
    if back_transition_phase == ...
            BackTransitionPhase.Idle || ...
       back_transition_phase == ...
            BackTransitionPhase.DecelHold || ...
       back_transition_phase == ...
            BackTransitionPhase.TiltSweep

        pos_hold_p = pos_current_ned;


    % MotorBlend
    elseif back_transition_phase == ...
            BackTransitionPhase.MotorBlend

        if enter_back_motor_blend

            pos_hold_p(3) = pos_current_ned(3);

        end

        pos_hold_p(1) = pos_current_ned(1);
        pos_hold_p(2) = pos_current_ned(2);


    % Complete
    elseif back_transition_phase == ...
            BackTransitionPhase.Complete

        if enter_back_complete

            pos_hold_p = pos_current_ned;

        end


    % Fallback
    else

        pos_hold_p = pos_current_ned;

    end


% ------------------------------------------------------------
% Defensive fallback
% ------------------------------------------------------------

else

    pos_hold_p = pos_current_ned;

    xy_use_vel_cmd = false;
    z_use_vel_cmd  = false;

end


% ============================================================
% 8. Output
% ============================================================

pos_hold_sp_ned = pos_hold_p;


% ============================================================
% 9. Previous-state update
% ============================================================

if flight_mode == VTOLFlightMode.MCMode

    if manual_takeover

        % 복귀 순간에는 이전 Stick 상태를 사용하지 않음
        prev_xy_active = false;
        prev_z_active  = false;

    else

        prev_xy_active = xy_active_b;
        prev_z_active  = z_active_b;

    end

else

    prev_xy_active = false;
    prev_z_active  = false;

end


prev_flight_mode_u8 = flight_mode_u8;

prev_forward_phase_u8 = forward_phase_u8;

prev_back_phase_u8 = back_phase_u8;

prev_source_u8 = current_source;

end

```

## chart_597: main/VTOL Command Source Manager/MATLAB Function

ZIP member: `simulink/stateflow/chart_597.xml`

```matlab

function [success, active_source] = ControlAuthorityManager( ...
    is_new, requested_mission, mission_ready, flight_mode)
%#codegen

persistent current_source

if isempty(current_source)
    current_source = uint8(0);
end

fm = double(flight_mode);

% 천이 중 제어권 변경 금지
transition_locked = ...
    (fm == 3) || (fm == 5) || ...
    ~isfinite(fm) || fm ~= floor(fm) || ...
    fm < 0 || fm > 5;

success = false;

if is_new && ~transition_locked

    if ~requested_mission
        current_source = uint8(0);
        success = true;

    elseif mission_ready
        current_source = uint8(1);
        success = true;
    end

end

active_source = current_source;

end

```

## chart_608: main/VTOL Command Source Manager/Manual Controller/MATLAB Function8

ZIP member: `simulink/stateflow/chart_608.xml`

```matlab

function FWCommand = ...
    ManualFWCommandGenerator( ...
        active_source, ...
        va_handover_ref_mps, ...
        pos_current_ned, ...
        simulation_time_s, ...
        flight_mode, ...
        forward_transition_phase, ...
        back_transition_phase, ...
        axis_yaw_raw, ...
        axis_z, ...
        axis_lat, ...
        axis_fwd, ...
        fw_param)
%#codegen
%
% ============================================================
% ManualFWCommandGenerator
%
% Purpose:
%   Manual Joystick으로 FW Command를 생성한다.
%
% Added:
%   Mission Computer -> Manual 복귀 순간
%   현재 고도 및 Va 기준값으로 Manual 목표를 초기화한다.
%
% active_source:
%   0 = Manual
%   1 = Mission Computer
%
% va_handover_ref_mps:
%   복귀 순간 사용할 Va 기준값 [m/s]
%   권장: 직전 적용 FW Va 목표 또는 현재 추정 Va
%
% Existing transition behavior is preserved.
%
% FWCommandBus:
%   l1_dist_m
%   l1_eta_rad
%   altitude_sp_m
%   airspeed_sp_mps
% ============================================================


% ============================================================
% 1. Input normalization
% ============================================================

axis_yaw_raw = ...
    min(max(double(axis_yaw_raw), -1.0), 1.0);

axis_z = ...
    min(max(double(axis_z), -1.0), 1.0);

axis_lat = ...
    min(max(double(axis_lat), -1.0), 1.0);

axis_fwd = ...
    min(max(double(axis_fwd), -1.0), 1.0);

pos_current_ned = ...
    reshape(double(pos_current_ned), 3, 1);

simulation_time_s = double(simulation_time_s);

current_source = uint8(active_source);

va_handover_ref_mps = double(va_handover_ref_mps);


% ============================================================
% 2. Current altitude
% ============================================================

% NED Z positive = Down
% Altitude positive = Up

current_altitude_raw_m = ...
    -pos_current_ned(3);


% ============================================================
% 3. Parameters
% ============================================================

% L1
l1_base_m = ...
    double(fw_param.manual_control.l1_base_m);

l1_min_m = ...
    double(fw_param.manual_control.l1_min_m);

l1_max_m = ...
    double(fw_param.manual_control.l1_max_m);

l1_offset_max_m = ...
    double(fw_param.manual_control.l1_offset_max_m);


% Eta
yaw_on_threshold = ...
    double(fw_param.manual_control.yaw_on_threshold);

yaw_off_threshold = ...
    double(fw_param.manual_control.yaw_off_threshold);

eta_step_rad = ...
    double(fw_param.manual_control.eta_step_rad);

eta_max_rad = ...
    double(fw_param.manual_control.eta_max_rad);


% Altitude
altitude_min_m = ...
    double(fw_param.manual_control.altitude_min_m);

altitude_max_m = ...
    double(fw_param.manual_control.altitude_max_m);

altitude_slew_mps = ...
    double(fw_param.manual_control.altitude_slew_mps);


% Airspeed
airspeed_default_mps = ...
    double(fw_param.manual_control.airspeed_default_mps);

airspeed_min_mps = ...
    double(fw_param.manual_control.airspeed_min_mps);

airspeed_max_mps = ...
    double(fw_param.manual_control.airspeed_max_mps);

airspeed_slew_mps2 = ...
    double(fw_param.manual_control.airspeed_slew_mps2);


% Stick threshold
active_epsilon = ...
    double(fw_param.manual_control.active_epsilon);


% ============================================================
% 4. Defensive parameter handling
% ============================================================

yaw_on_threshold = ...
    min(max(yaw_on_threshold, 0.0), 1.0);

yaw_off_threshold = ...
    min(max(yaw_off_threshold, 0.0), ...
        yaw_on_threshold);

active_epsilon = ...
    max(active_epsilon, 0.0);

altitude_slew_mps = ...
    max(altitude_slew_mps, 0.0);

airspeed_slew_mps2 = ...
    max(airspeed_slew_mps2, 0.0);


current_altitude_m = ...
    min(max(current_altitude_raw_m, ...
            altitude_min_m), ...
            altitude_max_m);


% ============================================================
% 5. Small input cleanup
% ============================================================

if abs(axis_z) < active_epsilon
    axis_z = 0.0;
end

if abs(axis_lat) < active_epsilon
    axis_lat = 0.0;
end

if abs(axis_fwd) < active_epsilon
    axis_fwd = 0.0;
end


% ============================================================
% 6. Persistent states
% ============================================================

persistent altitude_cmd_p
persistent airspeed_cmd_p

persistent back_altitude_hold_p
persistent yaw_dir

persistent prev_flight_mode_u8
persistent prev_forward_phase_u8
persistent prev_back_phase_u8

persistent prev_time_s

% Added: previous authority
persistent prev_source_u8

persistent initialized


if isempty(initialized)

    altitude_cmd_p = current_altitude_m;

    airspeed_cmd_p = airspeed_default_mps;

    back_altitude_hold_p = current_altitude_m;

    yaw_dir = int8(0);

    prev_flight_mode_u8 = uint8(flight_mode);

    prev_forward_phase_u8 = ...
        uint8(forward_transition_phase);

    prev_back_phase_u8 = ...
        uint8(back_transition_phase);

    prev_time_s = simulation_time_s;

    prev_source_u8 = current_source;

    initialized = true;

end


% ============================================================
% 7. Mission -> Manual detection
% ============================================================

manual_takeover = ...
    (prev_source_u8 == uint8(1)) && ...
    (current_source == uint8(0));


% ============================================================
% 8. Integration time step
% ============================================================

dt = simulation_time_s - prev_time_s;

if dt < 0.0
    dt = 0.0;
end


% ============================================================
% 9. Current enum values
% ============================================================

flight_mode_u8 = uint8(flight_mode);

forward_phase_u8 = ...
    uint8(forward_transition_phase);

back_phase_u8 = ...
    uint8(back_transition_phase);


% ============================================================
% 10. Phase entry detection
% ============================================================

enter_accel_hold = ...
    (flight_mode == VTOLFlightMode.FWTransition) && ...
    (forward_transition_phase == ...
        ForwardTransitionPhase.AccelHold) && ...
    (prev_forward_phase_u8 ~= ...
        uint8(ForwardTransitionPhase.AccelHold));


enter_back_decel = ...
    (flight_mode == VTOLFlightMode.MCTransition) && ...
    (back_transition_phase == ...
        BackTransitionPhase.DecelHold) && ...
    (prev_back_phase_u8 ~= ...
        uint8(BackTransitionPhase.DecelHold));


% ============================================================
% 11. Default FW command
% ============================================================

% Keep FWCommandBus element assignment order.

FWCommand.l1_dist_m = l1_base_m;

FWCommand.l1_eta_rad = 0.0;

FWCommand.altitude_sp_m = altitude_cmd_p;

FWCommand.airspeed_sp_mps = airspeed_cmd_p;


% ============================================================
% 12. EngineOff / Idle / MCMode
% ============================================================

if flight_mode == VTOLFlightMode.EngineOff || ...
   flight_mode == VTOLFlightMode.Idle || ...
   flight_mode == VTOLFlightMode.MCMode

    altitude_cmd_p = current_altitude_m;

    airspeed_cmd_p = airspeed_default_mps;

    yaw_dir = int8(0);

    FWCommand.l1_dist_m = l1_base_m;

    FWCommand.l1_eta_rad = 0.0;

    FWCommand.altitude_sp_m = altitude_cmd_p;

    FWCommand.airspeed_sp_mps = airspeed_cmd_p;


% ============================================================
% 13. Forward Transition
%
% Existing policy unchanged
% ============================================================

elseif flight_mode == VTOLFlightMode.FWTransition

    yaw_dir = int8(0);


    % Transition Idle:
    % Track current altitude.

    if forward_transition_phase == ...
            ForwardTransitionPhase.Idle

        altitude_cmd_p = current_altitude_m;


    % AccelHold entry:
    % Latch current altitude.

    elseif enter_accel_hold

        altitude_cmd_p = current_altitude_m;

    end


    % Actual transition airspeed policy is elsewhere.

    airspeed_cmd_p = airspeed_default_mps;


    FWCommand.l1_dist_m = l1_base_m;

    FWCommand.l1_eta_rad = 0.0;

    FWCommand.altitude_sp_m = altitude_cmd_p;

    FWCommand.airspeed_sp_mps = airspeed_cmd_p;


% ============================================================
% 14. Normal FWMode
% ============================================================

elseif flight_mode == VTOLFlightMode.FWMode


    % ========================================================
    % 14-A. Mission -> Manual takeover
    %
    % On takeover:
    %   1. Rebase altitude to current altitude.
    %   2. Rebase Va to supplied handover reference.
    %   3. Reset manual yaw-stick hysteresis.
    %   4. Do not integrate joystick increments this tick.
    %
    % L1 / Eta use neutral manual candidates.
    % This is NOT an absolute course/heading hold.
    % ========================================================

    if manual_takeover

        altitude_cmd_p = current_altitude_m;

        if isfinite(va_handover_ref_mps)

            airspeed_cmd_p = ...
                min(max(va_handover_ref_mps, ...
                        airspeed_min_mps), ...
                        airspeed_max_mps);

        else

            % Invalid reference:
            % Fall back to the normal manual default.
            % This is not guaranteed bumpless.
            airspeed_cmd_p = ...
                airspeed_default_mps;

        end

        yaw_dir = int8(0);


        FWCommand.l1_dist_m = l1_base_m;

        FWCommand.l1_eta_rad = 0.0;

        FWCommand.altitude_sp_m = altitude_cmd_p;

        FWCommand.airspeed_sp_mps = airspeed_cmd_p;


    % ========================================================
    % 14-B. Existing normal manual FW control
    % ========================================================

    else


        % ----------------------------------------------------
        % Eta hysteresis
        % ----------------------------------------------------

        if axis_yaw_raw > yaw_on_threshold

            yaw_dir = int8(-1);

        elseif axis_yaw_raw < -yaw_on_threshold

            yaw_dir = int8(1);

        elseif abs(axis_yaw_raw) < yaw_off_threshold

            yaw_dir = int8(0);

        end


        eta_cmd_rad = ...
            double(yaw_dir) * eta_step_rad;

        eta_cmd_rad = ...
            min(max(eta_cmd_rad, ...
                    -eta_max_rad), ...
                    eta_max_rad);


        % ----------------------------------------------------
        % L1 distance
        % ----------------------------------------------------

        l1_cmd_m = ...
            l1_base_m + ...
            l1_offset_max_m * axis_lat;

        l1_cmd_m = ...
            min(max(l1_cmd_m, ...
                    l1_min_m), ...
                    l1_max_m);


        % ----------------------------------------------------
        % Altitude SP integration
        % ----------------------------------------------------

        altitude_cmd_p = ...
            altitude_cmd_p + ...
            altitude_slew_mps * axis_z * dt;

        altitude_cmd_p = ...
            min(max(altitude_cmd_p, ...
                    altitude_min_m), ...
                    altitude_max_m);


        % ----------------------------------------------------
        % Airspeed SP integration
        % ----------------------------------------------------

        airspeed_cmd_p = ...
            airspeed_cmd_p + ...
            airspeed_slew_mps2 * axis_fwd * dt;

        airspeed_cmd_p = ...
            min(max(airspeed_cmd_p, ...
                    airspeed_min_mps), ...
                    airspeed_max_mps);


        % ----------------------------------------------------
        % Output
        % ----------------------------------------------------

        FWCommand.l1_dist_m = l1_cmd_m;

        FWCommand.l1_eta_rad = eta_cmd_rad;

        FWCommand.altitude_sp_m = altitude_cmd_p;

        FWCommand.airspeed_sp_mps = airspeed_cmd_p;

    end


% ============================================================
% 15. Back Transition
%
% Existing policy unchanged
% ============================================================

elseif flight_mode == VTOLFlightMode.MCTransition

    yaw_dir = int8(0);


    % MCTransition Idle:
    % Track current altitude.

    if back_transition_phase == ...
            BackTransitionPhase.Idle

        back_altitude_hold_p = current_altitude_m;

    end


    % DecelHold entry:
    % Latch current altitude.

    if enter_back_decel

        back_altitude_hold_p = current_altitude_m;

    end


    FWCommand.l1_dist_m = l1_base_m;

    FWCommand.l1_eta_rad = 0.0;


    if back_transition_phase == ...
            BackTransitionPhase.DecelHold || ...
       back_transition_phase == ...
            BackTransitionPhase.TiltSweep || ...
       back_transition_phase == ...
            BackTransitionPhase.MotorBlend

        FWCommand.altitude_sp_m = ...
            back_altitude_hold_p;

    else

        FWCommand.altitude_sp_m = ...
            current_altitude_m;

    end


    % Back-transition Va override remains downstream.

    FWCommand.airspeed_sp_mps = ...
        airspeed_cmd_p;


% ============================================================
% 16. Defensive fallback
% ============================================================

else

    yaw_dir = int8(0);

    altitude_cmd_p = current_altitude_m;

    airspeed_cmd_p = airspeed_default_mps;

    FWCommand.l1_dist_m = l1_base_m;

    FWCommand.l1_eta_rad = 0.0;

    FWCommand.altitude_sp_m = altitude_cmd_p;

    FWCommand.airspeed_sp_mps = airspeed_cmd_p;

end


% ============================================================
% 17. Previous-state update
% ============================================================

prev_flight_mode_u8 = flight_mode_u8;

prev_forward_phase_u8 = forward_phase_u8;

prev_back_phase_u8 = back_phase_u8;

prev_time_s = simulation_time_s;

% Added: remember current authority
prev_source_u8 = current_source;

end

```

## chart_626: main/VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function

ZIP member: `simulink/stateflow/chart_626.xml`

```matlab

function [cmd, frame_ok] = MissionCommandDecoder( ...
    is_new, data, received_length, current_length)
%#codegen

persistent last_cmd

if isempty(last_cmd)
    last_cmd = zeros(10,1);
end

frame_ok = false;

if is_new && ...
   received_length == 10 && ...
   current_length == 10 && ...
   numel(data) >= 10

    x = reshape(double(data(1:10)),10,1);

    if all(isfinite(x)) && ...
       x(1) >= 0 && x(1) <= 4294967295 && ...
       x(1) == floor(x(1)) && ...
       x(2) >= 0 && x(2) <= 7 && ...
       x(2) == floor(x(2))

        last_cmd = x;
        frame_ok = true;

    end
end

cmd = last_cmd;

end

```

## chart_637: main/VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function2

ZIP member: `simulink/stateflow/chart_637.xml`

```matlab

function mode_cmd = ModeRequestManager(cmd,frame_ok,recent,flight_mode,active_source)
%#codegen
%
% Mission Mode Request -> VTOLModeCommandBus
%
% cmd(1): Request ID
% cmd(2): Mode Request
%
% Mode:
% 0 NONE
% 1 ENGINE_START
% 2 ENGINE_STOP
% 3 FLIGHT_START
% 4 FLIGHT_STOP
% 5 REQUEST_FW
% 6 REQUEST_MC
% 7 CANCEL_PENDING

persistent last_id pending_op pending_age

if isempty(last_id)
    last_id = 0;
    pending_op = uint8(0);
    pending_age = 0;
end

% Internal settings
Ts = 0.01;
PendingTimeout = 5.0;

% Default output
mode_cmd = struct( ...
    'engine_start_cmd', false, ...
    'engine_stop_cmd', false, ...
    'flight_start_cmd', false, ...
    'flight_stop_cmd', false, ...
    'mode_to_fw_cmd', false, ...
    'mode_to_mc_cmd', false);

fm = uint8(flight_mode);
mission_active = (active_source == 1) && recent;

% Mission authority or communication lost
if ~mission_active
    pending_op = uint8(0);
    pending_age = 0;
    return;
end

% Check existing pending request
if pending_op ~= 0

    % Expected source flight mode
    source_mode = uint8(255);

    switch pending_op
        case 1
            source_mode = uint8(0); % EngineOff

        case 2
            source_mode = uint8(1); % Idle

        case 3
            source_mode = uint8(1); % Idle

        case 4
            source_mode = uint8(2); % MCMode

        case 5
            source_mode = uint8(2); % MCMode

        case 6
            source_mode = uint8(4); % FWMode
    end

    % Stop requesting when FSM leaves source mode
    if fm ~= source_mode
        pending_op = uint8(0);
        pending_age = 0;
    else
        pending_age = pending_age + Ts;

        if pending_age >= PendingTimeout
            pending_op = uint8(0);
            pending_age = 0;
        end
    end
end

% Process new request
if frame_ok

    id = cmd(1);
    request = uint8(cmd(2));

    % Only new, increasing IDs
    if request ~= 0 && id > last_id

        last_id = id;

        if request == 7
            % Cancel pending request
            pending_op = uint8(0);
            pending_age = 0;

        elseif pending_op == 0

            allowed = ...
                (request == 1 && fm == 0) || ...
                (request == 2 && fm == 1) || ...
                (request == 3 && fm == 1) || ...
                (request == 4 && fm == 2) || ...
                (request == 5 && fm == 2) || ...
                (request == 6 && fm == 4);

            if allowed
                pending_op = request;
                pending_age = 0;
            end
        end
    end
end

% Generate existing VTOL Mode Command Bus
mode_cmd.engine_start_cmd = (pending_op == 1);
mode_cmd.engine_stop_cmd  = (pending_op == 2);

mode_cmd.flight_start_cmd = (pending_op == 3);
mode_cmd.flight_stop_cmd  = (pending_op == 4);

mode_cmd.mode_to_fw_cmd   = (pending_op == 5);
mode_cmd.mode_to_mc_cmd   = (pending_op == 6);

end

```

## chart_648: main/VTOL Command Source Manager/Mission Computer Command Interface/MissionSetpointAdapter

ZIP member: `simulink/stateflow/chart_648.xml`

```matlab

function [mc,fw] = MissionSetpointAdapter( ...
    cmd,frame_ok,recent,flight_mode,active_source)
%#codegen
% Mission Computer Command -> Existing V7 Command Buses
%
% Mission Computer:
%   - MC Position / Yaw generation
%   - FW Airspeed / Altitude / L1 / Eta generation
%   - Setpoint initialization and management
%
% Simulink:
%   - Command source selection
%   - Flight mode FSM and transition control
%   - MC/FW flight control
%
% flight_mode and active_source are reserved inputs.
% They do not modify the mission setpoints here.

persistent last_cmd

if isempty(last_cmd)
    last_cmd = zeros(10,1);
end

% Store the latest valid mission command.
if frame_ok && recent
    last_cmd = reshape(double(cmd(1:10)),10,1);
end

% Multicopter Command
mc = struct( ...
    'yaw_sp', last_cmd(6), ...
    'pos_sp_ned', reshape(last_cmd(3:5),3,1), ...
    'vel_cmd_ned', zeros(3,1));

% Fixed Wing Command
fw = struct( ...
    'l1_dist_m', last_cmd(9), ...
    'l1_eta_rad', last_cmd(10), ...
    'altitude_sp_m', last_cmd(8), ...
    'airspeed_sp_mps', last_cmd(7));

end

```

## chart_660: main/VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function1

ZIP member: `simulink/stateflow/chart_660.xml`

```matlab

function recent = MissionCommandRecent(frame_ok)
%#codegen
% Sample time: 0.01 s
% Watchdog: 0.5 s

persistent missed_ticks

if isempty(missed_ticks)
    missed_ticks = uint16(50);
end

if frame_ok
    missed_ticks = uint16(0);
elseif missed_ticks < 50
    missed_ticks = missed_ticks + uint16(1);
end

recent = (missed_ticks < 50);

end

```

## Simulink 계산 블록/포트/배선 정적 목록

블록 속성은 저장 XML 기준이다. 상속 sample time은 컴파일된 유효주기로 확정하지 않는다. 연결선의 SID:port는 같은 system 문맥에서 해석한다.

### main
`simulink/systems/system_root.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2083 | Battery Model | SubSystem |  |
| 2057 | Control Flags Manager | SubSystem |  |
| 9 | Estimator | SubSystem |  |
| 682 | Fixed Wing Controller | SubSystem |  |
| 173 | Multicopter Controller | SubSystem |  |
| 1788 | Transition Manager | SubSystem |  |
| 1659 | VTOL Actuator Interface | SubSystem |  |
| 2017 | VTOL Actuator Mixer | SubSystem |  |
| 2337 | VTOL Command Source Manager | SubSystem |  |
| 1702 | VTOL Flight Mode Manager | SubSystem | SFBlockType=Chart |
| 2196 | Vehicle State & Telemetry Interface | SubSystem |  |
- 1702#out:1 → 2337#in:2, 1788#in:1, 2196#in:2, 2057#in:3
- 1788#out:3 → 1702#in:2
- 1788#out:4 → 1702#in:3
- 2017#out:1 → 2083#in:1, 1659#in:1
- 9#out:1 → 173#in:1, 682#in:3, 2196#in:1, 2337#in:3, 1788#in:2
- 1788#out:5 → 682#in:4, 2057#in:1
- 2057#out:1 → 682#in:2, 173#in:2
- 1788#out:2 → 2017#in:4
- 682#out:2 → 2017#in:2
- 682#out:1 → 2017#in:1
- 173#out:1 → 2017#in:3
- 2083#out:1 → 2196#in:4
- 1788#out:1 → 2337#in:1, 2196#in:3
- 2337#out:4 → 2057#in:2
- 2337#out:1 → 173#in:3
- 2337#out:2 → 682#in:1
- 2337#out:3 → 1702#in:1
### main/Battery Model
`simulink/systems/system_2083.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2087 | In Bus Element | Inport |  |
| 2090 | Abs | Abs |  |
| 2170 | Battery1 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2180 | Battery10 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2181 | Battery11 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2182 | Battery12 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2171 | Battery2 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2130 | Battery3 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2172 | Battery4 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2173 | Battery5 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2176 | Battery6 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2177 | Battery7 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2178 | Battery8 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2179 | Battery9 | Reference | SourceBlock=batteryecm_lib/Battery |
| 2093 | Constant | Constant | Value=3 |
| 2097 | Constant1 | Constant | Value=actuator_param.motor_constant |
| 2099 | Constant2 | Constant | Value=battery_param.load_model.esc_efficiency |
| 2098 | Constant3 | Constant | Value=actuator_param.moment_constant |
| 2100 | Constant4 | Constant | Value=battery_param.load_model.motor_efficiency |
| 2112 | Constant5 | Constant | Value=battery_param.pack.series_cell_count * battery_param.cell.minimum_voltage_v |
| 2119 | Controlled Current<br>Source | Reference | SourceBlock=fl_lib/Electrical/Electrical Sources/Controlled Current<br>Source |
| 2137 | Current Sensor | Reference | SourceBlock=fl_lib/Electrical/Electrical Sensors/Current Sensor |
| 2105 | Demux | Demux |  |
| 2102 | Divide | Product | Inputs=*/ |
| 2110 | Divide1 | Product | Inputs=*/ |
| 2120 | Electrical Reference | Reference | SourceBlock=fl_lib/Electrical/Electrical Elements/Electrical Reference |
| 2167 | From | From | GotoTag=I_pack |
| 2168 | From1 | From | GotoTag=I_load |
| 2169 | From2 | From | GotoTag=V_pack |
| 2163 | Goto | Goto | GotoTag=I_load |
| 2164 | Goto1 | Goto | GotoTag=V_pack |
| 2165 | Goto2 | Goto | GotoTag=I_pack |
| 2162 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2092 | Math<br>Function | Math | Operator=pow |
| 2111 | Max | MinMax | Function=max; Inputs=2 |
| 2115 | Max1 | MinMax | Function=max; Inputs=2 |
| 2140 | PS-Simulink<br>Converter1 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2156 | PS-Simulink<br>Converter10 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2157 | PS-Simulink<br>Converter11 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2158 | PS-Simulink<br>Converter12 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2159 | PS-Simulink<br>Converter13 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2166 | PS-Simulink<br>Converter14 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2148 | PS-Simulink<br>Converter2 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2149 | PS-Simulink<br>Converter3 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2150 | PS-Simulink<br>Converter4 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2151 | PS-Simulink<br>Converter5 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2152 | PS-Simulink<br>Converter6 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2153 | PS-Simulink<br>Converter7 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2154 | PS-Simulink<br>Converter8 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2155 | PS-Simulink<br>Converter9 | Reference | SourceBlock=nesl_utility/PS-Simulink<br>Converter |
| 2094 | Product | Product |  |
| 2096 | Product1 | Product |  |
| 2101 | Product2 | Product |  |
| 2161 | Reshape | Reshape |  |
| 2089 | Saturation | Saturate | UpperLimit=actuator_param.limit.motor_max; LowerLimit=actuator_param.limit.motor_min |
| 2118 | Simulink-PS<br>Converter | Reference | SourceBlock=nesl_utility/Simulink-PS<br>Converter |
| 2121 | Solver<br>Configuration | Reference | SourceBlock=nesl_utility/Solver<br>Configuration |
| 2109 | Sum | Sum | Inputs=++++ |
| 2113 | Unit Delay | UnitDelay | InitialCondition=battery_param.pack.series_cell_count * battery_param.cell.nominal_voltage_v; SampleTime=-1 |
| 2160 | Vector<br>Concatenate | Concatenate |  |
| 2138 | Voltage Sensor | Reference | SourceBlock=fl_lib/Electrical/Electrical Sensors/Voltage Sensor |
| 2117 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 2186 | Out Bus Element3 | Outport |  |
| 2188 | Out Bus Element4 | Outport |  |
| 2189 | Out Bus Element5 | Outport |  |
| 2190 | Out Bus Element6 | Outport |  |
| 2191 | Out Bus Element7 | Outport |  |
| 2192 | Out Bus Element8 | Outport |  |
| 2193 | Out Bus Element9 | Outport |  |
| 2184 | Out Bus Element1 | Outport |  |
| 2183 | Out Bus Element | Outport |  |
| 2185 | Out Bus Element2 | Outport |  |
- 2087#out:1 → 2089#in:1
- 2089#out:1 → 2090#in:1
- 2090#out:1 → 2092#in:1
- 2093#out:1 → 2092#in:2
- 2098#out:1 → 2096#in:1
- 2097#out:1 → 2096#in:2
- 2092#out:1 → 2094#in:1
- 2096#out:1 → 2094#in:2
- 2100#out:1 → 2101#in:1
- 2099#out:1 → 2101#in:2
- 2094#out:1 → 2102#in:1
- 2101#out:1 → 2102#in:2
- 2102#out:1 → 2105#in:1
- 2105#out:1 → 2109#in:1
- 2105#out:2 → 2109#in:2
- 2105#out:3 → 2109#in:3
- 2105#out:4 → 2109#in:4
- 2109#out:1 → 2110#in:1
- 2111#out:1 → 2110#in:2
- 2112#out:1 → 2111#in:1
- 2113#out:1 → 2111#in:2
- 2110#out:1 → 2115#in:1
- 2117#out:1 → 2115#in:2
- 2119#rconn:1 → 2118#rconn:1
- 2121#rconn:1 → 2120#lconn:1
- 2173#lconn:1 → 2176#rconn:1
- 2179#rconn:1 → 2176#lconn:1
- 2179#lconn:1 → 2170#rconn:1
- 2181#rconn:1 → 2170#lconn:1
- 2181#lconn:1 → 2130#rconn:1
- 2182#rconn:1 → 2180#lconn:1
- 2178#rconn:1 → 2171#lconn:1
- 2172#rconn:1 → 2177#lconn:1
- 2137#lconn:1 → 2130#lconn:1
- 2137#rconn:2 → 2119#rconn:2
- 2140#lconn:1 → 2138#rconn:1
- 2140#out:1 → 2164#in:1, 2113#in:1
- 2149#out:1 → 2160#in:1
- 2148#out:1 → 2160#in:2
- 2150#out:1 → 2160#in:3
- 2151#out:1 → 2160#in:4
- 2158#out:1 → 2160#in:5
- 2159#out:1 → 2160#in:6
- 2152#out:1 → 2160#in:7
- 2153#out:1 → 2160#in:8
- 2156#out:1 → 2160#in:9
- 2157#out:1 → 2160#in:10
- 2154#out:1 → 2160#in:11
- 2155#out:1 → 2160#in:12
- 2160#out:1 → 2161#in:1
- 2161#out:1 → 2162#in:1
- 2166#out:1 → 2165#in:1
- 2166#lconn:1 → 2137#rconn:1
- 2171#rconn:1 → 2182#lconn:1
- 2177#rconn:1 → 2178#lconn:1
- 2172#lconn:1 → 2173#rconn:1
- 2155#lconn:1 → 2173#lconn:2
- 2154#lconn:1 → 2172#lconn:2
- 2157#lconn:1 → 2176#lconn:2
- 2156#lconn:1 → 2177#lconn:2
- 2153#lconn:1 → 2179#lconn:2
- 2152#lconn:1 → 2178#lconn:2
- 2159#lconn:1 → 2170#lconn:2
- 2158#lconn:1 → 2171#lconn:2
- 2151#lconn:1 → 2181#lconn:2
- 2150#lconn:1 → 2182#lconn:2
- 2148#lconn:1 → 2130#lconn:2
- 2149#lconn:1 → 2180#lconn:2
- 2169#out:1 → 2185#in:1
- 2168#out:1 → 2183#in:1
- 2167#out:1 → 2184#in:1
- 2162#out:1 → 2186#in:1
- 2162#out:2 → 2188#in:1
- 2162#out:3 → 2189#in:1
- 2162#out:4 → 2190#in:1
- 2162#out:5 → 2191#in:1
- 2162#out:6 → 2192#in:1
- 2162#out:7 → 2193#in:1
- 2115#out:1 → 2163#in:1, 2118#in:1
### main/Battery Model/MATLAB Function
`simulink/systems/system_2162.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2162::1 | q_C | Inport |  |
| 2162::26 |  Demux  | Demux |  |
| 2162::25 |  SFunction  | S-Function |  |
| 2162::27 |  Terminator  | Terminator |  |
| 2162::5 | SOC_cells | Outport |  |
| 2162::28 | SOC_pack | Outport | Port=2 |
| 2162::29 | DOD_pack | Outport | Port=3 |
| 2162::30 | SOC_op | Outport | Port=4 |
| 2162::31 | DOD_op | Outport | Port=5 |
| 2162::32 | low_cell_idx | Outport | Port=6 |
| 2162::33 | low_batt | Outport | Port=7 |
- 2162::1#out:1 → 2162::25#in:1
- 2162::25#out:2 → 2162::5#in:1
- 2162::25#out:3 → 2162::28#in:1
- 2162::25#out:4 → 2162::29#in:1
- 2162::25#out:5 → 2162::30#in:1
- 2162::25#out:6 → 2162::31#in:1
- 2162::25#out:7 → 2162::32#in:1
- 2162::25#out:8 → 2162::33#in:1
- 2162::26#out:1 → 2162::27#in:1
- 2162::25#out:1 → 2162::26#in:1
### main/Control Flags Manager
`simulink/systems/system_2057.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2062 | In Bus Element1 | Inport |  |
| 2061 | In Bus Element | Inport |  |
| 2063 | In Bus Element2 | Inport |  |
| 2064 | In Bus Element3 | Inport |  |
| 2364 | control flag_vel | Inport | Port=2 |
| 2060 | flight_mode | Inport | Port=3 |
| 2371 | Bus<br>Selector | BusSelector | OutputSignals=xy_use_vel_cmd,z_use_vel_cmd |
| 2065 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2066 | Out Bus Element | Outport |  |
- 2060#out:1 → 2065#in:1
- 2062#out:1 → 2065#in:2
- 2061#out:1 → 2065#in:3
- 2063#out:1 → 2065#in:4
- 2064#out:1 → 2065#in:5
- 2065#out:1 → 2066#in:1
- 2371#out:2 → 2065#in:7
- 2364#out:1 → 2371#in:1
- 2371#out:1 → 2065#in:6
### main/Control Flags Manager/MATLAB Function
`simulink/systems/system_2065.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2065::1 | flight_mode | Inport |  |
| 2065::28 | transition_mc_enable | Inport | Port=2 |
| 2065::29 | transition_fw_enable | Inport | Port=3 |
| 2065::30 | transition_mc_accel_xy_enable | Inport | Port=4 |
| 2065::31 | transition_mc_accel_z_enable | Inport | Port=5 |
| 2065::32 | xy_use_vel_cmd | Inport | Port=6 |
| 2065::33 | z_use_vel_cmd | Inport | Port=7 |
| 2065::26 |  Demux  | Demux |  |
| 2065::25 |  SFunction  | S-Function |  |
| 2065::27 |  Terminator  | Terminator |  |
| 2065::5 | ControllerFlags | Outport |  |
- 2065::1#out:1 → 2065::25#in:1
- 2065::28#out:1 → 2065::25#in:2
- 2065::29#out:1 → 2065::25#in:3
- 2065::30#out:1 → 2065::25#in:4
- 2065::31#out:1 → 2065::25#in:5
- 2065::32#out:1 → 2065::25#in:6
- 2065::33#out:1 → 2065::25#in:7
- 2065::25#out:2 → 2065::5#in:1
- 2065::26#out:1 → 2065::27#in:1
- 2065::25#out:1 → 2065::26#in:1
### main/Estimator
`simulink/systems/system_9.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 12 | Air_Data_Sensor | SubSystem |  |
| 40 | IMU | SubSystem |  |
| 74 | Magnetometer | SubSystem |  |
| 86 | Matrix Multiply | Product |  |
| 87 | Navigation_Satellite | SubSystem |  |
| 94 | Odometry_State_Conversion | SubSystem |  |
| 130 | ROS_Sim_Clock | SubSystem |  |
| 140 | Tilt_&_Surface_Angle_Sensor | SubSystem |  |
| 153 | Bus Element Out | Outport |  |
| 154 | Bus Element Out1 | Outport |  |
| 155 | Bus Element Out2 | Outport |  |
| 156 | Bus Element Out3 | Outport |  |
| 157 | Bus Element Out4 | Outport |  |
| 158 | Bus Element Out5 | Outport |  |
| 159 | Bus Element Out6 | Outport |  |
| 160 | Bus Element Out7 | Outport |  |
| 161 | Bus Element Out8 | Outport |  |
| 162 | Bus Element Out9 | Outport |  |
| 163 | Bus Element Out10 | Outport |  |
| 164 | Bus Element Out11 | Outport |  |
| 165 | Bus Element Out12 | Outport |  |
| 166 | Bus Element Out13 | Outport |  |
| 167 | Bus Element Out14 | Outport |  |
| 168 | Bus Element Out15 | Outport |  |
| 169 | Bus Element Out16 | Outport |  |
| 170 | Bus Element Out17 | Outport |  |
- 40#out:5 → 162#in:1, 86#in:1
- 40#out:3 → 160#in:1
- 94#out:3 → 156#in:1
- 40#out:6 → 163#in:1, 74#in:1
- 87#out:1 → 170#in:1
- 12#out:2 → 167#in:1
- 140#out:1 → 169#in:1
- 12#out:3 → 168#in:1
- 12#out:1 → 166#in:1
- 40#out:1 → 158#in:1
- 94#out:4 → 157#in:1, 86#in:2
- 86#out:1 → 165#in:1
- 94#out:1 → 154#in:1
- 74#out:1 → 164#in:1
- 94#out:2 → 155#in:1
- 40#out:4 → 161#in:1
- 130#out:1 → 153#in:1, 94#in:1
- 40#out:2 → 159#in:1
### main/Estimator/Air_Data_Sensor
`simulink/systems/system_12.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 13 | Bus<br>Selector4 | BusSelector | OutputSignals=fluid_pressure |
| 14 | Bus<br>Selector5 | BusSelector | OutputSignals=data |
| 15 | Bus<br>Selector6 | BusSelector | OutputSignals=data |
| 16 | Constant | Constant | Value=287.05 |
| 17 | Constant1 | Constant | Value=0 |
| 18 | Demux | Demux |  |
| 19 | Demux1 | Demux |  |
| 20 | Demux2 | Demux |  |
| 21 | Discrete<br>Transfer Fcn | DiscreteTransferFcn | Numerator=[estimator_param.filter.alpha]; Denominator=[1 -(1-estimator_param.filter.alpha)] |
| 22 | Divide | Product | Inputs=*/ |
| 23 | Divide1 | Product | Inputs=*/ |
| 24 | Gain | Gain | Gain=2 |
| 25 | Max | MinMax | Function=max; Inputs=2 |
| 26 | Product | Product |  |
| 27 | Saturation | Saturate | UpperLimit=inf; LowerLimit=0 |
| 28 | Saturation1 | Saturate | UpperLimit=inf; LowerLimit=estimator_param.limit.min_temperature_k |
| 29 | Saturation2 | Saturate | UpperLimit=inf; LowerLimit=estimator_param.limit.min_air_density |
| 30 | Sqrt | Sqrt |  |
| 31 | Terminator4 | Terminator |  |
| 32 | Terminator5 | Terminator |  |
| 33 | Terminator6 | Terminator |  |
| 34 | topic: tiltrotor_airPressure | Reference | SourceBlock=ros2lib/Subscribe |
| 35 | topic: tiltrotor_airSpeed_diffPressure | Reference | SourceBlock=ros2lib/Subscribe |
| 36 | topic: tiltrotor_airSpeed_temperature | Reference | SourceBlock=ros2lib/Subscribe |
| 37 | diff_pressure_pa | Outport |  |
| 38 | air_density | Outport | Port=2 |
| 39 | Va | Outport | Port=3 |
- 34#out:1 → 31#in:1
- 19#out:1 → 27#in:1
- 36#out:1 → 33#in:1
- 35#out:1 → 32#in:1
- 35#out:2 → 14#in:1
- 34#out:2 → 13#in:1
- 14#out:1 → 19#in:1
- 36#out:2 → 15#in:1
- 15#out:1 → 20#in:1
- 13#out:1 → 18#in:1
- 18#out:1 → 21#in:1
- 20#out:1 → 28#in:1
- 28#out:1 → 26#in:1
- 16#out:1 → 26#in:2
- 22#out:1 → 29#in:1
- 27#out:1 → 37#in:1, 24#in:1
- 26#out:1 → 22#in:2
- 21#out:1 → 22#in:1
- 24#out:1 → 23#in:1
- 29#out:1 → 38#in:1, 23#in:2
- 23#out:1 → 25#in:1
- 17#out:1 → 25#in:2
- 25#out:1 → 30#in:1
- 30#out:1 → 39#in:1
### main/Estimator/IMU
`simulink/systems/system_40.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 41 | Bus<br>Selector12 | BusSelector | OutputSignals=w,x,y,z |
| 42 | Bus<br>Selector13 | BusSelector | OutputSignals=x,y,z |
| 43 | Bus<br>Selector14 | BusSelector | OutputSignals=x,y,z |
| 44 | Bus<br>Selector2 | BusSelector | OutputSignals=orientation,angular_velocity,linear_acceleration |
| 45 | Constant | Constant | Value=estimator_param.transform.flu_to_frd |
| 46 | Constant1 | Constant | Value=estimator_param.transform.enu_to_ned |
| 47 | Coordinate Transformation Conversion | Reference | SourceBlock=robotcorelib/Coordinate Transformation Conversion |
| 48 | Coordinate Transformation Conversion1 | Reference | SourceBlock=robotcorelib/Coordinate Transformation Conversion |
| 49 | Coordinate Transformation Conversion2 | Reference | SourceBlock=robotcorelib/Coordinate Transformation Conversion |
| 50 | Direction Cosine Matrix <br>to Quaternions | Reference | SourceBlock=sharedtransform/Direction Cosine Matrix <br>to Quaternions |
| 51 | Matrix Multiply | Product |  |
| 52 | Matrix Multiply1 | Product |  |
| 53 | Quaternions to <br>Direction Cosine Matrix | Reference | SourceBlock=sharedtransform/Quaternions to <br>Direction Cosine Matrix |
| 54 | Reshape | Reshape |  |
| 55 | Reshape1 | Reshape |  |
| 2391 | Selector | Selector |  |
| 56 | Terminator | Terminator |  |
| 57 | Unary Minus | UnaryMinus |  |
| 58 | Unary Minus1 | UnaryMinus |  |
| 59 | Unary Minus2 | UnaryMinus |  |
| 60 | Unary Minus3 | UnaryMinus |  |
| 61 | Vector<br>Concatenate | Concatenate |  |
| 62 | Vector<br>Concatenate1 | Concatenate |  |
| 63 | Vector<br>Concatenate2 | Concatenate |  |
| 64 | Zero-Order<br>Hold | ZeroOrderHold | SampleTime=estimator_param.sample_time.imu_s |
| 65 | Zero-Order<br>Hold1 | ZeroOrderHold | SampleTime=estimator_param.sample_time.imu_s |
| 66 | Zero-Order<br>Hold2 | ZeroOrderHold | SampleTime=estimator_param.sample_time.imu_s |
| 67 | topic: tiltrotor_imu | Reference | SourceBlock=ros2lib/Subscribe |
| 68 | IMU_flag | Outport |  |
| 69 | Gyro | Outport | Port=2 |
| 70 | Quaternion | Outport | Port=3 |
| 71 | euler | Outport | Port=4 |
| 72 | DCMbe | Outport | Port=5 |
| 73 | ypr | Outport | Port=6 |
- 60#out:1 → 61#in:3
- 44#out:1 → 41#in:1
- 58#out:1 → 62#in:3
- 43#out:3 → 60#in:1
- 46#out:1 → 52#in:2
- 43#out:2 → 59#in:1
- 67#out:2 → 44#in:1
- 42#out:1 → 62#in:1
- 59#out:1 → 61#in:2
- 44#out:3 → 43#in:1
- 63#out:1 → 53#in:1
- 43#out:1 → 61#in:1
- 44#out:2 → 42#in:1
- 65#out:1 → 69#in:1
- 50#out:1 → 66#in:1
- 42#out:3 → 58#in:1
- 57#out:1 → 62#in:2
- 42#out:2 → 57#in:1
- 53#out:1 → 51#in:2
- 54#out:1 → 64#in:1
- 64#out:1 → 56#in:1
- 61#out:1 → 54#in:1
- 45#out:1 → 51#in:1
- 41#out:3 → 63#in:3
- 52#out:1 → 50#in:1
- 41#out:2 → 63#in:2
- 41#out:4 → 63#in:4
- 41#out:1 → 63#in:1
- 66#out:1 → 49#in:1, 48#in:1, 47#in:1, 70#in:1
- 51#out:1 → 52#in:1
- 55#out:1 → 65#in:1
- 62#out:1 → 55#in:1
- 67#out:1 → 68#in:1
- 47#out:1 → 73#in:1
- 48#out:1 → 2391#in:1
- 49#out:1 → 72#in:1
- 2391#out:1 → 71#in:1
### main/Estimator/Magnetometer
`simulink/systems/system_74.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 75 | ypr | Inport |  |
| 76 | Bus<br>Creator1 | BusCreator | Inputs=6; OutDataTypeStr=Bus: HeadingBus |
| 77 | Bus<br>Selector8 | BusSelector | OutputSignals=magnetic_field.x,magnetic_field.y,magnetic_field.z |
| 78 | Demux | Demux |  |
| 79 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 80 | Terminator1 | Terminator |  |
| 81 | Terminator8 | Terminator |  |
| 82 | Unary Minus | UnaryMinus |  |
| 83 | Unary Minus1 | UnaryMinus |  |
| 84 | topic: tiltrotor_magnetometer | Reference | SourceBlock=ros2lib/Subscribe |
| 85 | Heading | Outport |  |
- 77#out:3 → 83#in:1
- 79#out:6 → 76#in:6
- 79#out:5 → 76#in:5
- 79#out:2 → 76#in:2
- 83#out:1 → 79#in:5
- 79#out:4 → 76#in:4
- 84#out:2 → 77#in:1
- 78#out:1 → 80#in:1
- 84#out:1 → 81#in:1
- 79#out:1 → 76#in:1
- 77#out:2 → 82#in:1
- 78#out:3 → 79#in:2
- 77#out:1 → 79#in:3
- 78#out:2 → 79#in:1
- 79#out:3 → 76#in:3
- 82#out:1 → 79#in:4
- 75#out:1 → 78#in:1
- 76#out:1 → 85#in:1
### main/Estimator/Magnetometer/MATLAB Function
`simulink/systems/system_79.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 79::28 | pitch | Inport |  |
| 79::1 | roll | Inport | Port=2 |
| 79::29 | mx | Inport | Port=3 |
| 79::30 | my | Inport | Port=4 |
| 79::31 | mz | Inport | Port=5 |
| 79::26 |  Demux  | Demux |  |
| 79::25 |  SFunction  | S-Function |  |
| 79::27 |  Terminator  | Terminator |  |
| 79::5 | heading_deg_180 | Outport |  |
| 79::32 | heading_deg_360 | Outport | Port=2 |
| 79::33 | heading_rad | Outport | Port=3 |
| 79::34 | mx_h | Outport | Port=4 |
| 79::35 | my_h | Outport | Port=5 |
| 79::36 | mag_norm | Outport | Port=6 |
- 79::28#out:1 → 79::25#in:1
- 79::1#out:1 → 79::25#in:2
- 79::29#out:1 → 79::25#in:3
- 79::30#out:1 → 79::25#in:4
- 79::31#out:1 → 79::25#in:5
- 79::25#out:2 → 79::5#in:1
- 79::25#out:3 → 79::32#in:1
- 79::25#out:4 → 79::33#in:1
- 79::25#out:5 → 79::34#in:1
- 79::25#out:6 → 79::35#in:1
- 79::25#out:7 → 79::36#in:1
- 79::26#out:1 → 79::27#in:1
- 79::25#out:1 → 79::26#in:1
### main/Estimator/Navigation_Satellite
`simulink/systems/system_87.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 88 | Bus<br>Selector3 | BusSelector | OutputSignals=latitude,longitude,altitude |
| 89 | Reshape | Reshape |  |
| 90 | Terminator3 | Terminator |  |
| 91 | Vector<br>Concatenate | Concatenate |  |
| 92 | topic: tiltrotor_navsat | Reference | SourceBlock=ros2lib/Subscribe |
| 93 | LLA | Outport |  |
- 89#out:1 → 93#in:1
- 88#out:2 → 91#in:2
- 92#out:2 → 88#in:1
- 92#out:1 → 90#in:1
- 88#out:1 → 91#in:1
- 88#out:3 → 91#in:3
- 91#out:1 → 89#in:1
### main/Estimator/Odometry_State_Conversion
`simulink/systems/system_94.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 95 | Simulation_time | Inport |  |
| 96 | Atan2 | Trigonometry | Operator=atan2 |
| 97 | Bus<br>Selector1 | BusSelector | OutputSignals=pose.pose.position,pose.pose.orientation,twist.twist.linear |
| 98 | Bus<br>Selector10 | BusSelector | OutputSignals=x,y,z |
| 99 | Bus<br>Selector11 | BusSelector | OutputSignals=w,x,y,z |
| 100 | Bus<br>Selector9 | BusSelector | OutputSignals=x,y,z |
| 102 | Constant | Constant | Value=estimator_param.transform.flu_to_frd |
| 103 | Constant1 | Constant | Value=estimator_param.transform.enu_to_ned |
| 104 | Constant2 | Constant | Value=[0; 0; 0]; |
| 105 | Demux | Demux |  |
| 106 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 107 | Math<br>Function | Math | Operator=square |
| 108 | Math<br>Function1 | Math | Operator=square |
| 109 | Matrix Multiply | Product |  |
| 110 | Matrix Multiply1 | Product |  |
| 111 | Matrix Multiply2 | Product |  |
| 112 | Quaternions to <br>Direction Cosine Matrix | Reference | SourceBlock=sharedtransform/Quaternions to <br>Direction Cosine Matrix |
| 114 | Sqrt | Sqrt |  |
| 115 | Sum | Sum | Inputs=\|++ |
| 116 | Switch | Switch |  |
| 171 | Switch1 | Switch |  |
| 172 | Switch2 | Switch |  |
| 119 | Terminator | Terminator |  |
| 2500 | Terminator1 | Terminator |  |
| 120 | Transpose | Math | Operator=transpose |
| 121 | Unary Minus | UnaryMinus |  |
| 122 | Unary Minus1 | UnaryMinus |  |
| 123 | Vector<br>Concatenate1 | Concatenate |  |
| 124 | Vector<br>Concatenate2 | Concatenate |  |
| 125 | topic: tiltrotor_odom | Reference | SourceBlock=ros2lib/Subscribe |
| 126 | Xe | Outport |  |
| 127 | GND_Speed | Outport | Port=2 |
| 128 | Course | Outport | Port=3 |
| 129 | Ve | Outport | Port=4 |
- 124#out:1 → 112#in:1
- 97#out:1 → 100#in:1
- 99#out:4 → 124#in:4
- 97#out:3 → 98#in:1
- 121#out:1 → 123#in:2
- 110#out:1 → 120#in:1
- 172#out:1 → 105#in:1, 129#in:1
- 103#out:1 → 110#in:2
- 125#out:2 → 97#in:1
- 125#out:1 → 106#in:1
- 97#out:2 → 99#in:1
- 98#out:1 → 123#in:1
- 99#out:1 → 124#in:1
- 99#out:3 → 124#in:3
- 99#out:2 → 124#in:2
- 98#out:2 → 121#in:1
- 100#out:3 → 106#in:4
- 106#out:1 → 116#in:1
- 100#out:2 → 106#in:3
- 100#out:1 → 106#in:2
- 105#out:1 → 96#in:2, 107#in:1
- 105#out:3 → 119#in:1
- 105#out:2 → 96#in:1, 108#in:1
- 107#out:1 → 115#in:1
- 108#out:1 → 115#in:2
- 115#out:1 → 114#in:1
- 96#out:1 → 128#in:1
- 114#out:1 → 127#in:1
- 98#out:3 → 122#in:1
- 122#out:1 → 123#in:3
- 120#out:1 → 111#in:1
- 109#out:1 → 110#in:1
- 123#out:1 → 111#in:2
- 112#out:1 → 109#in:2
- 102#out:1 → 109#in:1
- 111#out:1 → 172#in:1
- 116#out:1 → 171#in:1
- 95#out:1 → 172#in:2, 171#in:2
- 106#out:2 → 116#in:2
- 104#out:1 → 171#in:3, 172#in:3, 116#in:3
- 171#out:1 → 126#in:1
- 106#out:3 → 2500#in:1
### main/Estimator/Odometry_State_Conversion/MATLAB Function
`simulink/systems/system_106.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 106::30 | odom_is_new | Inport |  |
| 106::1 | x_enu | Inport | Port=2 |
| 106::28 | y_enu | Inport | Port=3 |
| 106::29 | z_enu | Inport | Port=4 |
| 106::26 |  Demux  | Demux |  |
| 106::25 |  SFunction  | S-Function |  |
| 106::27 |  Terminator  | Terminator |  |
| 106::5 | pos_ned_local | Outport |  |
| 106::32 | origin_valid | Outport | Port=2 |
| 106::33 | origin_enu | Outport | Port=3 |
- 106::30#out:1 → 106::25#in:1
- 106::1#out:1 → 106::25#in:2
- 106::28#out:1 → 106::25#in:3
- 106::29#out:1 → 106::25#in:4
- 106::25#out:2 → 106::5#in:1
- 106::25#out:3 → 106::32#in:1
- 106::25#out:4 → 106::33#in:1
- 106::26#out:1 → 106::27#in:1
- 106::25#out:1 → 106::26#in:1
### main/Estimator/ROS_Sim_Clock
`simulink/systems/system_130.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 131 | Bus<br>Selector | BusSelector | OutputSignals=clock.sec,clock.nanosec |
| 132 | Constant | Constant | Value=1e-9 |
| 133 | Data Type Conversion | DataTypeConversion | OutDataTypeStr=double |
| 134 | Data Type Conversion1 | DataTypeConversion | OutDataTypeStr=double |
| 135 | Product | Product |  |
| 136 | Sum | Sum | Inputs=\|++ |
| 137 | Terminator | Terminator |  |
| 138 | topic: clock | Reference | SourceBlock=ros2lib/Subscribe |
| 139 | Simulation_time | Outport |  |
- 131#out:2 → 134#in:1
- 138#out:1 → 137#in:1
- 131#out:1 → 133#in:1
- 135#out:1 → 136#in:2
- 138#out:2 → 131#in:1
- 136#out:1 → 139#in:1
- 132#out:1 → 135#in:2
- 133#out:1 → 136#in:1
- 134#out:1 → 135#in:1
### main/Estimator/Tilt_&_Surface_Angle_Sensor
`simulink/systems/system_140.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 141 | Bus<br>Creator | BusCreator | Inputs=5; OutDataTypeStr=Bus: ServoAngleBus |
| 142 | Bus<br>Selector7 | BusSelector | OutputSignals=position |
| 143 | Demux | Demux |  |
| 149 | Selector | Selector |  |
| 150 | Terminator7 | Terminator |  |
| 151 | topic: tiltrotor_jointStates | Reference | SourceBlock=ros2lib/Subscribe |
| 152 | servo_angle | Outport |  |
- 143#out:5 → 141#in:5
- 143#out:3 → 141#in:3
- 143#out:1 → 141#in:1
- 149#out:1 → 143#in:1
- 151#out:2 → 142#in:1
- 143#out:4 → 141#in:4
- 151#out:1 → 150#in:1
- 143#out:2 → 141#in:2
- 142#out:1 → 149#in:1
- 141#out:1 → 152#in:1
### main/Fixed Wing Controller
`simulink/systems/system_682.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1657 | In Bus Element4 | Inport |  |
| 1658 | In Bus Element5 | Inport |  |
| 688 | In Bus Element1 | Inport | Port=2 |
| 1617 | In Bus Element8 | Inport | Port=2 |
| 1655 | In Bus Element2 | Inport | Port=2 |
| 685 | In Bus Element | Inport | Port=3 |
| 1274 | In Bus Element6 | Inport | Port=3 |
| 1616 | In Bus Element7 | Inport | Port=3 |
| 1656 | In Bus Element3 | Inport | Port=3 |
| 2072 | In Bus Element9 | Inport | Port=4 |
| 1618 | Airspeed Controller for Fixed Wing | SubSystem |  |
| 788 | Attitude Controller for Fixed Wing | SubSystem |  |
| 1474 | Attitude Setpoint Generator for Fixed Wing | SubSystem |  |
| 963 | Control Allocation for Fixed Wing | SubSystem |  |
| 2020 | Motor Speed : FW | Outport |  |
| 2022 | Surface Angle : FW | Outport | Port=2 |
- 688#out:1 → 788#in:3
- 1274#out:1 → 963#in:2
- 788#out:1 → 963#in:3
- 685#out:1 → 788#in:2
- 1474#out:1 → 788#in:1
- 1616#out:1 → 1474#in:2
- 1617#out:1 → 1474#in:3
- 1618#out:1 → 963#in:1
- 1655#out:1 → 1618#in:3
- 1656#out:1 → 1618#in:2
- 1657#out:1 → 1474#in:1
- 1658#out:1 → 1618#in:1
- 963#out:1 → 2020#in:1
- 963#out:2 → 2022#in:1
- 2072#out:1 → 1618#in:4
### main/Fixed Wing Controller/Airspeed Controller for Fixed Wing
`simulink/systems/system_1618.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1622 | In Bus Element1 | Inport |  |
| 1621 | In Bus Element5 | Inport | Port=2 |
| 1649 | In Bus Element7 | Inport | Port=3 |
| 1650 | In Bus Element2 | Inport | Port=3 |
| 2069 | In Bus Element | Inport | Port=4 |
| 2070 | In Bus Element3 | Inport | Port=4 |
| 1624 | Airspeed PI | SubSystem |  |
| 1652 | Constant | Constant | Value=fw_param.airspeed_control.thrust_feedforward_n |
| 1653 | Constant4 | Constant | Value=vehicle_param.mass_kg |
| 1651 | Product | Product |  |
| 1646 | Saturation4 | Saturate | UpperLimit=fw_param.airspeed_control.accel_limit.max_mps2; LowerLimit=fw_param.airspeed_control.accel_limit.min_mps2 |
| 1623 | Sum | Sum | Inputs=\|+- |
| 1654 | Sum1 | Sum | Inputs=\|++ |
| 1648 | Sum4 | Sum | Inputs=\|-+ |
| 2071 | Switch | Switch |  |
| 1620 | Body Thrust X | Outport |  |
- 1621#out:1 → 1623#in:2
- 1624#out:1 → 1646#in:1, 1648#in:2
- 1648#out:1 → 1624#in:4
- 1646#out:1 → 1651#in:1, 1648#in:1
- 1623#out:1 → 1624#in:1
- 1649#out:1 → 1624#in:2
- 1650#out:1 → 1624#in:3
- 1653#out:1 → 1651#in:2
- 1651#out:1 → 1654#in:1
- 1654#out:1 → 1620#in:1
- 1652#out:1 → 1654#in:2
- 1622#out:1 → 2071#in:3
- 2071#out:1 → 1623#in:1
- 2069#out:1 → 2071#in:2
- 2070#out:1 → 2071#in:1
### main/Fixed Wing Controller/Airspeed Controller for Fixed Wing/Airspeed PI
`simulink/systems/system_1624.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1625 | e | Inport |  |
| 1626 | KI_enable | Inport | Port=2 |
| 1627 | KI_reset | Inport | Port=3 |
| 1628 | anti_windup | Inport | Port=4 |
| 1629 | AND | Logic | OutDataTypeStr=boolean |
| 1630 | AND1 | Logic | OutDataTypeStr=boolean |
| 1631 | Abs | Abs |  |
| 1632 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1633 | Compare<br>To Zero | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 1634 | Discrete-Time<br>Integrator | DiscreteIntegrator | ExternalReset=rising; SampleTime=0.004; LimitOutput=on; UpperSaturationLimit=fw_param.airspeed_control.integral_limit.max; LowerSaturationLimit=fw_param.airspeed_control.integral_limit.min |
| 1635 | Gain | Gain | Gain=fw_param.airspeed_control.kp |
| 1636 | Gain1 | Gain | Gain=fw_param.airspeed_control.ki |
| 1637 | Gain3 | Gain | Gain=fw_param.airspeed_control.antiwindup_gain |
| 1638 | NOT | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 1639 | Product | Product |  |
| 1640 | Sum | Sum | Inputs=++\| |
| 1641 | Sum1 | Sum | Inputs=\|+- |
| 1642 | Switch | Switch |  |
| 1643 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 1644 | u | Outport |  |
- 1625#out:1 → 1639#in:1, 1636#in:1, 1635#in:1
- 1635#out:1 → 1640#in:1
- 1634#out:1 → 1640#in:2
- 1629#out:1 → 1642#in:2
- 1643#out:1 → 1642#in:3
- 1636#out:1 → 1642#in:1
- 1638#out:1 → 1629#in:1
- 1630#out:1 → 1638#in:1
- 1642#out:1 → 1641#in:1
- 1641#out:1 → 1634#in:1
- 1637#out:1 → 1641#in:2
- 1632#out:1 → 1630#in:2
- 1633#out:1 → 1630#in:1
- 1631#out:1 → 1632#in:1
- 1639#out:1 → 1633#in:1
- 1628#out:1 → 1639#in:2, 1631#in:1, 1637#in:1
- 1640#out:1 → 1644#in:1
- 1626#out:1 → 1629#in:2
- 1627#out:1 → 1634#in:2
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing
`simulink/systems/system_788.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1472 | Roll & Pitch SP | Inport |  |
| 792 | In Bus Element | Inport | Port=2 |
| 791 | In Bus Element2 | Inport | Port=2 |
| 1471 | In Bus Element1 | Inport | Port=3 |
| 796 | In Bus Element3 | Inport | Port=3 |
| 1279 | In Bus Element4 | Inport | Port=3 |
| 1280 | In Bus Element5 | Inport | Port=3 |
| 1281 | In Bus Element6 | Inport | Port=3 |
| 797 | Angular Accel Estimator 3Axis | SubSystem |  |
| 807 | Attitude Controller | SubSystem |  |
| 850 | Attitude SP Feed-Forward 3Axis | SubSystem |  |
| 859 | Demux | Demux |  |
| 860 | Mux | Mux | Inputs=3 |
| 861 | Rate PID | SubSystem |  |
| 956 | Saturation | Saturate | UpperLimit=fw_param.rate_control.output_limit.max.x; LowerLimit=fw_param.rate_control.output_limit.min.x |
| 1277 | Saturation1 | Saturate | UpperLimit=fw_param.rate_control.output_limit.max.y; LowerLimit=fw_param.rate_control.output_limit.min.y |
| 1278 | Saturation2 | Saturate | UpperLimit=fw_param.rate_control.output_limit.max.z; LowerLimit=fw_param.rate_control.output_limit.min.z |
| 959 | Sum | Sum | Inputs=\|+- |
| 960 | Sum3 | Sum | Inputs=++\| |
| 961 | Sum4 | Sum | Inputs=\|-+ |
| 962 | Body Torque | Outport |  |
- 861#out:1 → 960#in:2
- 850#out:1 → 960#in:1
- 797#out:1 → 861#in:2
- 1277#out:1 → 860#in:2
- 960#out:1 → 961#in:2, 859#in:1
- 807#out:1 → 959#in:1, 850#in:1
- 956#out:1 → 860#in:1
- 860#out:1 → 962#in:1, 961#in:1
- 859#out:3 → 1278#in:1
- 961#out:1 → 861#in:5
- 791#out:1 → 797#in:1, 959#in:2
- 859#out:2 → 1277#in:1
- 1278#out:1 → 860#in:3
- 859#out:1 → 956#in:1
- 959#out:1 → 861#in:1
- 796#out:1 → 850#enable
- 1279#out:1 → 861#in:4
- 1280#out:1 → 861#in:3
- 1281#out:1 → 797#in:2
- 792#out:1 → 807#in:3
- 1471#out:1 → 807#in:2
- 1472#out:1 → 807#in:1
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Angular Accel Estimator 3Axis
`simulink/systems/system_797.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 798 | pqr | Inport |  |
| 799 | diff_Reset | Inport | Port=2 |
| 800 | Constant | Constant | Value=[0 0 0] |
| 801 | Discrete<br>Transfer Fcn | DiscreteTransferFcn | Numerator=[1-fw_param.filter.rate_alpha 0]; Denominator=[1 -fw_param.filter.rate_alpha] |
| 802 | Gain | Gain | Gain=1/fw_param.sample_time.rate_control_s |
| 803 | Sum | Sum | Inputs=\|+- |
| 804 | Switch | Switch |  |
| 805 | Unit Delay | UnitDelay | SampleTime=fw_param.sample_time.rate_control_s |
| 806 | d_meas | Outport |  |
- 798#out:1 → 801#in:1
- 801#out:1 → 805#in:1, 803#in:1
- 803#out:1 → 802#in:1
- 802#out:1 → 804#in:3
- 799#out:1 → 804#in:2
- 804#out:1 → 806#in:1
- 800#out:1 → 804#in:1
- 805#out:1 → 803#in:2
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller
`simulink/systems/system_807.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1457 | Roll & Pitch SP | Inport |  |
| 1283 | In Bus Element4 | Inport | Port=2 |
| 1284 | In Bus Element5 | Inport | Port=2 |
| 1285 | In Bus Element6 | Inport | Port=2 |
| 1455 | In Bus Element | Inport | Port=3 |
| 1456 | In Bus Element1 | Inport | Port=3 |
| 1463 | In Bus Element2 | Inport | Port=3 |
| 1286 | Angular Accel Estimator 3Axis | SubSystem |  |
| 1348 | Demux1 | Demux |  |
| 1451 | Demux2 | Demux |  |
| 1458 | Demux3 | Demux |  |
| 1350 | Horizontal attitude PID | SubSystem |  |
| 1464 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 1349 | Mux | Mux | Inputs=2 |
| 1452 | Mux1 | Mux | Inputs=3 |
| 1459 | Mux2 | Mux | Inputs=2 |
| 1445 | Saturation3 | Saturate | UpperLimit=fw_param.attitude_control.output_limit.max.x; LowerLimit=fw_param.attitude_control.output_limit.min.x |
| 1446 | Saturation4 | Saturate | UpperLimit=fw_param.attitude_control.output_limit.max.y; LowerLimit=fw_param.attitude_control.output_limit.min.y |
| 1448 | Sum | Sum | Inputs=\|+- |
| 1450 | Sum4 | Sum | Inputs=\|-+ |
| 1462 | Terminator | Terminator |  |
| 849 | Attitude Rate SP | Outport |  |
- 1348#out:1 → 1445#in:1
- 1448#out:1 → 1350#in:1
- 1450#out:1 → 1350#in:5
- 1285#out:1 → 1286#in:2
- 1286#out:1 → 1350#in:2
- 1446#out:1 → 1349#in:2
- 1284#out:1 → 1350#in:3
- 1445#out:1 → 1349#in:1
- 1348#out:2 → 1446#in:1
- 1350#out:1 → 1348#in:1, 1450#in:2
- 1283#out:1 → 1350#in:4
- 1349#out:1 → 1451#in:1, 1450#in:1
- 1451#out:2 → 1452#in:2
- 1451#out:1 → 1452#in:1
- 1452#out:1 → 849#in:1
- 1455#out:1 → 1286#in:1
- 1457#out:1 → 1448#in:1
- 1458#out:2 → 1459#in:2
- 1456#out:1 → 1458#in:1
- 1458#out:1 → 1459#in:1
- 1458#out:3 → 1462#in:1
- 1459#out:1 → 1448#in:2, 1464#in:1
- 1464#out:1 → 1452#in:3
- 1463#out:1 → 1464#in:2
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller/Angular Accel Estimator 3Axis
`simulink/systems/system_1286.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1287 | pqr | Inport |  |
| 1288 | d_Reset | Inport | Port=2 |
| 1289 | Constant | Constant | Value=[0 0] |
| 1468 | Demux3 | Demux |  |
| 1290 | Discrete<br>Transfer Fcn | DiscreteTransferFcn | Numerator=[1-fw_param.filter.rate_alpha 0]; Denominator=[1 -fw_param.filter.rate_alpha] |
| 1469 | Mux2 | Mux | Inputs=2 |
| 1293 | Switch | Switch |  |
| 1470 | Terminator | Terminator |  |
| 1295 | d_meas | Outport |  |
- 1290#out:1 → 1293#in:3
- 1288#out:1 → 1293#in:2
- 1293#out:1 → 1295#in:1
- 1289#out:1 → 1293#in:1
- 1468#out:2 → 1469#in:2
- 1468#out:3 → 1470#in:1
- 1468#out:1 → 1469#in:1
- 1287#out:1 → 1468#in:1
- 1469#out:1 → 1290#in:1
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller/Horizontal attitude PID
`simulink/systems/system_1350.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1351 | e | Inport |  |
| 1352 | d_meas | Inport | Port=2 |
| 1353 | KI_reset | Inport | Port=3 |
| 1354 | KI_enable | Inport | Port=4 |
| 1355 | anti_windup | Inport | Port=5 |
| 1356 | AND | Logic | OutDataTypeStr=boolean |
| 1357 | AND1 | Logic | OutDataTypeStr=boolean |
| 1358 | AND2 | Logic | OutDataTypeStr=boolean |
| 1359 | AND3 | Logic | OutDataTypeStr=boolean |
| 1362 | Abs | Abs |  |
| 1363 | Abs1 | Abs |  |
| 1365 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1366 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1368 | Compare<br>To Zero | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 1369 | Compare<br>To Zero1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 1371 | Demux | Demux |  |
| 1372 | Demux1 | Demux |  |
| 1373 | Demux2 | Demux |  |
| 1374 | Discrete-Time<br>Integrator | DiscreteIntegrator | ExternalReset=rising; SampleTime=fw_param.sample_time.attitude_control_s; LimitOutput=on; UpperSaturationLimit=fw_param.attitude_control.integral_limit.max.x; LowerSaturationLimit=fw_param.attitude_control.integral_limit.min.x |
| 1473 | Discrete-Time<br>Integrator1 | DiscreteIntegrator | ExternalReset=rising; SampleTime=fw_param.sample_time.attitude_control_s; LimitOutput=on; UpperSaturationLimit=fw_param.attitude_control.integral_limit.max.y; LowerSaturationLimit=fw_param.attitude_control.integral_limit.min.y |
| 1377 | From | From | GotoTag=KI_enable |
| 1378 | From1 | From | GotoTag=KI_enable |
| 1382 | From13 | From | GotoTag=d_term_x |
| 1383 | From14 | From | GotoTag=aw_x |
| 1384 | From15 | From | GotoTag=u_x |
| 1385 | From16 | From | GotoTag=u_y |
| 1388 | From3 | From | GotoTag=KI_reset |
| 1389 | From4 | From | GotoTag=KI_reset |
| 1391 | From6 | From | GotoTag=error_x |
| 1392 | From7 | From | GotoTag=error_y |
| 1393 | From8 | From | GotoTag=d_term_y |
| 1394 | From9 | From | GotoTag=aw_y |
| 1395 | Gain | Gain | Gain=fw_param.attitude_control.kp.x |
| 1396 | Gain1 | Gain | Gain=fw_param.attitude_control.ki.x |
| 1399 | Gain2 | Gain | Gain=fw_param.attitude_control.kd.x |
| 1400 | Gain3 | Gain | Gain=fw_param.attitude_control.antiwindup_gain.x |
| 1401 | Gain4 | Gain | Gain=fw_param.attitude_control.kp.y |
| 1402 | Gain5 | Gain | Gain=fw_param.attitude_control.ki.y |
| 1403 | Gain6 | Gain | Gain=fw_param.attitude_control.kd.y |
| 1404 | Gain7 | Gain | Gain=fw_param.attitude_control.antiwindup_gain.y |
| 1407 | Goto | Goto | GotoTag=KI_enable |
| 1408 | Goto1 | Goto | GotoTag=KI_reset |
| 1410 | Goto11 | Goto | GotoTag=u_x |
| 1411 | Goto12 | Goto | GotoTag=u_y |
| 1413 | Goto2 | Goto | GotoTag=error_x |
| 1414 | Goto3 | Goto | GotoTag=error_y |
| 1416 | Goto5 | Goto | GotoTag=d_term_x |
| 1417 | Goto6 | Goto | GotoTag=d_term_y |
| 1419 | Goto8 | Goto | GotoTag=aw_x |
| 1420 | Goto9 | Goto | GotoTag=aw_y |
| 1421 | Mux | Mux | Inputs=2 |
| 1422 | NOT | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 1423 | NOT1 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 1425 | Product | Product |  |
| 1426 | Product1 | Product |  |
| 1428 | Sum | Sum | Inputs=++- |
| 1429 | Sum1 | Sum | Inputs=\|+- |
| 1430 | Sum2 | Sum | Inputs=++- |
| 1431 | Sum3 | Sum | Inputs=\|+- |
| 1434 | Switch | Switch |  |
| 1435 | Switch1 | Switch |  |
| 1437 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 1438 | Zero1 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 1440 | u | Outport |  |
- 1391#out:1 → 1425#in:1, 1396#in:1, 1395#in:1
- 1395#out:1 → 1428#in:1
- 1374#out:1 → 1428#in:2
- 1399#out:1 → 1428#in:3
- 1382#out:1 → 1399#in:1
- 1389#out:1 → 1374#in:2
- 1356#out:1 → 1434#in:2
- 1437#out:1 → 1434#in:3
- 1396#out:1 → 1434#in:1
- 1378#out:1 → 1356#in:2
- 1422#out:1 → 1356#in:1
- 1357#out:1 → 1422#in:1
- 1434#out:1 → 1429#in:1
- 1429#out:1 → 1374#in:1
- 1400#out:1 → 1429#in:2
- 1365#out:1 → 1357#in:2
- 1368#out:1 → 1357#in:1
- 1362#out:1 → 1365#in:1
- 1425#out:1 → 1368#in:1
- 1383#out:1 → 1425#in:2, 1362#in:1, 1400#in:1
- 1403#out:1 → 1430#in:3
- 1358#out:1 → 1435#in:2
- 1394#out:1 → 1426#in:2, 1363#in:1, 1404#in:1
- 1473#out:1 → 1430#in:2
- 1401#out:1 → 1430#in:1
- 1393#out:1 → 1403#in:1
- 1369#out:1 → 1359#in:1
- 1423#out:1 → 1358#in:1
- 1431#out:1 → 1473#in:1
- 1366#out:1 → 1359#in:2
- 1377#out:1 → 1358#in:2
- 1359#out:1 → 1423#in:1
- 1435#out:1 → 1431#in:1
- 1402#out:1 → 1435#in:1
- 1438#out:1 → 1435#in:3
- 1404#out:1 → 1431#in:2
- 1388#out:1 → 1473#in:2
- 1392#out:1 → 1426#in:1, 1402#in:1, 1401#in:1
- 1426#out:1 → 1369#in:1
- 1363#out:1 → 1366#in:1
- 1354#out:1 → 1407#in:1
- 1353#out:1 → 1408#in:1
- 1352#out:1 → 1371#in:1
- 1355#out:1 → 1372#in:1
- 1351#out:1 → 1373#in:1
- 1373#out:1 → 1413#in:1
- 1373#out:2 → 1414#in:1
- 1371#out:1 → 1416#in:1
- 1371#out:2 → 1417#in:1
- 1372#out:1 → 1419#in:1
- 1372#out:2 → 1420#in:1
- 1430#out:1 → 1411#in:1
- 1428#out:1 → 1410#in:1
- 1385#out:1 → 1421#in:2
- 1421#out:1 → 1440#in:1
- 1384#out:1 → 1421#in:1
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude Controller/MATLAB Function
`simulink/systems/system_1464.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1464::1 | roll_pitch_rad | Inport |  |
| 1464::29 | va | Inport | Port=2 |
| 1464::26 |  Demux  | Demux |  |
| 1464::25 |  SFunction  | S-Function |  |
| 1464::27 |  Terminator  | Terminator |  |
| 1464::5 | r_sp_rad_s | Outport |  |
- 1464::1#out:1 → 1464::25#in:1
- 1464::29#out:1 → 1464::25#in:2
- 1464::25#out:2 → 1464::5#in:1
- 1464::26#out:1 → 1464::27#in:1
- 1464::25#out:1 → 1464::26#in:1
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Attitude SP Feed-Forward 3Axis
`simulink/systems/system_850.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 851 | Attitude Rate SP | Inport |  |
| 852 | Enable | EnablePort |  |
| 853 | Demux | Demux |  |
| 854 | Gain | Gain | Gain=fw_param.rate_control.ff.x |
| 855 | Gain1 | Gain | Gain=fw_param.rate_control.ff.y |
| 856 | Gain2 | Gain | Gain=fw_param.rate_control.ff.z |
| 857 | Mux | Mux | Inputs=3 |
| 858 | uFF | Outport |  |
- 851#out:1 → 853#in:1
- 853#out:1 → 854#in:1
- 853#out:2 → 855#in:1
- 853#out:3 → 856#in:1
- 855#out:1 → 857#in:2
- 854#out:1 → 857#in:1
- 856#out:1 → 857#in:3
- 857#out:1 → 858#in:1
### main/Fixed Wing Controller/Attitude Controller for Fixed Wing/Rate PID
`simulink/systems/system_861.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 862 | e | Inport |  |
| 863 | d_meas | Inport | Port=2 |
| 864 | KI_reset | Inport | Port=3 |
| 865 | KI_enable | Inport | Port=4 |
| 866 | anti_windup | Inport | Port=5 |
| 867 | AND | Logic | OutDataTypeStr=boolean |
| 868 | AND1 | Logic | OutDataTypeStr=boolean |
| 869 | AND2 | Logic | OutDataTypeStr=boolean |
| 870 | AND3 | Logic | OutDataTypeStr=boolean |
| 871 | AND4 | Logic | OutDataTypeStr=boolean |
| 872 | AND5 | Logic | OutDataTypeStr=boolean |
| 873 | Abs | Abs |  |
| 874 | Abs1 | Abs |  |
| 875 | Abs2 | Abs |  |
| 876 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 877 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 878 | Compare<br>To Constant2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 879 | Compare<br>To Zero | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 880 | Compare<br>To Zero1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 881 | Compare<br>To Zero2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 882 | Demux | Demux |  |
| 883 | Demux1 | Demux |  |
| 884 | Demux2 | Demux |  |
| 885 | Discrete-Time<br>Integrator | DiscreteIntegrator | ExternalReset=rising; SampleTime=fw_param.sample_time.rate_control_s; LimitOutput=on; UpperSaturationLimit=fw_param.rate_control.integral_limit.max.x; LowerSaturationLimit=fw_param.rate_control.integral_limit.min.x |
| 1275 | Discrete-Time<br>Integrator1 | DiscreteIntegrator | ExternalReset=rising; SampleTime=fw_param.sample_time.rate_control_s; LimitOutput=on; UpperSaturationLimit=fw_param.rate_control.integral_limit.max.y; LowerSaturationLimit=fw_param.rate_control.integral_limit.min.y |
| 1276 | Discrete-Time<br>Integrator2 | DiscreteIntegrator | ExternalReset=rising; SampleTime=fw_param.sample_time.rate_control_s; LimitOutput=on; UpperSaturationLimit=fw_param.rate_control.integral_limit.max.z; LowerSaturationLimit=fw_param.rate_control.integral_limit.min.z |
| 888 | From | From | GotoTag=KI_enable |
| 889 | From1 | From | GotoTag=KI_enable |
| 890 | From10 | From | GotoTag=error_z |
| 891 | From11 | From | GotoTag=aw_z |
| 892 | From12 | From | GotoTag=d_term_z |
| 893 | From13 | From | GotoTag=d_term_x |
| 894 | From14 | From | GotoTag=aw_x |
| 895 | From15 | From | GotoTag=u_x |
| 896 | From16 | From | GotoTag=u_y |
| 897 | From17 | From | GotoTag=u_z |
| 898 | From2 | From | GotoTag=KI_enable |
| 899 | From3 | From | GotoTag=KI_reset |
| 900 | From4 | From | GotoTag=KI_reset |
| 901 | From5 | From | GotoTag=KI_reset |
| 902 | From6 | From | GotoTag=error_x |
| 903 | From7 | From | GotoTag=error_y |
| 904 | From8 | From | GotoTag=d_term_y |
| 905 | From9 | From | GotoTag=aw_y |
| 906 | Gain | Gain | Gain=fw_param.rate_control.kp.x |
| 907 | Gain1 | Gain | Gain=fw_param.rate_control.ki.x |
| 908 | Gain10 | Gain | Gain=fw_param.rate_control.kd.z |
| 909 | Gain11 | Gain | Gain=fw_param.rate_control.antiwindup_gain.z |
| 910 | Gain2 | Gain | Gain=fw_param.rate_control.kd.x |
| 911 | Gain3 | Gain | Gain=fw_param.rate_control.antiwindup_gain.x |
| 912 | Gain4 | Gain | Gain=fw_param.rate_control.kp.y |
| 913 | Gain5 | Gain | Gain=fw_param.rate_control.ki.y |
| 914 | Gain6 | Gain | Gain=fw_param.rate_control.kd.y |
| 915 | Gain7 | Gain | Gain=fw_param.rate_control.antiwindup_gain.y |
| 916 | Gain8 | Gain | Gain=fw_param.rate_control.kp.z |
| 917 | Gain9 | Gain | Gain=fw_param.rate_control.ki.z |
| 918 | Goto | Goto | GotoTag=KI_enable |
| 919 | Goto1 | Goto | GotoTag=KI_reset |
| 920 | Goto10 | Goto | GotoTag=aw_z |
| 921 | Goto11 | Goto | GotoTag=u_x |
| 922 | Goto12 | Goto | GotoTag=u_y |
| 923 | Goto13 | Goto | GotoTag=u_z |
| 924 | Goto2 | Goto | GotoTag=error_x |
| 925 | Goto3 | Goto | GotoTag=error_y |
| 926 | Goto4 | Goto | GotoTag=error_z |
| 927 | Goto5 | Goto | GotoTag=d_term_x |
| 928 | Goto6 | Goto | GotoTag=d_term_y |
| 929 | Goto7 | Goto | GotoTag=d_term_z |
| 930 | Goto8 | Goto | GotoTag=aw_x |
| 931 | Goto9 | Goto | GotoTag=aw_y |
| 932 | Mux | Mux | Inputs=3 |
| 933 | NOT | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 934 | NOT1 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 935 | NOT2 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 936 | Product | Product |  |
| 937 | Product1 | Product |  |
| 938 | Product2 | Product |  |
| 939 | Sum | Sum | Inputs=++- |
| 940 | Sum1 | Sum | Inputs=\|+- |
| 941 | Sum2 | Sum | Inputs=++- |
| 942 | Sum3 | Sum | Inputs=\|+- |
| 943 | Sum4 | Sum | Inputs=++- |
| 944 | Sum5 | Sum | Inputs=\|+- |
| 945 | Switch | Switch |  |
| 946 | Switch1 | Switch |  |
| 947 | Switch2 | Switch |  |
| 948 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 949 | Zero1 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 950 | Zero2 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 951 | u | Outport |  |
- 902#out:1 → 936#in:1, 907#in:1, 906#in:1
- 906#out:1 → 939#in:1
- 885#out:1 → 939#in:2
- 910#out:1 → 939#in:3
- 893#out:1 → 910#in:1
- 900#out:1 → 885#in:2
- 867#out:1 → 945#in:2
- 948#out:1 → 945#in:3
- 907#out:1 → 945#in:1
- 889#out:1 → 867#in:2
- 933#out:1 → 867#in:1
- 868#out:1 → 933#in:1
- 945#out:1 → 940#in:1
- 940#out:1 → 885#in:1
- 911#out:1 → 940#in:2
- 876#out:1 → 868#in:2
- 879#out:1 → 868#in:1
- 873#out:1 → 876#in:1
- 936#out:1 → 879#in:1
- 894#out:1 → 936#in:2, 873#in:1, 911#in:1
- 914#out:1 → 941#in:3
- 869#out:1 → 946#in:2
- 905#out:1 → 937#in:2, 874#in:1, 915#in:1
- 1275#out:1 → 941#in:2
- 912#out:1 → 941#in:1
- 904#out:1 → 914#in:1
- 880#out:1 → 870#in:1
- 934#out:1 → 869#in:1
- 942#out:1 → 1275#in:1
- 877#out:1 → 870#in:2
- 888#out:1 → 869#in:2
- 870#out:1 → 934#in:1
- 946#out:1 → 942#in:1
- 913#out:1 → 946#in:1
- 949#out:1 → 946#in:3
- 915#out:1 → 942#in:2
- 899#out:1 → 1275#in:2
- 903#out:1 → 937#in:1, 913#in:1, 912#in:1
- 937#out:1 → 880#in:1
- 874#out:1 → 877#in:1
- 938#out:1 → 881#in:1
- 901#out:1 → 1276#in:2
- 950#out:1 → 947#in:3
- 890#out:1 → 938#in:1, 917#in:1, 916#in:1
- 872#out:1 → 935#in:1
- 1276#out:1 → 943#in:2
- 891#out:1 → 938#in:2, 875#in:1, 909#in:1
- 881#out:1 → 872#in:1
- 917#out:1 → 947#in:1
- 916#out:1 → 943#in:1
- 898#out:1 → 871#in:2
- 878#out:1 → 872#in:2
- 944#out:1 → 1276#in:1
- 947#out:1 → 944#in:1
- 909#out:1 → 944#in:2
- 871#out:1 → 947#in:2
- 892#out:1 → 908#in:1
- 875#out:1 → 878#in:1
- 908#out:1 → 943#in:3
- 935#out:1 → 871#in:1
- 865#out:1 → 918#in:1
- 864#out:1 → 919#in:1
- 863#out:1 → 882#in:1
- 866#out:1 → 883#in:1
- 862#out:1 → 884#in:1
- 884#out:1 → 924#in:1
- 884#out:2 → 925#in:1
- 884#out:3 → 926#in:1
- 882#out:1 → 927#in:1
- 882#out:2 → 928#in:1
- 882#out:3 → 929#in:1
- 883#out:1 → 930#in:1
- 883#out:2 → 931#in:1
- 883#out:3 → 920#in:1
- 943#out:1 → 923#in:1
- 941#out:1 → 922#in:1
- 939#out:1 → 921#in:1
- 896#out:1 → 932#in:2
- 932#out:1 → 951#in:1
- 895#out:1 → 932#in:1
- 897#out:1 → 932#in:3
### main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing
`simulink/systems/system_1474.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1480 | In Bus Element1 | Inport |  |
| 1481 | In Bus Element2 | Inport |  |
| 1482 | In Bus Element3 | Inport |  |
| 1483 | In Bus Element4 | Inport | Port=2 |
| 1479 | In Bus Element | Inport | Port=2 |
| 1496 | In Bus Element6 | Inport | Port=2 |
| 1495 | In Bus Element5 | Inport | Port=2 |
| 1614 | In Bus Element8 | Inport | Port=3 |
| 1613 | In Bus Element7 | Inport | Port=3 |
| 1507 | Asin | Trigonometry | Operator=asin |
| 1512 | Climb Rate PI | SubSystem |  |
| 1497 | Demux1 | Demux |  |
| 1484 | Demux3 | Demux |  |
| 1506 | Divide | Product | Inputs=*/ |
| 1492 | Gain | Gain | Gain=fw_param.altitude_control.kp |
| 1478 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 1490 | Rate Limiter | RateLimiter | RisingSlewLimit=fw_param.altitude_control.setpoint_rate_limit.rising_mps; FallingSlewLimit=fw_param.altitude_control.setpoint_rate_limit.falling_mps |
| 1493 | Saturation | Saturate | UpperLimit=fw_param.altitude_control.output_limit.max_mps; LowerLimit=fw_param.altitude_control.output_limit.min_mps |
| 1505 | Saturation1 | Saturate | UpperLimit=inf; LowerLimit=fw_param.climb_rate_control.min_airspeed_mps |
| 1508 | Saturation2 | Saturate | UpperLimit=fw_param.climb_rate_control.feedforward_limit.max_rad; LowerLimit=fw_param.climb_rate_control.feedforward_limit.min_rad |
| 1608 | Saturation4 | Saturate | UpperLimit=fw_param.climb_rate_control.output_limit.max_rad; LowerLimit=fw_param.climb_rate_control.output_limit.min_rad |
| 1491 | Sum | Sum | Inputs=\|+- |
| 1509 | Sum1 | Sum | Inputs=\|+- |
| 1610 | Sum3 | Sum | Inputs=\|++ |
| 1611 | Sum4 | Sum | Inputs=\|-+ |
| 1486 | Terminator | Terminator |  |
| 1498 | Terminator1 | Terminator |  |
| 1488 | Terminator2 | Terminator |  |
| 1499 | Terminator3 | Terminator |  |
| 1489 | Unary Minus | UnaryMinus |  |
| 1500 | Unary Minus1 | UnaryMinus |  |
| 1477 | Vector<br>Concatenate | Concatenate |  |
| 1476 | Roll & Pitch SP | Outport |  |
- 1477#out:1 → 1476#in:1
- 1480#out:1 → 1478#in:1
- 1481#out:1 → 1478#in:2
- 1479#out:1 → 1478#in:3
- 1484#out:1 → 1488#in:1
- 1484#out:2 → 1486#in:1
- 1483#out:1 → 1484#in:1
- 1484#out:3 → 1489#in:1
- 1482#out:1 → 1490#in:1
- 1490#out:1 → 1491#in:1
- 1489#out:1 → 1491#in:2
- 1491#out:1 → 1492#in:1
- 1492#out:1 → 1493#in:1
- 1497#out:3 → 1500#in:1
- 1497#out:2 → 1498#in:1
- 1497#out:1 → 1499#in:1
- 1496#out:1 → 1497#in:1
- 1495#out:1 → 1505#in:1
- 1505#out:1 → 1506#in:2
- 1506#out:1 → 1507#in:1
- 1507#out:1 → 1508#in:1
- 1493#out:1 → 1509#in:1, 1506#in:1
- 1500#out:1 → 1509#in:2
- 1608#out:1 → 1477#in:2, 1611#in:1
- 1611#out:1 → 1512#in:4
- 1610#out:1 → 1608#in:1, 1611#in:2
- 1509#out:1 → 1512#in:1
- 1512#out:1 → 1610#in:1
- 1508#out:1 → 1610#in:2
- 1614#out:1 → 1512#in:2
- 1613#out:1 → 1512#in:3
- 1478#out:1 → 1477#in:1
### main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing/Climb Rate PI
`simulink/systems/system_1512.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1513 | e | Inport |  |
| 1516 | KI_enable | Inport | Port=2 |
| 1515 | KI_reset | Inport | Port=3 |
| 1517 | anti_windup | Inport | Port=4 |
| 1518 | AND | Logic | OutDataTypeStr=boolean |
| 1519 | AND1 | Logic | OutDataTypeStr=boolean |
| 1524 | Abs | Abs |  |
| 1527 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1530 | Compare<br>To Zero | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 1536 | Discrete-Time<br>Integrator | DiscreteIntegrator | ExternalReset=rising; SampleTime=0.004; LimitOutput=on; UpperSaturationLimit=fw_param.climb_rate_control.integral_limit.max; LowerSaturationLimit=fw_param.climb_rate_control.integral_limit.min |
| 1557 | Gain | Gain | Gain=fw_param.climb_rate_control.kp |
| 1558 | Gain1 | Gain | Gain=fw_param.climb_rate_control.ki |
| 1562 | Gain3 | Gain | Gain=fw_param.climb_rate_control.antiwindup_gain |
| 1584 | NOT | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 1587 | Product | Product |  |
| 1590 | Sum | Sum | Inputs=++\| |
| 1591 | Sum1 | Sum | Inputs=\|+- |
| 1596 | Switch | Switch |  |
| 1599 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 1602 | u | Outport |  |
- 1513#out:1 → 1587#in:1, 1558#in:1, 1557#in:1
- 1557#out:1 → 1590#in:1
- 1536#out:1 → 1590#in:2
- 1518#out:1 → 1596#in:2
- 1599#out:1 → 1596#in:3
- 1558#out:1 → 1596#in:1
- 1584#out:1 → 1518#in:1
- 1519#out:1 → 1584#in:1
- 1596#out:1 → 1591#in:1
- 1591#out:1 → 1536#in:1
- 1562#out:1 → 1591#in:2
- 1527#out:1 → 1519#in:2
- 1530#out:1 → 1519#in:1
- 1524#out:1 → 1527#in:1
- 1587#out:1 → 1530#in:1
- 1517#out:1 → 1587#in:2, 1524#in:1, 1562#in:1
- 1590#out:1 → 1602#in:1
- 1516#out:1 → 1518#in:2
- 1515#out:1 → 1536#in:2
### main/Fixed Wing Controller/Attitude Setpoint Generator for Fixed Wing/MATLAB Function
`simulink/systems/system_1478.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1478::28 | L1_dist_m | Inport |  |
| 1478::29 | eta_rad | Inport | Port=2 |
| 1478::32 | Vg_mps | Inport | Port=3 |
| 1478::26 |  Demux  | Demux |  |
| 1478::25 |  SFunction  | S-Function |  |
| 1478::27 |  Terminator  | Terminator |  |
| 1478::5 | roll_sp_rad | Outport |  |
- 1478::28#out:1 → 1478::25#in:1
- 1478::29#out:1 → 1478::25#in:2
- 1478::32#out:1 → 1478::25#in:3
- 1478::25#out:2 → 1478::5#in:1
- 1478::26#out:1 → 1478::27#in:1
- 1478::25#out:1 → 1478::26#in:1
### main/Fixed Wing Controller/Control Allocation for Fixed Wing
`simulink/systems/system_963.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1210 | Body Thrust X | Inport |  |
| 1228 | In Bus Element | Inport | Port=2 |
| 1229 | In Bus Element1 | Inport | Port=2 |
| 1257 | In Bus Element2 | Inport | Port=2 |
| 964 | Body Torque | Inport | Port=3 |
| 1263 | 1-D Lookup<br>Table | Lookup_n-D |  |
| 1241 | Airspeed Blend Factor | SubSystem |  |
| 1196 | Constant2 | Constant | Value=actuator_param.motor_constant |
| 968 | Demux1 | Demux |  |
| 1223 | Differential Thrust Allocation | SubSystem |  |
| 1249 | Divide1 | Product | Inputs=*/ |
| 1250 | Divide2 | Product | Inputs=*/ |
| 1198 | Divide4 | Product | Inputs=*/ |
| 1245 | From | From | GotoTag=yaw_moment_cmd_nm |
| 1212 | Gain | Gain | Gain=0.5 |
| 1231 | Gain1 | Gain | Gain=fw_param.control_allocation.roll_effectiveness_gain_m3_per_rad  |
| 1246 | Gain2 | Gain | Gain=fw_param.control_allocation.pitch_effectiveness_gain_m3_per_rad |
| 1237 | Gain3 | Gain | Gain=fw_param.control_allocation.diff_thrust_yaw_moment_ratio  |
| 1244 | Goto | Goto | GotoTag=yaw_moment_cmd_nm |
| 1227 | Product | Product |  |
| 1264 | Product1 | Product |  |
| 1211 | Saturation | Saturate | UpperLimit=2*(actuator_param.limit.motor_max^2)*actuator_param.motor_constant; LowerLimit=0 |
| 1258 | Saturation10 | Saturate | UpperLimit=fw_param.trim.speed_table_mps(end); LowerLimit=fw_param.trim.speed_table_mps(1) |
| 1230 | Saturation2 | Saturate | UpperLimit=fw_param.control_allocation.dynamic_pressure_limit.max_pa; LowerLimit=fw_param.control_allocation.dynamic_pressure_limit.min_pa |
| 1247 | Saturation3 | Saturate | UpperLimit=fw_param.control_allocation.roll_effectiveness_limit.max_nm_per_rad; LowerLimit=fw_param.control_allocation.roll_effectiveness_limit.min_nm_per_rad |
| 1199 | Saturation4 | Saturate | UpperLimit=actuator_param.limit.motor_max; LowerLimit=actuator_param.limit.motor_min |
| 1200 | Saturation5 | Saturate | UpperLimit=(actuator_param.limit.motor_max^2)*actuator_param.motor_constant; LowerLimit=0 |
| 1201 | Saturation6 | Saturate | UpperLimit=(actuator_param.limit.motor_max^2)*actuator_param.motor_constant; LowerLimit=0 |
| 1248 | Saturation7 | Saturate | UpperLimit=fw_param.control_allocation.pitch_effectiveness_limit.max_nm_per_rad; LowerLimit=fw_param.control_allocation.pitch_effectiveness_limit.min_nm_per_rad |
| 1251 | Saturation8 | Saturate | UpperLimit=fw_param.control_allocation.surface_limit.roll.max_rad; LowerLimit=fw_param.control_allocation.surface_limit.roll.min_rad |
| 1252 | Saturation9 | Saturate | UpperLimit=fw_param.control_allocation.surface_limit.pitch.max_rad; LowerLimit=fw_param.control_allocation.surface_limit.pitch.min_rad |
| 1203 | Sqrt3 | Sqrt |  |
| 1207 | Sum | Sum | Inputs=\|+- |
| 1209 | Sum1 | Sum | Inputs=\|++ |
| 1256 | Sum2 | Sum | Inputs=\|++ |
| 1265 | Trim Airspeed Blend Factor | SubSystem |  |
| 1254 | Unary Minus1 | UnaryMinus |  |
| 1253 | Vector<br>Concatenate | Concatenate |  |
| 1204 | Vector<br>Concatenate1 | Concatenate |  |
| 1205 | Zero1 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 1002 | Motor Speed : FW | Outport |  |
| 1255 | Surface Angle : FW | Outport | Port=2 |
- 1205#out:1 → 1204#in:2, 1204#in:4
- 1198#out:1 → 1203#in:1
- 1196#out:1 → 1198#in:2
- 1199#out:1 → 1002#in:1
- 1204#out:1 → 1198#in:1
- 1203#out:1 → 1199#in:1
- 1200#out:1 → 1204#in:1
- 1201#out:1 → 1204#in:3
- 1207#out:1 → 1200#in:1
- 1209#out:1 → 1201#in:1
- 1210#out:1 → 1211#in:1
- 1211#out:1 → 1212#in:1
- 1212#out:1 → 1223#in:1, 1209#in:1, 1207#in:1
- 1223#out:1 → 1207#in:2, 1209#in:2
- 1227#out:1 → 968#in:1
- 1228#out:1 → 1230#in:1
- 1237#out:1 → 1223#in:2
- 1229#out:1 → 1241#in:1
- 1241#out:1 → 1227#in:1
- 968#out:3 → 1244#in:1
- 1245#out:1 → 1237#in:1
- 1230#out:1 → 1246#in:1, 1231#in:1
- 1231#out:1 → 1247#in:1
- 1246#out:1 → 1248#in:1
- 968#out:1 → 1249#in:1
- 968#out:2 → 1250#in:1
- 1248#out:1 → 1250#in:2
- 1247#out:1 → 1249#in:2
- 1249#out:1 → 1251#in:1
- 1250#out:1 → 1252#in:1
- 1251#out:1 → 1254#in:1, 1253#in:2
- 1254#out:1 → 1253#in:1
- 1252#out:1 → 1256#in:1
- 1256#out:1 → 1253#in:3
- 1257#out:1 → 1265#in:1, 1258#in:1
- 1258#out:1 → 1263#in:1
- 1265#out:1 → 1264#in:2
- 1263#out:1 → 1264#in:1
- 964#out:1 → 1227#in:2
- 1264#out:1 → 1256#in:2
- 1253#out:1 → 1255#in:1
### main/Fixed Wing Controller/Control Allocation for Fixed Wing/Airspeed Blend Factor
`simulink/systems/system_1241.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1242 | Va | Inport |  |
| 1233 | Constant1 | Constant | Value=fw_param.control_allocation.airspeed_blend_start_mps |
| 1239 | Constant3 | Constant | Value=fw_param.control_allocation.airspeed_blend_end_mps |
| 1238 | Divide1 | Product | Inputs=*/ |
| 1235 | Saturation3 | Saturate | UpperLimit=1; LowerLimit=0 |
| 1232 | Sum2 | Sum | Inputs=\|+- |
| 1240 | Sum3 | Sum | Inputs=\|+- |
| 1243 | airspeed_blend_factor | Outport |  |
- 1235#out:1 → 1243#in:1
- 1238#out:1 → 1235#in:1
- 1240#out:1 → 1238#in:2
- 1232#out:1 → 1238#in:1
- 1233#out:1 → 1240#in:2, 1232#in:2
- 1239#out:1 → 1240#in:1
- 1242#out:1 → 1232#in:1
### main/Fixed Wing Controller/Control Allocation for Fixed Wing/Differential Thrust Allocation
`simulink/systems/system_1223.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1224 | base_thrust_n | Inport |  |
| 1225 | yaw_moment_cmd_nm | Inport | Port=2 |
| 1214 | Constant1 | Constant | Value=fw_param.control_allocation.diff_thrust_max_n |
| 1216 | Constant3 | Constant | Value=(actuator_param.limit.motor_max^2)*actuator_param.motor_constant |
| 1222 | Constant4 | Constant | Value=fw_param.control_allocation.motor_arm_y_m*2 |
| 1220 | Divide1 | Product | Inputs=*/ |
| 1215 | Gain1 | Gain | Gain=fw_param.control_allocation.diff_thrust_ratio |
| 1213 | MinMax | MinMax | Inputs=4 |
| 1218 | Saturation<br>Dynamic | Reference | SourceBlock=simulink/Discontinuities/Saturation<br>Dynamic |
| 1217 | Saturation2 | Saturate | UpperLimit=inf; LowerLimit=0 |
| 1219 | Unary Minus1 | UnaryMinus |  |
| 1226 | diff_thrust_cmd_n | Outport |  |
- 1220#out:1 → 1218#in:2
- 1216#out:1 → 1213#in:4
- 1219#out:1 → 1218#in:3
- 1213#out:1 → 1217#in:1
- 1214#out:1 → 1213#in:1
- 1217#out:1 → 1219#in:1, 1218#in:1
- 1218#out:1 → 1226#in:1
- 1215#out:1 → 1213#in:2
- 1225#out:1 → 1220#in:1
- 1224#out:1 → 1213#in:3, 1215#in:1
- 1222#out:1 → 1220#in:2
### main/Fixed Wing Controller/Control Allocation for Fixed Wing/Trim Airspeed Blend Factor
`simulink/systems/system_1265.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1266 | Va | Inport |  |
| 1267 | Constant1 | Constant | Value=fw_param.trim.blend_start_mps |
| 1268 | Constant3 | Constant | Value=fw_param.trim.blend_end_mps |
| 1269 | Divide1 | Product | Inputs=*/ |
| 1270 | Saturation3 | Saturate | UpperLimit=1; LowerLimit=0 |
| 1271 | Sum2 | Sum | Inputs=\|+- |
| 1272 | Sum3 | Sum | Inputs=\|+- |
| 1273 | trim_blend_factor | Outport |  |
- 1270#out:1 → 1273#in:1
- 1269#out:1 → 1270#in:1
- 1272#out:1 → 1269#in:2
- 1271#out:1 → 1269#in:1
- 1267#out:1 → 1272#in:2, 1271#in:2
- 1268#out:1 → 1272#in:1
- 1266#out:1 → 1271#in:1
### main/Multicopter Controller
`simulink/systems/system_173.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 176 | In Bus Element | Inport |  |
| 177 | In Bus Element4 | Inport |  |
| 178 | In Bus Element2 | Inport |  |
| 179 | In Bus Element1 | Inport | Port=2 |
| 180 | In Bus Element5 | Inport | Port=2 |
| 181 | In Bus Element3 | Inport | Port=2 |
| 182 | Bus Element In | Inport | Port=3 |
| 681 | Bus Element In1 | Inport | Port=3 |
| 192 | Acceleration to Thrust & Attitude | SubSystem |  |
| 193 | Attitude Controller for Multicopter | SubSystem |  |
| 194 | Control Allocation for Multicopter | SubSystem |  |
| 188 | Position Controller for Multicopter | SubSystem |  |
| 191 | Velocity Controller for Multicopter | SubSystem |  |
| 2024 | Motor Speed : MC | Outport |  |
- 176#out:1 → 193#in:2
- 182#out:1 → 188#in:1
- 178#out:1 → 191#in:1
- 192#out:2 → 194#in:2
- 192#out:3 → 191#in:4
- 181#out:1 → 191#in:3
- 192#out:1 → 193#in:1
- 179#out:1 → 193#in:3
- 177#out:1 → 188#in:2
- 180#out:1 → 188#in:3
- 188#out:1 → 191#in:2
- 191#out:1 → 192#in:2
- 193#out:1 → 194#in:1
- 681#out:1 → 192#in:1
- 194#out:1 → 2024#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude
`simulink/systems/system_192.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 375 | Yaw SP | Inport |  |
| 374 | Accel_XYZ_cmd | Inport | Port=2 |
| 376 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 377 | Constant | Constant | Value=[0; 0; 1]; |
| 378 | Coordinate Transformation Conversion | Reference | SourceBlock=robotcorelib/Coordinate Transformation Conversion |
| 379 | Divide | Product | Inputs=*/ |
| 380 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 381 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 382 | MATLAB Function2 | SubSystem | SFBlockType=MATLAB Function |
| 383 | Switch | Switch |  |
| 384 | Thrust Saturation & Priority | SubSystem |  |
| 461 | Unary Minus | UnaryMinus |  |
| 462 | Unary Minus1 | UnaryMinus |  |
| 463 | Vector<br>Concatenate | Concatenate |  |
| 464 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 467 | Target Quaternion | Outport |  |
| 466 | Thrust Body | Outport | Port=2 |
| 465 | Bus Element Out | Outport | Port=3 |
- 379#out:1 → 383#in:1
- 462#out:1 → 379#in:1
- 382#out:1 → 378#in:1
- 463#out:1 → 466#in:1
- 377#out:1 → 383#in:3
- 461#out:1 → 463#in:3
- 384#out:2 → 465#in:1
- 383#out:1 → 382#in:1
- 375#out:1 → 382#in:2
- 376#out:1 → 383#in:2
- 374#out:1 → 384#in:1
- 381#out:1 → 376#in:1, 379#in:2
- 384#out:1 → 462#in:1, 381#in:1, 380#in:1
- 380#out:1 → 461#in:1
- 464#out:1 → 463#in:2, 463#in:1
- 378#out:1 → 467#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function
`simulink/systems/system_380.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 380::1 | u | Inport |  |
| 380::26 |  Demux  | Demux |  |
| 380::25 |  SFunction  | S-Function |  |
| 380::27 |  Terminator  | Terminator |  |
| 380::5 | norm_u | Outport |  |
- 380::1#out:1 → 380::25#in:1
- 380::25#out:2 → 380::5#in:1
- 380::26#out:1 → 380::27#in:1
- 380::25#out:1 → 380::26#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function1
`simulink/systems/system_381.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 381::1 | u | Inport |  |
| 381::26 |  Demux  | Demux |  |
| 381::25 |  SFunction  | S-Function |  |
| 381::27 |  Terminator  | Terminator |  |
| 381::5 | norm_u | Outport |  |
- 381::1#out:1 → 381::25#in:1
- 381::25#out:2 → 381::5#in:1
- 381::26#out:1 → 381::27#in:1
- 381::25#out:1 → 381::26#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/MATLAB Function2
`simulink/systems/system_382.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 382::1 | body_z_in | Inport |  |
| 382::28 | yaw_sp | Inport | Port=2 |
| 382::26 |  Demux  | Demux |  |
| 382::25 |  SFunction  | S-Function |  |
| 382::27 |  Terminator  | Terminator |  |
| 382::5 | RotM | Outport |  |
- 382::1#out:1 → 382::25#in:1
- 382::28#out:1 → 382::25#in:2
- 382::25#out:2 → 382::5#in:1
- 382::26#out:1 → 382::27#in:1
- 382::25#out:1 → 382::26#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority
`simulink/systems/system_384.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 385 | Accel_XYZ_cmd | Inport |  |
| 386 | AND | Logic | OutDataTypeStr=boolean |
| 387 | AccelToThrustSetpoint | SubSystem |  |
| 422 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 423 | Constant | Constant | Value=mc_param.control_allocation.hover_thrust_total |
| 424 | Constant1 | Constant |  |
| 425 | Constant3 | Constant | Value=vehicle_param.gravity_mps2 |
| 426 | Constant4 | Constant | Value=vehicle_param.mass_kg |
| 427 | Demux | Demux |  |
| 428 | Demux1 | Demux |  |
| 429 | Divide | Product | Inputs=*/ |
| 430 | Divide1 | Product | Inputs=*/ |
| 431 | Divide2 | Product | Inputs=*/ |
| 432 | Divide3 | Product | Inputs=*/ |
| 433 | Gain | Gain | Gain=mc_param.accel_to_attitude.thrust_limit.lower_hover_ratio |
| 434 | Gain1 | Gain | Gain=mc_param.accel_to_attitude.thrust_limit.threshold_hover_ratio |
| 435 | Gain2 | Gain | Gain=mc_param.accel_to_attitude.thrust_limit.upper_hover_ratio |
| 436 | Gain3 | Gain | Gain=mc_param.accel_to_attitude.thrust_limit.lower_hover_ratio |
| 437 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 438 | OR | Logic | Operator=OR; OutDataTypeStr=boolean |
| 439 | Product | Product |  |
| 440 | Relational<br>Operator | RelationalOperator | Operator=<; OutDataTypeStr=boolean |
| 441 | Relational<br>Operator1 | RelationalOperator | Operator=>; OutDataTypeStr=boolean |
| 442 | Relational<br>Operator2 | RelationalOperator | Operator=>; OutDataTypeStr=boolean |
| 443 | Saturation | Saturate | UpperLimit=inf; LowerLimit=0 |
| 444 | Saturation<br>Dynamic | Reference | SourceBlock=simulink/Discontinuities/Saturation<br>Dynamic |
| 445 | Saturation1 | Saturate | UpperLimit=1; LowerLimit=0 |
| 446 | Sqrt | Sqrt |  |
| 447 | Square | Math | Operator=square |
| 448 | Square1 | Math | Operator=square |
| 449 | Sum | Sum | Inputs=\|+- |
| 450 | Sum1 | Sum | Inputs=\|++ |
| 451 | Sum2 | Sum | Inputs=+-\| |
| 452 | Switch | Switch |  |
| 453 | Unary Minus | UnaryMinus |  |
| 454 | Vector<br>Concatenate | Concatenate |  |
| 455 | Vector<br>Concatenate1 | Concatenate |  |
| 456 | Vector<br>Concatenate2 | Concatenate |  |
| 457 | thr_sp | Outport |  |
| 458 | Bus Element Out | Outport | Port=2 |
| 459 | Bus Element Out1 | Outport | Port=2 |
| 460 | Bus Element Out2 | Outport | Port=2 |
- 437#out:1 → 442#in:1, 429#in:2, 422#in:1
- 428#out:2 → 431#in:1, 455#in:2
- 447#out:1 → 449#in:2
- 423#out:1 → 436#in:1, 453#in:1
- 387#out:1 → 427#in:1
- 436#out:1 → 448#in:1
- 438#out:1 → 460#in:1
- 434#out:1 → 441#in:2
- 422#out:1 → 386#in:1
- 442#out:1 → 459#in:1, 386#in:2
- 386#out:1 → 452#in:2
- 439#out:1 → 428#in:1
- 444#out:1 → 432#in:1, 455#in:3, 447#in:1
- 429#out:1 → 445#in:1
- 446#out:1 → 429#in:1, 442#in:2
- 454#out:1 → 439#in:1, 437#in:1
- 433#out:1 → 444#in:3, 440#in:2
- 445#out:1 → 452#in:1
- 435#out:1 → 444#in:1
- 440#out:1 → 438#in:1
- 432#out:1 → 450#in:1
- 428#out:1 → 430#in:1, 455#in:1
- 455#out:1 → 457#in:1
- 427#out:1 → 454#in:1
- 449#out:1 → 443#in:1
- 427#out:2 → 454#in:2
- 431#out:1 → 456#in:2
- 427#out:3 → 441#in:1, 440#in:1, 444#in:2
- 426#out:1 → 432#in:2, 431#in:2, 430#in:2
- 430#out:1 → 456#in:1
- 452#out:1 → 439#in:2
- 425#out:1 → 450#in:2
- 448#out:1 → 449#in:1
- 443#out:1 → 446#in:1
- 424#out:1 → 452#in:3
- 441#out:1 → 438#in:2
- 453#out:1 → 434#in:1, 435#in:1, 433#in:1
- 450#out:1 → 456#in:3
- 385#out:1 → 451#in:1, 387#in:1
- 456#out:1 → 451#in:2
- 451#out:1 → 458#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint
`simulink/systems/system_387.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 388 | Accel_XYZ_cmd | Inport |  |
| 389 | CollectiveThrustCalculation | SubSystem |  |
| 404 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 405 | Constant | Constant | Value=vehicle_param.gravity_mps2 |
| 406 | Constant1 | Constant | Value=[0; 0; 1]; |
| 407 | Constant2 | Constant | Value=mc_param.accel_to_attitude.limit.max_tilt_rad |
| 408 | Demux | Demux |  |
| 409 | Gain | Gain | Gain=0.8 |
| 410 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 411 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 412 | Normalization | Reference | SourceBlock=dspmathops/Normalization |
| 413 | Product3 | Product |  |
| 414 | Reshape | Reshape |  |
| 415 | Saturation | Saturate | UpperLimit=1; LowerLimit=mc_param.accel_to_attitude.limit.min_body_z |
| 416 | Sum | Sum | Inputs=\|-+ |
| 417 | Switch | Switch |  |
| 418 | Unary Minus | UnaryMinus |  |
| 419 | Unary Minus1 | UnaryMinus |  |
| 420 | Vector<br>Concatenate | Concatenate |  |
| 421 | thrust_ned_cmd_pre_sat | Outport |  |
- 405#out:1 → 416#in:2
- 408#out:2 → 419#in:1
- 420#out:1 → 414#in:1
- 418#out:1 → 420#in:1
- 416#out:1 → 420#in:3
- 412#out:1 → 417#in:1
- 408#out:3 → 389#in:2, 416#in:1
- 411#out:2 → 415#in:1
- 404#out:1 → 417#in:2
- 408#out:1 → 418#in:1
- 406#out:1 → 417#in:3
- 417#out:1 → 411#in:1
- 414#out:1 → 412#in:1, 410#in:1
- 389#out:1 → 413#in:2
- 419#out:1 → 420#in:2
- 410#out:1 → 404#in:1
- 415#out:1 → 389#in:1
- 411#out:1 → 413#in:1
- 407#out:1 → 409#in:1
- 409#out:1 → 411#in:2
- 388#out:1 → 408#in:1
- 413#out:1 → 421#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint/CollectiveThrustCalculation
`simulink/systems/system_389.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 390 | body_z_limited_z | Inport |  |
| 391 | accel_z_cmd | Inport | Port=2 |
| 392 | Constant3 | Constant | Value=vehicle_param.gravity_mps2 |
| 393 | Constant4 | Constant | Value=vehicle_param.mass_kg |
| 394 | Constant5 | Constant | Value=mc_param.control_allocation.idle_ratio |
| 395 | Divide | Product | Inputs=*/ |
| 396 | Divide1 | Product | Inputs=*/ |
| 397 | Min | MinMax | Inputs=2 |
| 398 | Product | Product |  |
| 399 | Product1 | Product |  |
| 400 | Product2 | Product |  |
| 401 | Sum1 | Sum | Inputs=\|+- |
| 402 | Unary Minus2 | UnaryMinus |  |
| 403 | collective_thrust_cmd | Outport |  |
- 396#out:1 → 397#in:1
- 398#out:1 → 401#in:2, 400#in:1, 395#in:1
- 395#out:1 → 399#in:2
- 392#out:1 → 395#in:2, 398#in:2
- 402#out:1 → 397#in:2
- 391#out:1 → 399#in:1
- 399#out:1 → 401#in:1
- 400#out:1 → 402#in:1
- 401#out:1 → 396#in:1
- 394#out:1 → 400#in:2
- 393#out:1 → 398#in:1
- 390#out:1 → 396#in:2
- 397#out:1 → 403#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint/MATLAB Function
`simulink/systems/system_410.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 410::1 | u | Inport |  |
| 410::26 |  Demux  | Demux |  |
| 410::25 |  SFunction  | S-Function |  |
| 410::27 |  Terminator  | Terminator |  |
| 410::5 | norm_u | Outport |  |
- 410::1#out:1 → 410::25#in:1
- 410::25#out:2 → 410::5#in:1
- 410::26#out:1 → 410::27#in:1
- 410::25#out:1 → 410::26#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/AccelToThrustSetpoint/MATLAB Function1
`simulink/systems/system_411.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 411::1 | body_z_raw | Inport |  |
| 411::28 | tilt_max | Inport | Port=2 |
| 411::26 |  Demux  | Demux |  |
| 411::25 |  SFunction  | S-Function |  |
| 411::27 |  Terminator  | Terminator |  |
| 411::5 | body_z_limited | Outport |  |
| 411::29 | body_z_limited_z | Outport | Port=2 |
- 411::1#out:1 → 411::25#in:1
- 411::28#out:1 → 411::25#in:2
- 411::25#out:2 → 411::5#in:1
- 411::25#out:3 → 411::29#in:1
- 411::26#out:1 → 411::27#in:1
- 411::25#out:1 → 411::26#in:1
### main/Multicopter Controller/Acceleration to Thrust & Attitude/Thrust Saturation & Priority/MATLAB Function
`simulink/systems/system_437.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 437::1 | u | Inport |  |
| 437::26 |  Demux  | Demux |  |
| 437::25 |  SFunction  | S-Function |  |
| 437::27 |  Terminator  | Terminator |  |
| 437::5 | norm_u | Outport |  |
- 437::1#out:1 → 437::25#in:1
- 437::25#out:2 → 437::5#in:1
- 437::26#out:1 → 437::27#in:1
- 437::25#out:1 → 437::26#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter
`simulink/systems/system_193.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 468 | Quaternion SP | Inport |  |
| 469 | In Bus Element1 | Inport | Port=2 |
| 470 | In Bus Element2 | Inport | Port=2 |
| 471 | In Bus Element | Inport | Port=2 |
| 472 | In Bus Element4 | Inport | Port=3 |
| 473 | In Bus Element5 | Inport | Port=3 |
| 474 | In Bus Element6 | Inport | Port=3 |
| 475 | In Bus Element3 | Inport | Port=3 |
| 476 | Angular Accel Estimator 3Axis | SubSystem |  |
| 486 | Attitude Quaternion Controller | SubSystem |  |
| 529 | Attitude SP Feed-Forward 3Axis | SubSystem |  |
| 538 | Demux | Demux |  |
| 539 | Mux | Mux | Inputs=3 |
| 540 | Rate PID | SubSystem |  |
| 635 | Saturation | Saturate | UpperLimit=mc_param.rate_control.output_limit.max.x; LowerLimit=mc_param.rate_control.output_limit.min.x |
| 636 | Saturation1 | Saturate | UpperLimit=mc_param.rate_control.output_limit.max.y; LowerLimit=mc_param.rate_control.output_limit.min.y |
| 637 | Saturation2 | Saturate | UpperLimit=mc_param.rate_control.output_limit.max.z; LowerLimit=mc_param.rate_control.output_limit.min.z |
| 638 | Sum | Sum | Inputs=\|+- |
| 639 | Sum3 | Sum | Inputs=++\| |
| 640 | Sum4 | Sum | Inputs=\|-+ |
| 641 | Body Torque | Outport |  |
- 540#out:1 → 639#in:2
- 529#out:1 → 639#in:1
- 476#out:1 → 540#in:2
- 636#out:1 → 539#in:2
- 639#out:1 → 640#in:2, 538#in:1
- 468#out:1 → 486#in:1
- 486#out:1 → 638#in:1, 529#in:1
- 635#out:1 → 539#in:1
- 473#out:1 → 540#in:4
- 539#out:1 → 641#in:1, 640#in:1
- 469#out:1 → 486#in:3
- 538#out:3 → 637#in:1
- 640#out:1 → 540#in:5
- 470#out:1 → 476#in:1, 638#in:2
- 538#out:2 → 636#in:1
- 637#out:1 → 539#in:3
- 538#out:1 → 635#in:1
- 638#out:1 → 540#in:1
- 472#out:1 → 529#enable
- 474#out:1 → 540#in:3
- 475#out:1 → 476#in:2
- 471#out:1 → 486#in:2
### main/Multicopter Controller/Attitude Controller for Multicopter/Angular Accel Estimator 3Axis
`simulink/systems/system_476.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 477 | pqr | Inport |  |
| 478 | diff_Reset | Inport | Port=2 |
| 479 | Constant | Constant | Value=[0 0 0] |
| 480 | Discrete<br>Transfer Fcn | DiscreteTransferFcn | Numerator=[1-mc_param.filter.rate_alpha 0]; Denominator=[1 -mc_param.filter.rate_alpha] |
| 481 | Gain | Gain | Gain=1/mc_param.sample_time.rate_control_s |
| 482 | Sum | Sum | Inputs=\|+- |
| 483 | Switch | Switch |  |
| 484 | Unit Delay | UnitDelay | SampleTime=mc_param.sample_time.rate_control_s |
| 485 | d_meas | Outport |  |
- 477#out:1 → 480#in:1
- 480#out:1 → 484#in:1, 482#in:1
- 482#out:1 → 481#in:1
- 481#out:1 → 483#in:3
- 478#out:1 → 483#in:2
- 483#out:1 → 485#in:1
- 479#out:1 → 483#in:1
- 484#out:1 → 482#in:2
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller
`simulink/systems/system_486.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 487 | Target Quaternion | Inport |  |
| 488 | Current Quaternion | Inport | Port=2 |
| 489 | IMU Enable Flag | Inport | Port=3 |
| 490 | Constant | Constant | Value=[0; 0; 0]; |
| 491 | Demux | Demux |  |
| 492 | Detect Rise<br>Positive | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Detect Rise<br>Positive |
| 493 | Gain | Gain | Gain=mc_param.attitude_control.kp.x |
| 494 | Gain1 | Gain | Gain=mc_param.attitude_control.kp.y |
| 495 | Gain2 | Gain | Gain=mc_param.attitude_control.kp.z |
| 496 | OR | Logic | Operator=OR; OutDataTypeStr=boolean |
| 497 | Quaternion Error Calculator | SubSystem |  |
| 522 | Saturation | Saturate | UpperLimit=mc_param.attitude_control.limit.max.x ; LowerLimit=mc_param.attitude_control.limit.min.x |
| 523 | Saturation1 | Saturate | UpperLimit=mc_param.attitude_control.limit.max.y; LowerLimit=mc_param.attitude_control.limit.min.y |
| 524 | Saturation2 | Saturate | UpperLimit=mc_param.attitude_control.limit.max.z; LowerLimit=mc_param.attitude_control.limit.min.z |
| 525 | Switch | Switch |  |
| 526 | Unit Delay | UnitDelay | SampleTime=mc_param.sample_time.attitude_control_s |
| 527 | Vector<br>Concatenate | Concatenate |  |
| 528 | Attitude Rate SP | Outport |  |
- 491#out:2 → 494#in:1
- 524#out:1 → 527#in:3
- 527#out:1 → 525#in:1
- 522#out:1 → 527#in:1
- 525#out:1 → 528#in:1
- 491#out:1 → 493#in:1
- 496#out:1 → 526#in:1, 525#in:2
- 492#out:1 → 496#in:1
- 490#out:1 → 525#in:3
- 493#out:1 → 522#in:1
- 494#out:1 → 523#in:1
- 497#out:1 → 491#in:1
- 495#out:1 → 524#in:1
- 491#out:3 → 495#in:1
- 523#out:1 → 527#in:2
- 526#out:1 → 496#in:2
- 489#out:1 → 492#in:1
- 487#out:1 → 497#in:1
- 488#out:1 → 497#in:2
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator
`simulink/systems/system_497.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 498 | Target Quaternion | Inport |  |
| 499 | Current Quaternion | Inport | Port=2 |
| 500 | Demux | Demux |  |
| 501 | Gain | Gain | Gain=2 |
| 502 | Quaternion<br>Inverse | Reference | SourceBlock=aerolibutil/Quaternion<br>Inverse |
| 503 | Quaternion<br>Multiplication | Reference | SourceBlock=aerolibutil/Quaternion<br>Multiplication |
| 504 | Subsystem | SubSystem |  |
| 509 | Subsystem1 | SubSystem |  |
| 514 | Subsystem2 | SubSystem |  |
| 519 | Terminator | Terminator |  |
| 520 | Vector<br>Concatenate | Concatenate |  |
| 521 | Quaternion Error Vector | Outport |  |
- 502#out:1 → 503#in:1
- 500#out:4 → 520#in:3
- 503#out:1 → 514#in:1
- 500#out:1 → 519#in:1
- 509#out:1 → 503#in:2
- 500#out:2 → 520#in:1
- 504#out:1 → 502#in:1
- 520#out:1 → 501#in:1
- 500#out:3 → 520#in:2
- 514#out:1 → 500#in:1
- 499#out:1 → 504#in:1
- 498#out:1 → 509#in:1
- 501#out:1 → 521#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem
`simulink/systems/system_504.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 505 | q_in | Inport |  |
| 506 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 507 | Quaternion<br>Normalize1 | Reference | SourceBlock=sharedutil/Quaternion<br>Normalize |
| 508 | q_out | Outport |  |
- 507#out:1 → 506#in:1
- 505#out:1 → 507#in:1
- 506#out:1 → 508#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem/MATLAB Function1
`simulink/systems/system_506.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 506::1 | q_in | Inport |  |
| 506::26 |  Demux  | Demux |  |
| 506::25 |  SFunction  | S-Function |  |
| 506::27 |  Terminator  | Terminator |  |
| 506::5 | q_out | Outport |  |
- 506::1#out:1 → 506::25#in:1
- 506::25#out:2 → 506::5#in:1
- 506::26#out:1 → 506::27#in:1
- 506::25#out:1 → 506::26#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem1
`simulink/systems/system_509.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 510 | q_in | Inport |  |
| 511 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 512 | Quaternion<br>Normalize1 | Reference | SourceBlock=sharedutil/Quaternion<br>Normalize |
| 513 | q_out | Outport |  |
- 512#out:1 → 511#in:1
- 510#out:1 → 512#in:1
- 511#out:1 → 513#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem1/MATLAB Function1
`simulink/systems/system_511.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 511::1 | q_in | Inport |  |
| 511::26 |  Demux  | Demux |  |
| 511::25 |  SFunction  | S-Function |  |
| 511::27 |  Terminator  | Terminator |  |
| 511::5 | q_out | Outport |  |
- 511::1#out:1 → 511::25#in:1
- 511::25#out:2 → 511::5#in:1
- 511::26#out:1 → 511::27#in:1
- 511::25#out:1 → 511::26#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem2
`simulink/systems/system_514.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 515 | q_in | Inport |  |
| 516 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 517 | Quaternion<br>Normalize1 | Reference | SourceBlock=sharedutil/Quaternion<br>Normalize |
| 518 | q_out | Outport |  |
- 517#out:1 → 516#in:1
- 515#out:1 → 517#in:1
- 516#out:1 → 518#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude Quaternion Controller/Quaternion Error Calculator/Subsystem2/MATLAB Function1
`simulink/systems/system_516.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 516::1 | q_in | Inport |  |
| 516::26 |  Demux  | Demux |  |
| 516::25 |  SFunction  | S-Function |  |
| 516::27 |  Terminator  | Terminator |  |
| 516::5 | q_out | Outport |  |
- 516::1#out:1 → 516::25#in:1
- 516::25#out:2 → 516::5#in:1
- 516::26#out:1 → 516::27#in:1
- 516::25#out:1 → 516::26#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Attitude SP Feed-Forward 3Axis
`simulink/systems/system_529.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 530 | Attitude Rate SP | Inport |  |
| 531 | Enable | EnablePort |  |
| 532 | Demux | Demux |  |
| 533 | Gain | Gain | Gain=mc_param.rate_control.ff.x |
| 534 | Gain1 | Gain | Gain=mc_param.rate_control.ff.y |
| 535 | Gain2 | Gain | Gain=mc_param.rate_control.ff.z |
| 536 | Mux | Mux | Inputs=3 |
| 537 | uFF | Outport |  |
- 530#out:1 → 532#in:1
- 532#out:1 → 533#in:1
- 532#out:2 → 534#in:1
- 532#out:3 → 535#in:1
- 534#out:1 → 536#in:2
- 533#out:1 → 536#in:1
- 535#out:1 → 536#in:3
- 536#out:1 → 537#in:1
### main/Multicopter Controller/Attitude Controller for Multicopter/Rate PID
`simulink/systems/system_540.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 541 | e | Inport |  |
| 542 | d_meas | Inport | Port=2 |
| 543 | KI_reset | Inport | Port=3 |
| 544 | KI_enable | Inport | Port=4 |
| 545 | anti_windup | Inport | Port=5 |
| 546 | AND | Logic | OutDataTypeStr=boolean |
| 547 | AND1 | Logic | OutDataTypeStr=boolean |
| 548 | AND2 | Logic | OutDataTypeStr=boolean |
| 549 | AND3 | Logic | OutDataTypeStr=boolean |
| 550 | AND4 | Logic | OutDataTypeStr=boolean |
| 551 | AND5 | Logic | OutDataTypeStr=boolean |
| 552 | Abs | Abs |  |
| 553 | Abs1 | Abs |  |
| 554 | Abs2 | Abs |  |
| 555 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 556 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 557 | Compare<br>To Constant2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 558 | Compare<br>To Zero | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 559 | Compare<br>To Zero1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 560 | Compare<br>To Zero2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 561 | Demux | Demux |  |
| 562 | Demux1 | Demux |  |
| 563 | Demux2 | Demux |  |
| 564 | Discrete-Time<br>Integrator | DiscreteIntegrator | ExternalReset=rising; SampleTime=mc_param.sample_time.rate_control_s; LimitOutput=on; UpperSaturationLimit=mc_param.rate_control.integral_limit.max.x; LowerSaturationLimit=mc_param.rate_control.integral_limit.min.x |
| 565 | Discrete-Time<br>Integrator1 | DiscreteIntegrator | ExternalReset=rising; SampleTime=mc_param.sample_time.rate_control_s; LimitOutput=on; UpperSaturationLimit=mc_param.rate_control.integral_limit.max.y; LowerSaturationLimit=mc_param.rate_control.integral_limit.min.y |
| 566 | Discrete-Time<br>Integrator2 | DiscreteIntegrator | ExternalReset=rising; SampleTime=mc_param.sample_time.rate_control_s; LimitOutput=on; UpperSaturationLimit=mc_param.rate_control.integral_limit.max.z; LowerSaturationLimit=mc_param.rate_control.integral_limit.min.z |
| 567 | From | From | GotoTag=KI_enable |
| 568 | From1 | From | GotoTag=KI_enable |
| 569 | From10 | From | GotoTag=error_z |
| 570 | From11 | From | GotoTag=aw_z |
| 571 | From12 | From | GotoTag=d_term_z |
| 572 | From13 | From | GotoTag=d_term_x |
| 573 | From14 | From | GotoTag=aw_x |
| 574 | From15 | From | GotoTag=u_x |
| 575 | From16 | From | GotoTag=u_y |
| 576 | From17 | From | GotoTag=u_z |
| 577 | From2 | From | GotoTag=KI_enable |
| 578 | From3 | From | GotoTag=KI_reset |
| 579 | From4 | From | GotoTag=KI_reset |
| 580 | From5 | From | GotoTag=KI_reset |
| 581 | From6 | From | GotoTag=error_x |
| 582 | From7 | From | GotoTag=error_y |
| 583 | From8 | From | GotoTag=d_term_y |
| 584 | From9 | From | GotoTag=aw_y |
| 585 | Gain | Gain | Gain=mc_param.rate_control.kp.x |
| 586 | Gain1 | Gain | Gain=mc_param.rate_control.ki.x |
| 587 | Gain10 | Gain | Gain=mc_param.rate_control.kd.z |
| 588 | Gain11 | Gain | Gain=mc_param.rate_control.antiwindup_gain |
| 589 | Gain2 | Gain | Gain=mc_param.rate_control.kd.x |
| 590 | Gain3 | Gain | Gain=mc_param.rate_control.antiwindup_gain |
| 591 | Gain4 | Gain | Gain=mc_param.rate_control.kp.y |
| 592 | Gain5 | Gain | Gain=mc_param.rate_control.ki.y |
| 593 | Gain6 | Gain | Gain=mc_param.rate_control.kd.y |
| 594 | Gain7 | Gain | Gain=mc_param.rate_control.antiwindup_gain |
| 595 | Gain8 | Gain | Gain=mc_param.rate_control.kp.z |
| 596 | Gain9 | Gain | Gain=mc_param.rate_control.ki.z |
| 597 | Goto | Goto | GotoTag=KI_enable |
| 598 | Goto1 | Goto | GotoTag=KI_reset |
| 599 | Goto10 | Goto | GotoTag=aw_z |
| 600 | Goto11 | Goto | GotoTag=u_x |
| 601 | Goto12 | Goto | GotoTag=u_y |
| 602 | Goto13 | Goto | GotoTag=u_z |
| 603 | Goto2 | Goto | GotoTag=error_x |
| 604 | Goto3 | Goto | GotoTag=error_y |
| 605 | Goto4 | Goto | GotoTag=error_z |
| 606 | Goto5 | Goto | GotoTag=d_term_x |
| 607 | Goto6 | Goto | GotoTag=d_term_y |
| 608 | Goto7 | Goto | GotoTag=d_term_z |
| 609 | Goto8 | Goto | GotoTag=aw_x |
| 610 | Goto9 | Goto | GotoTag=aw_y |
| 611 | Mux | Mux | Inputs=3 |
| 612 | NOT | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 613 | NOT1 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 614 | NOT2 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 615 | Product | Product |  |
| 616 | Product1 | Product |  |
| 617 | Product2 | Product |  |
| 618 | Sum | Sum | Inputs=++- |
| 619 | Sum1 | Sum | Inputs=\|+- |
| 620 | Sum2 | Sum | Inputs=++- |
| 621 | Sum3 | Sum | Inputs=\|+- |
| 622 | Sum4 | Sum | Inputs=++- |
| 623 | Sum5 | Sum | Inputs=\|+- |
| 624 | Switch | Switch |  |
| 625 | Switch1 | Switch |  |
| 626 | Switch2 | Switch |  |
| 627 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 628 | Zero1 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 629 | Zero2 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 630 | u | Outport |  |
- 581#out:1 → 615#in:1, 586#in:1, 585#in:1
- 585#out:1 → 618#in:1
- 564#out:1 → 618#in:2
- 589#out:1 → 618#in:3
- 572#out:1 → 589#in:1
- 579#out:1 → 564#in:2
- 546#out:1 → 624#in:2
- 627#out:1 → 624#in:3
- 586#out:1 → 624#in:1
- 568#out:1 → 546#in:2
- 612#out:1 → 546#in:1
- 547#out:1 → 612#in:1
- 624#out:1 → 619#in:1
- 619#out:1 → 564#in:1
- 590#out:1 → 619#in:2
- 555#out:1 → 547#in:2
- 558#out:1 → 547#in:1
- 552#out:1 → 555#in:1
- 615#out:1 → 558#in:1
- 573#out:1 → 615#in:2, 552#in:1, 590#in:1
- 593#out:1 → 620#in:3
- 548#out:1 → 625#in:2
- 584#out:1 → 616#in:2, 553#in:1, 594#in:1
- 565#out:1 → 620#in:2
- 591#out:1 → 620#in:1
- 583#out:1 → 593#in:1
- 559#out:1 → 549#in:1
- 613#out:1 → 548#in:1
- 621#out:1 → 565#in:1
- 556#out:1 → 549#in:2
- 567#out:1 → 548#in:2
- 549#out:1 → 613#in:1
- 625#out:1 → 621#in:1
- 592#out:1 → 625#in:1
- 628#out:1 → 625#in:3
- 594#out:1 → 621#in:2
- 578#out:1 → 565#in:2
- 582#out:1 → 616#in:1, 592#in:1, 591#in:1
- 616#out:1 → 559#in:1
- 553#out:1 → 556#in:1
- 617#out:1 → 560#in:1
- 580#out:1 → 566#in:2
- 629#out:1 → 626#in:3
- 569#out:1 → 617#in:1, 596#in:1, 595#in:1
- 551#out:1 → 614#in:1
- 566#out:1 → 622#in:2
- 570#out:1 → 617#in:2, 554#in:1, 588#in:1
- 560#out:1 → 551#in:1
- 596#out:1 → 626#in:1
- 595#out:1 → 622#in:1
- 577#out:1 → 550#in:2
- 557#out:1 → 551#in:2
- 623#out:1 → 566#in:1
- 626#out:1 → 623#in:1
- 588#out:1 → 623#in:2
- 550#out:1 → 626#in:2
- 571#out:1 → 587#in:1
- 554#out:1 → 557#in:1
- 587#out:1 → 622#in:3
- 614#out:1 → 550#in:1
- 544#out:1 → 597#in:1
- 543#out:1 → 598#in:1
- 542#out:1 → 561#in:1
- 545#out:1 → 562#in:1
- 541#out:1 → 563#in:1
- 563#out:1 → 603#in:1
- 563#out:2 → 604#in:1
- 563#out:3 → 605#in:1
- 561#out:1 → 606#in:1
- 561#out:2 → 607#in:1
- 561#out:3 → 608#in:1
- 562#out:1 → 609#in:1
- 562#out:2 → 610#in:1
- 562#out:3 → 599#in:1
- 622#out:1 → 602#in:1
- 620#out:1 → 601#in:1
- 618#out:1 → 600#in:1
- 575#out:1 → 611#in:2
- 611#out:1 → 630#in:1
- 574#out:1 → 611#in:1
- 576#out:1 → 611#in:3
### main/Multicopter Controller/Control Allocation for Multicopter
`simulink/systems/system_194.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 642 | Body Torque | Inport |  |
| 643 | Body Thrust | Inport | Port=2 |
| 644 | Constant | Constant | Value=actuator_param.motor_constant |
| 645 | Demux | Demux |  |
| 646 | Demux1 | Demux |  |
| 647 | Divide | Product | Inputs=*/ |
| 648 | Saturation | Saturate | UpperLimit=actuator_param.limit.motor_max; LowerLimit=actuator_param.limit.motor_min |
| 649 | Saturation1 | Saturate | UpperLimit=(actuator_param.limit.motor_max^2)*actuator_param.motor_constant; LowerLimit=0 |
| 650 | Sqrt | Sqrt |  |
| 651 | Subsystem | SubSystem |  |
| 677 | Terminator | Terminator |  |
| 678 | Terminator1 | Terminator |  |
| 679 | Unary Minus | UnaryMinus |  |
| 680 | Motor Speed : MC | Outport |  |
- 679#out:1 → 651#in:4
- 651#out:1 → 649#in:1
- 646#out:2 → 678#in:1
- 650#out:1 → 648#in:1
- 642#out:1 → 645#in:1
- 646#out:1 → 677#in:1
- 645#out:3 → 651#in:3
- 646#out:3 → 679#in:1
- 645#out:1 → 651#in:1
- 645#out:2 → 651#in:2
- 648#out:1 → 680#in:1
- 644#out:1 → 647#in:2
- 649#out:1 → 647#in:1
- 647#out:1 → 650#in:1
- 643#out:1 → 646#in:1
### main/Multicopter Controller/Control Allocation for Multicopter/Subsystem
`simulink/systems/system_651.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 652 | tau_roll | Inport |  |
| 653 | tau_pitch | Inport | Port=2 |
| 654 | tau_yaw | Inport | Port=3 |
| 655 | T_col | Inport | Port=4 |
| 656 | Add | Sum | Inputs=-++ |
| 657 | Add1 | Sum | Inputs=+-+ |
| 658 | Add2 | Sum | Inputs=++- |
| 659 | Add3 | Sum | Inputs=--- |
| 660 | Constant | Constant | Value=mc_param.control_allocation.arm_x_rear_m |
| 661 | Constant1 | Constant | Value=mc_param.control_allocation.arm_x_front_m |
| 662 | Constant2 | Constant | Value=mc_param.control_allocation.arm_y_m |
| 663 | Constant3 | Constant | Value=actuator_param.moment_constant |
| 664 | Constant4 | Constant | Value=mc_param.control_allocation.thrust_alpha |
| 665 | Divide | Product | Inputs=*/ |
| 666 | Divide1 | Product | Inputs=*/ |
| 667 | Divide2 | Product | Inputs=*/ |
| 668 | Divide3 | Product | Inputs=*/ |
| 669 | Gain | Gain | Gain=1/4 |
| 670 | Gain1 | Gain | Gain=1/4 |
| 671 | Gain2 | Gain | Gain=1/4 |
| 672 | Gain3 | Gain | Gain=1/4 |
| 673 | Product | Product |  |
| 674 | Sum | Sum | Inputs=\|++ |
| 675 | Vector<br>Concatenate | Concatenate |  |
| 676 | F_i | Outport |  |
- 652#out:1 → 665#in:1
- 662#out:1 → 665#in:2
- 653#out:1 → 667#in:1, 666#in:1
- 661#out:1 → 666#in:2
- 660#out:1 → 667#in:2
- 654#out:1 → 668#in:1
- 663#out:1 → 668#in:2
- 656#out:1 → 669#in:1
- 657#out:1 → 670#in:1
- 658#out:1 → 671#in:1
- 659#out:1 → 672#in:1
- 665#out:1 → 659#in:1, 658#in:1, 657#in:1, 656#in:1
- 666#out:1 → 656#in:2, 658#in:2
- 667#out:1 → 657#in:2, 659#in:2
- 668#out:1 → 656#in:3, 657#in:3, 658#in:3, 659#in:3
- 672#out:1 → 675#in:4
- 671#out:1 → 675#in:3
- 670#out:1 → 675#in:2
- 669#out:1 → 675#in:1
- 675#out:1 → 674#in:1
- 673#out:1 → 674#in:2
- 664#out:1 → 673#in:1
- 655#out:1 → 673#in:2
- 674#out:1 → 676#in:1
### main/Multicopter Controller/Position Controller for Multicopter
`simulink/systems/system_188.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 195 | In Bus Element | Inport |  |
| 196 | In Bus Element6 | Inport |  |
| 197 | In Bus Element3 | Inport | Port=2 |
| 198 | In Bus Element2 | Inport | Port=3 |
| 199 | In Bus Element4 | Inport | Port=3 |
| 200 | In Bus Element5 | Inport | Port=3 |
| 201 | In Bus Element1 | Inport | Port=3 |
| 202 | Constant | Constant | Value=mc_param.sample_time.position_control_s |
| 203 | Constant1 | Constant | Value=mc_param.position_control.limit.max_up_velocity_mps |
| 204 | Constant2 | Constant | Value=mc_param.position_control.limit.max_down_velocity_mps |
| 205 | Constant3 | Constant | Value=mc_param.position_control.limit.max_xy_feedforward_velocity_mps |
| 206 | Constant4 | Constant | Value=mc_param.position_control.limit.max_xy_velocity_mps |
| 207 | Demux | Demux |  |
| 208 | Demux1 | Demux |  |
| 209 | Demux2 | Demux |  |
| 210 | Demux3 | Demux |  |
| 211 | Gain | Gain | Gain=mc_param.position_control.kp.x |
| 212 | Gain1 | Gain | Gain=mc_param.position_control.kp.y |
| 213 | Gain2 | Gain | Gain=mc_param.position_control.kp.z |
| 214 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 215 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 216 | Saturation | Saturate | UpperLimit=mc_param.position_control.limit.max_z; LowerLimit=mc_param.position_control.limit.min_z |
| 217 | Sum | Sum | Inputs=\|+- |
| 218 | Sum1 | Sum | Inputs=\|++ |
| 219 | Switch | Switch |  |
| 220 | Switch1 | Switch |  |
| 221 | Unit Delay | UnitDelay | InitialCondition=zeros(3,1); SampleTime=mc_param.sample_time.position_control_s |
| 222 | Vector<br>Concatenate | Concatenate |  |
| 223 | Vector<br>Concatenate1 | Concatenate |  |
| 224 | Vector<br>Concatenate2 | Concatenate |  |
| 225 | Vector<br>Concatenate3 | Concatenate |  |
| 226 | Velocity SP | Outport |  |
- 209#out:2 → 224#in:2
- 215#out:1 → 219#in:3
- 217#out:1 → 207#in:1
- 197#out:1 → 217#in:2, 214#in:9
- 205#out:1 → 214#in:3
- 201#out:1 → 214#in:7
- 209#out:1 → 224#in:1
- 223#out:1 → 215#in:2
- 195#out:1 → 214#in:2
- 196#out:1 → 210#in:1
- 207#out:2 → 212#in:1
- 207#out:1 → 211#in:1
- 211#out:1 → 222#in:1
- 216#out:1 → 220#in:3
- 207#out:3 → 213#in:1
- 224#out:1 → 226#in:1
- 206#out:1 → 215#in:1
- 218#out:1 → 208#in:1
- 208#out:1 → 223#in:1
- 199#out:1 → 220#in:2
- 210#out:3 → 220#in:1
- 208#out:3 → 216#in:1
- 213#out:1 → 222#in:3
- 225#out:1 → 219#in:1
- 221#out:1 → 214#in:1
- 204#out:1 → 214#in:5
- 198#out:1 → 219#in:2
- 214#out:2 → 218#in:2
- 219#out:1 → 209#in:1
- 202#out:1 → 214#in:6
- 222#out:1 → 218#in:1
- 210#out:1 → 225#in:1
- 212#out:1 → 222#in:2
- 208#out:2 → 223#in:2
- 210#out:2 → 225#in:2
- 214#out:1 → 217#in:1, 221#in:1
- 200#out:1 → 214#in:8
- 203#out:1 → 214#in:4
- 220#out:1 → 224#in:3
### main/Multicopter Controller/Position Controller for Multicopter/MATLAB Function
`simulink/systems/system_214.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 214::28 | pos_sp_prev | Inport |  |
| 214::1 | pos_target | Inport | Port=2 |
| 214::30 | Vxy_ff_max | Inport | Port=3 |
| 214::35 | Vz_up_max | Inport | Port=4 |
| 214::36 | Vz_down_max | Inport | Port=5 |
| 214::31 | Ts | Inport | Port=6 |
| 214::32 | reset | Inport | Port=7 |
| 214::33 | ff_enable | Inport | Port=8 |
| 214::29 | pos_actual | Inport | Port=9 |
| 214::26 |  Demux  | Demux |  |
| 214::25 |  SFunction  | S-Function |  |
| 214::27 |  Terminator  | Terminator |  |
| 214::5 | pos_sp_next | Outport |  |
| 214::34 | vel_ff | Outport | Port=2 |
- 214::28#out:1 → 214::25#in:1
- 214::1#out:1 → 214::25#in:2
- 214::30#out:1 → 214::25#in:3
- 214::35#out:1 → 214::25#in:4
- 214::36#out:1 → 214::25#in:5
- 214::31#out:1 → 214::25#in:6
- 214::32#out:1 → 214::25#in:7
- 214::33#out:1 → 214::25#in:8
- 214::29#out:1 → 214::25#in:9
- 214::25#out:2 → 214::5#in:1
- 214::25#out:3 → 214::34#in:1
- 214::26#out:1 → 214::27#in:1
- 214::25#out:1 → 214::26#in:1
### main/Multicopter Controller/Position Controller for Multicopter/MATLAB Function1
`simulink/systems/system_215.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 215::1 | v_max | Inport |  |
| 215::28 | v_in | Inport | Port=2 |
| 215::26 |  Demux  | Demux |  |
| 215::25 |  SFunction  | S-Function |  |
| 215::27 |  Terminator  | Terminator |  |
| 215::5 | v_out | Outport |  |
- 215::1#out:1 → 215::25#in:1
- 215::28#out:1 → 215::25#in:2
- 215::25#out:2 → 215::5#in:1
- 215::26#out:1 → 215::27#in:1
- 215::25#out:1 → 215::26#in:1
### main/Multicopter Controller/Velocity Controller for Multicopter
`simulink/systems/system_191.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 227 | In Bus Element3 | Inport |  |
| 229 | Velocity SP | Inport | Port=2 |
| 230 | In Bus Element4 | Inport | Port=3 |
| 231 | In Bus Element5 | Inport | Port=3 |
| 232 | In Bus Element6 | Inport | Port=3 |
| 233 | In Bus Element2 | Inport | Port=3 |
| 228 | In Bus Element1 | Inport | Port=4 |
| 234 | Axle Accel Estimator | SubSystem |  |
| 273 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 274 | Sum | Sum | Inputs=\|+- |
| 275 | Sum1 | Sum | Inputs=\|++ |
| 276 | Velocity PID | SubSystem |  |
| 364 | Velocity SP Feed-Forward 3Axis | SubSystem |  |
| 373 | Accel_XYZ_cmd | Outport |  |
- 228#out:1 → 276#in:2
- 230#out:1 → 276#in:1
- 234#out:1 → 276#in:4
- 233#out:1 → 364#enable
- 227#out:1 → 234#in:2, 274#in:2
- 273#out:1 → 373#in:1
- 229#out:1 → 274#in:1, 234#in:1
- 364#out:1 → 275#in:2
- 275#out:1 → 273#in:1
- 231#out:1 → 234#in:3
- 234#out:2 → 364#in:1
- 276#out:1 → 275#in:1
- 274#out:1 → 276#in:3
- 232#out:1 → 273#in:2
### main/Multicopter Controller/Velocity Controller for Multicopter/Axle Accel Estimator
`simulink/systems/system_234.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 235 | Ve SP | Inport |  |
| 236 | Ve | Inport | Port=2 |
| 238 | Bus Element In1 | Inport | Port=3 |
| 237 | Bus Element In3 | Inport | Port=3 |
| 239 | Constant | Constant | Value=[0; 0] |
| 240 | Constant1 | Constant | Value=0 |
| 241 | Constant2 | Constant | Value=[0; 0] |
| 242 | Constant3 | Constant | Value=0 |
| 243 | Demux | Demux |  |
| 244 | Demux1 | Demux |  |
| 245 | Demux2 | Demux |  |
| 246 | Demux3 | Demux |  |
| 247 | Discrete<br>Transfer Fcn | DiscreteTransferFcn | Numerator=[1-mc_param.filter.velocity_alpha 0]; Denominator=[1 -mc_param.filter.velocity_alpha] |
| 248 | Discrete<br>Transfer Fcn1 | DiscreteTransferFcn | Numerator=[1-mc_param.filter.velocity_alpha 0]; Denominator=[1 -mc_param.filter.velocity_alpha] |
| 249 | Discrete<br>Transfer Fcn2 | DiscreteTransferFcn | Numerator=[1-mc_param.filter.velocity_alpha 0]; Denominator=[1 -mc_param.filter.velocity_alpha] |
| 250 | Discrete<br>Transfer Fcn3 | DiscreteTransferFcn | Numerator=[1-mc_param.filter.velocity_alpha 0]; Denominator=[1 -mc_param.filter.velocity_alpha] |
| 251 | Gain | Gain | Gain=1/mc_param.sample_time.velocity_control_s |
| 252 | Gain1 | Gain | Gain=1/mc_param.sample_time.velocity_control_s |
| 253 | Gain2 | Gain | Gain=1/mc_param.sample_time.velocity_control_s |
| 254 | Gain3 | Gain | Gain=1/mc_param.sample_time.velocity_control_s |
| 255 | Sum | Sum | Inputs=\|+- |
| 256 | Sum1 | Sum | Inputs=\|+- |
| 257 | Sum2 | Sum | Inputs=\|+- |
| 258 | Sum3 | Sum | Inputs=\|+- |
| 259 | Switch | Switch |  |
| 260 | Switch1 | Switch |  |
| 261 | Switch2 | Switch |  |
| 262 | Switch3 | Switch |  |
| 263 | Unit Delay | UnitDelay | SampleTime=mc_param.sample_time.velocity_control_s |
| 264 | Unit Delay1 | UnitDelay | SampleTime=mc_param.sample_time.velocity_control_s |
| 265 | Unit Delay2 | UnitDelay | SampleTime=mc_param.sample_time.velocity_control_s |
| 266 | Unit Delay3 | UnitDelay | SampleTime=mc_param.sample_time.velocity_control_s |
| 267 | Vector<br>Concatenate | Concatenate |  |
| 268 | Vector<br>Concatenate2 | Concatenate |  |
| 269 | Vector<br>Concatenate3 | Concatenate |  |
| 270 | Vector<br>Concatenate4 | Concatenate |  |
| 271 | d_meas | Outport |  |
| 272 | d_SP_meas | Outport | Port=2 |
- 267#out:1 → 263#in:1, 255#in:1
- 255#out:1 → 251#in:1
- 239#out:1 → 259#in:1
- 263#out:1 → 255#in:2
- 236#out:1 → 243#in:1
- 235#out:1 → 244#in:1
- 243#out:2 → 267#in:2
- 243#out:1 → 267#in:1
- 251#out:1 → 247#in:1
- 247#out:1 → 259#in:3
- 245#out:1 → 268#in:1
- 245#out:2 → 268#in:2
- 259#out:1 → 245#in:1
- 240#out:1 → 260#in:1
- 256#out:1 → 252#in:1
- 264#out:1 → 256#in:2
- 243#out:3 → 264#in:1, 256#in:1
- 248#out:1 → 260#in:3
- 252#out:1 → 248#in:1
- 268#out:1 → 271#in:1
- 260#out:1 → 268#in:3
- 241#out:1 → 261#in:1
- 265#out:1 → 257#in:2
- 261#out:1 → 246#in:1
- 262#out:1 → 270#in:3
- 244#out:3 → 266#in:1, 258#in:1
- 250#out:1 → 262#in:3
- 266#out:1 → 258#in:2
- 269#out:1 → 265#in:1, 257#in:1
- 258#out:1 → 254#in:1
- 249#out:1 → 261#in:3
- 253#out:1 → 249#in:1
- 242#out:1 → 262#in:1
- 254#out:1 → 250#in:1
- 270#out:1 → 272#in:1
- 246#out:2 → 270#in:2
- 257#out:1 → 253#in:1
- 246#out:1 → 270#in:1
- 244#out:2 → 269#in:2
- 244#out:1 → 269#in:1
- 237#out:1 → 260#in:2, 259#in:2
- 238#out:1 → 262#in:2, 261#in:2
### main/Multicopter Controller/Velocity Controller for Multicopter/MATLAB Function
`simulink/systems/system_273.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 273::1 | Accel_XYZ_cmd_raw | Inport |  |
| 273::28 | accel_gate | Inport | Port=2 |
| 273::26 |  Demux  | Demux |  |
| 273::25 |  SFunction  | S-Function |  |
| 273::27 |  Terminator  | Terminator |  |
| 273::5 | Accel_XYZ_cmd | Outport |  |
- 273::1#out:1 → 273::25#in:1
- 273::28#out:1 → 273::25#in:2
- 273::25#out:2 → 273::5#in:1
- 273::26#out:1 → 273::27#in:1
- 273::25#out:1 → 273::26#in:1
### main/Multicopter Controller/Velocity Controller for Multicopter/Velocity PID
`simulink/systems/system_276.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 277 | In Bus Element | Inport |  |
| 278 | In Bus Element3 | Inport |  |
| 279 | In Bus Element1 | Inport |  |
| 280 | In Bus Element4 | Inport |  |
| 281 | In Bus Element2 | Inport |  |
| 282 | In Bus Element5 | Inport |  |
| 283 | In Bus Element6 | Inport | Port=2 |
| 284 | In Bus Element7 | Inport | Port=2 |
| 285 | In Bus Element9 | Inport | Port=2 |
| 286 | In Bus Element8 | Inport | Port=2 |
| 287 | e | Inport | Port=3 |
| 288 | d_meas | Inport | Port=4 |
| 289 | AND | Logic | OutDataTypeStr=boolean |
| 290 | AND1 | Logic | OutDataTypeStr=boolean |
| 291 | AND2 | Logic | OutDataTypeStr=boolean |
| 292 | AND3 | Logic | OutDataTypeStr=boolean |
| 293 | AND4 | Logic | OutDataTypeStr=boolean |
| 294 | AND5 | Logic | OutDataTypeStr=boolean |
| 295 | Compare<br>To Zero | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 296 | Compare<br>To Zero1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 297 | Compare<br>To Zero2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Zero |
| 298 | Demux | Demux |  |
| 299 | Demux1 | Demux |  |
| 300 | Demux2 | Demux |  |
| 301 | Discrete-Time<br>Integrator | DiscreteIntegrator | ExternalReset=rising; SampleTime=mc_param.sample_time.velocity_control_s; LimitOutput=on; UpperSaturationLimit=mc_param.velocity_control.integral_limit.max.x; LowerSaturationLimit=mc_param.velocity_control.integral_limit.min.x |
| 302 | Discrete-Time<br>Integrator1 | DiscreteIntegrator | ExternalReset=rising; SampleTime=mc_param.sample_time.velocity_control_s; LimitOutput=on; UpperSaturationLimit=mc_param.velocity_control.integral_limit.max.y; LowerSaturationLimit=mc_param.velocity_control.integral_limit.min.y |
| 303 | Discrete-Time<br>Integrator2 | DiscreteIntegrator | ExternalReset=rising; SampleTime=mc_param.sample_time.velocity_control_s; LimitOutput=on; UpperSaturationLimit=mc_param.velocity_control.integral_limit.max.z; LowerSaturationLimit=mc_param.velocity_control.integral_limit.min.z |
| 304 | From | From | GotoTag=aw_x |
| 305 | From1 | From | GotoTag=aw_y |
| 306 | From10 | From | GotoTag=error_z |
| 307 | From12 | From | GotoTag=d_term_z |
| 308 | From13 | From | GotoTag=d_term_x |
| 309 | From15 | From | GotoTag=u_x |
| 310 | From16 | From | GotoTag=u_y |
| 311 | From17 | From | GotoTag=u_z |
| 312 | From2 | From | GotoTag=aw_z |
| 313 | From6 | From | GotoTag=error_x |
| 314 | From7 | From | GotoTag=error_y |
| 315 | From8 | From | GotoTag=d_term_y |
| 316 | Gain | Gain | Gain=mc_param.velocity_control.kp.x |
| 317 | Gain1 | Gain | Gain=mc_param.velocity_control.ki.x |
| 318 | Gain10 | Gain | Gain=mc_param.velocity_control.kd.z |
| 319 | Gain11 | Gain | Gain=mc_param.velocity_control.antiwindup_gain |
| 320 | Gain2 | Gain | Gain=mc_param.velocity_control.kd.x |
| 321 | Gain3 | Gain | Gain=mc_param.velocity_control.antiwindup_gain |
| 322 | Gain4 | Gain | Gain=mc_param.velocity_control.kp.y |
| 323 | Gain5 | Gain | Gain=mc_param.velocity_control.ki.y |
| 324 | Gain6 | Gain | Gain=mc_param.velocity_control.kd.y |
| 325 | Gain7 | Gain | Gain=mc_param.velocity_control.antiwindup_gain |
| 326 | Gain8 | Gain | Gain=mc_param.velocity_control.kp.z |
| 327 | Gain9 | Gain | Gain=mc_param.velocity_control.ki.z |
| 328 | Goto10 | Goto | GotoTag=aw_z |
| 329 | Goto11 | Goto | GotoTag=u_x |
| 330 | Goto12 | Goto | GotoTag=u_y |
| 331 | Goto13 | Goto | GotoTag=u_z |
| 332 | Goto2 | Goto | GotoTag=error_x |
| 333 | Goto3 | Goto | GotoTag=error_y |
| 334 | Goto4 | Goto | GotoTag=error_z |
| 335 | Goto5 | Goto | GotoTag=d_term_x |
| 336 | Goto6 | Goto | GotoTag=d_term_y |
| 337 | Goto7 | Goto | GotoTag=d_term_z |
| 338 | Goto8 | Goto | GotoTag=aw_x |
| 339 | Goto9 | Goto | GotoTag=aw_y |
| 340 | Mux | Mux | Inputs=3 |
| 341 | NOT | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 342 | NOT1 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 343 | NOT2 | Logic | Operator=NOT; OutDataTypeStr=boolean |
| 344 | Product | Product |  |
| 345 | Product1 | Product |  |
| 346 | Product2 | Product |  |
| 347 | Sum | Sum | Inputs=++- |
| 348 | Sum1 | Sum | Inputs=\|+- |
| 349 | Sum2 | Sum | Inputs=++- |
| 350 | Sum3 | Sum | Inputs=\|+- |
| 351 | Sum4 | Sum | Inputs=++- |
| 352 | Sum5 | Sum | Inputs=\|+- |
| 353 | Switch | Switch |  |
| 354 | Switch1 | Switch |  |
| 355 | Switch2 | Switch |  |
| 356 | Zero | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 357 | Zero1 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 358 | Zero2 | Constant | Value=0; OutDataTypeStr=Inherit: Inherit via back propagation |
| 359 | u | Outport |  |
- 313#out:1 → 344#in:1, 317#in:1, 316#in:1
- 316#out:1 → 347#in:1
- 301#out:1 → 347#in:2
- 320#out:1 → 347#in:3
- 308#out:1 → 320#in:1
- 289#out:1 → 353#in:2
- 356#out:1 → 353#in:3
- 317#out:1 → 353#in:1
- 341#out:1 → 289#in:1
- 290#out:1 → 341#in:1
- 353#out:1 → 348#in:1
- 348#out:1 → 301#in:1
- 321#out:1 → 348#in:2
- 284#out:1 → 290#in:2
- 295#out:1 → 290#in:1
- 344#out:1 → 295#in:1
- 324#out:1 → 349#in:3
- 291#out:1 → 354#in:2
- 302#out:1 → 349#in:2
- 322#out:1 → 349#in:1
- 315#out:1 → 324#in:1
- 296#out:1 → 292#in:1
- 342#out:1 → 291#in:1
- 350#out:1 → 302#in:1
- 285#out:1 → 292#in:2
- 292#out:1 → 342#in:1
- 354#out:1 → 350#in:1
- 323#out:1 → 354#in:1
- 357#out:1 → 354#in:3
- 325#out:1 → 350#in:2
- 314#out:1 → 345#in:1, 323#in:1, 322#in:1
- 345#out:1 → 296#in:1
- 346#out:1 → 297#in:1
- 358#out:1 → 355#in:3
- 306#out:1 → 346#in:1, 327#in:1, 326#in:1
- 294#out:1 → 343#in:1
- 303#out:1 → 351#in:2
- 297#out:1 → 294#in:1
- 327#out:1 → 355#in:1
- 326#out:1 → 351#in:1
- 286#out:1 → 294#in:2
- 352#out:1 → 303#in:1
- 355#out:1 → 352#in:1
- 319#out:1 → 352#in:2
- 293#out:1 → 355#in:2
- 307#out:1 → 318#in:1
- 318#out:1 → 351#in:3
- 343#out:1 → 293#in:1
- 288#out:1 → 298#in:1
- 287#out:1 → 300#in:1
- 300#out:1 → 332#in:1
- 300#out:2 → 333#in:1
- 300#out:3 → 334#in:1
- 298#out:1 → 335#in:1
- 298#out:2 → 336#in:1
- 298#out:3 → 337#in:1
- 351#out:1 → 331#in:1
- 349#out:1 → 330#in:1
- 347#out:1 → 329#in:1
- 310#out:1 → 340#in:2
- 340#out:1 → 359#in:1
- 309#out:1 → 340#in:1
- 311#out:1 → 340#in:3
- 277#out:1 → 289#in:2
- 279#out:1 → 291#in:2
- 281#out:1 → 293#in:2
- 282#out:1 → 303#in:2
- 280#out:1 → 302#in:2
- 278#out:1 → 301#in:2
- 299#out:1 → 338#in:1
- 299#out:3 → 328#in:1
- 299#out:2 → 339#in:1
- 283#out:1 → 299#in:1
- 304#out:1 → 321#in:1, 344#in:2
- 305#out:1 → 325#in:1, 345#in:2
- 312#out:1 → 319#in:1, 346#in:2
### main/Multicopter Controller/Velocity Controller for Multicopter/Velocity SP Feed-Forward 3Axis
`simulink/systems/system_364.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 365 | Accel SP | Inport |  |
| 366 | Enable | EnablePort |  |
| 367 | Demux | Demux |  |
| 368 | Gain | Gain | Gain=mc_param.velocity_control.ff.x |
| 369 | Gain1 | Gain | Gain=mc_param.velocity_control.ff.y |
| 370 | Gain2 | Gain | Gain=mc_param.velocity_control.ff.z |
| 371 | Mux | Mux | Inputs=3 |
| 372 | uFF | Outport |  |
- 365#out:1 → 367#in:1
- 367#out:1 → 368#in:1
- 367#out:2 → 369#in:1
- 367#out:3 → 370#in:1
- 369#out:1 → 371#in:2
- 368#out:1 → 371#in:1
- 370#out:1 → 371#in:3
- 371#out:1 → 372#in:1
### main/Transition Manager
`simulink/systems/system_1788.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1799 | flight_mode | Inport |  |
| 1794 | In Bus Element4 | Inport | Port=2 |
| 1873 | In Bus Element2 | Inport | Port=2 |
| 1922 | In Bus Element6 | Inport | Port=2 |
| 1976 | In Bus Element1 | Inport | Port=2 |
| 1977 | In Bus Element3 | Inport | Port=2 |
| 1958 | In Bus Element7 | Inport | Port=2 |
| 1959 | In Bus Element8 | Inport | Port=2 |
| 1882 | Back Transition Condition Monitor | SubSystem |  |
| 1796 | Back Transition Manager | SubSystem | SFBlockType=Chart |
| 2280 | Bus<br>Creator | BusCreator | Inputs=2 |
| 1964 | Bus<br>Selector | BusSelector | OutputSignals=fw_transition_reset |
| 1965 | Bus<br>Selector1 | BusSelector | OutputSignals=mc_transition_reset |
| 1797 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1802 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1813 | Forward Transition Condition Monitor | SubSystem |  |
| 1795 | Forward Transition Manager | SubSystem | SFBlockType=Chart |
| 1804 | From | From | GotoTag=flight_mode |
| 1805 | From1 | From | GotoTag=flight_mode |
| 1928 | From10 | From | GotoTag=motor_blend_complete |
| 1932 | From11 | From | GotoTag=flight_mode |
| 1934 | From12 | From | GotoTag=forward_transition_phase |
| 1935 | From13 | From | GotoTag=back_transition_phase |
| 1940 | From14 | From | GotoTag=back_transition_phase |
| 1941 | From15 | From | GotoTag=flight_mode |
| 1945 | From16 | From | GotoTag=flight_mode |
| 1946 | From17 | From | GotoTag=back_transition_phase |
| 1947 | From18 | From | GotoTag=forward_transition_phase |
| 1949 | From19 | From | GotoTag=flight_mode |
| 1807 | From2 | From | GotoTag=fw_transition_abort_detected |
| 1950 | From20 | From | GotoTag=back_transition_phase |
| 1951 | From21 | From | GotoTag=forward_transition_phase |
| 1953 | From22 | From | GotoTag=flight_mode |
| 1954 | From23 | From | GotoTag=back_transition_phase |
| 1955 | From24 | From | GotoTag=forward_transition_phase |
| 1961 | From25 | From | GotoTag=flight_mode |
| 1963 | From26 | From | GotoTag=transition_reset |
| 1966 | From27 | From | GotoTag=transition_reset |
| 1967 | From28 | From | GotoTag=transition_reset |
| 1968 | From29 | From | GotoTag=transition_reset |
| 1860 | From3 | From | GotoTag=flight_mode |
| 2278 | From30 | From | GotoTag=forward_transition_phase |
| 2279 | From31 | From | GotoTag=back_transition_phase |
| 1867 | From4 | From | GotoTag=forward_transition_phase |
| 1879 | From5 | From | GotoTag=tilt_sweep_ready |
| 1880 | From6 | From | GotoTag=fw_complete_condition |
| 1881 | From7 | From | GotoTag=tilt_mc_ready |
| 1926 | From8 | From | GotoTag=decel_complete |
| 1927 | From9 | From | GotoTag=tilt_sweep_complete |
| 1803 | Goto | Goto | GotoTag=flight_mode |
| 1806 | Goto1 | Goto | GotoTag=fw_transition_abort_detected |
| 1962 | Goto10 | Goto | GotoTag=transition_reset |
| 1866 | Goto2 | Goto | GotoTag=forward_transition_phase |
| 1876 | Goto3 | Goto | GotoTag=tilt_sweep_ready |
| 1877 | Goto4 | Goto | GotoTag=fw_complete_condition |
| 1878 | Goto5 | Goto | GotoTag=tilt_mc_ready |
| 1923 | Goto6 | Goto | GotoTag=decel_complete |
| 1924 | Goto7 | Goto | GotoTag=tilt_sweep_complete |
| 1925 | Goto8 | Goto | GotoTag=motor_blend_complete |
| 1933 | Goto9 | Goto | GotoTag=back_transition_phase |
| 1931 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 1939 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 1943 | MATLAB Function2 | SubSystem | SFBlockType=MATLAB Function |
| 1948 | MATLAB Function3 | SubSystem | SFBlockType=MATLAB Function |
| 1952 | MATLAB Function4 | SubSystem | SFBlockType=MATLAB Function |
| 1960 | MATLAB Function5 | SubSystem | SFBlockType=MATLAB Function |
| 1716 | MC_IDLE Entry Guard | SubSystem |  |
| 1936 | Rate Limiter<br>Dynamic | Reference | SourceBlock=simulink/Discontinuities/Rate Limiter<br>Dynamic |
| 2390 | Rate Transition | RateTransition |  |
| 2393 | Rate Transition1 | RateTransition |  |
| 2394 | Rate Transition2 | RateTransition |  |
| 2395 | Rate Transition3 | RateTransition |  |
| 2396 | Rate Transition4 | RateTransition |  |
| 2397 | Rate Transition5 | RateTransition |  |
| 1703 | System Readiness Monitor | SubSystem |  |
| 1760 | Transition Enable & Abort Monitor | SubSystem |  |
| 1980 | Unit Delay | UnitDelay | SampleTime=system_param.sample_time.transition_manager_s |
| 1982 | Unit Delay1 | UnitDelay | SampleTime=system_param.sample_time.transition_manager_s |
| 1983 | Unit Delay2 | UnitDelay | SampleTime=system_param.sample_time.transition_manager_s |
| 1989 | Unit Delay3 | UnitDelay | SampleTime=system_param.sample_time.transition_manager_s |
| 2281 | transition_phase | Outport |  |
| 2031 | Out Bus Element18 | Outport | Port=2 |
| 2004 | Out Bus Element8 | Outport | Port=2 |
| 2003 | Out Bus Element7 | Outport | Port=2 |
| 2007 | Out Bus Element9 | Outport | Port=2 |
| 2008 | Out Bus Element10 | Outport | Port=2 |
| 2009 | Out Bus Element11 | Outport | Port=2 |
| 1974 | Out Bus Element5 | Outport | Port=3 |
| 1973 | Out Bus Element4 | Outport | Port=3 |
| 1972 | Out Bus Element3 | Outport | Port=3 |
| 1975 | Out Bus Element6 | Outport | Port=3 |
| 1970 | Out Bus Element1 | Outport | Port=4 |
| 1969 | Out Bus Element | Outport | Port=4 |
| 1971 | Out Bus Element2 | Outport | Port=4 |
| 2014 | Out Bus Element15 | Outport | Port=5 |
| 2012 | Out Bus Element14 | Outport | Port=5 |
| 2015 | Out Bus Element16 | Outport | Port=5 |
| 2016 | Out Bus Element17 | Outport | Port=5 |
| 2010 | Out Bus Element12 | Outport | Port=5 |
| 2011 | Out Bus Element13 | Outport | Port=5 |
- 1794#out:1 → 1760#in:1
- 1797#out:1 → 1795#in:1
- 1802#out:1 → 1796#in:1
- 1804#out:1 → 1797#in:1
- 1805#out:1 → 1802#in:1
- 1760#out:3 → 1806#in:1
- 1807#out:1 → 1795#in:3
- 1860#out:1 → 1813#in:3
- 1795#out:1 → 1866#in:1
- 1867#out:1 → 1813#in:4
- 1873#out:1 → 1813#in:1
- 1813#out:1 → 1876#in:1
- 1813#out:2 → 1877#in:1
- 1813#out:3 → 1878#in:1
- 1879#out:1 → 1795#in:2
- 1880#out:1 → 1795#in:4
- 1881#out:1 → 1795#in:5
- 1922#out:1 → 1882#in:1
- 1882#out:1 → 1923#in:1
- 1882#out:2 → 1924#in:1
- 1882#out:3 → 1925#in:1
- 1926#out:1 → 1796#in:2
- 1927#out:1 → 1796#in:3
- 1928#out:1 → 1796#in:4
- 1932#out:1 → 1931#in:1
- 1796#out:1 → 1933#in:1
- 1934#out:1 → 1931#in:2
- 1935#out:1 → 1931#in:3
- 1931#out:1 → 1936#in:1
- 1931#out:2 → 1936#in:2
- 1931#out:3 → 1936#in:3
- 1936#out:1 → 2394#in:1
- 1940#out:1 → 1939#in:2
- 1941#out:1 → 1939#in:1
- 1945#out:1 → 1943#in:1
- 1946#out:1 → 1943#in:3
- 1947#out:1 → 1943#in:2
- 1949#out:1 → 1948#in:1
- 1950#out:1 → 1948#in:3
- 1951#out:1 → 1948#in:2
- 1953#out:1 → 1952#in:1
- 1955#out:1 → 1952#in:2
- 1954#out:1 → 1952#in:3
- 1959#out:1 → 1952#in:5
- 1958#out:1 → 1952#in:4
- 1961#out:1 → 1960#in:1
- 1963#out:1 → 1964#in:1
- 1964#out:1 → 1795#in:6
- 1965#out:1 → 1796#in:5
- 1966#out:1 → 1965#in:1
- 1967#out:1 → 1813#in:2
- 1968#out:1 → 1760#in:2
- 1795#out:2 → 1980#in:1
- 1796#out:2 → 1983#in:1
- 1703#out:1 → 1974#in:1
- 1716#out:1 → 1973#in:1
- 1976#out:1 → 1716#in:1
- 1977#out:1 → 1703#in:1
- 1980#out:1 → 1970#in:1
- 1795#out:3 → 1982#in:1
- 1982#out:1 → 1969#in:1
- 1983#out:1 → 1971#in:1
- 1960#out:1 → 1989#in:1
- 1760#out:1 → 1972#in:1
- 1760#out:2 → 1975#in:1
- 1989#out:1 → 1962#in:1
- 1943#out:1 → 2393#in:1
- 1952#out:1 → 2395#in:1
- 1952#out:3 → 2397#in:1
- 1952#out:2 → 2396#in:1
- 1948#out:1 → 2014#in:1
- 1948#out:2 → 2012#in:1
- 1948#out:3 → 2015#in:1
- 1948#out:4 → 2016#in:1
- 1939#out:1 → 2010#in:1
- 1939#out:2 → 2011#in:1
- 2278#out:1 → 2280#in:1
- 2279#out:1 → 2280#in:2
- 2280#out:1 → 2281#in:1
- 1799#out:1 → 2390#in:1, 1803#in:1
- 2390#out:1 → 2031#in:1
- 2393#out:1 → 2008#in:1
- 2394#out:1 → 2009#in:1
- 2395#out:1 → 2004#in:1
- 2396#out:1 → 2003#in:1
- 2397#out:1 → 2007#in:1
### main/Transition Manager/Back Transition Condition Monitor
`simulink/systems/system_1882.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1889 | In Bus Element5 | Inport |  |
| 1891 | In Bus Element7 | Inport |  |
| 1894 | In Bus Element8 | Inport |  |
| 1904 | Add | Sum |  |
| 1921 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1908 | Compare<br>To Constant2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1920 | Compare<br>To Constant3 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1910 | Gain | Gain | Gain=0.5 |
| 1914 | decel_complete | Outport |  |
| 1915 | tilt_sweep_complete | Outport | Port=2 |
| 1916 | motor_blend_complete | Outport | Port=3 |
- 1889#out:1 → 1908#in:1
- 1908#out:1 → 1914#in:1
- 1904#out:1 → 1910#in:1
- 1891#out:1 → 1904#in:1
- 1894#out:1 → 1904#in:2
- 1910#out:1 → 1921#in:1, 1920#in:1
- 1920#out:1 → 1915#in:1
- 1921#out:1 → 1916#in:1
### main/Transition Manager/Back Transition Manager
`simulink/systems/system_1796.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1796::113 | manager_enable | Inport |  |
| 1796::114 | decel_complete | Inport | Port=2 |
| 1796::115 | tilt_sweep_complete | Inport | Port=3 |
| 1796::116 | motor_blend_complete | Inport | Port=4 |
| 1796::117 | reset | Inport | Port=5 |
| 1796::110 |  Demux  | Demux |  |
| 1796::109 |  SFunction  | S-Function |  |
| 1796::111 |  Terminator  | Terminator |  |
| 1796::118 | back_transition_phase | Outport |  |
| 1796::119 | mc_transition_complete | Outport | Port=2 |
- 1796::113#out:1 → 1796::109#in:1
- 1796::114#out:1 → 1796::109#in:2
- 1796::115#out:1 → 1796::109#in:3
- 1796::116#out:1 → 1796::109#in:4
- 1796::117#out:1 → 1796::109#in:5
- 1796::109#out:2 → 1796::118#in:1
- 1796::109#out:3 → 1796::119#in:1
- 1796::110#out:1 → 1796::111#in:1
- 1796::109#out:1 → 1796::110#in:1
### main/Transition Manager/Forward Transition Condition Monitor
`simulink/systems/system_1813.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1852 | In Bus Element9 | Inport |  |
| 1855 | In Bus Element12 | Inport |  |
| 1853 | In Bus Element10 | Inport |  |
| 1854 | In Bus Element11 | Inport |  |
| 1850 | In Bus Element5 | Inport |  |
| 1851 | In Bus Element6 | Inport |  |
| 1838 | In Bus Element7 | Inport |  |
| 1846 | In Bus Element1 | Inport |  |
| 1848 | In Bus Element3 | Inport |  |
| 1839 | In Bus Element8 | Inport |  |
| 1847 | In Bus Element2 | Inport |  |
| 1849 | In Bus Element4 | Inport |  |
| 1863 | In Bus Element | Inport | Port=2 |
| 1864 | In Bus Element13 | Inport | Port=2 |
| 1862 | flight_mode | Inport | Port=3 |
| 1868 | forward_transition_phase | Inport | Port=4 |
| 1845 | AND | Logic | OutDataTypeStr=boolean |
| 1840 | Abs | Abs |  |
| 1843 | Abs1 | Abs |  |
| 1811 | Add | Sum |  |
| 1812 | Add1 | Sum | Inputs=+- |
| 1841 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1844 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1861 | Compare<br>To Constant2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1865 | Compare<br>To Constant3 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1842 | Gain | Gain | Gain=0.5 |
| 1809 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 1810 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 1869 | Unit Delay | UnitDelay | SampleTime=system_param.sample_time.transition_manager_s |
| 1856 | tilt_sweep_ready | Outport |  |
| 1858 | fw_complete_condition | Outport | Port=2 |
| 1859 | tilt_mc_ready | Outport | Port=3 |
- 1838#out:1 → 1812#in:1, 1811#in:1
- 1839#out:1 → 1812#in:2, 1811#in:2
- 1812#out:1 → 1840#in:1
- 1840#out:1 → 1841#in:1
- 1811#out:1 → 1842#in:1
- 1842#out:1 → 1843#in:1
- 1843#out:1 → 1844#in:1
- 1844#out:1 → 1845#in:1
- 1841#out:1 → 1845#in:2
- 1846#out:1 → 1810#in:2
- 1847#out:1 → 1810#in:3
- 1848#out:1 → 1809#in:4
- 1849#out:1 → 1809#in:5
- 1850#out:1 → 1809#in:1
- 1851#out:1 → 1810#in:1
- 1852#out:1 → 1809#in:6
- 1853#out:1 → 1809#in:3
- 1854#out:1 → 1809#in:2
- 1855#out:1 → 1810#in:4
- 1809#out:1 → 1856#in:1
- 1810#out:1 → 1858#in:1
- 1845#out:1 → 1859#in:1
- 1861#out:1 → 1809#in:7
- 1862#out:1 → 1861#in:1
- 1863#out:1 → 1809#in:8
- 1864#out:1 → 1810#in:6
- 1865#out:1 → 1869#in:1
- 1868#out:1 → 1865#in:1
- 1869#out:1 → 1810#in:5
### main/Transition Manager/Forward Transition Condition Monitor/MATLAB Function
`simulink/systems/system_1809.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1809::1 | Va_mps | Inport |  |
| 1809::28 | Ve | Inport | Port=2 |
| 1809::29 | Xe | Inport | Port=3 |
| 1809::30 | tilt_fr_rad | Inport | Port=4 |
| 1809::31 | tilt_fl_rad | Inport | Port=5 |
| 1809::32 | simulation_time_s | Inport | Port=6 |
| 1809::33 | manager_enable | Inport | Port=7 |
| 1809::34 | reset | Inport | Port=8 |
| 1809::26 |  Demux  | Demux |  |
| 1809::25 |  SFunction  | S-Function |  |
| 1809::27 |  Terminator  | Terminator |  |
| 1809::5 | tilt_sweep_ready | Outport |  |
- 1809::1#out:1 → 1809::25#in:1
- 1809::28#out:1 → 1809::25#in:2
- 1809::29#out:1 → 1809::25#in:3
- 1809::30#out:1 → 1809::25#in:4
- 1809::31#out:1 → 1809::25#in:5
- 1809::32#out:1 → 1809::25#in:6
- 1809::33#out:1 → 1809::25#in:7
- 1809::34#out:1 → 1809::25#in:8
- 1809::25#out:2 → 1809::5#in:1
- 1809::26#out:1 → 1809::27#in:1
- 1809::25#out:1 → 1809::26#in:1
### main/Transition Manager/Forward Transition Condition Monitor/MATLAB Function1
`simulink/systems/system_1810.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1810::1 | Va_mps | Inport |  |
| 1810::28 | tilt_fr_rad | Inport | Port=2 |
| 1810::29 | tilt_fl_rad | Inport | Port=3 |
| 1810::30 | simulation_time_s | Inport | Port=4 |
| 1810::31 | tilt_sweep_active | Inport | Port=5 |
| 1810::32 | reset | Inport | Port=6 |
| 1810::26 |  Demux  | Demux |  |
| 1810::25 |  SFunction  | S-Function |  |
| 1810::27 |  Terminator  | Terminator |  |
| 1810::5 | fw_complete_condition | Outport |  |
- 1810::1#out:1 → 1810::25#in:1
- 1810::28#out:1 → 1810::25#in:2
- 1810::29#out:1 → 1810::25#in:3
- 1810::30#out:1 → 1810::25#in:4
- 1810::31#out:1 → 1810::25#in:5
- 1810::32#out:1 → 1810::25#in:6
- 1810::25#out:2 → 1810::5#in:1
- 1810::26#out:1 → 1810::27#in:1
- 1810::25#out:1 → 1810::26#in:1
### main/Transition Manager/Forward Transition Manager
`simulink/systems/system_1795.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1795::113 | manager_enable | Inport |  |
| 1795::114 | tilt_sweep_ready | Inport | Port=2 |
| 1795::115 | fw_transition_abort_detected | Inport | Port=3 |
| 1795::116 | fw_complete_condition | Inport | Port=4 |
| 1795::117 | tilt_mc_ready | Inport | Port=5 |
| 1795::118 | reset | Inport | Port=6 |
| 1795::110 |  Demux  | Demux |  |
| 1795::109 |  SFunction  | S-Function |  |
| 1795::111 |  Terminator  | Terminator |  |
| 1795::119 | forward_transition_phase | Outport |  |
| 1795::120 | fw_transition_complete | Outport | Port=2 |
| 1795::121 | fw_transition_abort_complete | Outport | Port=3 |
- 1795::113#out:1 → 1795::109#in:1
- 1795::114#out:1 → 1795::109#in:2
- 1795::115#out:1 → 1795::109#in:3
- 1795::116#out:1 → 1795::109#in:4
- 1795::117#out:1 → 1795::109#in:5
- 1795::118#out:1 → 1795::109#in:6
- 1795::109#out:2 → 1795::119#in:1
- 1795::109#out:3 → 1795::120#in:1
- 1795::109#out:4 → 1795::121#in:1
- 1795::110#out:1 → 1795::111#in:1
- 1795::109#out:1 → 1795::110#in:1
### main/Transition Manager/MATLAB Function
`simulink/systems/system_1931.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1931::1 | flight_mode | Inport |  |
| 1931::28 | forward_transition_phase | Inport | Port=2 |
| 1931::29 | back_transition_phase | Inport | Port=3 |
| 1931::26 |  Demux  | Demux |  |
| 1931::25 |  SFunction  | S-Function |  |
| 1931::27 |  Terminator  | Terminator |  |
| 1931::32 | tilt_slew_rate_up_rad_s | Outport |  |
| 1931::31 | tilt_target_rad | Outport | Port=2 |
| 1931::33 | tilt_slew_rate_down_rad_s | Outport | Port=3 |
- 1931::1#out:1 → 1931::25#in:1
- 1931::28#out:1 → 1931::25#in:2
- 1931::29#out:1 → 1931::25#in:3
- 1931::25#out:2 → 1931::32#in:1
- 1931::25#out:3 → 1931::31#in:1
- 1931::25#out:4 → 1931::33#in:1
- 1931::26#out:1 → 1931::27#in:1
- 1931::25#out:1 → 1931::26#in:1
### main/Transition Manager/MATLAB Function1
`simulink/systems/system_1939.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1939::1 | flight_mode | Inport |  |
| 1939::28 | back_transition_phase | Inport | Port=2 |
| 1939::26 |  Demux  | Demux |  |
| 1939::25 |  SFunction  | S-Function |  |
| 1939::27 |  Terminator  | Terminator |  |
| 1939::5 | transition_va_override_enable | Outport |  |
| 1939::30 | transition_va_sp_mps | Outport | Port=2 |
- 1939::1#out:1 → 1939::25#in:1
- 1939::28#out:1 → 1939::25#in:2
- 1939::25#out:2 → 1939::5#in:1
- 1939::25#out:3 → 1939::30#in:1
- 1939::26#out:1 → 1939::27#in:1
- 1939::25#out:1 → 1939::26#in:1
### main/Transition Manager/MATLAB Function2
`simulink/systems/system_1943.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1943::1 | flight_mode | Inport |  |
| 1943::28 | forward_transition_phase | Inport | Port=2 |
| 1943::29 | back_transition_phase | Inport | Port=3 |
| 1943::26 |  Demux  | Demux |  |
| 1943::25 |  SFunction  | S-Function |  |
| 1943::27 |  Terminator  | Terminator |  |
| 1943::5 | transition_surface_fw_enable | Outport |  |
- 1943::1#out:1 → 1943::25#in:1
- 1943::28#out:1 → 1943::25#in:2
- 1943::29#out:1 → 1943::25#in:3
- 1943::25#out:2 → 1943::5#in:1
- 1943::26#out:1 → 1943::27#in:1
- 1943::25#out:1 → 1943::26#in:1
### main/Transition Manager/MATLAB Function3
`simulink/systems/system_1948.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1948::1 | flight_mode | Inport |  |
| 1948::28 | forward_transition_phase | Inport | Port=2 |
| 1948::29 | back_transition_phase | Inport | Port=3 |
| 1948::26 |  Demux  | Demux |  |
| 1948::25 |  SFunction  | S-Function |  |
| 1948::27 |  Terminator  | Terminator |  |
| 1948::5 | transition_mc_controller_enable | Outport |  |
| 1948::30 | transition_fw_controller_enable | Outport | Port=2 |
| 1948::31 | transition_mc_accel_xy_enable | Outport | Port=3 |
| 1948::32 | transition_mc_accel_z_enable | Outport | Port=4 |
- 1948::1#out:1 → 1948::25#in:1
- 1948::28#out:1 → 1948::25#in:2
- 1948::29#out:1 → 1948::25#in:3
- 1948::25#out:2 → 1948::5#in:1
- 1948::25#out:3 → 1948::30#in:1
- 1948::25#out:4 → 1948::31#in:1
- 1948::25#out:5 → 1948::32#in:1
- 1948::26#out:1 → 1948::27#in:1
- 1948::25#out:1 → 1948::26#in:1
### main/Transition Manager/MATLAB Function4
`simulink/systems/system_1952.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1952::1 | flight_mode | Inport |  |
| 1952::28 | forward_transition_phase | Inport | Port=2 |
| 1952::29 | back_transition_phase | Inport | Port=3 |
| 1952::30 | tilt_angle_fr_rad | Inport | Port=4 |
| 1952::31 | tilt_angle_fl_rad | Inport | Port=5 |
| 1952::26 |  Demux  | Demux |  |
| 1952::25 |  SFunction  | S-Function |  |
| 1952::27 |  Terminator  | Terminator |  |
| 1952::5 | front_mc_weight | Outport |  |
| 1952::33 | front_fw_weight | Outport | Port=2 |
| 1952::34 | rear_mc_weight | Outport | Port=3 |
- 1952::1#out:1 → 1952::25#in:1
- 1952::28#out:1 → 1952::25#in:2
- 1952::29#out:1 → 1952::25#in:3
- 1952::30#out:1 → 1952::25#in:4
- 1952::31#out:1 → 1952::25#in:5
- 1952::25#out:2 → 1952::5#in:1
- 1952::25#out:3 → 1952::33#in:1
- 1952::25#out:4 → 1952::34#in:1
- 1952::26#out:1 → 1952::27#in:1
- 1952::25#out:1 → 1952::26#in:1
### main/Transition Manager/MATLAB Function5
`simulink/systems/system_1960.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1960::1 | flight_mode | Inport |  |
| 1960::26 |  Demux  | Demux |  |
| 1960::25 |  SFunction  | S-Function |  |
| 1960::27 |  Terminator  | Terminator |  |
| 1960::5 | transition_reset | Outport |  |
- 1960::1#out:1 → 1960::25#in:1
- 1960::25#out:2 → 1960::5#in:1
- 1960::26#out:1 → 1960::27#in:1
- 1960::25#out:1 → 1960::26#in:1
### main/Transition Manager/MC_IDLE Entry Guard
`simulink/systems/system_1716.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1741 | In Bus Element3 | Inport |  |
| 1722 | In Bus Element4 | Inport |  |
| 1723 | In Bus Element2 | Inport |  |
| 1721 | In Bus Element1 | Inport |  |
| 1735 | AND | Logic | OutDataTypeStr=boolean |
| 1744 | AND1 | Logic | OutDataTypeStr=boolean |
| 1729 | Abs | Abs |  |
| 1730 | Abs1 | Abs |  |
| 1731 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1734 | Compare<br>To Constant1 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1739 | Compare<br>To Constant2 | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1740 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 1738 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 1736 | mc_idle_entry_ready | Outport |  |
- 1721#out:1 → 1729#in:1
- 1722#out:1 → 1738#in:1
- 1723#out:1 → 1730#in:1
- 1729#out:1 → 1731#in:1
- 1730#out:1 → 1734#in:1
- 1731#out:1 → 1735#in:1
- 1734#out:1 → 1735#in:2
- 1738#out:1 → 1739#in:1
- 1739#out:1 → 1740#in:1
- 1741#out:1 → 1740#in:2
- 1740#out:1 → 1744#in:1
- 1735#out:1 → 1744#in:2
- 1744#out:1 → 1736#in:1
### main/Transition Manager/MC_IDLE Entry Guard/MATLAB Function
`simulink/systems/system_1740.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1740::1 | stationary_raw | Inport |  |
| 1740::28 | simulation_time_s | Inport | Port=2 |
| 1740::26 |  Demux  | Demux |  |
| 1740::25 |  SFunction  | S-Function |  |
| 1740::27 |  Terminator  | Terminator |  |
| 1740::5 | vehicle_stationary | Outport |  |
- 1740::1#out:1 → 1740::25#in:1
- 1740::28#out:1 → 1740::25#in:2
- 1740::25#out:2 → 1740::5#in:1
- 1740::26#out:1 → 1740::27#in:1
- 1740::25#out:1 → 1740::26#in:1
### main/Transition Manager/MC_IDLE Entry Guard/MATLAB Function1
`simulink/systems/system_1738.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1738::1 | u | Inport |  |
| 1738::26 |  Demux  | Demux |  |
| 1738::25 |  SFunction  | S-Function |  |
| 1738::27 |  Terminator  | Terminator |  |
| 1738::5 | norm_u | Outport |  |
- 1738::1#out:1 → 1738::25#in:1
- 1738::25#out:2 → 1738::5#in:1
- 1738::26#out:1 → 1738::27#in:1
- 1738::25#out:1 → 1738::26#in:1
### main/Transition Manager/System Readiness Monitor
`simulink/systems/system_1703.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1707 | In Bus Element1 | Inport |  |
| 1706 | In Bus Element4 | Inport |  |
| 1711 | AND | Logic | OutDataTypeStr=boolean |
| 1709 | Compare<br>To Constant | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Compare<br>To Constant |
| 1708 | Detect Rise<br>Positive | Reference | SourceBlock=simulink/Logic and Bit<br>Operations/Detect Rise<br>Positive |
| 1712 | OR | Logic | Operator=OR; OutDataTypeStr=boolean |
| 1978 | Unit Delay | UnitDelay | SampleTime=system_param.sample_time.transition_manager_s |
| 1714 | system_ready | Outport |  |
- 1706#out:1 → 1708#in:1
- 1707#out:1 → 1709#in:1
- 1709#out:1 → 1711#in:1
- 1711#out:1 → 1714#in:1
- 1712#out:1 → 1978#in:1, 1711#in:2
- 1708#out:1 → 1712#in:1
- 1978#out:1 → 1712#in:2
### main/Transition Manager/Transition Enable & Abort Monitor
`simulink/systems/system_1760.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1767 | In Bus Element1 | Inport |  |
| 1773 | In Bus Element6 | Inport |  |
| 1784 | In Bus Element16 | Inport |  |
| 1766 | In Bus Element4 | Inport |  |
| 1777 | In Bus Element10 | Inport |  |
| 1780 | In Bus Element12 | Inport |  |
| 1768 | In Bus Element2 | Inport |  |
| 1776 | In Bus Element9 | Inport |  |
| 1781 | In Bus Element13 | Inport |  |
| 1778 | In Bus Element11 | Inport |  |
| 1772 | In Bus Element5 | Inport |  |
| 1774 | In Bus Element7 | Inport |  |
| 1782 | In Bus Element14 | Inport |  |
| 1771 | In Bus Element3 | Inport |  |
| 1775 | In Bus Element8 | Inport |  |
| 1783 | In Bus Element15 | Inport |  |
| 1786 | In Bus Element17 | Inport | Port=2 |
| 1785 | In Bus Element | Inport | Port=2 |
| 1787 | In Bus Element18 | Inport | Port=2 |
| 1763 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 1764 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 1779 | MATLAB Function2 | SubSystem | SFBlockType=MATLAB Function |
| 1762 | fw_transition_entry_ready | Outport |  |
| 1792 | mc_transition_entry_ready | Outport | Port=2 |
| 1793 | fw_transition_abort_detected | Outport | Port=3 |
- 1766#out:1 → 1763#in:1
- 1767#out:1 → 1763#in:5
- 1768#out:1 → 1763#in:2
- 1771#out:1 → 1763#in:4
- 1772#out:1 → 1763#in:3
- 1774#out:1 → 1764#in:4
- 1775#out:1 → 1764#in:5
- 1773#out:1 → 1764#in:6
- 1776#out:1 → 1764#in:3
- 1777#out:1 → 1764#in:2
- 1778#out:1 → 1764#in:1
- 1784#out:1 → 1779#in:5
- 1783#out:1 → 1779#in:4
- 1782#out:1 → 1779#in:3
- 1781#out:1 → 1779#in:2
- 1780#out:1 → 1779#in:1
- 1785#out:1 → 1779#in:6
- 1786#out:1 → 1763#in:6
- 1787#out:1 → 1764#in:7
- 1763#out:1 → 1762#in:1
- 1764#out:1 → 1792#in:1
- 1779#out:1 → 1793#in:1
### main/Transition Manager/Transition Enable & Abort Monitor/MATLAB Function
`simulink/systems/system_1763.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1763::1 | Ve | Inport |  |
| 1763::28 | Euler | Inport | Port=2 |
| 1763::29 | tilt_fr_rad | Inport | Port=3 |
| 1763::30 | tilt_fl_rad | Inport | Port=4 |
| 1763::31 | simulation_time_s | Inport | Port=5 |
| 1763::32 | reset | Inport | Port=6 |
| 1763::26 |  Demux  | Demux |  |
| 1763::25 |  SFunction  | S-Function |  |
| 1763::27 |  Terminator  | Terminator |  |
| 1763::5 | fw_transition_entry_ready | Outport |  |
- 1763::1#out:1 → 1763::25#in:1
- 1763::28#out:1 → 1763::25#in:2
- 1763::29#out:1 → 1763::25#in:3
- 1763::30#out:1 → 1763::25#in:4
- 1763::31#out:1 → 1763::25#in:5
- 1763::32#out:1 → 1763::25#in:6
- 1763::25#out:2 → 1763::5#in:1
- 1763::26#out:1 → 1763::27#in:1
- 1763::25#out:1 → 1763::26#in:1
### main/Transition Manager/Transition Enable & Abort Monitor/MATLAB Function1
`simulink/systems/system_1764.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1764::1 | Va_mps | Inport |  |
| 1764::28 | Ve | Inport | Port=2 |
| 1764::29 | Euler | Inport | Port=3 |
| 1764::30 | tilt_fr_rad | Inport | Port=4 |
| 1764::31 | tilt_fl_rad | Inport | Port=5 |
| 1764::32 | simulation_time_s | Inport | Port=6 |
| 1764::33 | reset | Inport | Port=7 |
| 1764::26 |  Demux  | Demux |  |
| 1764::25 |  SFunction  | S-Function |  |
| 1764::27 |  Terminator  | Terminator |  |
| 1764::5 | mc_transition_entry_ready | Outport |  |
- 1764::1#out:1 → 1764::25#in:1
- 1764::28#out:1 → 1764::25#in:2
- 1764::29#out:1 → 1764::25#in:3
- 1764::30#out:1 → 1764::25#in:4
- 1764::31#out:1 → 1764::25#in:5
- 1764::32#out:1 → 1764::25#in:6
- 1764::33#out:1 → 1764::25#in:7
- 1764::25#out:2 → 1764::5#in:1
- 1764::26#out:1 → 1764::27#in:1
- 1764::25#out:1 → 1764::26#in:1
### main/Transition Manager/Transition Enable & Abort Monitor/MATLAB Function2
`simulink/systems/system_1779.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1779::1 | Ve | Inport |  |
| 1779::28 | Euler | Inport | Port=2 |
| 1779::29 | tilt_fr_rad | Inport | Port=3 |
| 1779::30 | tilt_fl_rad | Inport | Port=4 |
| 1779::31 | simulation_time_s | Inport | Port=5 |
| 1779::32 | reset | Inport | Port=6 |
| 1779::26 |  Demux  | Demux |  |
| 1779::25 |  SFunction  | S-Function |  |
| 1779::27 |  Terminator  | Terminator |  |
| 1779::5 | fw_transition_abort_detected | Outport |  |
- 1779::1#out:1 → 1779::25#in:1
- 1779::28#out:1 → 1779::25#in:2
- 1779::29#out:1 → 1779::25#in:3
- 1779::30#out:1 → 1779::25#in:4
- 1779::31#out:1 → 1779::25#in:5
- 1779::32#out:1 → 1779::25#in:6
- 1779::25#out:2 → 1779::5#in:1
- 1779::26#out:1 → 1779::27#in:1
- 1779::25#out:1 → 1779::26#in:1
### main/VTOL Actuator Interface
`simulink/systems/system_1659.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1662 | In Bus Element | Inport |  |
| 1663 | In Bus Element1 | Inport |  |
| 1664 | In Bus Element2 | Inport |  |
| 1671 | Assignment | Assignment |  |
| 1674 | Blank Message | Reference | SourceBlock=ros2lib/Blank Message |
| 1683 | Blank Message1 | Reference | SourceBlock=ros2lib/Blank Message |
| 1689 | Blank Message2 | Reference | SourceBlock=ros2lib/Blank Message |
| 1673 | Bus<br>Assignment | BusAssignment |  |
| 1684 | Bus<br>Assignment1 | BusAssignment |  |
| 1685 | Bus<br>Assignment2 | BusAssignment |  |
| 1686 | Bus<br>Assignment3 | BusAssignment |  |
| 1690 | Bus<br>Assignment4 | BusAssignment |  |
| 1691 | Bus<br>Assignment5 | BusAssignment |  |
| 1672 | Constant | Constant | Value=zeros(1, 128) |
| 1675 | Constant1 | Constant | Value=uint32(4) |
| 1688 | Demux | Demux |  |
| 1693 | Demux1 | Demux |  |
| 1676 | Publish | Reference | SourceBlock=ros2lib/Publish |
| 1677 | Publish1 | Reference | SourceBlock=ros2lib/Publish |
| 1678 | Publish2 | Reference | SourceBlock=ros2lib/Publish |
| 1679 | Publish3 | Reference | SourceBlock=ros2lib/Publish |
| 1680 | Publish4 | Reference | SourceBlock=ros2lib/Publish |
| 1681 | Publish5 | Reference | SourceBlock=ros2lib/Publish |
| 1670 | Reshape | Reshape |  |
| 1667 | Saturation | Saturate | UpperLimit=actuator_param.limit.motor_max; LowerLimit=actuator_param.limit.motor_min |
| 1668 | Saturation1 | Saturate | UpperLimit=actuator_param.limit.surface_max_rad; LowerLimit=actuator_param.limit.surface_min_rad |
| 1669 | Saturation2 | Saturate | UpperLimit=actuator_param.limit.tilt_max_rad; LowerLimit=actuator_param.limit.tilt_min_rad |
| 1687 | Zero-Order<br>Hold | ZeroOrderHold | SampleTime=actuator_param.sample_time.surface_s |
| 1694 | Zero-Order<br>Hold1 | ZeroOrderHold | SampleTime=actuator_param.sample_time.tilt_s |
- 1662#out:1 → 1667#in:1
- 1664#out:1 → 1668#in:1
- 1663#out:1 → 1669#in:1
- 1667#out:1 → 1670#in:1
- 1670#out:1 → 1671#in:2
- 1672#out:1 → 1671#in:1
- 1674#out:1 → 1673#in:1
- 1671#out:1 → 1673#in:2
- 1675#out:1 → 1673#in:3
- 1673#out:1 → 1676#in:1
- 1683#out:1 → 1686#in:1, 1685#in:1, 1684#in:1
- 1686#out:1 → 1681#in:1
- 1685#out:1 → 1680#in:1
- 1684#out:1 → 1679#in:1
- 1668#out:1 → 1687#in:1
- 1688#out:3 → 1686#in:2
- 1688#out:2 → 1685#in:2
- 1688#out:1 → 1684#in:2
- 1687#out:1 → 1688#in:1
- 1689#out:1 → 1691#in:1, 1690#in:1
- 1693#out:2 → 1691#in:2
- 1694#out:1 → 1693#in:1
- 1693#out:1 → 1690#in:2
- 1669#out:1 → 1694#in:1
- 1690#out:1 → 1677#in:1
- 1691#out:1 → 1678#in:1
### main/VTOL Actuator Mixer
`simulink/systems/system_2017.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2025 | Motor Speed : FW | Inport |  |
| 2026 | Surface Angle : FW | Inport | Port=2 |
| 2018 | Motor Speed : MC | Inport | Port=3 |
| 2027 | Bus Element In4 | Inport | Port=4 |
| 2037 | Bus Element In1 | Inport | Port=4 |
| 2056 | Bus Element In2 | Inport | Port=4 |
| 2081 | Bus Element In3 | Inport | Port=4 |
| 2033 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2036 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 2053 | MATLAB Function2 | SubSystem | SFBlockType=MATLAB Function |
| 2080 | MATLAB Function3 | SubSystem | SFBlockType=MATLAB Function |
| 2028 | Out Bus Element | Outport |  |
| 2029 | Out Bus Element1 | Outport |  |
| 2030 | Out Bus Element2 | Outport |  |
- 2033#out:1 → 2028#in:1
- 2036#out:1 → 2029#in:1
- 2025#out:1 → 2033#in:2
- 2037#out:1 → 2036#in:1
- 2027#out:1 → 2033#in:3
- 2053#out:1 → 2030#in:1
- 2026#out:1 → 2053#in:1
- 2056#out:1 → 2053#in:2
- 2018#out:1 → 2080#in:2
- 2080#out:1 → 2033#in:1
- 2081#out:1 → 2080#in:1
### main/VTOL Actuator Mixer/MATLAB Function
`simulink/systems/system_2033.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2033::1 | motor_speed_mc_rad_s | Inport |  |
| 2033::28 | motor_speed_fw_rad_s | Inport | Port=2 |
| 2033::29 | ActuatorMixing | Inport | Port=3 |
| 2033::26 |  Demux  | Demux |  |
| 2033::25 |  SFunction  | S-Function |  |
| 2033::27 |  Terminator  | Terminator |  |
| 2033::5 | motor_speed_rad_s | Outport |  |
- 2033::1#out:1 → 2033::25#in:1
- 2033::28#out:1 → 2033::25#in:2
- 2033::29#out:1 → 2033::25#in:3
- 2033::25#out:2 → 2033::5#in:1
- 2033::26#out:1 → 2033::27#in:1
- 2033::25#out:1 → 2033::26#in:1
### main/VTOL Actuator Mixer/MATLAB Function1
`simulink/systems/system_2036.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2036::1 | ActuatorMixing | Inport |  |
| 2036::26 |  Demux  | Demux |  |
| 2036::25 |  SFunction  | S-Function |  |
| 2036::27 |  Terminator  | Terminator |  |
| 2036::5 | tilt_angle_rad | Outport |  |
- 2036::1#out:1 → 2036::25#in:1
- 2036::25#out:2 → 2036::5#in:1
- 2036::26#out:1 → 2036::27#in:1
- 2036::25#out:1 → 2036::26#in:1
### main/VTOL Actuator Mixer/MATLAB Function2
`simulink/systems/system_2053.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2053::1 | surface_angle_fw_rad | Inport |  |
| 2053::28 | ActuatorMixing | Inport | Port=2 |
| 2053::26 |  Demux  | Demux |  |
| 2053::25 |  SFunction  | S-Function |  |
| 2053::27 |  Terminator  | Terminator |  |
| 2053::5 | surface_angle_rad | Outport |  |
- 2053::1#out:1 → 2053::25#in:1
- 2053::28#out:1 → 2053::25#in:2
- 2053::25#out:2 → 2053::5#in:1
- 2053::26#out:1 → 2053::27#in:1
- 2053::25#out:1 → 2053::26#in:1
### main/VTOL Actuator Mixer/MATLAB Function3
`simulink/systems/system_2080.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2080::1 | flight_mode | Inport |  |
| 2080::28 | motor_speed_mc_raw_rad_s | Inport | Port=2 |
| 2080::26 |  Demux  | Demux |  |
| 2080::25 |  SFunction  | S-Function |  |
| 2080::27 |  Terminator  | Terminator |  |
| 2080::5 | motor_speed_mc_spooled_rad_s | Outport |  |
- 2080::1#out:1 → 2080::25#in:1
- 2080::28#out:1 → 2080::25#in:2
- 2080::25#out:2 → 2080::5#in:1
- 2080::26#out:1 → 2080::27#in:1
- 2080::25#out:1 → 2080::26#in:1
### main/VTOL Command Source Manager
`simulink/systems/system_2337.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2346 | transition_phase | Inport |  |
| 2351 | flight_mode | Inport | Port=2 |
| 2354 | In Bus Element5 | Inport | Port=3 |
| 2402 | Bus<br>Selector | BusSelector | OutputSignals=data |
| 2496 | Constant | Constant | Value=true |
| 2398 | Control Source Request Receiver | Reference | SourceBlock=ros2lib/Receive Service Request |
| 2413 | Control Source Response Handler | SubSystem |  |
| 2433 | From | From | GotoTag=Manual_use_vel_cmd |
| 2434 | From1 | From | GotoTag=MComputer_Mode_Command |
| 2435 | From2 | From | GotoTag=MComputer_MC_Command |
| 2436 | From3 | From | GotoTag=MComputer_FW_Command |
| 2366 | From4 | From | GotoTag=Manual_Mode_Command |
| 2367 | From5 | From | GotoTag=Manual_MC_Command |
| 2368 | From6 | From | GotoTag=Manual_FW_Command |
| 2437 | From7 | From | GotoTag=MComputer_use_vel_cmd |
| 2347 | Goto | Goto | GotoTag=Manual_Mode_Command |
| 2348 | Goto1 | Goto | GotoTag=Manual_MC_Command |
| 2349 | Goto2 | Goto | GotoTag=Manual_FW_Command |
| 2350 | Goto3 | Goto | GotoTag=Manual_use_vel_cmd |
| 2429 | Goto4 | Goto | GotoTag=MComputer_Mode_Command |
| 2430 | Goto5 | Goto | GotoTag=MComputer_MC_Command |
| 2431 | Goto6 | Goto | GotoTag=MComputer_FW_Command |
| 2432 | Goto7 | Goto | GotoTag=MComputer_use_vel_cmd |
| 2403 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2284 | Manual Controller | SubSystem |  |
| 2421 | Mission Computer Command Interface | SubSystem |  |
| 2290 | Switch | Switch |  |
| 2292 | Switch1 | Switch |  |
| 2296 | Switch2 | Switch |  |
| 2358 | Switch3 | Switch |  |
| 2370 | Unit Delay | UnitDelay | InitialCondition=VTOLFlightMode.EngineOff; SampleTime=-1 |
| 2360 | Out Bus Element | Outport |  |
| 2361 | Out Bus Element1 | Outport | Port=2 |
| 2499 | Bus Element Out | Outport | Port=3 |
| 2363 | control flag_vel | Outport | Port=4 |
- 2435#out:1 → 2292#in:1
- 2436#out:1 → 2296#in:1
- 2437#out:1 → 2358#in:1
- 2358#out:1 → 2363#in:1
- 2292#out:1 → 2360#in:1
- 2296#out:1 → 2361#in:1
- 2367#out:1 → 2292#in:3
- 2368#out:1 → 2296#in:3
- 2433#out:1 → 2358#in:3
- 2434#out:1 → 2290#in:1
- 2351#out:1 → 2370#in:1
- 2370#out:1 → 2421#in:1, 2284#in:2, 2403#in:4
- 2398#out:1 → 2413#enable, 2403#in:1
- 2398#out:2 → 2402#in:1
- 2290#out:1 → 2499#in:1
- 2366#out:1 → 2290#in:3
- 2421#out:4 → 2432#in:1
- 2421#out:3 → 2431#in:1
- 2421#out:2 → 2430#in:1
- 2421#out:1 → 2429#in:1
- 2346#out:1 → 2284#in:1
- 2284#out:2 → 2348#in:1
- 2284#out:3 → 2349#in:1
- 2284#out:4 → 2350#in:1
- 2354#out:1 → 2284#in:3
- 2284#out:1 → 2347#in:1
- 2402#out:1 → 2403#in:2
- 2403#out:1 → 2413#in:2
- 2398#out:3 → 2413#in:1
- 2403#out:2 → 2421#in:2, 2284#in:4, 2358#in:2, 2296#in:2, 2292#in:2, 2290#in:2
- 2496#out:1 → 2403#in:3
### main/VTOL Command Source Manager/Control Source Response Handler
`simulink/systems/system_2413.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2414 | Bus | Inport |  |
| 2416 | success | Inport | Port=2 |
| 2419 | Enable | EnablePort |  |
| 2417 | Bus<br>Assignment | BusAssignment |  |
| 2418 | Control Source Response Sender | Reference | SourceBlock=ros2lib/Send Service Response |
- 2414#out:1 → 2417#in:1
- 2416#out:1 → 2417#in:2
- 2417#out:1 → 2418#in:1
### main/VTOL Command Source Manager/MATLAB Function
`simulink/systems/system_2403.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2403::1 | is_new | Inport |  |
| 2403::28 | requested_mission | Inport | Port=2 |
| 2403::29 | mission_ready | Inport | Port=3 |
| 2403::31 | flight_mode | Inport | Port=4 |
| 2403::26 |  Demux  | Demux |  |
| 2403::25 |  SFunction  | S-Function |  |
| 2403::27 |  Terminator  | Terminator |  |
| 2403::30 | success | Outport |  |
| 2403::5 | active_source | Outport | Port=2 |
- 2403::1#out:1 → 2403::25#in:1
- 2403::28#out:1 → 2403::25#in:2
- 2403::29#out:1 → 2403::25#in:3
- 2403::31#out:1 → 2403::25#in:4
- 2403::25#out:2 → 2403::30#in:1
- 2403::25#out:3 → 2403::5#in:1
- 2403::26#out:1 → 2403::27#in:1
- 2403::25#out:1 → 2403::26#in:1
### main/VTOL Command Source Manager/Manual Controller
`simulink/systems/system_2284.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2320 | transition_phase | Inport |  |
| 2308 | flight_mode | Inport | Port=2; OutDataTypeStr=Enum: VTOLFlightMode |
| 2316 | In Bus Element2 | Inport | Port=3 |
| 2386 | In Bus Element6 | Inport | Port=3 |
| 2325 | In Bus Element4 | Inport | Port=3 |
| 2344 | In Bus Element5 | Inport | Port=3 |
| 2312 | In Bus Element3 | Inport | Port=3 |
| 2315 | In Bus Element1 | Inport | Port=3 |
| 2463 | In Bus Element7 | Inport | Port=3 |
| 2459 | active_source | Inport | Port=4 |
| 2335 | Bus<br>Creator | BusCreator | Inputs=2 |
| 2302 | Bus<br>Selector | BusSelector | OutputSignals=axes,buttons |
| 2321 | Bus<br>Selector1 | BusSelector | OutputSignals=forward_transition_phase,back_transition_phase |
| 2326 | Bus<br>Selector2 | BusSelector | OutputSignals=forward_transition_phase,back_transition_phase |
| 2341 | Bus<br>Selector3 | BusSelector | OutputSignals=forward_transition_phase,back_transition_phase |
| 2304 | Edge Detector | Reference | SourceBlock=spsEdgeDetectorLib/Edge Detector |
| 2305 | Edge Detector1 | Reference | SourceBlock=spsEdgeDetectorLib/Edge Detector |
| 2306 | Edge Detector2 | Reference | SourceBlock=spsEdgeDetectorLib/Edge Detector |
| 2307 | Edge Detector3 | Reference | SourceBlock=spsEdgeDetectorLib/Edge Detector |
| 2319 | From | From | GotoTag=flight_mode |
| 2324 | From1 | From | GotoTag=flight_mode |
| 2328 | From2 | From | GotoTag=transition_phase |
| 2342 | From3 | From | GotoTag=transition_phase |
| 2343 | From4 | From | GotoTag=flight_mode |
| 2461 | From5 | From | GotoTag=active_source |
| 2462 | From6 | From | GotoTag=active_source |
| 2317 | Goto | Goto | GotoTag=flight_mode |
| 2327 | Goto1 | Goto | GotoTag=transition_phase |
| 2460 | Goto2 | Goto | GotoTag=active_source |
| 2303 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2309 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 2310 | MATLAB Function2 | SubSystem | SFBlockType=MATLAB Function |
| 2311 | MATLAB Function3 | SubSystem | SFBlockType=MATLAB Function |
| 2313 | MATLAB Function4 | SubSystem | SFBlockType=MATLAB Function |
| 2314 | MATLAB Function5 | SubSystem | SFBlockType=MATLAB Function |
| 2322 | MATLAB Function6 | SubSystem | SFBlockType=MATLAB Function |
| 2385 | MATLAB Function8 | SubSystem | SFBlockType=MATLAB Function |
| 2301 | Terminator | Terminator |  |
| 2300 | topic: clock | Reference | SourceBlock=ros2lib/Subscribe |
| 2329 | Out Bus Element | Outport |  |
| 2332 | Out Bus Element2 | Outport | Port=2 |
| 2331 | Out Bus Element1 | Outport | Port=2 |
| 2333 | Out Bus Element3 | Outport | Port=2 |
| 2345 | Out Bus Element4 | Outport | Port=3 |
| 2336 | use_vel_cmd | Outport | Port=4 |
- 2300#out:1 → 2301#in:1
- 2300#out:2 → 2302#in:1
- 2302#out:1 → 2303#in:1
- 2302#out:2 → 2303#in:2
- 2303#out:5 → 2304#in:1
- 2303#out:6 → 2305#in:1
- 2303#out:7 → 2306#in:1
- 2303#out:8 → 2307#in:1
- 2307#out:1 → 2309#in:4
- 2306#out:1 → 2309#in:3
- 2305#out:1 → 2309#in:2
- 2304#out:1 → 2309#in:1
- 2308#out:1 → 2317#in:1, 2309#in:5
- 2303#out:2 → 2385#in:9, 2310#in:1
- 2303#out:3 → 2385#in:10, 2310#in:2
- 2303#out:4 → 2385#in:11, 2310#in:3
- 2310#out:1 → 2311#in:2
- 2310#out:2 → 2311#in:3
- 2310#out:3 → 2311#in:4
- 2303#out:1 → 2385#in:8, 2311#in:1
- 2311#out:3 → 2313#in:1
- 2311#out:4 → 2313#in:2
- 2311#out:5 → 2313#in:3
- 2312#out:1 → 2313#in:4
- 2311#out:6 → 2314#in:1
- 2311#out:7 → 2314#in:2
- 2315#out:1 → 2314#in:4
- 2316#out:1 → 2314#in:3
- 2319#out:1 → 2314#in:5
- 2320#out:1 → 2327#in:1, 2321#in:1
- 2321#out:1 → 2314#in:6
- 2321#out:2 → 2314#in:7
- 2311#out:2 → 2322#in:7
- 2311#out:1 → 2322#in:6
- 2324#out:1 → 2322#in:3
- 2325#out:1 → 2322#in:2
- 2328#out:1 → 2326#in:1
- 2326#out:2 → 2322#in:5
- 2326#out:1 → 2322#in:4
- 2309#out:1 → 2329#in:1
- 2322#out:1 → 2331#in:1
- 2314#out:1 → 2332#in:1
- 2313#out:1 → 2333#in:1
- 2322#out:3 → 2335#in:2
- 2322#out:2 → 2335#in:1
- 2335#out:1 → 2336#in:1
- 2341#out:2 → 2385#in:7
- 2342#out:1 → 2341#in:1
- 2341#out:1 → 2385#in:6
- 2343#out:1 → 2385#in:5
- 2344#out:1 → 2385#in:3
- 2385#out:1 → 2345#in:1
- 2386#out:1 → 2385#in:4
- 2459#out:1 → 2460#in:1, 2322#in:1
- 2461#out:1 → 2314#in:8
- 2462#out:1 → 2385#in:1
- 2463#out:1 → 2385#in:2
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function
`simulink/systems/system_2303.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2303::1 | axes | Inport |  |
| 2303::28 | buttons | Inport | Port=2 |
| 2303::26 |  Demux  | Demux |  |
| 2303::25 |  SFunction  | S-Function |  |
| 2303::27 |  Terminator  | Terminator |  |
| 2303::5 | axis_yaw_raw | Outport |  |
| 2303::29 | axis_z_raw | Outport | Port=2 |
| 2303::30 | axis_lat_raw | Outport | Port=3 |
| 2303::31 | axis_fwd_raw | Outport | Port=4 |
| 2303::32 | button_A | Outport | Port=5 |
| 2303::33 | button_B | Outport | Port=6 |
| 2303::34 | button_X | Outport | Port=7 |
| 2303::35 | button_Y | Outport | Port=8 |
- 2303::1#out:1 → 2303::25#in:1
- 2303::28#out:1 → 2303::25#in:2
- 2303::25#out:2 → 2303::5#in:1
- 2303::25#out:3 → 2303::29#in:1
- 2303::25#out:4 → 2303::30#in:1
- 2303::25#out:5 → 2303::31#in:1
- 2303::25#out:6 → 2303::32#in:1
- 2303::25#out:7 → 2303::33#in:1
- 2303::25#out:8 → 2303::34#in:1
- 2303::25#out:9 → 2303::35#in:1
- 2303::26#out:1 → 2303::27#in:1
- 2303::25#out:1 → 2303::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function1
`simulink/systems/system_2309.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2309::28 | A_pressed | Inport |  |
| 2309::29 | B_pressed | Inport | Port=2 |
| 2309::30 | X_pressed | Inport | Port=3 |
| 2309::31 | Y_pressed | Inport | Port=4 |
| 2309::1 | flight_mode | Inport | Port=5 |
| 2309::26 |  Demux  | Demux |  |
| 2309::25 |  SFunction  | S-Function |  |
| 2309::27 |  Terminator  | Terminator |  |
| 2309::5 | VTOLModeCommand | Outport |  |
- 2309::28#out:1 → 2309::25#in:1
- 2309::29#out:1 → 2309::25#in:2
- 2309::30#out:1 → 2309::25#in:3
- 2309::31#out:1 → 2309::25#in:4
- 2309::1#out:1 → 2309::25#in:5
- 2309::25#out:2 → 2309::5#in:1
- 2309::26#out:1 → 2309::27#in:1
- 2309::25#out:1 → 2309::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function2
`simulink/systems/system_2310.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2310::1 | axis_z_raw | Inport |  |
| 2310::28 | axis_lat_raw | Inport | Port=2 |
| 2310::29 | axis_fwd_raw | Inport | Port=3 |
| 2310::26 |  Demux  | Demux |  |
| 2310::25 |  SFunction  | S-Function |  |
| 2310::27 |  Terminator  | Terminator |  |
| 2310::5 | axis_z | Outport |  |
| 2310::31 | axis_lat | Outport | Port=2 |
| 2310::32 | axis_fwd | Outport | Port=3 |
- 2310::1#out:1 → 2310::25#in:1
- 2310::28#out:1 → 2310::25#in:2
- 2310::29#out:1 → 2310::25#in:3
- 2310::25#out:2 → 2310::5#in:1
- 2310::25#out:3 → 2310::31#in:1
- 2310::25#out:4 → 2310::32#in:1
- 2310::26#out:1 → 2310::27#in:1
- 2310::25#out:1 → 2310::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function3
`simulink/systems/system_2311.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2311::1 | axis_yaw_raw | Inport |  |
| 2311::28 | axis_z | Inport | Port=2 |
| 2311::29 | axis_lat | Inport | Port=3 |
| 2311::30 | axis_fwd | Inport | Port=4 |
| 2311::26 |  Demux  | Demux |  |
| 2311::25 |  SFunction  | S-Function |  |
| 2311::27 |  Terminator  | Terminator |  |
| 2311::36 | xy_active | Outport |  |
| 2311::37 | z_active | Outport | Port=2 |
| 2311::32 | vx_body_cmd | Outport | Port=3 |
| 2311::33 | vy_body_cmd | Outport | Port=4 |
| 2311::34 | vz_ned_cmd | Outport | Port=5 |
| 2311::5 | yaw_rate_cmd | Outport | Port=6 |
| 2311::35 | yaw_active | Outport | Port=7 |
- 2311::1#out:1 → 2311::25#in:1
- 2311::28#out:1 → 2311::25#in:2
- 2311::29#out:1 → 2311::25#in:3
- 2311::30#out:1 → 2311::25#in:4
- 2311::25#out:2 → 2311::36#in:1
- 2311::25#out:3 → 2311::37#in:1
- 2311::25#out:4 → 2311::32#in:1
- 2311::25#out:5 → 2311::33#in:1
- 2311::25#out:6 → 2311::34#in:1
- 2311::25#out:7 → 2311::5#in:1
- 2311::25#out:8 → 2311::35#in:1
- 2311::26#out:1 → 2311::27#in:1
- 2311::25#out:1 → 2311::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function4
`simulink/systems/system_2313.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2313::1 | vx_body_cmd | Inport |  |
| 2313::28 | vy_body_cmd | Inport | Port=2 |
| 2313::29 | vz_ned_cmd | Inport | Port=3 |
| 2313::30 | euler_rad | Inport | Port=4 |
| 2313::26 |  Demux  | Demux |  |
| 2313::25 |  SFunction  | S-Function |  |
| 2313::27 |  Terminator  | Terminator |  |
| 2313::5 | vel_cmd_ned | Outport |  |
- 2313::1#out:1 → 2313::25#in:1
- 2313::28#out:1 → 2313::25#in:2
- 2313::29#out:1 → 2313::25#in:3
- 2313::30#out:1 → 2313::25#in:4
- 2313::25#out:2 → 2313::5#in:1
- 2313::26#out:1 → 2313::27#in:1
- 2313::25#out:1 → 2313::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function5
`simulink/systems/system_2314.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2314::28 | yaw_rate_cmd | Inport |  |
| 2314::29 | yaw_active | Inport | Port=2 |
| 2314::30 | simulation_time_s | Inport | Port=3 |
| 2314::1 | euler_rad | Inport | Port=4 |
| 2314::31 | flight_mode | Inport | Port=5 |
| 2314::32 | forward_transition_phase | Inport | Port=6 |
| 2314::33 | back_transition_phase | Inport | Port=7 |
| 2314::36 | active_source | Inport | Port=8 |
| 2314::26 |  Demux  | Demux |  |
| 2314::25 |  SFunction  | S-Function |  |
| 2314::27 |  Terminator  | Terminator |  |
| 2314::5 | yaw_sp | Outport |  |
- 2314::28#out:1 → 2314::25#in:1
- 2314::29#out:1 → 2314::25#in:2
- 2314::30#out:1 → 2314::25#in:3
- 2314::1#out:1 → 2314::25#in:4
- 2314::31#out:1 → 2314::25#in:5
- 2314::32#out:1 → 2314::25#in:6
- 2314::33#out:1 → 2314::25#in:7
- 2314::36#out:1 → 2314::25#in:8
- 2314::25#out:2 → 2314::5#in:1
- 2314::26#out:1 → 2314::27#in:1
- 2314::25#out:1 → 2314::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function6
`simulink/systems/system_2322.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2322::35 | active_source | Inport |  |
| 2322::1 | pos_current_ned | Inport | Port=2 |
| 2322::30 | flight_mode | Inport | Port=3 |
| 2322::31 | forward_transition_phase | Inport | Port=4 |
| 2322::32 | back_transition_phase | Inport | Port=5 |
| 2322::28 | xy_active | Inport | Port=6 |
| 2322::29 | z_active | Inport | Port=7 |
| 2322::26 |  Demux  | Demux |  |
| 2322::25 |  SFunction  | S-Function |  |
| 2322::27 |  Terminator  | Terminator |  |
| 2322::5 | pos_hold_sp_ned | Outport |  |
| 2322::33 | xy_use_vel_cmd | Outport | Port=2 |
| 2322::34 | z_use_vel_cmd | Outport | Port=3 |
- 2322::35#out:1 → 2322::25#in:1
- 2322::1#out:1 → 2322::25#in:2
- 2322::30#out:1 → 2322::25#in:3
- 2322::31#out:1 → 2322::25#in:4
- 2322::32#out:1 → 2322::25#in:5
- 2322::28#out:1 → 2322::25#in:6
- 2322::29#out:1 → 2322::25#in:7
- 2322::25#out:2 → 2322::5#in:1
- 2322::25#out:3 → 2322::33#in:1
- 2322::25#out:4 → 2322::34#in:1
- 2322::26#out:1 → 2322::27#in:1
- 2322::25#out:1 → 2322::26#in:1
### main/VTOL Command Source Manager/Manual Controller/MATLAB Function8
`simulink/systems/system_2385.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2385::37 | active_source | Inport |  |
| 2385::38 | va_handover_ref_mps | Inport | Port=2 |
| 2385::39 | pos_current_ned | Inport | Port=3 |
| 2385::40 | simulation_time_s | Inport | Port=4 |
| 2385::41 | flight_mode | Inport | Port=5 |
| 2385::42 | forward_transition_phase | Inport | Port=6 |
| 2385::43 | back_transition_phase | Inport | Port=7 |
| 2385::44 | axis_yaw_raw | Inport | Port=8 |
| 2385::45 | axis_z | Inport | Port=9 |
| 2385::46 | axis_lat | Inport | Port=10 |
| 2385::47 | axis_fwd | Inport | Port=11 |
| 2385::26 |  Demux  | Demux |  |
| 2385::25 |  SFunction  | S-Function |  |
| 2385::27 |  Terminator  | Terminator |  |
| 2385::5 | FWCommand | Outport |  |
- 2385::37#out:1 → 2385::25#in:1
- 2385::38#out:1 → 2385::25#in:2
- 2385::39#out:1 → 2385::25#in:3
- 2385::40#out:1 → 2385::25#in:4
- 2385::41#out:1 → 2385::25#in:5
- 2385::42#out:1 → 2385::25#in:6
- 2385::43#out:1 → 2385::25#in:7
- 2385::44#out:1 → 2385::25#in:8
- 2385::45#out:1 → 2385::25#in:9
- 2385::46#out:1 → 2385::25#in:10
- 2385::47#out:1 → 2385::25#in:11
- 2385::25#out:2 → 2385::5#in:1
- 2385::26#out:1 → 2385::27#in:1
- 2385::25#out:1 → 2385::26#in:1
### main/VTOL Command Source Manager/Mission Computer Command Interface
`simulink/systems/system_2421.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2447 | flight_mode | Inport |  |
| 2448 | active_source | Inport | Port=2 |
| 2427 | Bus<br>Creator | BusCreator | Inputs=2 |
| 2441 | Bus<br>Selector | BusSelector | OutputSignals=data,data_SL_Info.ReceivedLength,data_SL_Info.CurrentLength |
| 2438 | Constant | Constant | Value=false; OutDataTypeStr=boolean |
| 2439 | Constant1 | Constant | Value=false; OutDataTypeStr=boolean |
| 2442 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2458 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 2495 | MATLAB Function2 | SubSystem | SFBlockType=MATLAB Function |
| 2457 | MCVirtualBus | SignalConversion |  |
| 2440 | Mission Command Receiver | Reference | SourceBlock=ros2lib/Subscribe |
| 2446 | MissionSetpointAdapter | SubSystem | SFBlockType=MATLAB Function |
| 2425 | Out Bus Element | Outport |  |
| 2424 | Out Bus Element1 | Outport | Port=2 |
| 2426 | Out Bus Element4 | Outport | Port=3 |
| 2428 | use_vel_cmd | Outport | Port=4 |
- 2427#out:1 → 2428#in:1
- 2438#out:1 → 2427#in:1
- 2439#out:1 → 2427#in:2
- 2446#out:2 → 2426#in:1
- 2495#out:1 → 2425#in:1
- 2441#out:3 → 2442#in:4
- 2440#out:1 → 2442#in:1
- 2441#out:2 → 2442#in:3
- 2441#out:1 → 2442#in:2
- 2440#out:2 → 2441#in:1
- 2446#out:1 → 2457#in:1
- 2447#out:1 → 2495#in:4, 2446#in:4
- 2448#out:1 → 2495#in:5, 2446#in:5
- 2457#out:1 → 2424#in:1
- 2442#out:1 → 2495#in:1, 2446#in:1
- 2442#out:2 → 2458#in:1, 2495#in:2, 2446#in:2
- 2458#out:1 → 2495#in:3, 2446#in:3
### main/VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function
`simulink/systems/system_2442.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2442::1 | is_new | Inport |  |
| 2442::28 | data | Inport | Port=2 |
| 2442::29 | received_length | Inport | Port=3 |
| 2442::32 | current_length | Inport | Port=4 |
| 2442::26 |  Demux  | Demux |  |
| 2442::25 |  SFunction  | S-Function |  |
| 2442::27 |  Terminator  | Terminator |  |
| 2442::5 | cmd | Outport |  |
| 2442::30 | frame_ok | Outport | Port=2 |
- 2442::1#out:1 → 2442::25#in:1
- 2442::28#out:1 → 2442::25#in:2
- 2442::29#out:1 → 2442::25#in:3
- 2442::32#out:1 → 2442::25#in:4
- 2442::25#out:2 → 2442::5#in:1
- 2442::25#out:3 → 2442::30#in:1
- 2442::26#out:1 → 2442::27#in:1
- 2442::25#out:1 → 2442::26#in:1
### main/VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function1
`simulink/systems/system_2458.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2458::1 | frame_ok | Inport |  |
| 2458::26 |  Demux  | Demux |  |
| 2458::25 |  SFunction  | S-Function |  |
| 2458::27 |  Terminator  | Terminator |  |
| 2458::5 | recent | Outport |  |
- 2458::1#out:1 → 2458::25#in:1
- 2458::25#out:2 → 2458::5#in:1
- 2458::26#out:1 → 2458::27#in:1
- 2458::25#out:1 → 2458::26#in:1
### main/VTOL Command Source Manager/Mission Computer Command Interface/MATLAB Function2
`simulink/systems/system_2495.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2495::1 | cmd | Inport |  |
| 2495::28 | frame_ok | Inport | Port=2 |
| 2495::29 | recent | Inport | Port=3 |
| 2495::30 | flight_mode | Inport | Port=4 |
| 2495::31 | active_source | Inport | Port=5 |
| 2495::26 |  Demux  | Demux |  |
| 2495::25 |  SFunction  | S-Function |  |
| 2495::27 |  Terminator  | Terminator |  |
| 2495::5 | mode_cmd | Outport |  |
- 2495::1#out:1 → 2495::25#in:1
- 2495::28#out:1 → 2495::25#in:2
- 2495::29#out:1 → 2495::25#in:3
- 2495::30#out:1 → 2495::25#in:4
- 2495::31#out:1 → 2495::25#in:5
- 2495::25#out:2 → 2495::5#in:1
- 2495::26#out:1 → 2495::27#in:1
- 2495::25#out:1 → 2495::26#in:1
### main/VTOL Command Source Manager/Mission Computer Command Interface/MissionSetpointAdapter
`simulink/systems/system_2446.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2446::1 | cmd | Inport |  |
| 2446::28 | frame_ok | Inport | Port=2 |
| 2446::29 | recent | Inport | Port=3 |
| 2446::30 | flight_mode | Inport | Port=4 |
| 2446::31 | active_source | Inport | Port=5 |
| 2446::26 |  Demux  | Demux |  |
| 2446::25 |  SFunction  | S-Function |  |
| 2446::27 |  Terminator  | Terminator |  |
| 2446::5 | mc | Outport |  |
| 2446::36 | fw | Outport | Port=2 |
- 2446::1#out:1 → 2446::25#in:1
- 2446::28#out:1 → 2446::25#in:2
- 2446::29#out:1 → 2446::25#in:3
- 2446::30#out:1 → 2446::25#in:4
- 2446::31#out:1 → 2446::25#in:5
- 2446::25#out:2 → 2446::5#in:1
- 2446::25#out:3 → 2446::36#in:1
- 2446::26#out:1 → 2446::27#in:1
- 2446::25#out:1 → 2446::26#in:1
### main/VTOL Flight Mode Manager
`simulink/systems/system_1702.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 1702::114 | VTOLModeCommand | Inport |  |
| 1702::115 | VTOLModeGuard | Inport | Port=2 |
| 1702::116 | VTOLTransitionStatus | Inport | Port=3 |
| 1702::110 |  Demux  | Demux |  |
| 1702::109 |  SFunction  | S-Function |  |
| 1702::111 |  Terminator  | Terminator |  |
| 1702::113 | flight_mode | Outport |  |
- 1702::114#out:1 → 1702::109#in:1
- 1702::115#out:1 → 1702::109#in:2
- 1702::116#out:1 → 1702::109#in:3
- 1702::109#out:2 → 1702::113#in:1
- 1702::110#out:1 → 1702::111#in:1
- 1702::109#out:1 → 1702::110#in:1
### main/Vehicle State & Telemetry Interface
`simulink/systems/system_2196.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2238 | In Bus Element3 | Inport |  |
| 2245 | In Bus Element12 | Inport |  |
| 2204 | In Bus Element | Inport |  |
| 2224 | In Bus Element5 | Inport |  |
| 2260 | In Bus Element18 | Inport |  |
| 2246 | In Bus Element13 | Inport |  |
| 2247 | In Bus Element14 | Inport |  |
| 2248 | In Bus Element15 | Inport |  |
| 2205 | In Bus Element1 | Inport |  |
| 2206 | In Bus Element2 | Inport |  |
| 2262 | In Bus Element20 | Inport |  |
| 2226 | In Bus Element7 | Inport |  |
| 2263 | In Bus Element21 | Inport |  |
| 2225 | In Bus Element6 | Inport |  |
| 2259 | In Bus Element17 | Inport |  |
| 2258 | In Bus Element16 | Inport |  |
| 2256 | In Bus Element23 | Inport |  |
| 2222 | In Bus Element4 | Inport |  |
| 2261 | In Bus Element19 | Inport |  |
| 2230 | flight_mode | Inport | Port=2 |
| 2282 | transition_phase | Inport | Port=3 |
| 2228 | In Bus Element9 | Inport | Port=4 |
| 2264 | In Bus Element22 | Inport | Port=4 |
| 2265 | In Bus Element24 | Inport | Port=4 |
| 2268 | In Bus Element27 | Inport | Port=4 |
| 2267 | In Bus Element26 | Inport | Port=4 |
| 2227 | In Bus Element8 | Inport | Port=4 |
| 2266 | In Bus Element25 | Inport | Port=4 |
| 2207 | Blank Message1 | Reference | SourceBlock=ros2lib/Blank Message |
| 2217 | Blank Message2 | Reference | SourceBlock=ros2lib/Blank Message |
| 2233 | Blank Message3 | Reference | SourceBlock=ros2lib/Blank Message |
| 2271 | Blank Message4 | Reference | SourceBlock=ros2lib/Blank Message |
| 2208 | Bus<br>Assignment1 | BusAssignment |  |
| 2218 | Bus<br>Assignment2 | BusAssignment |  |
| 2234 | Bus<br>Assignment3 | BusAssignment |  |
| 2272 | Bus<br>Assignment4 | BusAssignment |  |
| 2283 | Bus<br>Selector | BusSelector | OutputSignals=forward_transition_phase,back_transition_phase |
| 2236 | Constant | Constant | Value=uint32(12) |
| 2273 | Constant1 | Constant | Value=uint32(27) |
| 2210 | Demux | Demux |  |
| 2212 | Demux1 | Demux |  |
| 2219 | Demux2 | Demux |  |
| 2270 | From | From | GotoTag=flight_mode |
| 2269 | Goto | Goto | GotoTag=flight_mode |
| 2231 | MATLAB Function | SubSystem | SFBlockType=MATLAB Function |
| 2276 | MATLAB Function1 | SubSystem | SFBlockType=MATLAB Function |
| 2199 | Publish | Reference | SourceBlock=ros2lib/Publish |
| 2200 | Publish1 | Reference | SourceBlock=ros2lib/Publish |
| 2201 | Publish2 | Reference | SourceBlock=ros2lib/Publish |
| 2203 | Publish3 | Reference | SourceBlock=ros2lib/Publish |
| 2213 | Selector | Selector |  |
| 2209 | Zero-Order<br>Hold | ZeroOrderHold | SampleTime=0.033 |
| 2211 | Zero-Order<br>Hold1 | ZeroOrderHold | SampleTime=0.033 |
| 2216 | Zero-Order<br>Hold2 | ZeroOrderHold | SampleTime=0.033 |
| 2232 | Zero-Order<br>Hold3 | ZeroOrderHold | SampleTime=0.02 |
| 2275 | Zero-Order<br>Hold4 | ZeroOrderHold | SampleTime=0.05 |
- 2207#out:1 → 2208#in:1
- 2208#out:1 → 2199#in:1
- 2204#out:1 → 2209#in:1
- 2210#out:3 → 2208#in:4
- 2210#out:2 → 2208#in:3
- 2210#out:1 → 2208#in:2
- 2209#out:1 → 2210#in:1
- 2205#out:1 → 2211#in:1
- 2212#out:1 → 2208#in:5
- 2212#out:2 → 2208#in:6
- 2212#out:3 → 2208#in:7
- 2212#out:4 → 2208#in:8
- 2213#out:1 → 2212#in:1
- 2211#out:1 → 2213#in:1
- 2206#out:1 → 2216#in:1
- 2218#out:1 → 2200#in:1
- 2217#out:1 → 2218#in:1
- 2219#out:1 → 2218#in:2
- 2219#out:2 → 2218#in:3
- 2219#out:3 → 2218#in:4
- 2216#out:1 → 2219#in:1
- 2238#out:1 → 2231#in:1
- 2222#out:1 → 2231#in:2
- 2224#out:1 → 2231#in:3
- 2225#out:1 → 2231#in:4
- 2226#out:1 → 2231#in:5
- 2227#out:1 → 2231#in:6
- 2228#out:1 → 2231#in:7
- 2230#out:1 → 2269#in:1, 2231#in:8
- 2231#out:1 → 2232#in:1
- 2234#out:1 → 2201#in:1
- 2233#out:1 → 2234#in:1
- 2232#out:1 → 2234#in:2
- 2236#out:1 → 2234#in:3
- 2271#out:1 → 2272#in:1
- 2275#out:1 → 2272#in:2
- 2272#out:1 → 2203#in:1
- 2273#out:1 → 2272#in:3
- 2267#out:1 → 2276#in:15
- 2266#out:1 → 2276#in:14
- 2265#out:1 → 2276#in:13
- 2264#out:1 → 2276#in:12
- 2258#out:1 → 2276#in:11
- 2256#out:1 → 2276#in:10
- 2263#out:1 → 2276#in:9
- 2262#out:1 → 2276#in:8
- 2259#out:1 → 2276#in:7
- 2247#out:1 → 2276#in:6
- 2246#out:1 → 2276#in:5
- 2248#out:1 → 2276#in:4
- 2261#out:1 → 2276#in:3
- 2260#out:1 → 2276#in:2
- 2245#out:1 → 2276#in:1
- 2268#out:1 → 2276#in:16
- 2270#out:1 → 2276#in:17
- 2276#out:1 → 2275#in:1
- 2282#out:1 → 2283#in:1
- 2283#out:1 → 2276#in:18
- 2283#out:2 → 2276#in:19
### main/Vehicle State & Telemetry Interface/MATLAB Function
`simulink/systems/system_2231.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2231::30 | simulation_time_s | Inport |  |
| 2231::31 | LLA | Inport | Port=2 |
| 2231::32 | Xe | Inport | Port=3 |
| 2231::33 | Va_mps | Inport | Port=4 |
| 2231::34 | heading_deg_360 | Inport | Port=5 |
| 2231::35 | pack_voltage_v | Inport | Port=6 |
| 2231::36 | soc_pack | Inport | Port=7 |
| 2231::1 | flight_mode | Inport | Port=8 |
| 2231::26 |  Demux  | Demux |  |
| 2231::25 |  SFunction  | S-Function |  |
| 2231::27 |  Terminator  | Terminator |  |
| 2231::5 | data128 | Outport |  |
- 2231::30#out:1 → 2231::25#in:1
- 2231::31#out:1 → 2231::25#in:2
- 2231::32#out:1 → 2231::25#in:3
- 2231::33#out:1 → 2231::25#in:4
- 2231::34#out:1 → 2231::25#in:5
- 2231::35#out:1 → 2231::25#in:6
- 2231::36#out:1 → 2231::25#in:7
- 2231::1#out:1 → 2231::25#in:8
- 2231::25#out:2 → 2231::5#in:1
- 2231::26#out:1 → 2231::27#in:1
- 2231::25#out:1 → 2231::26#in:1
### main/Vehicle State & Telemetry Interface/MATLAB Function1
`simulink/systems/system_2276.xml`

| SID | Block | Type | 계산/형식 속성 |
|---|---|---|---|
| 2276::1 | simulation_time_s | Inport |  |
| 2276::28 | Xe | Inport | Port=2 |
| 2276::29 | LLA | Inport | Port=3 |
| 2276::30 | Ve | Inport | Port=4 |
| 2276::31 | ground_speed_mps | Inport | Port=5 |
| 2276::32 | course_rad | Inport | Port=6 |
| 2276::33 | Va_mps | Inport | Port=7 |
| 2276::34 | euler_rad | Inport | Port=8 |
| 2276::35 | heading_deg_360 | Inport | Port=9 |
| 2276::36 | tilt_angle_fl_deg | Inport | Port=10 |
| 2276::37 | tilt_angle_fr_deg | Inport | Port=11 |
| 2276::38 | soc_pack | Inport | Port=12 |
| 2276::39 | soc_operational | Inport | Port=13 |
| 2276::40 | pack_voltage_v | Inport | Port=14 |
| 2276::41 | pack_current_a | Inport | Port=15 |
| 2276::42 | low_batt | Inport | Port=16 |
| 2276::43 | flight_mode | Inport | Port=17 |
| 2276::44 | forward_transition_phase | Inport | Port=18 |
| 2276::45 | back_transition_phase | Inport | Port=19 |
| 2276::26 |  Demux  | Demux |  |
| 2276::25 |  SFunction  | S-Function |  |
| 2276::27 |  Terminator  | Terminator |  |
| 2276::5 | data128 | Outport |  |
- 2276::1#out:1 → 2276::25#in:1
- 2276::28#out:1 → 2276::25#in:2
- 2276::29#out:1 → 2276::25#in:3
- 2276::30#out:1 → 2276::25#in:4
- 2276::31#out:1 → 2276::25#in:5
- 2276::32#out:1 → 2276::25#in:6
- 2276::33#out:1 → 2276::25#in:7
- 2276::34#out:1 → 2276::25#in:8
- 2276::35#out:1 → 2276::25#in:9
- 2276::36#out:1 → 2276::25#in:10
- 2276::37#out:1 → 2276::25#in:11
- 2276::38#out:1 → 2276::25#in:12
- 2276::39#out:1 → 2276::25#in:13
- 2276::40#out:1 → 2276::25#in:14
- 2276::41#out:1 → 2276::25#in:15
- 2276::42#out:1 → 2276::25#in:16
- 2276::43#out:1 → 2276::25#in:17
- 2276::44#out:1 → 2276::25#in:18
- 2276::45#out:1 → 2276::25#in:19
- 2276::25#out:2 → 2276::5#in:1
- 2276::26#out:1 → 2276::27#in:1
- 2276::25#out:1 → 2276::26#in:1
## Data Dictionary 정적 항목

원본 ZIP member `data/chunk0.xml`. 파라미터 수치와 단위는 선언 및 사용 블록을 함께 확인한다.

### Dictionary: ActuatorCommandBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| ActuatorCommandBus.Simulink.Bus.Alignment | double |  | -1.0 |
| ActuatorCommandBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad/s |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | motor_speed_rad_s |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 4.0 1.0 |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | tilt_angle_rad |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 2.0 1.0 |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | surface_angle_rad |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| ActuatorCommandBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: AntiWindupFeedbackBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| AntiWindupFeedbackBus.Simulink.Bus.Alignment | double |  | -1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s^2 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | e_aw |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | sat_xy_flag |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | sat_z_flag |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AntiWindupFeedbackBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| AntiWindupFeedbackBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: AttRateFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| AttRateFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| AttRateFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | FF_enable |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | I_enable |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | I_reset |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | diff_reset |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| AttRateFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| AttRateFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: EstimatedStatesBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| EstimatedStatesBus.Simulink.Bus.Alignment | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | s |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Simulation_time |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Xe |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | GND_Speed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Course |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Ve |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 3.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | IMU_flag |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad/s |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | pqr |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 1.0 3.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Quaternion |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 4.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | euler |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | DCMbe |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 3.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | ypr |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Heading |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: HeadingBus |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Vb |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 3.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | Pa |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | diff_pressure_pa |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | kg/m^3 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | air_density |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Va |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | servo_angle |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: ServoAngleBus |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | LLA |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| EstimatedStatesBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| EstimatedStatesBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: FWAttitudeFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| FWAttitudeFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | I_enable |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | I_reset |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | d_filter_reset |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWAttitudeFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWAttitudeFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: FWCommandBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| FWCommandBus.Simulink.Bus.Alignment | double |  | -1.0 |
| FWCommandBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | l1_dist_m |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | l1_eta_rad |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | altitude_sp_m |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | airspeed_sp_mps |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWCommandBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: FWControllerFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| FWControllerFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| FWControllerFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | AttRate |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: AttRateFlagsBus |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Attitude |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: FWAttitudeFlagsBus |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Va |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: IControlFlagsBus |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | ClimbRate |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: IControlFlagsBus |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| FWControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| FWControllerFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: HeadingBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| HeadingBus.Simulink.Bus.Alignment | double |  | -1.0 |
| HeadingBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Description | char |  | Tilt-compensated corrected magnetic heading in degrees, normalized to [-180,180) |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | heading_deg_180 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | heading_deg_360 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | heading_rad |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mx_h |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | my_h |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mag_norm |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| HeadingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| HeadingBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: IControlFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| IControlFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| IControlFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | I_enable |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | I_reset |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| IControlFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| IControlFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: MCAccelGateBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| MCAccelGateBus.Simulink.Bus.Alignment | double |  | -1.0 |
| MCAccelGateBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_accel_enable |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | xy_accel_enable |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | z_accel_enable |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCAccelGateBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCAccelGateBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: MCCommandBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| MCCommandBus.Simulink.Bus.Alignment | double |  | -1.0 |
| MCCommandBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | yaw_sp |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | pos_sp_ned |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | vel_cmd_ned |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 3.0 1.0 |
| MCCommandBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: MCControllerFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| MCControllerFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| MCControllerFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | AccelGate |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: MCAccelGateBus |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | AttRate |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: AttRateFlagsBus |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Velocity |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: MCVelocityFlagsBus |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Position |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: MCPositionFlagsBus |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCControllerFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: MCPositionFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| MCPositionFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| MCPositionFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | xy_use_vel_cmd |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | z_use_vel_cmd |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | FF_enable |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | FF_SP_reset |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCPositionFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCPositionFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: MCVelocityFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| MCVelocityFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | FF_enable |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | diff_reset |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | diff_sp_reset |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | X_I_enable |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | X_I_reset |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Y_I_enable |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Y_I_reset |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Z_I_enable |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Z_I_reset |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| MCVelocityFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| MCVelocityFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: ServoAngleBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| ServoAngleBus.Simulink.Bus.Alignment | double |  | -1.0 |
| ServoAngleBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | tiltAngle_FR |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | tiltAngle_FL |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | surfaceAngle_L_elevon |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | surfaceAngle_R_elevon |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | deg |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | surfaceAngle_elevator |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ServoAngleBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ServoAngleBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLModeCommandBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLModeCommandBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | engine_start_cmd |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | engine_stop_cmd |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | flight_start_cmd |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | flight_stop_cmd |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mode_to_fw_cmd |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mode_to_mc_cmd |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeCommandBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeCommandBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLModeGuardBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLModeGuardBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLModeGuardBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | system_ready |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_idle_entry_ready |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_transition_entry_ready |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_transition_entry_ready |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLModeGuardBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLModeGuardBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionResetBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionResetBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionResetBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_entry_guard_reset |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_transition_reset |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_entry_guard_reset |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_transition_reset |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionResetBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionResetBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: actuator_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| actuator_param.Element0.limit.Element0.motor_max | double |  | 1500.0 |
| actuator_param.Element0.limit.Element0.tilt_max_rad | double |  | 1.5707963267948966 |
| actuator_param.Element0.limit.Element0.surface_max_rad | double |  | 0.78539816339744828 |
| actuator_param.Element0.limit.Element0.motor_min | double |  | 0.0 |
| actuator_param.Element0.limit.Element0.tilt_min_rad | double |  | 0.0 |
| actuator_param.Element0.limit.Element0.surface_min_rad | double |  | -0.78539816339744828 |
| actuator_param.Element0.motor_constant | double |  | 2.0E-5 |
| actuator_param.Element0.moment_constant | double |  | 0.06 |
| actuator_param.Element0.sample_time.Element0.tilt_s | double |  | 0.01 |
| actuator_param.Element0.sample_time.Element0.motor_s | double |  | 0.01 |
| actuator_param.Element0.sample_time.Element0.surface_s | double |  | 0.01 |
### Dictionary: estimator_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| estimator_param.Element0.sample_time.Element0.clock_s | double |  | 0.004 |
| estimator_param.Element0.sample_time.Element0.imu_s | double |  | 0.004 |
| estimator_param.Element0.sample_time.Element0.joint_states_s | double |  | 0.004 |
| estimator_param.Element0.sample_time.Element0.odometry_s | double |  | 0.01 |
| estimator_param.Element0.sample_time.Element0.navsat_s | double |  | 0.033 |
| estimator_param.Element0.sample_time.Element0.air_pressure_s | double |  | 0.02 |
| estimator_param.Element0.sample_time.Element0.diff_pressure_s | double |  | 0.02 |
| estimator_param.Element0.sample_time.Element0.temperature_s | double |  | 0.02 |
| estimator_param.Element0.sample_time.Element0.magnetometer_s | double |  | 0.01 |
| estimator_param.Element0.transform.Element0.flu_to_frd | double | 3*3 | 1.0 0.0 0.0 0.0 -1.0 0.0 0.0 0.0 -1.0 |
| estimator_param.Element0.transform.Element0.enu_to_ned | double | 3*3 | 0.0 1.0 0.0 1.0 0.0 0.0 0.0 0.0 -1.0 |
| estimator_param.Element0.timing.Element0.odometry_activation_time_s | double |  | 0.2 |
| estimator_param.Element0.filter.Element0.alpha | double |  | 0.1667 |
| estimator_param.Element0.limit.Element0.min_temperature_k | double |  | 200.0 |
| estimator_param.Element0.limit.Element0.min_air_density | double |  | 0.1 |
### Dictionary: vehicle_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| vehicle_param.Element0.gravity_mps2 | double |  | 9.81 |
| vehicle_param.Element0.mass_kg | double |  | 5.135 |
### Dictionary: VTOLFlightMode

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Name | char |  | EngineOff |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Value | char |  | 0 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Description | char |  | Engine off state |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Name | char |  | Idle |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Value | char |  | 1 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Description | char |  | Engine idle state |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Name | char |  | MCMode |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Value | char |  | 2 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Description | char |  | Multicopter flight mode |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Name | char |  | FWTransition |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Value | char |  | 3 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Description | char |  | MC to fixed-wing transition |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Name | char |  | FWMode |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Value | char |  | 4 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Description | char |  | Fixed-wing flight mode |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element5.Name | char |  | MCTransition |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element5.Value | char |  | 5 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element5.Description | char |  | Fixed-wing to MC transition |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.Description | char |  | Top-level VTOL flight mode |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.DataScope | char |  | Auto |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.DefaultValue | char |  | EngineOff |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.StorageType | char |  | uint8 |
| VTOLFlightMode.Simulink.data.dictionary.EnumTypeDefinition.AddClassNameToEnumNames | logical |  | 0 |
### Dictionary: ForwardTransitionPhase

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Name | char |  | Idle |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Value | char |  | 0 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Description | char |  | Forward transition idle state |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Name | char |  | AccelHold |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Value | char |  | 1 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Description | char |  | Forward transition acceleration hold phase |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Name | char |  | TiltSweep |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Value | char |  | 2 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Description | char |  | Forward transition tilt sweep phase |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Name | char |  | AbortReturn |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Value | char |  | 3 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Description | char |  | Forward transition abort return to MC phase |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Name | char |  | Complete |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Value | char |  | 4 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Description | char |  | Forward transition normal completion state |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element5.Name | char |  | AbortComplete |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element5.Value | char |  | 5 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element5.Description | char |  | Forward transition abort-return completion state |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Description | char |  | Internal phase of the forward MC-to-FW transition manager |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.DataScope | char |  | Auto |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.DefaultValue | char |  | Idle |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.StorageType | char |  | uint8 |
| ForwardTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.AddClassNameToEnumNames | logical |  | 0 |
### Dictionary: BackTransitionPhase

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Name | char |  | Idle |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Value | char |  | 0 |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Description | char |  | Back transition idle state |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Name | char |  | DecelHold |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Value | char |  | 1 |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Description | char |  | Back transition deceleration hold phase |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Name | char |  | TiltSweep |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Value | char |  | 2 |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element2.Description | char |  | Back transition tilt sweep phase |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Name | char |  | MotorBlend |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Value | char |  | 3 |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element3.Description | char |  | Back transition MC motor blend phase |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Name | char |  | Complete |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Value | char |  | 4 |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element4.Description | char |  | Back transition complete state |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.Description | char |  | Internal phase of the FW-to-MC back transition manager |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.DataScope | char |  | Auto |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.DefaultValue | char |  | Idle |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.StorageType | char |  | uint8 |
| BackTransitionPhase.Simulink.data.dictionary.EnumTypeDefinition.AddClassNameToEnumNames | logical |  | 0 |
### Dictionary: VTOLTransitionTiltPolicyBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | rad |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | candidate_rad |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionTiltPolicyBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionAirspeedPolicyBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | override_enable |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | m/s |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | setpoint_mps |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionAirspeedPolicyBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionSurfacePolicyBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_enable |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionSurfacePolicyBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionControllerPolicyBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_enable |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_enable |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_accel_xy_enable |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_accel_z_enable |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionControllerPolicyBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionMotorPolicyBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | front_mc_weight |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | front_fw_weight |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | rear_mc_weight |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionMotorPolicyBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionPolicyBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionPolicyBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | tilt |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionTiltPolicyBus |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | airspeed |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionAirspeedPolicyBus |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | surface |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionSurfacePolicyBus |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | controller |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionControllerPolicyBus |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | motor |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionMotorPolicyBus |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionPolicyBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionPolicyBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: TransitionControlBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| TransitionControlBus.Simulink.Bus.Alignment | double |  | -1.0 |
| TransitionControlBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | ControllerPolicy |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionControllerPolicyBus |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | AirspeedPolicy |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionAirspeedPolicyBus |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| TransitionControlBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| TransitionControlBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: ActuatorMixingBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| ActuatorMixingBus.Simulink.Bus.Alignment | double |  | -1.0 |
| ActuatorMixingBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | flightMode |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Enum: VTOLFlightMode |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | MotorPolicy |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionMotorPolicyBus |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | SurfacePolicy |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionSurfacePolicyBus |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | TiltPolicy |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: VTOLTransitionTiltPolicyBus |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ActuatorMixingBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ActuatorMixingBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: ControllerFlagsBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| ControllerFlagsBus.Simulink.Bus.Alignment | double |  | -1.0 |
| ControllerFlagsBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | MC |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: MCControllerFlagsBus |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | FW |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: FWControllerFlagsBus |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| ControllerFlagsBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| ControllerFlagsBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: battery_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| battery_param.Element0.cell.Element0.nominal_voltage_v | double |  | 4.2 |
| battery_param.Element0.cell.Element0.minimum_voltage_v | double |  | 3.0 |
| battery_param.Element0.cell.Element0.internal_resistance_ohm | double |  | 0.001 |
| battery_param.Element0.cell.Element0.capacity_ah | double |  | 10.0 |
| battery_param.Element0.cell.Element0.voltage_v1_v | double |  | 3.7 |
| battery_param.Element0.cell.Element0.charge_ah1_ah | double |  | 5.0 |
| battery_param.Element0.cell.Element0.initial_charge_ah | double |  | 10.0 |
| battery_param.Element0.pack.Element0.series_cell_count | double |  | 12.0 |
| battery_param.Element0.load_model.Element0.motor_efficiency | double |  | 0.8 |
| battery_param.Element0.load_model.Element0.esc_efficiency | double |  | 0.97 |
| battery_param.Element0.soc.Element0.reserve_ratio | double |  | 0.2 |
### Dictionary: BatterySOCBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| BatterySOCBus.Simulink.Bus.Alignment | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | cells |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double | 1*2 | 12.0 1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | pack |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | dod_pack |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | operational |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | dod_operational |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | low_cell_idx |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | uint8 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | low_batt |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatterySOCBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatterySOCBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: BatteryStatusBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| BatteryStatusBus.Simulink.Bus.Alignment | double |  | -1.0 |
| BatteryStatusBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | SOC |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: BatterySOCBus |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | Electrical |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | Bus: BatteryElectricalBus |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatteryStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatteryStatusBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: BatteryElectricalBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| BatteryElectricalBus.Simulink.Bus.Alignment | double |  | -1.0 |
| BatteryElectricalBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | A |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | pack_current_a |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | load_current_a |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DocUnits | char |  | V |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | pack_voltage_v |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | double |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| BatteryElectricalBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| BatteryElectricalBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLTransitionStatusBus

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLTransitionStatusBus.Simulink.Bus.Alignment | double |  | -1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.PreserveElementDimensions | logical |  | 0 |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_transition_complete |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | fw_transition_abort_complete |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DimensionsMode | char |  | Fixed |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SamplingMode | char |  | Sample based |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.SampleTime | double |  | -1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Name | char |  | mc_transition_complete |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.DataType_internal | char |  | boolean |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Complexity | char |  | real |
| VTOLTransitionStatusBus.Simulink.Bus.Elements_internal.Simulink.BusElement.Dimensions | double |  | 1.0 |
| VTOLTransitionStatusBus.Simulink.Bus.DataScope | char |  | Auto |
### Dictionary: VTOLCommandSource

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Name | char |  | Manual |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element0.Value | char |  | 0 |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Name | char |  | MissionComputer |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.Enumerals.Element1.Value | char |  | 1 |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.DataScope | char |  | Auto |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.DefaultValue | char |  | Manual |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.StorageType | char |  | uint8 |
| VTOLCommandSource.Simulink.data.dictionary.EnumTypeDefinition.AddClassNameToEnumNames | logical |  | 0 |
### Dictionary: mc_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| mc_param.Element0.control_allocation.Element0.arm_x_rear_m | double |  | 0.35681597 |
| mc_param.Element0.control_allocation.Element0.arm_x_front_m | double |  | 0.34318403 |
| mc_param.Element0.control_allocation.Element0.arm_y_m | double |  | 0.35 |
| mc_param.Element0.control_allocation.Element0.thrust_alpha | double | 1*4 | 0.2552516 0.2447484 0.2552516 0.2447484 |
| mc_param.Element0.control_allocation.Element0.idle_ratio | double |  | 0.1 |
| mc_param.Element0.control_allocation.Element0.hover_thrust_total | double |  | 50.254999999999995 |
| mc_param.Element0.attitude_control.Element0.kp.Element0.x | double |  | 2.5 |
| mc_param.Element0.attitude_control.Element0.kp.Element0.y | double |  | 2.5 |
| mc_param.Element0.attitude_control.Element0.kp.Element0.z | double |  | 1.5 |
| mc_param.Element0.attitude_control.Element0.limit.Element0.max.Element0.x | double |  | 0.5 |
| mc_param.Element0.attitude_control.Element0.limit.Element0.max.Element0.y | double |  | 0.8 |
| mc_param.Element0.attitude_control.Element0.limit.Element0.max.Element0.z | double |  | 0.5 |
| mc_param.Element0.attitude_control.Element0.limit.Element0.min.Element0.x | double |  | -0.5 |
| mc_param.Element0.attitude_control.Element0.limit.Element0.min.Element0.y | double |  | -0.8 |
| mc_param.Element0.attitude_control.Element0.limit.Element0.min.Element0.z | double |  | -0.5 |
| mc_param.Element0.sample_time.Element0.attitude_control_s | double |  | 0.004 |
| mc_param.Element0.sample_time.Element0.rate_control_s | double |  | 0.004 |
| mc_param.Element0.sample_time.Element0.velocity_control_s | double |  | 0.01 |
| mc_param.Element0.sample_time.Element0.position_control_s | double |  | 0.01 |
| mc_param.Element0.rate_control.Element0.output_limit.Element0.max.Element0.x | double |  | 3.0 |
| mc_param.Element0.rate_control.Element0.output_limit.Element0.max.Element0.y | double |  | 3.0 |
| mc_param.Element0.rate_control.Element0.output_limit.Element0.max.Element0.z | double |  | 1.0 |
| mc_param.Element0.rate_control.Element0.output_limit.Element0.min.Element0.x | double |  | -3.0 |
| mc_param.Element0.rate_control.Element0.output_limit.Element0.min.Element0.y | double |  | -3.0 |
| mc_param.Element0.rate_control.Element0.output_limit.Element0.min.Element0.z | double |  | -1.0 |
| mc_param.Element0.rate_control.Element0.integral_limit.Element0.max.Element0.x | double |  | 0.5 |
| mc_param.Element0.rate_control.Element0.integral_limit.Element0.max.Element0.y | double |  | 0.5 |
| mc_param.Element0.rate_control.Element0.integral_limit.Element0.max.Element0.z | double |  | 0.15 |
| mc_param.Element0.rate_control.Element0.integral_limit.Element0.min.Element0.x | double |  | -0.5 |
| mc_param.Element0.rate_control.Element0.integral_limit.Element0.min.Element0.y | double |  | -0.5 |
| mc_param.Element0.rate_control.Element0.integral_limit.Element0.min.Element0.z | double |  | -0.15 |
| mc_param.Element0.rate_control.Element0.antiwindup_gain | double |  | 5.0 |
| mc_param.Element0.rate_control.Element0.kp.Element0.x | double |  | 2.5 |
| mc_param.Element0.rate_control.Element0.kp.Element0.y | double |  | 2.0 |
| mc_param.Element0.rate_control.Element0.kp.Element0.z | double |  | 1.2 |
| mc_param.Element0.rate_control.Element0.ki.Element0.x | double |  | 0.6 |
| mc_param.Element0.rate_control.Element0.ki.Element0.y | double |  | 1.2 |
| mc_param.Element0.rate_control.Element0.ki.Element0.z | double |  | 0.009 |
| mc_param.Element0.rate_control.Element0.kd.Element0.x | double |  | 0.12 |
| mc_param.Element0.rate_control.Element0.kd.Element0.y | double |  | 0.1 |
| mc_param.Element0.rate_control.Element0.kd.Element0.z | double |  | 0.0 |
| mc_param.Element0.rate_control.Element0.ff.Element0.x | double |  | 0.05 |
| mc_param.Element0.rate_control.Element0.ff.Element0.y | double |  | 0.05 |
| mc_param.Element0.rate_control.Element0.ff.Element0.z | double |  | 0.0 |
| mc_param.Element0.filter.Element0.rate_alpha | double |  | 0.78 |
| mc_param.Element0.filter.Element0.velocity_alpha | double |  | 0.65 |
| mc_param.Element0.accel_to_attitude.Element0.limit.Element0.max_tilt_rad | double |  | 1.5707963267948966 |
| mc_param.Element0.accel_to_attitude.Element0.limit.Element0.min_body_z | double |  | 0.001 |
| mc_param.Element0.accel_to_attitude.Element0.thrust_limit.Element0.upper_hover_ratio | double |  | 0.7 |
| mc_param.Element0.accel_to_attitude.Element0.thrust_limit.Element0.lower_hover_ratio | double |  | 1.4 |
| mc_param.Element0.accel_to_attitude.Element0.thrust_limit.Element0.threshold_hover_ratio | double |  | 0.5 |
| mc_param.Element0.velocity_control.Element0.antiwindup_gain | double |  | 5.0 |
| mc_param.Element0.velocity_control.Element0.kp.Element0.x | double |  | 1.2 |
| mc_param.Element0.velocity_control.Element0.kp.Element0.y | double |  | 1.2 |
| mc_param.Element0.velocity_control.Element0.kp.Element0.z | double |  | 4.0 |
| mc_param.Element0.velocity_control.Element0.ki.Element0.x | double |  | 0.6 |
| mc_param.Element0.velocity_control.Element0.ki.Element0.y | double |  | 0.6 |
| mc_param.Element0.velocity_control.Element0.ki.Element0.z | double |  | 0.8 |
| mc_param.Element0.velocity_control.Element0.kd.Element0.x | double |  | 0.2 |
| mc_param.Element0.velocity_control.Element0.kd.Element0.y | double |  | 0.2 |
| mc_param.Element0.velocity_control.Element0.kd.Element0.z | double |  | 0.0 |
| mc_param.Element0.velocity_control.Element0.ff.Element0.x | double |  | 0.0 |
| mc_param.Element0.velocity_control.Element0.ff.Element0.y | double |  | 0.0 |
| mc_param.Element0.velocity_control.Element0.ff.Element0.z | double |  | 0.0 |
| mc_param.Element0.velocity_control.Element0.integral_limit.Element0.max.Element0.x | double |  | 0.5 |
| mc_param.Element0.velocity_control.Element0.integral_limit.Element0.max.Element0.y | double |  | 0.5 |
| mc_param.Element0.velocity_control.Element0.integral_limit.Element0.max.Element0.z | double |  | 0.5 |
| mc_param.Element0.velocity_control.Element0.integral_limit.Element0.min.Element0.x | double |  | -0.5 |
| mc_param.Element0.velocity_control.Element0.integral_limit.Element0.min.Element0.y | double |  | -0.5 |
| mc_param.Element0.velocity_control.Element0.integral_limit.Element0.min.Element0.z | double |  | -0.5 |
| mc_param.Element0.position_control.Element0.kp.Element0.x | double |  | 0.45 |
| mc_param.Element0.position_control.Element0.kp.Element0.y | double |  | 0.45 |
| mc_param.Element0.position_control.Element0.kp.Element0.z | double |  | 1.0 |
| mc_param.Element0.position_control.Element0.limit.Element0.max_xy_velocity_mps | double |  | 2.0 |
| mc_param.Element0.position_control.Element0.limit.Element0.max_up_velocity_mps | double |  | 1.0 |
| mc_param.Element0.position_control.Element0.limit.Element0.max_down_velocity_mps | double |  | 0.7 |
| mc_param.Element0.position_control.Element0.limit.Element0.max_z | double |  | 0.7 |
| mc_param.Element0.position_control.Element0.limit.Element0.min_z | double |  | -1.0 |
| mc_param.Element0.position_control.Element0.limit.Element0.max_xy_feedforward_velocity_mps | double |  | 1.5 |
| mc_param.Element0.motor_spool.Element0.idle_thrust_n | double | 4*1 | 1.28 1.23 1.28 1.23 |
| mc_param.Element0.motor_spool.Element0.spool_up_time_s | double |  | 2.0 |
| mc_param.Element0.motor_spool.Element0.spool_down_time_s | double |  | 2.0 |
| mc_param.Element0.manual_control.Element0.z_stick_deadband | double |  | 0.12 |
| mc_param.Element0.manual_control.Element0.z_stick_expo | double |  | 0.4 |
| mc_param.Element0.manual_control.Element0.xy_stick_deadband | double |  | 0.1 |
| mc_param.Element0.manual_control.Element0.xy_stick_expo | double |  | 0.5 |
| mc_param.Element0.manual_control.Element0.yaw_on_threshold | double |  | 0.8 |
| mc_param.Element0.manual_control.Element0.yaw_off_threshold | double |  | 0.6 |
| mc_param.Element0.manual_control.Element0.max_yaw_rate_rad_s | double |  | 0.1745 |
| mc_param.Element0.manual_control.Element0.max_xy_velocity_mps | double |  | 2.0 |
| mc_param.Element0.manual_control.Element0.max_climb_rate_mps | double |  | 1.0 |
| mc_param.Element0.manual_control.Element0.max_descent_rate_mps | double |  | 0.7 |
| mc_param.Element0.manual_control.Element0.active_epsilon | double |  | 0.001 |
| mc_param.Element0.manual_control.Element0.yaw_dt_max_s | double |  | 0.05 |
### Dictionary: system_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| system_param.Element0.mode_guard.Element0.mc_tilt_tolerance_rad | double |  | 0.034906585039886591 |
| system_param.Element0.mode_guard.Element0.stationary_speed_limit_mps | double |  | 0.2 |
| system_param.Element0.mode_guard.Element0.idle_entry_hold_time_s | double |  | 0.5 |
| system_param.Element0.mode_guard.Element0.fw_transition.Element0.vz_abs_max_mps | double |  | 0.4 |
| system_param.Element0.mode_guard.Element0.fw_transition.Element0.roll_abs_max_rad | double |  | 0.26179938779914941 |
| system_param.Element0.mode_guard.Element0.fw_transition.Element0.pitch_abs_max_rad | double |  | 0.26179938779914941 |
| system_param.Element0.mode_guard.Element0.fw_transition.Element0.tilt_avg_abs_max_rad | double |  | 0.13962634015954636 |
| system_param.Element0.mode_guard.Element0.fw_transition.Element0.tilt_diff_max_rad | double |  | 0.087266462599716474 |
| system_param.Element0.mode_guard.Element0.fw_transition.Element0.confirm_time_s | double |  | 0.25 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.airspeed_min_mps | double |  | 18.0 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.vz_abs_max_mps | double |  | 0.5 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.roll_abs_max_rad | double |  | 0.13962634015954636 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.yaw_rate_abs_max_rad_s | double |  | 0.087266462599716474 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.tilt_min_rad | double |  | 1.53588974175501 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.tilt_diff_max_rad | double |  | 0.17453292519943295 |
| system_param.Element0.mode_guard.Element0.mc_transition.Element0.confirm_time_s | double |  | 0.3 |
| system_param.Element0.transition.Element0.fw_abort.Element0.vz_descent_max_mps | double |  | 4.0 |
| system_param.Element0.transition.Element0.fw_abort.Element0.vz_climb_abs_max_mps | double |  | 6.0 |
| system_param.Element0.transition.Element0.fw_abort.Element0.roll_abs_max_rad | double |  | 0.78539816339744828 |
| system_param.Element0.transition.Element0.fw_abort.Element0.pitch_abs_max_rad | double |  | 0.87266462599716477 |
| system_param.Element0.transition.Element0.fw_abort.Element0.tilt_diff_max_rad | double |  | 0.29670597283903605 |
| system_param.Element0.transition.Element0.fw_abort.Element0.tilt_min_rad | double |  | -0.17453292519943295 |
| system_param.Element0.transition.Element0.fw_abort.Element0.tilt_max_rad | double |  | 1.8325957145940461 |
| system_param.Element0.transition.Element0.fw_abort.Element0.confirm_time_s | double |  | 0.1 |
| system_param.Element0.transition.Element0.back.Element0.decel_airspeed_target_mps | double |  | 15.0 |
| system_param.Element0.transition.Element0.back.Element0.decel_complete_airspeed_mps | double |  | 16.0 |
| system_param.Element0.transition.Element0.back.Element0.decel_tilt_target_rad | double |  | 1.5707963267948966 |
| system_param.Element0.transition.Element0.back.Element0.sweep_airspeed_target_mps | double |  | 8.0 |
| system_param.Element0.transition.Element0.back.Element0.sweep_tilt_target_rad | double |  | 0.0 |
| system_param.Element0.transition.Element0.back.Element0.tilt_slew_rate_up_rad_s | double |  | 0.3 |
| system_param.Element0.transition.Element0.back.Element0.tilt_slew_rate_down_rad_s | double |  | -0.3 |
| system_param.Element0.transition.Element0.back.Element0.motor_blend_start_tilt_rad | double |  | 0.17453292519943295 |
| system_param.Element0.transition.Element0.back.Element0.complete_tilt_max_rad | double |  | 0.034906585039886591 |
| system_param.Element0.transition.Element0.back.Element0.motor.Element0.mc_blend_start_rad | double |  | 0.17453292519943295 |
| system_param.Element0.transition.Element0.back.Element0.motor.Element0.mc_blend_complete_rad | double |  | 0.034906585039886591 |
| system_param.Element0.transition.Element0.fw.Element0.accel_hold_tilt_target_rad | double |  | 0.3490658503988659 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_airspeed_min_mps | double |  | 14.0 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_tilt_tolerance_rad | double |  | 0.069813170079773182 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_tilt_diff_max_rad | double |  | 0.10471975511965977 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_vz_descent_max_mps | double |  | 2.0 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_vz_climb_abs_max_mps | double |  | 3.0 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_altitude_loss_max_m | double |  | 6.0 |
| system_param.Element0.transition.Element0.fw.Element0.sweep_ready_confirm_time_s | double |  | 0.5 |
| system_param.Element0.transition.Element0.fw.Element0.complete_tilt_min_rad | double |  | 1.53588974175501 |
| system_param.Element0.transition.Element0.fw.Element0.complete_tilt_diff_max_rad | double |  | 0.13962634015954636 |
| system_param.Element0.transition.Element0.fw.Element0.complete_airspeed_min_mps | double |  | 15.0 |
| system_param.Element0.transition.Element0.fw.Element0.complete_hold_time_s | double |  | 0.5 |
| system_param.Element0.transition.Element0.fw.Element0.abort_return_tilt_abs_max_rad | double |  | 0.034906585039886591 |
| system_param.Element0.transition.Element0.fw.Element0.abort_return_tilt_diff_max_rad | double |  | 0.13962634015954636 |
| system_param.Element0.transition.Element0.fw.Element0.tilt_sweep_target_rad | double |  | 1.5707963267948966 |
| system_param.Element0.transition.Element0.fw.Element0.tilt_slew_rate_up_rad_s | double |  | 0.15 |
| system_param.Element0.transition.Element0.fw.Element0.tilt_slew_rate_down_rad_s | double |  | -0.15 |
| system_param.Element0.transition.Element0.fw.Element0.motor.Element0.front_blend_start_rad | double |  | 0.3490658503988659 |
| system_param.Element0.transition.Element0.fw.Element0.motor.Element0.front_blend_end_rad | double |  | 1.5707963267948966 |
| system_param.Element0.transition.Element0.fw.Element0.motor.Element0.front_full_fw_min_rad | double |  | 1.53588974175501 |
| system_param.Element0.transition.Element0.fw.Element0.motor.Element0.rear_fade_start_rad | double |  | 0.52359877559829882 |
| system_param.Element0.transition.Element0.fw.Element0.motor.Element0.rear_fade_end_rad | double |  | 1.5707963267948966 |
| system_param.Element0.transition.Element0.fw.Element0.motor.Element0.rear_zero_min_rad | double |  | 1.53588974175501 |
| system_param.Element0.sample_time.Element0.transition_manager_s | double |  | 0.01 |
| system_param.Element0.manual_control.Element0.sample_time_s | double |  | 0.01 |
### Dictionary: fw_param

| 속성 경로 | 형 | Dimension | 값 |
|---|---|---|---|
| fw_param.Element0.control_allocation.Element0.diff_thrust_max_n | double |  | 1.0 |
| fw_param.Element0.control_allocation.Element0.diff_thrust_ratio | double |  | 0.2 |
| fw_param.Element0.control_allocation.Element0.motor_arm_y_m | double |  | 0.35 |
| fw_param.Element0.control_allocation.Element0.airspeed_blend_start_mps | double |  | 8.0 |
| fw_param.Element0.control_allocation.Element0.airspeed_blend_end_mps | double |  | 16.0 |
| fw_param.Element0.control_allocation.Element0.diff_thrust_yaw_moment_ratio | double |  | 0.3 |
| fw_param.Element0.control_allocation.Element0.dynamic_pressure_limit.Element0.max_pa | double |  | 500.0 |
| fw_param.Element0.control_allocation.Element0.dynamic_pressure_limit.Element0.min_pa | double |  | 0.0 |
| fw_param.Element0.control_allocation.Element0.roll_effectiveness_limit.Element0.max_nm_per_rad | double |  | 80.0 |
| fw_param.Element0.control_allocation.Element0.roll_effectiveness_limit.Element0.min_nm_per_rad | double |  | 8.0 |
| fw_param.Element0.control_allocation.Element0.pitch_effectiveness_limit.Element0.max_nm_per_rad | double |  | 18.0 |
| fw_param.Element0.control_allocation.Element0.pitch_effectiveness_limit.Element0.min_nm_per_rad | double |  | 1.5 |
| fw_param.Element0.control_allocation.Element0.roll_effectiveness_gain_m3_per_rad | double |  | 0.3 |
| fw_param.Element0.control_allocation.Element0.pitch_effectiveness_gain_m3_per_rad | double |  | 0.06 |
| fw_param.Element0.control_allocation.Element0.surface_limit.Element0.roll.Element0.max_rad | double |  | 0.78539816339744828 |
| fw_param.Element0.control_allocation.Element0.surface_limit.Element0.roll.Element0.min_rad | double |  | -0.78539816339744828 |
| fw_param.Element0.control_allocation.Element0.surface_limit.Element0.pitch.Element0.max_rad | double |  | 0.5 |
| fw_param.Element0.control_allocation.Element0.surface_limit.Element0.pitch.Element0.min_rad | double |  | -0.5 |
| fw_param.Element0.trim.Element0.speed_table_mps | double | 1*10 | 11.0 12.0 13.0 14.0 15.0 16.0 17.0 18.0 19.0 20.0 |
| fw_param.Element0.trim.Element0.elevator_rad_table | double | 1*10 | 0.78 0.58528626000000006 0.47933964 0.39430404 0.32620614000000003 0.26530218 0.2239809 0.19048146000000002 0.15873858 0.13448604 |
| fw_param.Element0.trim.Element0.blend_start_mps | double |  | 11.0 |
| fw_param.Element0.trim.Element0.blend_end_mps | double |  | 16.0 |
| fw_param.Element0.rate_control.Element0.output_limit.Element0.max.Element0.x | double |  | 6.0 |
| fw_param.Element0.rate_control.Element0.output_limit.Element0.max.Element0.y | double |  | 12.0 |
| fw_param.Element0.rate_control.Element0.output_limit.Element0.max.Element0.z | double |  | 6.0 |
| fw_param.Element0.rate_control.Element0.output_limit.Element0.min.Element0.x | double |  | -6.0 |
| fw_param.Element0.rate_control.Element0.output_limit.Element0.min.Element0.y | double |  | -12.0 |
| fw_param.Element0.rate_control.Element0.output_limit.Element0.min.Element0.z | double |  | -6.0 |
| fw_param.Element0.rate_control.Element0.integral_limit.Element0.max.Element0.x | double |  | 0.06 |
| fw_param.Element0.rate_control.Element0.integral_limit.Element0.max.Element0.y | double |  | 0.1 |
| fw_param.Element0.rate_control.Element0.integral_limit.Element0.max.Element0.z | double |  | 0.6 |
| fw_param.Element0.rate_control.Element0.integral_limit.Element0.min.Element0.x | double |  | -0.06 |
| fw_param.Element0.rate_control.Element0.integral_limit.Element0.min.Element0.y | double |  | -0.1 |
| fw_param.Element0.rate_control.Element0.integral_limit.Element0.min.Element0.z | double |  | -0.6 |
| fw_param.Element0.rate_control.Element0.antiwindup_gain.Element0.x | double |  | 4.0 |
| fw_param.Element0.rate_control.Element0.antiwindup_gain.Element0.y | double |  | 4.0 |
| fw_param.Element0.rate_control.Element0.antiwindup_gain.Element0.z | double |  | 0.0 |
| fw_param.Element0.rate_control.Element0.kp.Element0.x | double |  | 15.0 |
| fw_param.Element0.rate_control.Element0.kp.Element0.y | double |  | 39.0 |
| fw_param.Element0.rate_control.Element0.kp.Element0.z | double |  | 4.0 |
| fw_param.Element0.rate_control.Element0.ki.Element0.x | double |  | 5.0 |
| fw_param.Element0.rate_control.Element0.ki.Element0.y | double |  | 5.0 |
| fw_param.Element0.rate_control.Element0.ki.Element0.z | double |  | 0.0 |
| fw_param.Element0.rate_control.Element0.kd.Element0.x | double |  | 0.2 |
| fw_param.Element0.rate_control.Element0.kd.Element0.y | double |  | 0.0 |
| fw_param.Element0.rate_control.Element0.kd.Element0.z | double |  | 0.5 |
| fw_param.Element0.rate_control.Element0.ff.Element0.x | double |  | 1.5 |
| fw_param.Element0.rate_control.Element0.ff.Element0.y | double |  | 0.0 |
| fw_param.Element0.rate_control.Element0.ff.Element0.z | double |  | 0.0 |
| fw_param.Element0.sample_time.Element0.rate_control_s | double |  | 0.004 |
| fw_param.Element0.sample_time.Element0.attitude_control_s | double |  | 0.004 |
| fw_param.Element0.sample_time.Element0.l1_guidance_s | double |  | 0.01 |
| fw_param.Element0.sample_time.Element0.climb_rate_control_s | double |  | 0.01 |
| fw_param.Element0.sample_time.Element0.airspeed_control_s | double |  | 0.01 |
| fw_param.Element0.filter.Element0.rate_alpha | double |  | 0.78 |
| fw_param.Element0.coordinated_turn.Element0.gain | double |  | 0.5 |
| fw_param.Element0.coordinated_turn.Element0.min_airspeed_mps | double |  | 8.0 |
| fw_param.Element0.coordinated_turn.Element0.yaw_rate_limit_rad_s | double |  | 0.17453292519943295 |
| fw_param.Element0.coordinated_turn.Element0.yaw_rate_slew_limit_rad_s2 | double |  | 0.52359877559829882 |
| fw_param.Element0.attitude_control.Element0.kp.Element0.x | double |  | 0.7 |
| fw_param.Element0.attitude_control.Element0.kp.Element0.y | double |  | 3.0 |
| fw_param.Element0.attitude_control.Element0.ki.Element0.x | double |  | 0.2 |
| fw_param.Element0.attitude_control.Element0.ki.Element0.y | double |  | 1.0 |
| fw_param.Element0.attitude_control.Element0.kd.Element0.x | double |  | 0.0 |
| fw_param.Element0.attitude_control.Element0.kd.Element0.y | double |  | 0.2 |
| fw_param.Element0.attitude_control.Element0.antiwindup_gain.Element0.x | double |  | 4.0 |
| fw_param.Element0.attitude_control.Element0.antiwindup_gain.Element0.y | double |  | 3.0 |
| fw_param.Element0.attitude_control.Element0.integral_limit.Element0.max.Element0.x | double |  | 0.06 |
| fw_param.Element0.attitude_control.Element0.integral_limit.Element0.max.Element0.y | double |  | 0.1 |
| fw_param.Element0.attitude_control.Element0.integral_limit.Element0.min.Element0.x | double |  | -0.06 |
| fw_param.Element0.attitude_control.Element0.integral_limit.Element0.min.Element0.y | double |  | -0.1 |
| fw_param.Element0.attitude_control.Element0.output_limit.Element0.max.Element0.x | double |  | 0.78 |
| fw_param.Element0.attitude_control.Element0.output_limit.Element0.max.Element0.y | double |  | 0.35 |
| fw_param.Element0.attitude_control.Element0.output_limit.Element0.min.Element0.x | double |  | -0.78 |
| fw_param.Element0.attitude_control.Element0.output_limit.Element0.min.Element0.y | double |  | -0.35 |
| fw_param.Element0.l1_guidance.Element0.gain | double |  | 0.9 |
| fw_param.Element0.l1_guidance.Element0.min_ground_speed_mps | double |  | 8.0 |
| fw_param.Element0.l1_guidance.Element0.min_distance_m | double |  | 20.0 |
| fw_param.Element0.l1_guidance.Element0.roll_limit_rad | double |  | 0.31415926535897931 |
| fw_param.Element0.l1_guidance.Element0.roll_rate_limit_rad_s | double |  | 0.39269908169872414 |
| fw_param.Element0.altitude_control.Element0.kp | double |  | 1.0 |
| fw_param.Element0.altitude_control.Element0.setpoint_rate_limit.Element0.rising_mps | double |  | 3.0 |
| fw_param.Element0.altitude_control.Element0.setpoint_rate_limit.Element0.falling_mps | double |  | -1.5 |
| fw_param.Element0.altitude_control.Element0.output_limit.Element0.max_mps | double |  | 3.0 |
| fw_param.Element0.altitude_control.Element0.output_limit.Element0.min_mps | double |  | -1.5 |
| fw_param.Element0.climb_rate_control.Element0.min_airspeed_mps | double |  | 8.0 |
| fw_param.Element0.climb_rate_control.Element0.feedforward_limit.Element0.max_rad | double |  | 0.17453292519943295 |
| fw_param.Element0.climb_rate_control.Element0.feedforward_limit.Element0.min_rad | double |  | -0.17453292519943295 |
| fw_param.Element0.climb_rate_control.Element0.output_limit.Element0.max_rad | double |  | 0.26179938779914941 |
| fw_param.Element0.climb_rate_control.Element0.output_limit.Element0.min_rad | double |  | -0.17453292519943295 |
| fw_param.Element0.climb_rate_control.Element0.kp | double |  | 0.15 |
| fw_param.Element0.climb_rate_control.Element0.ki | double |  | 0.1 |
| fw_param.Element0.climb_rate_control.Element0.antiwindup_gain | double |  | 1.0 |
| fw_param.Element0.climb_rate_control.Element0.integral_limit.Element0.max | double |  | 0.6 |
| fw_param.Element0.climb_rate_control.Element0.integral_limit.Element0.min | double |  | -0.6 |
| fw_param.Element0.airspeed_control.Element0.kp | double |  | 1.2 |
| fw_param.Element0.airspeed_control.Element0.ki | double |  | 0.8 |
| fw_param.Element0.airspeed_control.Element0.antiwindup_gain | double |  | 1.0 |
| fw_param.Element0.airspeed_control.Element0.integral_limit.Element0.max | double |  | 0.8 |
| fw_param.Element0.airspeed_control.Element0.integral_limit.Element0.min | double |  | -0.8 |
| fw_param.Element0.airspeed_control.Element0.accel_limit.Element0.max_mps2 | double |  | 3.5 |
| fw_param.Element0.airspeed_control.Element0.accel_limit.Element0.min_mps2 | double |  | -1.5 |
| fw_param.Element0.airspeed_control.Element0.thrust_feedforward_n | double |  | 8.0 |
| fw_param.Element0.manual_control.Element0.l1_base_m | double |  | 90.0 |
| fw_param.Element0.manual_control.Element0.l1_min_m | double |  | 60.0 |
| fw_param.Element0.manual_control.Element0.l1_max_m | double |  | 120.0 |
| fw_param.Element0.manual_control.Element0.l1_offset_max_m | double |  | 30.0 |
| fw_param.Element0.manual_control.Element0.yaw_on_threshold | double |  | 0.8 |
| fw_param.Element0.manual_control.Element0.yaw_off_threshold | double |  | 0.6 |
| fw_param.Element0.manual_control.Element0.eta_step_rad | double |  | 0.3490658503988659 |
| fw_param.Element0.manual_control.Element0.eta_max_rad | double |  | 0.52359877559829882 |
| fw_param.Element0.manual_control.Element0.altitude_min_m | double |  | 5.0 |
| fw_param.Element0.manual_control.Element0.altitude_max_m | double |  | 500.0 |
| fw_param.Element0.manual_control.Element0.altitude_slew_mps | double |  | 3.0 |
| fw_param.Element0.manual_control.Element0.airspeed_default_mps | double |  | 20.0 |
| fw_param.Element0.manual_control.Element0.airspeed_min_mps | double |  | 8.0 |
| fw_param.Element0.manual_control.Element0.airspeed_max_mps | double |  | 25.0 |
| fw_param.Element0.manual_control.Element0.airspeed_slew_mps2 | double |  | 0.5 |
| fw_param.Element0.manual_control.Element0.active_epsilon | double |  | 0.03 |
