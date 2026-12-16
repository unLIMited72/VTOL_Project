# Ver.0.3 제어식–데이터 사전 전체 파라미터 대응

기준: 최종 프로젝트 `simulink/param.sldd`. V2 표 12·14의 전체 142개 필드 경로를 보존한다. 아래 표 번호는 SDD 본문 표의 확장 자료를 뜻하며 신규 번호가 아니다. 수치 변경이나 파라미터 조정을 하지 않았다. MC는 CSC-01 / CSU-01-01~04, FW는 CSC-02 / CSU-02-01~04와 연결된다.

P는 오차 비례항, I는 적분 상태, D는 모델의 측정 미분항, FF는 별도 전향보상, AW는 포화 잔차에 의한 적분 보정이다. 제한값은 각 제어계층의 목표·적분·출력 제한을 구분한다. 수식 (1)~(12)의 설명과 함께 사용한다.

**표 12. MC 제어식 기호와 데이터 사전 파라미터 대응**

| 수식 기호·계층 | 정확한 param.sldd 필드 | 적용 구분 |
|---|---|---|
| K_p (attitude_control) | `mc_param.attitude_control.kp.x` | 축별 이득·제한 |
| K_p (attitude_control) | `mc_param.attitude_control.kp.y` | 축별 이득·제한 |
| K_p (attitude_control) | `mc_param.attitude_control.kp.z` | 축별 이득·제한 |
| 축별 목표 제한 (attitude_control) | `mc_param.attitude_control.limit.max.x` | 축별 이득·제한 |
| 축별 목표 제한 (attitude_control) | `mc_param.attitude_control.limit.max.y` | 축별 이득·제한 |
| 축별 목표 제한 (attitude_control) | `mc_param.attitude_control.limit.max.z` | 축별 이득·제한 |
| 축별 목표 제한 (attitude_control) | `mc_param.attitude_control.limit.min.x` | 축별 이득·제한 |
| 축별 목표 제한 (attitude_control) | `mc_param.attitude_control.limit.min.y` | 축별 이득·제한 |
| 축별 목표 제한 (attitude_control) | `mc_param.attitude_control.limit.min.z` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `mc_param.rate_control.output_limit.max.x` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `mc_param.rate_control.output_limit.max.y` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `mc_param.rate_control.output_limit.max.z` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `mc_param.rate_control.output_limit.min.x` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `mc_param.rate_control.output_limit.min.y` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `mc_param.rate_control.output_limit.min.z` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `mc_param.rate_control.integral_limit.max.x` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `mc_param.rate_control.integral_limit.max.y` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `mc_param.rate_control.integral_limit.max.z` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `mc_param.rate_control.integral_limit.min.x` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `mc_param.rate_control.integral_limit.min.y` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `mc_param.rate_control.integral_limit.min.z` | 축별 이득·제한 |
| K_aw (rate_control) | `mc_param.rate_control.antiwindup_gain` | 스칼라 설정 |
| K_pω (rate_control) | `mc_param.rate_control.kp.x` | 축별 이득·제한 |
| K_pω (rate_control) | `mc_param.rate_control.kp.y` | 축별 이득·제한 |
| K_pω (rate_control) | `mc_param.rate_control.kp.z` | 축별 이득·제한 |
| K_i (rate_control) | `mc_param.rate_control.ki.x` | 축별 이득·제한 |
| K_i (rate_control) | `mc_param.rate_control.ki.y` | 축별 이득·제한 |
| K_i (rate_control) | `mc_param.rate_control.ki.z` | 축별 이득·제한 |
| K_d (rate_control) | `mc_param.rate_control.kd.x` | 축별 이득·제한 |
| K_d (rate_control) | `mc_param.rate_control.kd.y` | 축별 이득·제한 |
| K_d (rate_control) | `mc_param.rate_control.kd.z` | 축별 이득·제한 |
| K_ff (rate_control) | `mc_param.rate_control.ff.x` | 축별 이득·제한 |
| K_ff (rate_control) | `mc_param.rate_control.ff.y` | 축별 이득·제한 |
| K_ff (rate_control) | `mc_param.rate_control.ff.z` | 축별 이득·제한 |
| 축별 목표 제한 (accel_to_attitude) | `mc_param.accel_to_attitude.limit.max_tilt_rad` | 스칼라 설정 |
| 축별 목표 제한 (accel_to_attitude) | `mc_param.accel_to_attitude.limit.min_body_z` | 스칼라 설정 |
| 추력 포화 한계 (accel_to_attitude) | `mc_param.accel_to_attitude.thrust_limit.upper_hover_ratio` | 스칼라 설정 |
| 추력 포화 한계 (accel_to_attitude) | `mc_param.accel_to_attitude.thrust_limit.lower_hover_ratio` | 스칼라 설정 |
| 추력 포화 한계 (accel_to_attitude) | `mc_param.accel_to_attitude.thrust_limit.threshold_hover_ratio` | 스칼라 설정 |
| K_aw (velocity_control) | `mc_param.velocity_control.antiwindup_gain` | 스칼라 설정 |
| K_pv (velocity_control) | `mc_param.velocity_control.kp.x` | 축별 이득·제한 |
| K_pv (velocity_control) | `mc_param.velocity_control.kp.y` | 축별 이득·제한 |
| K_pv (velocity_control) | `mc_param.velocity_control.kp.z` | 축별 이득·제한 |
| K_i (velocity_control) | `mc_param.velocity_control.ki.x` | 축별 이득·제한 |
| K_i (velocity_control) | `mc_param.velocity_control.ki.y` | 축별 이득·제한 |
| K_i (velocity_control) | `mc_param.velocity_control.ki.z` | 축별 이득·제한 |
| K_d (velocity_control) | `mc_param.velocity_control.kd.x` | 축별 이득·제한 |
| K_d (velocity_control) | `mc_param.velocity_control.kd.y` | 축별 이득·제한 |
| K_d (velocity_control) | `mc_param.velocity_control.kd.z` | 축별 이득·제한 |
| K_ff (velocity_control) | `mc_param.velocity_control.ff.x` | 축별 이득·제한 |
| K_ff (velocity_control) | `mc_param.velocity_control.ff.y` | 축별 이득·제한 |
| K_ff (velocity_control) | `mc_param.velocity_control.ff.z` | 축별 이득·제한 |
| I_min / I_max (velocity_control) | `mc_param.velocity_control.integral_limit.max.x` | 축별 이득·제한 |
| I_min / I_max (velocity_control) | `mc_param.velocity_control.integral_limit.max.y` | 축별 이득·제한 |
| I_min / I_max (velocity_control) | `mc_param.velocity_control.integral_limit.max.z` | 축별 이득·제한 |
| I_min / I_max (velocity_control) | `mc_param.velocity_control.integral_limit.min.x` | 축별 이득·제한 |
| I_min / I_max (velocity_control) | `mc_param.velocity_control.integral_limit.min.y` | 축별 이득·제한 |
| I_min / I_max (velocity_control) | `mc_param.velocity_control.integral_limit.min.z` | 축별 이득·제한 |
| K_pp (position_control) | `mc_param.position_control.kp.x` | 축별 이득·제한 |
| K_pp (position_control) | `mc_param.position_control.kp.y` | 축별 이득·제한 |
| K_pp (position_control) | `mc_param.position_control.kp.z` | 축별 이득·제한 |
| 축별 목표 제한 (position_control) | `mc_param.position_control.limit.max_xy_velocity_mps` | 스칼라 설정 |
| 축별 목표 제한 (position_control) | `mc_param.position_control.limit.max_up_velocity_mps` | 스칼라 설정 |
| 축별 목표 제한 (position_control) | `mc_param.position_control.limit.max_down_velocity_mps` | 스칼라 설정 |
| 축별 목표 제한 (position_control) | `mc_param.position_control.limit.max_z` | 스칼라 설정 |
| 축별 목표 제한 (position_control) | `mc_param.position_control.limit.min_z` | 스칼라 설정 |
| 축별 목표 제한 (position_control) | `mc_param.position_control.limit.max_xy_feedforward_velocity_mps` | 스칼라 설정 |


**표 14. FW 제어식 기호와 데이터 사전 파라미터 대응**

| 수식 기호·계층 | 정확한 param.sldd 필드 | 적용 구분 |
|---|---|---|
| u_min / u_max (rate_control) | `fw_param.rate_control.output_limit.max.x` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `fw_param.rate_control.output_limit.max.y` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `fw_param.rate_control.output_limit.max.z` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `fw_param.rate_control.output_limit.min.x` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `fw_param.rate_control.output_limit.min.y` | 축별 이득·제한 |
| u_min / u_max (rate_control) | `fw_param.rate_control.output_limit.min.z` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `fw_param.rate_control.integral_limit.max.x` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `fw_param.rate_control.integral_limit.max.y` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `fw_param.rate_control.integral_limit.max.z` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `fw_param.rate_control.integral_limit.min.x` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `fw_param.rate_control.integral_limit.min.y` | 축별 이득·제한 |
| I_min / I_max (rate_control) | `fw_param.rate_control.integral_limit.min.z` | 축별 이득·제한 |
| K_aw (rate_control) | `fw_param.rate_control.antiwindup_gain.x` | 축별 이득·제한 |
| K_aw (rate_control) | `fw_param.rate_control.antiwindup_gain.y` | 축별 이득·제한 |
| K_aw (rate_control) | `fw_param.rate_control.antiwindup_gain.z` | 축별 이득·제한 |
| K_pω (rate_control) | `fw_param.rate_control.kp.x` | 축별 이득·제한 |
| K_pω (rate_control) | `fw_param.rate_control.kp.y` | 축별 이득·제한 |
| K_pω (rate_control) | `fw_param.rate_control.kp.z` | 축별 이득·제한 |
| K_i (rate_control) | `fw_param.rate_control.ki.x` | 축별 이득·제한 |
| K_i (rate_control) | `fw_param.rate_control.ki.y` | 축별 이득·제한 |
| K_i (rate_control) | `fw_param.rate_control.ki.z` | 축별 이득·제한 |
| K_d (rate_control) | `fw_param.rate_control.kd.x` | 축별 이득·제한 |
| K_d (rate_control) | `fw_param.rate_control.kd.y` | 축별 이득·제한 |
| K_d (rate_control) | `fw_param.rate_control.kd.z` | 축별 이득·제한 |
| K_ff (rate_control) | `fw_param.rate_control.ff.x` | 축별 이득·제한 |
| K_ff (rate_control) | `fw_param.rate_control.ff.y` | 축별 이득·제한 |
| K_ff (rate_control) | `fw_param.rate_control.ff.z` | 축별 이득·제한 |
| K_ct (coordinated_turn) | `fw_param.coordinated_turn.gain` | 스칼라 설정 |
| Va_min (coordinated_turn) | `fw_param.coordinated_turn.min_airspeed_mps` | 스칼라 설정 |
| r_max (coordinated_turn) | `fw_param.coordinated_turn.yaw_rate_limit_rad_s` | 스칼라 설정 |
| dr_max/dt (coordinated_turn) | `fw_param.coordinated_turn.yaw_rate_slew_limit_rad_s2` | 스칼라 설정 |
| K_p (attitude_control) | `fw_param.attitude_control.kp.x` | 축별 이득·제한 |
| K_p (attitude_control) | `fw_param.attitude_control.kp.y` | 축별 이득·제한 |
| K_i (attitude_control) | `fw_param.attitude_control.ki.x` | 축별 이득·제한 |
| K_i (attitude_control) | `fw_param.attitude_control.ki.y` | 축별 이득·제한 |
| K_d (attitude_control) | `fw_param.attitude_control.kd.x` | 축별 이득·제한 |
| K_d (attitude_control) | `fw_param.attitude_control.kd.y` | 축별 이득·제한 |
| K_aw (attitude_control) | `fw_param.attitude_control.antiwindup_gain.x` | 축별 이득·제한 |
| K_aw (attitude_control) | `fw_param.attitude_control.antiwindup_gain.y` | 축별 이득·제한 |
| I_min / I_max (attitude_control) | `fw_param.attitude_control.integral_limit.max.x` | 축별 이득·제한 |
| I_min / I_max (attitude_control) | `fw_param.attitude_control.integral_limit.max.y` | 축별 이득·제한 |
| I_min / I_max (attitude_control) | `fw_param.attitude_control.integral_limit.min.x` | 축별 이득·제한 |
| I_min / I_max (attitude_control) | `fw_param.attitude_control.integral_limit.min.y` | 축별 이득·제한 |
| u_min / u_max (attitude_control) | `fw_param.attitude_control.output_limit.max.x` | 축별 이득·제한 |
| u_min / u_max (attitude_control) | `fw_param.attitude_control.output_limit.max.y` | 축별 이득·제한 |
| u_min / u_max (attitude_control) | `fw_param.attitude_control.output_limit.min.x` | 축별 이득·제한 |
| u_min / u_max (attitude_control) | `fw_param.attitude_control.output_limit.min.y` | 축별 이득·제한 |
| K_L1 (l1_guidance) | `fw_param.l1_guidance.gain` | 스칼라 설정 |
| Vg_min (l1_guidance) | `fw_param.l1_guidance.min_ground_speed_mps` | 스칼라 설정 |
| L_min (l1_guidance) | `fw_param.l1_guidance.min_distance_m` | 스칼라 설정 |
| φ_max (l1_guidance) | `fw_param.l1_guidance.roll_limit_rad` | 스칼라 설정 |
| dφ_max/dt (l1_guidance) | `fw_param.l1_guidance.roll_rate_limit_rad_s` | 스칼라 설정 |
| K_h (altitude_control) | `fw_param.altitude_control.kp` | 스칼라 설정 |
| 목표 변화율 제한 (altitude_control) | `fw_param.altitude_control.setpoint_rate_limit.rising_mps` | 스칼라 설정 |
| 목표 변화율 제한 (altitude_control) | `fw_param.altitude_control.setpoint_rate_limit.falling_mps` | 스칼라 설정 |
| u_min / u_max (altitude_control) | `fw_param.altitude_control.output_limit.max_mps` | 스칼라 설정 |
| u_min / u_max (altitude_control) | `fw_param.altitude_control.output_limit.min_mps` | 스칼라 설정 |
| Va_min (climb_rate_control) | `fw_param.climb_rate_control.min_airspeed_mps` | 스칼라 설정 |
| θ_ff,min / θ_ff,max (climb_rate_control) | `fw_param.climb_rate_control.feedforward_limit.max_rad` | 스칼라 설정 |
| θ_ff,min / θ_ff,max (climb_rate_control) | `fw_param.climb_rate_control.feedforward_limit.min_rad` | 스칼라 설정 |
| u_min / u_max (climb_rate_control) | `fw_param.climb_rate_control.output_limit.max_rad` | 스칼라 설정 |
| u_min / u_max (climb_rate_control) | `fw_param.climb_rate_control.output_limit.min_rad` | 스칼라 설정 |
| K_pw (climb_rate_control) | `fw_param.climb_rate_control.kp` | 스칼라 설정 |
| K_i (climb_rate_control) | `fw_param.climb_rate_control.ki` | 스칼라 설정 |
| K_aw (climb_rate_control) | `fw_param.climb_rate_control.antiwindup_gain` | 스칼라 설정 |
| I_min / I_max (climb_rate_control) | `fw_param.climb_rate_control.integral_limit.max` | 스칼라 설정 |
| I_min / I_max (climb_rate_control) | `fw_param.climb_rate_control.integral_limit.min` | 스칼라 설정 |
| K_pa (airspeed_control) | `fw_param.airspeed_control.kp` | 스칼라 설정 |
| K_i (airspeed_control) | `fw_param.airspeed_control.ki` | 스칼라 설정 |
| K_aw (airspeed_control) | `fw_param.airspeed_control.antiwindup_gain` | 스칼라 설정 |
| I_min / I_max (airspeed_control) | `fw_param.airspeed_control.integral_limit.max` | 스칼라 설정 |
| I_min / I_max (airspeed_control) | `fw_param.airspeed_control.integral_limit.min` | 스칼라 설정 |
| a_min / a_max (airspeed_control) | `fw_param.airspeed_control.accel_limit.max_mps2` | 스칼라 설정 |
| a_min / a_max (airspeed_control) | `fw_param.airspeed_control.accel_limit.min_mps2` | 스칼라 설정 |
| T_ff (airspeed_control) | `fw_param.airspeed_control.thrust_feedforward_n` | 스칼라 설정 |
