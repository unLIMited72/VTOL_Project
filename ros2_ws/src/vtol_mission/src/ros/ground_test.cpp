#include "vtol_mission/mission_node.hpp"
#include <stdexcept>

namespace vtol_mission {
bool MissionNode::ground_state_ok() const {
  const auto s = state();
  const auto d = diagnostics_.snapshot(steady_now());
  return s.telemetry_valid && s.telemetry_recent && !s.simulation_paused &&
         !s.simulation_reset && s.flight_mode == FlightMode::EngineOff && d &&
         d->flight_mode == 0 && d->origin_valid && !d->transition_locked &&
         !intent_.pending() && !supervisor_.transition_pending();
}
void MissionNode::configure_ground_test() {
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  ground_enabled_ = declare_parameter("ground_test.enabled", false, ro);
  if (!ground_enabled_)
    return;
  if (mock_io_ || mock_sequence_ || live_sequence_ || !forwarding_)
    throw std::invalid_argument(
        "ground test requires real diagnostic path and explicit forwarding");
  if (get_parameter("tick_rate_hz").as_double() < 10.0 || command_age_s_ < .2)
    throw std::invalid_argument(
        "ground stream requires tick >=10Hz and prepared timeout >=0.2s");
  // Independent 100ms wall timer avoids rounding a relative deadline up
  // to the next 50ms supervisor tick. Same mutually-exclusive callback group.
  ground_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                    [this] { tick_ground_test(); });
  const auto name = declare_parameter(
      "ground_test.stream_service",
      std::string("/tiltrotor/mission/ground_command_stream"), ro);
  ground_service_ =
      create_service<Bool>(name, [this](Bool::Request::SharedPtr req,
                                        Bool::Response::SharedPtr res) {
        if (!req->data) {
          ground_active_ = false;
          prepared_valid_ = false;
          res->success = true;
          res->message = "ground_stream_stopped_no_source_change";
          return;
        }
        const auto d = diagnostics_.snapshot(steady_now());
        if (ground_active_ || busy_ || uncertain_ || !ground_state_ok() || !d ||
            d->active_source != 0 || commands_->subscribers() == 0) {
          res->success = false;
          res->message =
              "ground_start_requires_fresh_engineoff_manual_origin_relay";
          return;
        }
        const auto s = state();
        // Capture current target once; do not chase vehicle motion on later
        // ticks. FW values are protocol-valid ground-test values, not flight
        // clearance.
        ground_command_ = {
            0,    ModeRequest::NONE, s.north_m, s.east_m, s.down_m, s.yaw_rad,
            20.0, -s.down_m,         90.0,      0.0};
        prepare_command(ground_command_);
        ground_epoch_ = s.epoch;
        ground_origin_ = d->origin_enu;
        ground_active_ = true;
        ground_deadline_ = steady_now() + 120.0;
        res->success = true;
        res->message =
            "ground_NONE_ID0_stream_started_10Hz_max120s_no_authority_request";
      });
}
void MissionNode::tick_ground_test() {
  if (!ground_active_)
    return;
  const auto d = diagnostics_.snapshot(steady_now());
  if (!ground_state_ok() || !d || state().epoch != ground_epoch_ ||
      d->origin_enu != ground_origin_ || commands_->subscribers() == 0 ||
      steady_now() >= ground_deadline_) {
    ground_active_ = false;
    prepared_valid_ = false;
    RCLCPP_WARN(
        get_logger(),
        "Ground command stream stopped: state/relay changed or 120s limit");
    return;
  }
  prepare_command(ground_command_);
  publish_prepared_command();
}
} // namespace vtol_mission
