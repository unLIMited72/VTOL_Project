#include "vtol_mission/mission_node.hpp"
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
namespace vtol_mission {
MissionCommandClient::MissionCommandClient(rclcpp::Node &node,
                                           const std::string &topic) {
  pub_ = node.create_publisher<std_msgs::msg::Float64MultiArray>(
      topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
}
void MissionCommandClient::prepare(const MissionCommand &c) {
  encode_command(c);
  if (c.mode_request != ModeRequest::NONE) {
    if (active_request_ && c.request_id == active_request_->first) {
      if (c.mode_request != active_request_->second) {
        throw std::invalid_argument("ID reused for different mode");
      }
    } else {
      ids_.start(c.request_id, c.mode_request);
      active_request_ = std::make_pair(c.request_id, c.mode_request);
    }
  }
  prepared_ = c;
}
void MissionCommandClient::publish_prepared() {
  if (!prepared_) {
    throw std::logic_error("no prepared command");
  }
  const auto a = encode_command(*prepared_);
  std_msgs::msg::Float64MultiArray msg;
  msg.data.assign(a.begin(), a.end());
  pub_->publish(msg);
}
double MissionNode::steady_now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
MissionNode::MissionNode(const rclcpp::NodeOptions &options)
    : Node("mission_supervisor_node", options),
      states_(declare_parameter("telemetry_timeout_s", 0.5)) {
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  const auto immutable_bool = [&](const char *name, bool value) {
    return declare_parameter(name, value, ro);
  };
  if (immutable_bool("mission.auto_start", false) ||
      immutable_bool("stage1.enable_flight_commands", false)) {
    throw std::invalid_argument(
        "Stage1 flight commands/auto_start are not implemented");
  }
  if (!immutable_bool("authority.reject_during_transition", true)) {
    throw std::invalid_argument("transition rejection cannot be disabled");
  }
  forwarding_ =
      immutable_bool("stage1.enable_live_authority_forwarding", false);
  mock_io_ = immutable_bool("stage1.enable_mock_io", false);
  timeout_s_ = declare_parameter("backend_timeout_s", 0.5, ro);
  command_age_s_ = declare_parameter("command_prepared_timeout_s", 0.5, ro);
  const auto hz = declare_parameter("tick_rate_hz", 20.0, ro);
  const auto altitude =
      declare_parameter("takeoff.default_altitude_m", 0.0, ro);
  immutable_bool("takeoff.user_override_enabled", true);
  const auto low = declare_parameter("survey.agl_min_m", 80.0, ro);
  const auto high = declare_parameter("survey.agl_max_m", 120.0, ro);
  declare_parameter("survey.altitude_policy", std::string("adaptive"), ro);
  if (!std::isfinite(hz) || hz <= 0 || hz > 200 || !std::isfinite(timeout_s_) ||
      timeout_s_ <= 0 || !std::isfinite(command_age_s_) ||
      command_age_s_ <= 0 || !std::isfinite(altitude) || altitude < 0 ||
      !std::isfinite(low) || !std::isfinite(high) || low <= 0 || high < low) {
    throw std::invalid_argument("invalid config");
  }
  auto topic = declare_parameter(
      "telemetry_topic", std::string("/tiltrotor/telemetry_to_missionComputer"),
      ro);
  auto command = declare_parameter(
      "command_topic", std::string("/tiltrotor/mission/command_input"), ro);
  auto service = declare_parameter(
      "backend_service", std::string("/tiltrotor/control/select_source"), ro);
  auto wrapper = declare_parameter(
      "wrapper_service", std::string("/tiltrotor/control/request_source"), ro);
  auto status = declare_parameter(
      "status_topic", std::string("/tiltrotor/mission/supervisor_status"), ro);
  auto prepare = declare_parameter(
      "prepare_service", std::string("/tiltrotor/mission/prepare"), ro);
  if (mock_io_) {
    // Validate fully remapped names too: mock mode must not resolve to
    // operational I/O.
    for (const auto &n :
         {get_node_topics_interface()->resolve_topic_name(topic),
          get_node_topics_interface()->resolve_topic_name(command),
          get_node_services_interface()->resolve_service_name(service),
          get_node_services_interface()->resolve_service_name(wrapper),
          get_node_topics_interface()->resolve_topic_name(status),
          get_node_services_interface()->resolve_service_name(prepare)}) {
      if (n.rfind("/vtol_stage1_test/", 0) != 0) {
        throw std::invalid_argument(
            "mock I/O requires /vtol_stage1_test/ namespace");
      }
    }
  }
  const auto profile =
      declare_parameter("interface_profile", std::string("diagnostic16"), ro);
  if (profile != "diagnostic16" && profile != "raw27_service")
    throw std::invalid_argument("unknown interface_profile");
  service_profile_ = profile == "raw27_service";
  commands_ = std::make_unique<MissionCommandClient>(*this, command);
  if (service_profile_) {
    relay_echo_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        declare_parameter("relay_output_topic",
                          std::string("/tiltrotor/mission/command"), ro),
        rclcpp::QoS(1).reliable().durability_volatile(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
          try {
            const auto a = encode_command(decode_command(msg->data));
            if (live_last_sent_ && a == *live_last_sent_) {
              relay_received_s_ = steady_now();
              ++relay_count_;
            }
          } catch (const std::exception &) {
          }
        });
  }
  backend_ = create_client<Bool>(service);
  status_ = create_publisher<std_msgs::msg::String>(status, 10);
  telemetry_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      topic, rclcpp::QoS(1).reliable().durability_volatile(),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        states_.receive(msg->data, steady_now());
        const auto s = state();
        intent_.observe(s);
        if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_reset) {
          prepared_valid_ = false;
          if (s.simulation_reset)
            acknowledged_source_.reset();
        }
        if (busy_ && (s.flight_mode != request_mode_ ||
                      s.epoch != request_epoch_ || !s.telemetry_valid)) {
          inflight_state_changed_ = true;
        }
      });
  wrapper_ = create_service<Bool>(
      wrapper, [this](Header header, Bool::Request::SharedPtr req) {
        request(header, req);
      });
  prepare_ = create_service<std_srvs::srv::Trigger>(
      prepare, [this](std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr res) {
        auto reason =
            supervisor_.prepare(state(), true, !forwarding_ && !mock_io_);
        res->success = reason.empty();
        res->message =
            reason.empty() ? "stage1_prepared_no_flight_no_authority" : reason;
      });
  auto diagnostic_topic = declare_parameter(
      "diagnostic_topic", std::string("/tiltrotor/mission/diagnostics"), ro);
  // Mock tests never consume operational diagnostics.
  if (!mock_io_ && !service_profile_) {
    diagnostic_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        diagnostic_topic, rclcpp::QoS(1).reliable().durability_volatile(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
          if (!diagnostics_.update(msg->data, steady_now()))
            RCLCPP_WARN(get_logger(),
                        "Invalid or reset mission diagnostic snapshot");
        });
  }
  configure_mock_sequence();
  configure_ground_test();
  configure_recon();
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz),
                             [this] { tick(); });
}
VehicleState MissionNode::state() const {
  return states_.snapshot(steady_now());
}
void MissionNode::prepare_command(const MissionCommand &c) {
  const auto s = state();
  if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused) {
    throw std::logic_error("state not ready");
  }
  if (live_sequence_ && c.mode_request != ModeRequest::NONE &&
      (!live_authorized_ || !supervisor_.sequence_started() ||
       (c.mode_request != ModeRequest::ENGINE_START &&
        c.mode_request != ModeRequest::FLIGHT_START &&
        c.mode_request != ModeRequest::REQUEST_FW &&
        c.mode_request != ModeRequest::REQUEST_MC &&
        !(c.mode_request == ModeRequest::FLIGHT_STOP && supervisor_.phase() == MissionPhase::FLIGHT_STOP) &&
        !(c.mode_request == ModeRequest::ENGINE_STOP && supervisor_.phase() == MissionPhase::ENGINE_STOP))))
    throw std::logic_error("live_mode_command_not_authorized");
  commands_->prepare(c);
  if (live_sequence_)
    live_last_sent_ = encode_command(c);
  prepared_valid_ = true;
  prepared_at_ = steady_now();
  prepared_epoch_ = s.epoch;
}
bool MissionNode::publish_prepared_command() {
  // Operational output is limited to the explicit EngineOff ground stream.
  if ((!mock_io_ && !ground_active_ && !live_stream_) ||
      !context().mission_prepared || !commands_->prepared() ||
      (ground_active_ && !ground_state_ok())) {
    return false;
  }
  commands_->publish_prepared();
  return true;
}
void MissionNode::begin_transition_intent(ModeRequest r) {
  intent_.begin(r, state());
}
AuthorityContext MissionNode::context(bool include_busy) const {
  auto s = state();
  return {s, intent_.pending() || supervisor_.transition_pending(),
          include_busy && busy_,
          prepared_valid_ && s.epoch == prepared_epoch_ &&
              steady_now() - prepared_at_ < command_age_s_};
}
void MissionNode::respond(Header header, bool ok, const std::string &reason) {
  Bool::Response res;
  res.success = ok;
  res.message = reason;
  authority_state_ = reason;
  wrapper_->send_response(*header, res);
}
void MissionNode::request(Header header, Bool::Request::SharedPtr req) {
  auto reason = authority_rejection(req->data, context());
  if (reason.empty() && live_sequence_ && req->data &&
      supervisor_.phase()==MissionPhase::MANUAL_PAUSED && !live_resume_pending_)
    reason="use_acquire_authority_for_current_state_hold";
  if (reason.empty() && ground_enabled_ && !ground_state_ok())
    reason = "ground_test_requires_engineoff";
  if (reason.empty() && uncertain_) {
    reason = "backend_outcome_unknown_restart_required";
  }
  if (reason.empty() && !forwarding_ && !mock_io_) {
    reason = "forwarding_disabled";
  }
  if (reason.empty() && service_profile_ && req->data &&
      !relay_delivery_recent())
    reason = "relay_delivery_not_ready";
  if (reason.empty() && !mock_io_ && !service_profile_) {
    const auto d = diagnostics_.snapshot(steady_now());
    if (!d)
      reason = "diagnostics_unavailable";
    else if (d->transition_locked)
      reason = "transition_locked";
    else if (d->flight_mode != static_cast<uint8_t>(state().flight_mode))
      reason = "diagnostic_mode_mismatch";
    else if (req->data && (!d->command_ready || !d->origin_valid))
      reason = "receiver_not_prepared";
  }
  if (reason.empty() && !backend_->service_is_ready()) {
    reason = "backend_service_unavailable";
  }
  if (!reason.empty()) {
    respond(header, false, reason);
    return;
  }
  // Same callback group serializes state updates, request checks and send. This
  // is NOT a Simulink lock.
  reason = authority_rejection(req->data, context());
  if (!reason.empty()) {
    respond(header, false, reason);
    return;
  }
  busy_ = true;
  pending_header_ = header;
  deadline_ = steady_now() + timeout_s_;
  inflight_state_changed_ = false;
  request_mode_ = state().flight_mode;
  request_epoch_ = state().epoch;
  authority_state_ = "REQUEST_PENDING";
  try {
    auto pending = backend_->async_send_request(
        req, [this, requested_source =
                        req->data](rclcpp::Client<Bool>::SharedFuture f) {
          if (!busy_) {
            return;
          }
          if (steady_now() >= deadline_) {
            auto header = pending_header_;
            pending_header_.reset();
            busy_ = false;
            uncertain_ = true;
            respond(header, false, "backend_timeout");
            supervisor_.authority_result(false);
            return;
          }
          const auto current = context(false);
          const bool changed =
              inflight_state_changed_ || !current.state.telemetry_valid ||
              !current.state.telemetry_recent ||
              current.state.simulation_paused ||
              current.state.flight_mode != request_mode_ ||
              current.state.epoch != request_epoch_ || intent_.pending();
          auto header = pending_header_;
          busy_ = false;
          pending_header_.reset();
          try {
            auto result = f.get();
            if (changed) {
              uncertain_ = true;
              acknowledged_source_.reset();
              respond(header, false,
                      "backend_outcome_unverified_state_changed");
              supervisor_.authority_result(false);
            } else {
              if (result->success)
                acknowledged_source_ = requested_source ? 1 : 0;
              respond(header, result->success,
                      result->success ? "backend_accepted_unverified"
                                      : "backend_rejected");
              supervisor_.authority_result(result->success);
            }
          } catch (const std::exception &) {
            uncertain_ = true;
            respond(header, false, "backend_error_outcome_unknown");
          }
        });
    backend_request_id_ = pending.request_id;
  } catch (const std::exception &) {
    busy_ = false;
    uncertain_ = true;
    pending_header_.reset();
    respond(header, false, "backend_send_error");
  }
}
void MissionNode::tick() {
  const auto s = state();
  intent_.observe(s);
  supervisor_.tick(s);
  if (mock_sequence_)
    tick_mock_sequence();
  if (busy_ &&
      (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
       s.flight_mode != request_mode_ || intent_.pending())) {
    inflight_state_changed_ = true;
  }
  if (busy_ && steady_now() >= deadline_) {
    backend_->remove_pending_request(backend_request_id_);
    auto h = pending_header_;
    pending_header_.reset();
    busy_ = false;
    uncertain_ = true;
    respond(h, false, "backend_timeout");
    supervisor_.authority_result(false);
  }
  report();
}
void MissionNode::report() {
  poll_recon();
  const auto c = context();
  std::ostringstream s;
  s << std::boolalpha;
  s << "{\"phase\":\"" << MissionSupervisor::name(supervisor_.phase())
    << "\",\"guidance_step\":\"" << supervisor_.guidance_step()
    << "\",\"guidance_pass_mask\":" << supervisor_.guidance_pass_mask()
    << ",\"failed_back_hold_active\":" << supervisor_.failed_back_hold_active()
    << ",\"failed_fw_hold_active\":" << supervisor_.failed_fw_hold_active()
    << ",\"telemetry_valid\":" << c.state.telemetry_valid
    << ",\"telemetry_fresh\":" << c.state.telemetry_recent
    << ",\"flight_mode\":" << int(c.state.flight_mode)
    << ",\"simulation_paused\":" << c.state.simulation_paused
    << ",\"simulation_reset\":" << c.state.simulation_reset
    << ",\"transition_lock\":"
    << (transitioning(c.state.flight_mode) || intent_.pending() ||
        supervisor_.transition_pending())
    << ",\"ground_stream_active\":" << ground_active_
    << ",\"command_prepared\":" << c.mission_prepared
    << ",\"relay_matched\":" << (commands_->subscribers() > 0)
    << ",\"authority_request_state\":\"" << authority_state_
    << "\",\"actual_active_source\":\"UNKNOWN\""
    << ",\"command_received_by_simulink\":\"UNVERIFIED\",\"airspeed_sensor_"
       "freshness\":\"UNVERIFIED\""
    << ",\"origin_valid\":\"UNVERIFIED\",\"live_flight_blocked\":"
    << (!live_sequence_ || !live_authorized_ ||
        !supervisor_.sequence_started() || !live_error_.empty())
    << "}";
  std_msgs::msg::String msg;
  auto text = s.str();
  if (mock_sequence_) {
    text.pop_back();
    text += ",\"execution\":\"MOCK_ONLY\",\"stage2_complete\":";
    text += supervisor_.stage2_complete() ? "true" : "false";
    text += ",\"sequence_failure\":\"" + supervisor_.failure_reason() + "\"}";
  }
  const auto d = diagnostics_.snapshot(steady_now());
  if (!mock_io_ && !service_profile_) {
    text.pop_back();
    std::ostringstream extra;
    extra << std::boolalpha << ",\"diagnostics_fresh\":" << bool(d);
    if (d) {
      // Replace the old placeholders only with directly observed values.
      auto replace = [&](const std::string &from, const std::string &to) {
        const auto pos = text.find(from);
        if (pos != std::string::npos)
          text.replace(pos, from.size(), to);
      };
      replace("\"actual_active_source\":\"UNKNOWN\"",
              "\"actual_active_source\":" + std::to_string(d->active_source));
      replace("\"origin_valid\":\"UNVERIFIED\"",
              std::string("\"origin_valid\":") +
                  (d->origin_valid ? "true" : "false"));
      replace("\"command_received_by_simulink\":\"UNVERIFIED\"",
              std::string("\"command_received_by_simulink\":") +
                  (d->received ? "true" : "false"));
      extra << ",\"simulink_transition_locked\":" << d->transition_locked
            << ",\"command_recent\":" << d->recent
            << ",\"receiver_command_ready\":" << d->command_ready
            << ",\"command_rx_count\":" << d->rx_count
            << ",\"last_received_request_id\":" << d->last_received_id
            << ",\"processed_high_water_id\":" << d->processed_high_water
            << ",\"origin_enu_m\":[" << d->origin_enu[0] << ','
            << d->origin_enu[1] << ',' << d->origin_enu[2] << ']';
    }
    text += extra.str() + "}";
  }
  if (service_profile_) {
    text.pop_back();
    text += ",\"source_confirmation\":\"BACKEND_ACK_NOT_OBSERVED\",\"backend_"
            "acknowledged_source\":";
    text +=
        acknowledged_source_ ? std::to_string(*acknowledged_source_) : "null";
    text += ",\"relay_delivery_recent\":";
    text += relay_delivery_recent() ? "true" : "false";
    text += "}";
  }
  if (live_sequence_) {
    text.pop_back();
    text += ",\"execution\":\"LIVE\",\"live_stream_active\":";
    text += live_stream_ ? "true" : "false";
    text += ",\"mission_ready_for_start\":";
    const auto le = live_evidence();
    const auto ls = le.control_source();
    text += !supervisor_.sequence_started() && live_stream_ && !live_acquire_pending_ && live_error_.empty() &&
                    le.delivery_ready() && ls && *ls == 1
                ? "true"
                : "false";
    text += ",\"resume_choice_required\":";
    text +=
        supervisor_.phase() == MissionPhase::MANUAL_PAUSED ? "true" : "false";
    text += ",\"timed_fw_test\":\"" + timed_fw_state_ + "\"";
    text += ",\"timed_fw_manual_remaining_s\":" + std::to_string(timed_fw_remaining_s_);
    text += ",\"live_error\":\"" + live_error_ + "\"}";
  }
  if(recon_enabled_) {
    text.pop_back();
    text += ",\"recon_configured\":" + std::string(supervisor_.recon_configured()?"true":"false");
    text += ",\"world_ned_calibrated\":" + std::string(recon_origin_?"true":"false");
    text += ",\"scan_route_progress_pct\":" + std::to_string(100*supervisor_.recon_scan_progress());
    text += ",\"recon_segment\":" + std::to_string(supervisor_.recon_segment());
    text += ",\"recon_remaining_m\":" + std::to_string(supervisor_.recon_remaining_m());
    const bool world_fresh=recon_origin_ && c.state.telemetry_valid && c.state.telemetry_recent &&
        !c.state.simulation_reset && steady_now()-recon_odom_received_<.5;
    text += ",\"ned_origin_world\":";
    if(recon_origin_)text += "["+std::to_string(recon_origin_->x)+","+std::to_string(recon_origin_->y)+","+std::to_string(recon_origin_->z)+"]";
    else text += "null";
    text += ",\"airspeed_mps\":"+(std::isfinite(c.state.airspeed_mps)?std::to_string(c.state.airspeed_mps):"null");
    text += ",\"vertical_speed_down_mps\":"+(std::isfinite(c.state.vd_mps)?std::to_string(c.state.vd_mps):"null");
    text += ",\"world_position\":";
    if(world_fresh) text += "["+std::to_string(recon_world_.x)+","+std::to_string(recon_world_.y)+","+std::to_string(recon_world_.z)+"]";
    else text += "null";
    std::optional<double> terrain_height;
    if(world_fresh && recon_mission_)terrain_height=recon_mission_->terrain->height(recon_world_.x,recon_world_.y);
    text += ",\"fw_airspeed_command_mps\":"+(std::isfinite(supervisor_.target().airspeed_mps)?std::to_string(supervisor_.target().airspeed_mps):"null");
    text += ",\"fw_altitude_command_m\":"+(std::isfinite(supervisor_.target().altitude_m)?std::to_string(supervisor_.target().altitude_m):"null");
    text += ",\"terrain_world_z\":"+(terrain_height?std::to_string(*terrain_height):"null");
    text += ",\"terrain_agl_m\":" + (terrain_height ? std::to_string(recon_world_.z-*terrain_height) : "null");
    const bool camera_fresh=world_fresh&&gimbal_received_>=0&&steady_now()-gimbal_received_<.5&&std::abs(gimbal_stamp_-c.state.simulation_time_s)<.2;
    text += ",\"camera_pose_basis\":\""+std::string(camera_fresh?"OBSERVED_GAZEBO_JOINTS_RGB":"GIMBAL_OR_BODY_STALE")+"\"";
    // Visualization only; observed RGB FOV is 1.047 rad, square 640x640.
    // Keep ray casting at 5 Hz and bounded image-grid resolution.
    if(!camera_fresh||!recon_mission_){footprint_display_edges_.clear();footprint_display_full_.reset();footprint_display_time_=-1;}
    else if(footprint_display_time_<0||steady_now()-footprint_display_time_>=.2){
      auto mount=observed_rgb_camera_mount(gimbal_angles_[0],gimbal_angles_[1],gimbal_angles_[2]);
      auto camera=camera_world_pose(mount,recon_world_,c.state.roll_rad,c.state.pitch_rad,c.state.yaw_rad);
      footprint_display_full_=terrain_footprint(*recon_mission_->terrain,camera,1.047,1.047,2500,2);
      footprint_display_edges_=terrain_footprint_outline(*recon_mission_->terrain,camera,1.047,1.047,2500,8);
      footprint_display_time_=steady_now();
    }
    text += ",\"camera_footprint_world\":";
    if(footprint_display_full_){text+="[";for(size_t i=0;i<footprint_display_full_->size();++i){auto p=(*footprint_display_full_)[i];if(i)text+=",";text+="["+std::to_string(p.x)+","+std::to_string(p.y)+","+std::to_string(p.z)+"]";}text+="]";}else text+="null";
    text += ",\"camera_footprint_display_basis\":\"SAMPLED_PARTIAL_OBSERVED_RGB_NOT_COVERAGE\",\"camera_footprint_segments_world\":[";
    for(size_t i=0;i<footprint_display_edges_.size();++i){if(i)text+=",";text+="[";
      for(size_t j=0;j<footprint_display_edges_[i].size();++j){auto p=footprint_display_edges_[i][j];if(j)text+=",";text+="["+std::to_string(p.x)+","+std::to_string(p.y)+","+std::to_string(p.z)+"]";}text+="]";}
    text+="]";
    text += ",\"target_agl_m\":" + (recon_mission_ ? std::to_string(recon_mission_->config.agl_m) : "null") + "}";
  }
  msg.data = text;
  status_->publish(msg);
}
} // namespace vtol_mission
