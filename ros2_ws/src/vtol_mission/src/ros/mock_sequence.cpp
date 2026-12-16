#include "vtol_mission/mission_node.hpp"
#include <cmath>
#include <cstdlib>
#include <stdexcept>
namespace vtol_mission {
void MissionNode::configure_mock_sequence() {
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  const auto execution =
      declare_parameter("stage23.execution", std::string("passive"), ro);
  if (execution == "passive")
    return;
  if (execution == "live") {
    configure_live_sequence();
    return;
  }
  if (execution != "mock")
    throw std::invalid_argument(
        "LIVE_FLIGHT_BLOCKED: execution must be passive, mock or live");
  const char *domain = std::getenv("ROS_DOMAIN_ID"),
             *local = std::getenv("ROS_LOCALHOST_ONLY");
  if (!mock_io_ || forwarding_ || !domain || std::string(domain) != "187" ||
      !local || std::string(local) != "1")
    throw std::invalid_argument("stage23 mock requires test I/O, Domain187, "
                                "localhost and no live forwarding");
  const auto ns = declare_parameter(
      "stage23.mock_namespace", std::string("/vtol_stage1_test/stage23"), ro);
  const auto start_name =
      get_node_services_interface()->resolve_service_name(ns + "/start");
  const auto proof_name =
      get_node_topics_interface()->resolve_topic_name(ns + "/evidence");
  const auto perf_name =
      get_node_topics_interface()->resolve_topic_name(ns + "/performance");
  for (const auto &name : {start_name, proof_name, perf_name})
    if (name.rfind("/vtol_stage1_test/", 0) != 0)
      throw std::invalid_argument("mock sequence namespace invalid");
  configure_flight_config();
  mock_sequence_ = true;
  mock_evidence_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      proof_name, rclcpp::QoS(1).reliable(),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        const auto &a = msg->data;
        mock_evidence_ = {};
        mock_evidence_received_s_ = steady_now();
        if (a.size() != 7)
          return;
        for (auto v : a)
          if (!std::isfinite(v))
            return;
        for (size_t i : {1u, 2u, 4u, 5u, 6u})
          if (a[i] != 0. && a[i] != 1.)
            return;
        if (a[3] != -1. && a[3] != 0. && a[3] != 1.)
          return;
        mock_evidence_.mock_provenance = true;
        mock_evidence_.simulation_time_s = a[0];
        mock_evidence_.origin_verified = a[1] == 1;
        mock_evidence_.command_received = a[2] == 1;
        if (a[3] >= 0)
          mock_evidence_.source = uint8_t(a[3]);
        mock_evidence_.final_source_lock_verified = a[4] == 1;
        mock_evidence_.corridor_verified = a[5] == 1;
        mock_evidence_.airspeed_freshness_verified = a[6] == 1;
      });
  const auto wrapper = get_parameter("wrapper_service").as_string();
  wrapper_client_ = create_client<Bool>(wrapper);
  performance_ = create_publisher<std_msgs::msg::String>(perf_name, 10);
  start_sequence_ = create_service<std_srvs::srv::Trigger>(
      start_name, [this](std_srvs::srv::Trigger::Request::SharedPtr,
                         std_srvs::srv::Trigger::Response::SharedPtr res) {
        auto e = mock_evidence_;
        if (steady_now() - mock_evidence_received_s_ > .5)
          e.mock_provenance = false;
        auto why =
            supervisor_.start(sequence_config_, e, state(), steady_now());
        if (why.empty())
          last_coherent_mock_s_ = steady_now();
        res->success = why.empty();
        res->message = why.empty() ? "MOCK_SEQUENCE_STARTED_NOT_FLIGHT" : why;
      });
}
void MissionNode::configure_flight_config() {
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  auto &c = sequence_config_;
  const double user =
      declare_parameter("stage23.takeoff.user_altitude_m", -1., ro);
  const double def =
      declare_parameter("stage23.takeoff.default_altitude_m", -1., ro);
  if (user != -1.)
    c.user_takeoff_m = user;
  if (def != -1.)
    c.default_takeoff_m = def;
  const auto id = declare_parameter<int64_t>("stage23.first_request_id", 0, ro);
  if (id > 0 && uint64_t(id) <= UINT32_MAX)
    c.first_request_id = static_cast<uint32_t>(id);
  c.include_stage3 = declare_parameter("stage23.include_stage3", false, ro);
  c.operator_handover_test=declare_parameter("stage23.operator_handover_test",false,ro);
  c.guidance_test=declare_parameter("stage23.guidance.enabled",false,ro);
  c.mc_test_distance_m=declare_parameter("stage23.guidance.mc_distance_m",3.,ro);
  c.mc_test_yaw_rad=declare_parameter("stage23.guidance.mc_yaw_rad",.523598775598,ro);
  c.transition_heading_rad=declare_parameter("stage23.guidance.transition_heading_rad",-2.356194490192345,ro);
  c.transition_heading_relative=declare_parameter("stage23.guidance.transition_heading_relative",false,ro);
  c.test_cross_track_m=declare_parameter("stage23.guidance.cross_track_m",2000.,ro);
  c.fw_test_va_delta_mps=declare_parameter("stage23.guidance.va_delta_mps",2.,ro);
  c.fw_test_altitude_delta_m=declare_parameter("stage23.guidance.altitude_delta_m",3.,ro);
  c.fw_test_eta_rad=declare_parameter("stage23.guidance.eta_rad",.174532925199,ro);
  c.fw_turn_duration_s=declare_parameter("stage23.guidance.turn_duration_s",4.,ro);
  c.guidance_timeout_s=declare_parameter("stage23.guidance.timeout_s",45.,ro);
  c.test_min_ne_m=declare_parameter("stage23.guidance.min_ne_m",-1700.,ro);
  c.test_max_ne_m=declare_parameter("stage23.guidance.max_ne_m",100.,ro);
  c.test_min_height_m=declare_parameter("stage23.guidance.min_height_m",250.,ro);
  auto value = [&](const std::string &key) {
    return declare_parameter("stage23." + key, unknown, ro);
  };
  c.fw_airspeed_mps = value("fw.airspeed_mps");
  c.fw_l1_m = value("fw.l1_m");
  c.fw_eta_rad = value("fw.eta_rad");
  c.altitude_tolerance_m = value("stability.altitude_m");
  c.horizontal_tolerance_m = value("stability.horizontal_m");
  c.vertical_speed_tolerance_mps = value("stability.vertical_speed_mps");
  c.horizontal_speed_tolerance_mps = value("stability.horizontal_speed_mps");
  c.attitude_tolerance_rad = value("stability.attitude_rad");
  c.yaw_tolerance_rad = value("stability.yaw_rad");
  c.stable_dwell_s = value("stability.dwell_s");
  c.forward_settle_s=declare_parameter("stage23.forward_settle.dwell_s",0.,ro);
  c.forward_rate_rad_s=declare_parameter("stage23.forward_settle.rate_rad_s",.035,ro);
  c.forward_yaw_rad=declare_parameter("stage23.forward_settle.yaw_rad",.035,ro);
  c.forward_vz_mps=declare_parameter("stage23.forward_settle.vertical_speed_mps",.1,ro);
  c.request_timeout_s = value("timeout.request_s");
  c.takeoff_timeout_s = value("timeout.stabilize_s");
  c.transition_timeout_s = value("timeout.transition_s");
  c.fw_airspeed_tolerance_mps = value("stability.airspeed_mps");
  c.max_sample_gap_s = value("max_sample_gap_s");
  c.command_timeout_s = value("timeout.command_s");
}
void MissionNode::tick_mock_sequence() {
  if (!supervisor_.sequence_started())
    return;
  const auto s = state();
  auto e = mock_evidence_;
  const double now = steady_now();
  // raw27 and test-only evidence are separate DDS samples. Wait briefly for a
  // matching pair; never attach a previous source/origin proof to a newer
  // telemetry snapshot.
  const auto age = now - mock_evidence_received_s_;
  if (e.simulation_time_s == s.simulation_time_s && age <= .5)
    last_coherent_mock_s_ = now;
  if (e.simulation_time_s != s.simulation_time_s &&
      now - last_coherent_mock_s_ < .15 && s.telemetry_recent)
    return;
  if (age > .5)
    e.mock_provenance = false;
  auto action = supervisor_.advance(s, e, now);
  if (action.command) {
    try {
      prepare_command(*action.command);
      if (publish_prepared_command())
        supervisor_.command_sent(now);
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(get_logger(), "Mock command rejected: %s", ex.what());
    }
  }
  if (action.request_mission_authority) {
    if (!wrapper_client_->service_is_ready())
      supervisor_.authority_result(false);
    else {
      auto request = std::make_shared<Bool::Request>();
      request->data = true;
      wrapper_client_->async_send_request(
          request, [this](rclcpp::Client<Bool>::SharedFuture future) {
            try {
              supervisor_.authority_result(future.get()->success);
            } catch (const std::exception &) {
              supervisor_.authority_result(false);
            }
          });
    }
  }
  std_msgs::msg::String report;
  report.data = transition_metrics_json(supervisor_.transition_records());
  performance_->publish(report);
}
} // namespace vtol_mission
