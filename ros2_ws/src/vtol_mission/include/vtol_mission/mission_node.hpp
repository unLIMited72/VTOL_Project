#pragma once
#include "vtol_mission/core.hpp"
#include "vtol_mission/diagnostics.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <future>
#include "vtol_mission/recon_config.hpp"
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace vtol_mission {
class MissionCommandClient {
public:
  MissionCommandClient(rclcpp::Node &node, const std::string &topic);
  void prepare(const MissionCommand &command);
  void publish_prepared();
  bool prepared() const { return prepared_.has_value(); }
  size_t subscribers() const { return pub_->get_subscription_count(); }

private:
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
  std::optional<MissionCommand> prepared_;
  RequestIds ids_{0};
  std::optional<std::pair<uint32_t, ModeRequest>> active_request_;
};
// All callbacks use the same mutually-exclusive callback group. No callback
// blocks. Public integration seams must be called from that serialized
// execution context.
class MissionNode : public rclcpp::Node {
public:
  explicit MissionNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  void prepare_command(const MissionCommand &command);
  bool publish_prepared_command();
  void begin_transition_intent(ModeRequest request);
  VehicleState state() const;
  static double steady_now();

private:
  void configure_recon();
  void poll_recon();
  bool recon_enabled_{false},recon_resume_pending_{false},recon_require_world_identity_{true};
  std::string recon_terrain_profile_{"mountain"};
  std::string recon_root_,recon_error_,recon_snapshot_;
  std::optional<Point3> recon_origin_;
  Point3 recon_candidate_{},recon_world_{};
  uint64_t recon_epoch_{0},recon_last_sequence_{0},recon_plan_epoch_{0};
  std::shared_ptr<const ReconMission> recon_mission_;
  unsigned recon_origin_samples_{0};
  double recon_odom_received_{0};
  double footprint_display_time_{-1};
  double gimbal_received_{-1},gimbal_stamp_{-1};
  std::array<double,3> gimbal_angles_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gimbal_sub_;
  std::vector<std::vector<Point3>> footprint_display_edges_;
  std::optional<std::vector<Point3>> footprint_display_full_;
  std::shared_ptr<GeographicFrame> recon_geographic_;
  std::future<PreparedRecon> recon_planning_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr recon_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr recon_apply_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr recon_plan_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recon_continue_,recon_rtb_;
  using Bool = std_srvs::srv::SetBool;
  using Header = std::shared_ptr<rmw_request_id_t>;
  AuthorityContext context(bool include_busy = true) const;
  void request(Header header, Bool::Request::SharedPtr req);
  void respond(Header header, bool ok, const std::string &reason);
  void tick();
  void configure_ground_test();
  void tick_ground_test();
  bool ground_state_ok() const;
  bool ground_enabled_{false}, ground_active_{false};
  MissionCommand ground_command_;
  uint64_t ground_epoch_{0};
  double ground_deadline_{0};
  rclcpp::TimerBase::SharedPtr ground_timer_;
  std::array<double, 3> ground_origin_{};
  rclcpp::Service<Bool>::SharedPtr ground_service_;
  void report();
  void configure_mock_sequence();
  void configure_flight_config();
  void configure_live_sequence();
  std::string begin_live_acquisition();
  bool relay_delivery_recent() const;
  bool service_profile_{false}, live_auto_acquire_{true},
      live_auto_attempted_{false};
  std::optional<uint8_t> acknowledged_source_;
  double relay_received_s_{0}, first_live_state_s_{0};
  uint64_t relay_count_{0}, live_relay_baseline_{0};
  std::optional<CommandArray> live_last_sent_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      relay_echo_sub_;
  void tick_live_sequence();
  void tick_timed_fw_handover(const VehicleState &, double);
  double timed_fw_manual_s_{0}, timed_fw_deadline_{0}, timed_fw_remaining_s_{0};
  bool timed_fw_requested_{false}, timed_fw_resuming_{false}, timed_fw_done_{false};
  std::optional<double> timed_fw_notice_sim_, timed_fw_manual_sim_;
  std::optional<VehicleState> timed_fw_origin_;
  std::optional<bool> timed_fw_reply_;
  std::string timed_fw_state_{"disabled"};
  FlightEvidence live_evidence() const;
  bool live_sequence_{false}, live_stream_{false}, live_authorized_{false};
  bool live_acquire_pending_{false}, live_acquire_sent_{false}, live_resume_pending_{false};
  bool live_corridor_reviewed_{false}, live_airspeed_reviewed_{false};
  double live_acquire_deadline_{0}, live_coherent_s_{0};
  std::optional<bool> live_acquire_reply_;
  uint64_t live_rx_baseline_{0}, live_epoch_{0};
  std::array<double, 3> live_origin_{};
  MissionCommand live_hold_;
  FlightMode live_resume_mode_{FlightMode::UNKNOWN};
  rclcpp::TimerBase::SharedPtr live_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr acquire_live_;
  std::string live_error_;

  void tick_mock_sequence();
  bool mock_sequence_{false};
  FlightConfig sequence_config_;
  FlightEvidence mock_evidence_;
  double mock_evidence_received_s_{0}, last_coherent_mock_s_{0};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      mock_evidence_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_sequence_, land_service_, touchdown_service_;
  rclcpp::Client<Bool>::SharedPtr wrapper_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr performance_;

  DiagnosticStore diagnostics_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      diagnostic_sub_;
  VehicleStateStore states_;
  TransitionIntent intent_;
  MissionSupervisor supervisor_;
  std::unique_ptr<MissionCommandClient> commands_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr telemetry_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Service<Bool>::SharedPtr wrapper_;
  rclcpp::Client<Bool>::SharedPtr backend_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr prepare_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool forwarding_{false}, mock_io_{false}, busy_{false}, uncertain_{false};
  bool inflight_state_changed_{false};
  bool prepared_valid_{false};
  double prepared_at_{0}, command_age_s_{0.5}, timeout_s_{0.5}, deadline_{0};
  uint64_t prepared_epoch_{0}, request_epoch_{0};
  FlightMode request_mode_{FlightMode::UNKNOWN};
  Header pending_header_;
  int64_t backend_request_id_{0};
  std::string authority_state_{"IDLE"};
};
} // namespace vtol_mission
