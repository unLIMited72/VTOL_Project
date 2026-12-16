#pragma once
#include <array>
#include "vtol_mission/recon.hpp"
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace vtol_mission {
constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
enum class ModeRequest : uint8_t {
  NONE,
  ENGINE_START,
  ENGINE_STOP,
  FLIGHT_START,
  FLIGHT_STOP,
  REQUEST_FW,
  REQUEST_MC,
  CANCEL_PENDING
};
enum class FlightMode : uint8_t {
  EngineOff,
  Idle,
  MCMode,
  FWTransition,
  FWMode,
  MCTransition,
  UNKNOWN = 255
};
enum class MissionPhase : uint8_t {
  READY,
  PRECHECK,
  AUTHORITY_PREPARE,
  AUTHORITY_ACQUIRE,
  STANDBY,
  MANUAL_PAUSED,
  FAILED,
  ENGINE_START,
  FLIGHT_START,
  MC_TAKEOFF,
  MC_STABILIZE,
  STAGE2_COMPLETE,
  FORWARD_TRANSITION_PREPARE,
  FORWARD_TRANSITION,
  FW_STABILIZE,
  BACK_TRANSITION_PREPARE,
  BACK_TRANSITION,
  MC_STABILIZE_AFTER_BACK,
  MC_GUIDANCE_TEST, FW_GUIDANCE_TEST,
  FW_ENTRY, SURVEY, FW_RETURN, MC_HOME_APPROACH,
  STAGE3_COMPLETE, MC_LANDING, TOUCHDOWN_CONFIRM, FLIGHT_STOP, ENGINE_STOP, COMPLETE
};
struct MissionCommand {
  uint32_t request_id{0};
  ModeRequest mode_request{ModeRequest::NONE};
  double north_m{unknown}, east_m{unknown}, down_m{unknown}, yaw_rad{unknown};
  double airspeed_mps{unknown}, altitude_m{unknown}, l1_distance_m{unknown},
      l1_eta_rad{unknown};
};
using CommandArray = std::array<double, 10>;
CommandArray encode_command(const MissionCommand &command);
MissionCommand decode_command(const std::vector<double> &values);
// Explicit IDs only. A new instance cannot know the receiver's high-water ID.
class RequestIds {
public:
  explicit RequestIds(uint32_t known_high_water) : high_(known_high_water) {}
  uint32_t start(uint32_t id, ModeRequest mode);
  uint32_t repeat() const;

private:
  uint32_t high_;
  std::optional<uint32_t> active_;
};
struct VehicleState {
  double simulation_time_s{unknown};
  double north_m{unknown}, east_m{unknown}, down_m{unknown};
  double latitude_deg{unknown}, longitude_deg{unknown}, gps_altitude_m{unknown};
  double vn_mps{unknown}, ve_mps{unknown}, vd_mps{unknown};
  double roll_rad{unknown}, pitch_rad{unknown}, yaw_rad{unknown};
  double ground_speed_mps{unknown}, ground_course_rad{unknown},
      airspeed_mps{unknown};
  double magnetic_heading_deg{unknown}, tilt_fl_rad{unknown},
      tilt_fr_rad{unknown};
  std::array<double, 5> battery{{unknown, unknown, unknown, unknown, unknown}};
  FlightMode flight_mode{FlightMode::UNKNOWN};
  uint8_t forward_transition_phase{255}, back_transition_phase{255};
  bool telemetry_valid{false}, telemetry_recent{false},
      simulation_paused{false};
  bool simulation_reset{false};
  // No timestamps/origin/source/ack exist on raw27: never infer these.
  bool airspeed_sensor_freshness_verified{false}, origin_valid_verified{false};
  std::optional<uint8_t> actual_active_source;
  std::optional<uint32_t> accepted_request_id;
  double last_receive_s{unknown}, last_valid_receive_s{unknown};
  uint64_t sequence{0}, epoch{0};
  std::string error{"state_uninitialized"};
};
class VehicleStateStore {
public:
  explicit VehicleStateStore(double stale_s = 0.5);
  bool receive(const std::vector<double> &values, double steady_s);
  VehicleState snapshot(double steady_s) const;

private:
  VehicleState state_;
  double stale_s_;
  std::optional<double> last_sim_;
  double last_sim_progress_s_{unknown};
  static constexpr double pause_timeout_s_ = 1.0;
  bool reset_latched_{false};
};
bool transitioning(FlightMode mode);
class TransitionIntent {
public:
  void begin(ModeRequest request, const VehicleState &state);
  void observe(const VehicleState &state);
  bool pending() const { return pending_; }

private:
  bool pending_{false}, seen_transition_{false};
  FlightMode transition_{FlightMode::UNKNOWN}, target_{FlightMode::UNKNOWN};
  FlightMode origin_{FlightMode::UNKNOWN};
  uint64_t epoch_{0}, sequence_{0};
};
struct AuthorityContext {
  VehicleState state;
  bool transition_intent_pending{false}, busy{false}, mission_prepared{false};
};
// Empty reason means eligible; forwarding has a separate explicit enable gate.
std::string authority_rejection(bool mission, const AuthorityContext &context);
// All numeric tolerances are explicit test/qualification inputs, not
// flight-approved defaults.
struct FlightConfig {
  std::optional<double> user_takeoff_m, default_takeoff_m;
  std::optional<uint32_t> first_request_id;
  bool include_stage3{false};
  bool guidance_test{false}, operator_handover_test{false};
  double mc_test_distance_m{3}, mc_test_yaw_rad{0.5235987755982988};
  double transition_heading_rad{-2.356194490192345};
  bool transition_heading_relative{false};
  double test_cross_track_m{2000};
  double fw_test_va_delta_mps{2}, fw_test_altitude_delta_m{3};
  double fw_test_eta_rad{0.17453292519943295}, fw_turn_duration_s{4};
  double guidance_timeout_s{45};
  // Relative N/E box around the captured launch point, operator-reviewed.
  double test_min_ne_m{-1700}, test_max_ne_m{100}, test_min_height_m{250};
  double fw_airspeed_mps{unknown}, fw_l1_m{unknown}, fw_eta_rad{unknown};
  double altitude_tolerance_m{unknown}, horizontal_tolerance_m{unknown};
  double vertical_speed_tolerance_mps{unknown},
      horizontal_speed_tolerance_mps{unknown};
  double attitude_tolerance_rad{unknown}, yaw_tolerance_rad{unknown};
  // Optional forward preparation qualification; zero preserves existing profiles.
  double forward_settle_s{0}, forward_rate_rad_s{0.035};
  double forward_yaw_rad{0.035}, forward_vz_mps{0.1};
  double stable_dwell_s{unknown}, request_timeout_s{unknown};
  double takeoff_timeout_s{unknown}, transition_timeout_s{unknown};
  double fw_airspeed_tolerance_mps{unknown}, max_sample_gap_s{unknown};
  double command_timeout_s{unknown};
};
// This separate evidence is NOT decoded or inferred from raw27.
struct FlightEvidence {
  bool mock_provenance{false}, origin_verified{false}, command_received{false};
  bool live_diagnostics_valid{false}; // actual Diagnostic16, never Mock proof
  bool live_service_feedback_valid{false}, local_reference_ready{false};
  bool relay_delivery_ready{false}, ros_transition_policy_ready{false};
  std::optional<uint8_t>
      acknowledged_source; // Backend acknowledgement, NOT observed Source
  bool live_valid() const {
    return live_diagnostics_valid || live_service_feedback_valid;
  }
  bool reference_ready() const {
    return origin_verified ||
           (live_service_feedback_valid && local_reference_ready);
  }
  bool delivery_ready() const {
    return command_received ||
           (live_service_feedback_valid && relay_delivery_ready);
  }
  std::optional<uint8_t> control_source() const {
    return source ? source
                  : (live_service_feedback_valid ? acknowledged_source
                                                 : std::nullopt);
  }
  bool final_source_lock_verified{false}, corridor_verified{false};
  bool airspeed_freshness_verified{false};
  std::optional<uint8_t> source;
  double simulation_time_s{unknown};
};
struct TransitionRecord {
  ModeRequest request{ModeRequest::NONE};
  uint32_t request_id{0};
  double request_steady_s{unknown};
  std::optional<double> entry_steady_s, finish_steady_s;
  std::optional<size_t> entry_index;
  bool completed{false}, aborted{false}, finished{false};
  std::string outcome{"IN_PROGRESS"};
  std::vector<VehicleState> samples;
};
std::string
transition_metrics_json(const std::vector<TransitionRecord> &records);

struct MissionAction {
  std::optional<MissionCommand> command;
  bool request_mission_authority{false};
};
double resolve_takeoff_height(const FlightConfig &config);

class MissionSupervisor {
public:
  MissionPhase phase() const { return phase_; }
  std::string apply_recon(std::shared_ptr<const ReconMission>);
  std::string prepare_recon_resume(const VehicleState &,bool continue_scan);
  std::string request_recon_rtb(const VehicleState &,double now);
  std::string activate_recon_resume(const VehicleState &,double now);
  bool recon_configured() const { return bool(recon_); }
  size_t recon_segment() const { return recon_segment_; }
  double recon_remaining_m() const { return recon_remaining_m_; }
  double recon_scan_progress() const;

  std::string prepare(const VehicleState &state, bool configured, bool passive);
  void tick(const VehicleState &state);
  void authority_result(bool accepted);
  void await_explicit_start() {
    if (!flight_started_)
      phase_ = MissionPhase::READY;
  }
  void observe_source(std::optional<uint8_t> observed_source);
  static const char *name(MissionPhase phase);
  std::string start(const FlightConfig &, const FlightEvidence &,
                    const VehicleState &, double steady_s);
  MissionAction advance(const VehicleState &, const FlightEvidence &,
                        double steady_s);
  std::string request_landing(const VehicleState &, double steady_s);
  std::string confirm_touchdown(const VehicleState &, double steady_s);
  std::string resume_hold(const VehicleState &, const FlightEvidence &, double steady_s);
  std::string continue_after_handover(const VehicleState &, const FlightEvidence &, double steady_s);
  bool failed_back_hold_active() const { return failed_back_hold_; }
  bool failed_fw_hold_active() const { return failed_fw_hold_; }
  const char *guidance_step() const;
  unsigned guidance_pass_mask() const { return guidance_pass_mask_; }
  void command_sent(double steady_s);
  bool sequence_started() const { return flight_started_; }
  bool transition_pending() const { return flight_intent_.pending(); }
  const std::string &failure_reason() const { return failure_; }
  const MissionCommand &target() const { return flight_command_; }
  bool stage2_complete() const { return stage2_complete_; }
  const std::vector<TransitionRecord> &transition_records() const {
    return transitions_;
  }

private:
  MissionPhase phase_{MissionPhase::READY};
  std::shared_ptr<const ReconMission> recon_;
  std::vector<RoutePoint> recon_active_route_,recon_resume_route_;
  size_t recon_segment_{0},recon_saved_scan_segment_{0};
  bool recon_returning_{false},recon_resume_return_{false};
  double recon_remaining_m_{0},recon_last_sim_{0};
  void advance_recon(const VehicleState &,double now,bool new_sample);
  void begin_recon_route(bool returning,const VehicleState &,double now);
  void fail_recon_hold(const std::string &,const VehicleState &);

  void enter(MissionPhase, double steady_s);
  void fail(const std::string &);
  void request_mode(ModeRequest, double steady_s);
  bool mc_stable(const VehicleState &) const;
  bool dwell(bool condition, const VehicleState &);
  FlightConfig flight_config_;
  bool flight_started_{false}, authority_requested_{false},
      stage2_complete_{false};
  std::optional<bool> authority_accepted_;
  MissionCommand flight_command_;
  std::optional<RequestIds> flight_ids_;
  uint64_t next_id_{0}, flight_epoch_{0}, last_sequence_{0};
  double phase_started_s_{0}, last_command_sent_s_{0}, last_step_s_{0};
  double last_sample_sim_s_{unknown}, target_down_m_{unknown};
  std::optional<double> stable_since_sim_s_;
  size_t sent_count_{0};
  std::string failure_;
  TransitionIntent flight_intent_;
  std::vector<TransitionRecord> transitions_;
  VehicleState metric_state_;
  bool seen_transition_{false};
  unsigned guidance_index_{0}, guidance_pass_mask_{0};
  MissionCommand guidance_base_;
  double guidance_sim_start_{0}, guidance_course_start_{0};
  void begin_guidance(bool fw, const VehicleState &, double);
  void set_guidance_target(bool fw, const VehicleState &, double);
  void advance_guidance(bool fw, const VehicleState &, double, bool);
  void capture_mc_hold(const VehicleState &);
  bool failed_back_hold_{false}, failed_back_captured_{false};
  bool failed_fw_hold_{false};
  std::optional<VehicleState> forward_previous_;
  bool forward_settled(const VehicleState &);
  FlightMode standby_mode_{FlightMode::MCMode};
  MissionCommand home_;
  double landing_last_sim_s_{0};
  bool landing_candidate(const VehicleState &) const;
  void sample_transition(const VehicleState &, double steady_s);
  void finish_transition(bool completed, bool aborted, const std::string &,
                         double steady_s);
  bool fw_stable(const VehicleState &) const;
};
} // namespace vtol_mission
