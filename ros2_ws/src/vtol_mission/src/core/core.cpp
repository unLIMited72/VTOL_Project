#include "vtol_mission/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace vtol_mission {
namespace {
bool integer(double v, double max) {
  return std::isfinite(v) && v >= 0 && v <= max && std::floor(v) == v;
}
} // namespace
CommandArray encode_command(const MissionCommand &c) {
  CommandArray a{{double(c.request_id), double(c.mode_request), c.north_m,
                  c.east_m, c.down_m, c.yaw_rad, c.airspeed_mps, c.altitude_m,
                  c.l1_distance_m, c.l1_eta_rad}};
  if (!std::all_of(a.begin(), a.end(),
                   [](double v) { return std::isfinite(v); }) ||
      !integer(a[1], 7) ||
      ((c.mode_request == ModeRequest::NONE) != (c.request_id == 0))) {
    throw std::invalid_argument("invalid command");
  }
  return a;
}
MissionCommand decode_command(const std::vector<double> &a) {
  if (a.size() != 10 || !integer(a[0], UINT32_MAX) || !integer(a[1], 7)) {
    throw std::invalid_argument("invalid command length/id/mode");
  }
  MissionCommand c{static_cast<uint32_t>(a[0]),
                   static_cast<ModeRequest>(a[1]),
                   a[2],
                   a[3],
                   a[4],
                   a[5],
                   a[6],
                   a[7],
                   a[8],
                   a[9]};
  encode_command(c);
  return c;
}
uint32_t RequestIds::start(uint32_t id, ModeRequest mode) {
  if (id <= high_ || mode == ModeRequest::NONE ||
      static_cast<uint8_t>(mode) > 7) {
    throw std::invalid_argument(
        "new request requires increasing positive explicit ID");
  }
  high_ = id;
  active_ = id;
  return id;
}
uint32_t RequestIds::repeat() const {
  if (!active_) {
    throw std::logic_error("no active request");
  }
  return *active_;
}
VehicleStateStore::VehicleStateStore(double stale_s) : stale_s_(stale_s) {
  if (!std::isfinite(stale_s) || stale_s <= 0) {
    throw std::invalid_argument("invalid stale timeout");
  }
}
bool VehicleStateStore::receive(const std::vector<double> &a, double now) {
  const double previous_receive = state_.last_receive_s;
  state_.last_receive_s = now;
  ++state_.sequence;
  auto reject = [&](const char *reason) {
    state_.telemetry_valid = false;
    state_.flight_mode = FlightMode::UNKNOWN;
    state_.error = reason;
    return false;
  };
  if (!std::isfinite(now) ||
      (std::isfinite(previous_receive) && now < previous_receive)) {
    return reject("receive_clock_regressed");
  }
  if (a.size() != 27) {
    return reject("invalid_length");
  }
  if (!std::all_of(a.begin(), a.end(),
                   [](double v) { return std::isfinite(v); })) {
    return reject("non_finite");
  }
  if (!integer(a[24], 5) || !integer(a[25], 5) || !integer(a[26], 4) ||
      !integer(a[23], 1)) {
    return reject("invalid_mode_or_phase");
  }
  if (a[0] < 0 || std::abs(a[4]) > 90 || std::abs(a[5]) > 180 || a[19] < 0 ||
      a[19] > 1 || a[20] < 0 || a[20] > 1) {
    return reject("invalid_state_range");
  }
  if (last_sim_ && a[0] < *last_sim_) {
    if (!reset_latched_) {
      ++state_.epoch;
    }
    reset_latched_ = true;
    state_.simulation_reset = true;
  }
  if (reset_latched_) {
    return reject("simulation_time_reset_restart_required");
  }
  const bool same_sim_time = last_sim_ && a[0] == *last_sim_;
  if (!last_sim_ || a[0] > *last_sim_)
    last_sim_progress_s_ = now;
  // Tolerate cached/duplicate 20Hz samples; require 1s of no time progress.
  state_.simulation_paused = now - last_sim_progress_s_ >= pause_timeout_s_;
  // Identical simtime with changing physical state cannot be a coherent
  // snapshot.
  if (same_sim_time && state_.telemetry_valid &&
      (a[1] != state_.north_m || a[2] != state_.east_m ||
       a[3] != state_.down_m ||
       a[24] != static_cast<uint8_t>(state_.flight_mode))) {
    return reject("same_time_state_changed");
  }
  last_sim_ = a[0];
  state_.simulation_time_s = a[0];
  state_.north_m = a[1];
  state_.east_m = a[2];
  state_.down_m = a[3];
  state_.latitude_deg = a[4];
  state_.longitude_deg = a[5];
  state_.gps_altitude_m = a[6];
  state_.vn_mps = a[7];
  state_.ve_mps = a[8];
  state_.vd_mps = a[9];
  state_.ground_speed_mps = a[10];
  state_.ground_course_rad = a[11];
  state_.airspeed_mps = a[12];
  state_.roll_rad = a[13];
  state_.pitch_rad = a[14];
  state_.yaw_rad = a[15];
  state_.magnetic_heading_deg = a[16];
  state_.tilt_fl_rad = a[17];
  state_.tilt_fr_rad = a[18];
  std::copy_n(a.begin() + 19, 5, state_.battery.begin());
  state_.flight_mode = static_cast<FlightMode>(a[24]);
  state_.forward_transition_phase = static_cast<uint8_t>(a[25]);
  state_.back_transition_phase = static_cast<uint8_t>(a[26]);
  state_.telemetry_valid = true;
  state_.last_valid_receive_s = now;
  state_.error.clear();
  return true;
}
VehicleState VehicleStateStore::snapshot(double now) const {
  auto s = state_;
  s.simulation_paused = std::isfinite(now) &&
                        std::isfinite(last_sim_progress_s_) &&
                        now - last_sim_progress_s_ >= pause_timeout_s_;
  s.telemetry_recent =
      std::isfinite(now) && std::isfinite(s.last_valid_receive_s) &&
      now >= s.last_valid_receive_s && now - s.last_valid_receive_s < stale_s_;
  return s;
}
bool transitioning(FlightMode m) {
  return m == FlightMode::FWTransition || m == FlightMode::MCTransition;
}
void TransitionIntent::begin(ModeRequest request, const VehicleState &s) {
  if (pending_ || !s.telemetry_valid || !s.telemetry_recent ||
      s.simulation_paused ||
      !((request == ModeRequest::REQUEST_FW &&
         s.flight_mode == FlightMode::MCMode) ||
        (request == ModeRequest::REQUEST_MC &&
         s.flight_mode == FlightMode::FWMode))) {
    throw std::logic_error("invalid transition intent");
  }
  pending_ = true;
  seen_transition_ = false;
  epoch_ = s.epoch;
  sequence_ = s.sequence;
  origin_ = s.flight_mode;
  transition_ = request == ModeRequest::REQUEST_FW ? FlightMode::FWTransition
                                                   : FlightMode::MCTransition;
  target_ = request == ModeRequest::REQUEST_FW ? FlightMode::FWMode
                                               : FlightMode::MCMode;
}
void TransitionIntent::observe(const VehicleState &s) {
  if (!pending_ || !s.telemetry_valid || !s.telemetry_recent ||
      s.simulation_paused || s.epoch != epoch_ || s.sequence <= sequence_) {
    return;
  }
  sequence_ = s.sequence;
  if (s.flight_mode == transition_) {
    seen_transition_ = true;
  }
  if (seen_transition_ &&
      (s.flight_mode == target_ ||
       (transition_ == FlightMode::FWTransition && s.flight_mode == origin_))) {
    pending_ = false;
  }
}
std::string authority_rejection(bool mission, const AuthorityContext &c) {
  if (!c.state.telemetry_valid || c.state.flight_mode == FlightMode::UNKNOWN) {
    return "flight_mode_unknown";
  }
  if (!c.state.telemetry_recent) {
    return "telemetry_stale";
  }
  if (transitioning(c.state.flight_mode)) {
    return "transition_locked";
  }
  if (static_cast<uint8_t>(c.state.flight_mode) > 5) {
    return "flight_mode_unknown";
  }
  if (c.transition_intent_pending) {
    return "transition_intent_pending";
  }
  if (c.state.simulation_paused) {
    return "simulation_paused";
  }
  if (c.busy) {
    return "request_busy";
  }
  if (mission && !c.mission_prepared) {
    return "mission_not_prepared";
  }
  return {};
}
std::string MissionSupervisor::prepare(const VehicleState &s, bool configured,
                                       bool passive) {
  if (flight_started_)
    return "mission_sequence_already_started";
  phase_ = MissionPhase::PRECHECK;
  auto reason = authority_rejection(false, {s, false, false, false});
  if (!reason.empty() || !configured || !passive) {
    phase_ = MissionPhase::FAILED;
    return !reason.empty() ? reason
                           : (!configured ? "interface_not_configured"
                                          : "stage1_not_passive");
  }
  phase_ = MissionPhase::AUTHORITY_PREPARE;
  return {};
}
void MissionSupervisor::tick(const VehicleState &s) {
  if (flight_started_)
    return; // advance() owns the extended, explicitly-started sequence.
  if (phase_ == MissionPhase::READY || phase_ == MissionPhase::FAILED ||
      phase_ == MissionPhase::MANUAL_PAUSED) {
    return;
  }
  if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
      transitioning(s.flight_mode)) {
    phase_ = MissionPhase::FAILED;
    return;
  }
  if (phase_ == MissionPhase::AUTHORITY_PREPARE) {
    phase_ = MissionPhase::STANDBY;
  }
}
void MissionSupervisor::authority_result(bool accepted) {
  if (flight_started_) {
    if (phase_ == MissionPhase::AUTHORITY_ACQUIRE)
      authority_accepted_ = accepted;
    return;
  }
  phase_ = accepted ? MissionPhase::AUTHORITY_ACQUIRE : MissionPhase::FAILED;
  // Backend acceptance alone never establishes actual source.
}
void MissionSupervisor::observe_source(std::optional<uint8_t> source) {
  if (source && *source == 0) {
    phase_ = MissionPhase::MANUAL_PAUSED;
  } else if (source && *source == 1 &&
             phase_ == MissionPhase::AUTHORITY_ACQUIRE) {
    phase_ = MissionPhase::STANDBY;
  }
}
const char *MissionSupervisor::name(MissionPhase p) {
  switch (p) {
  case MissionPhase::READY:
    return "READY";
  case MissionPhase::PRECHECK:
    return "PRECHECK";
  case MissionPhase::AUTHORITY_PREPARE:
    return "AUTHORITY_PREPARE";
  case MissionPhase::AUTHORITY_ACQUIRE:
    return "AUTHORITY_ACQUIRE";
  case MissionPhase::STANDBY:
    return "STANDBY";
  case MissionPhase::MANUAL_PAUSED:
    return "MANUAL_PAUSED";
  case MissionPhase::ENGINE_START:
    return "ENGINE_START";
  case MissionPhase::FLIGHT_START:
    return "FLIGHT_START";
  case MissionPhase::MC_TAKEOFF:
    return "MC_TAKEOFF";
  case MissionPhase::MC_STABILIZE:
    return "MC_STABILIZE";
  case MissionPhase::STAGE2_COMPLETE:
    return "STAGE2_COMPLETE";
  case MissionPhase::FORWARD_TRANSITION_PREPARE:
    return "FORWARD_TRANSITION_PREPARE";
  case MissionPhase::FORWARD_TRANSITION:
    return "FORWARD_TRANSITION";
  case MissionPhase::FW_STABILIZE:
    return "FW_STABILIZE";
  case MissionPhase::BACK_TRANSITION_PREPARE:
    return "BACK_TRANSITION_PREPARE";
  case MissionPhase::BACK_TRANSITION:
    return "BACK_TRANSITION";
  case MissionPhase::MC_STABILIZE_AFTER_BACK:
    return "MC_STABILIZE_AFTER_BACK";
  case MissionPhase::MC_GUIDANCE_TEST: return "MC_GUIDANCE_TEST";
  case MissionPhase::FW_GUIDANCE_TEST: return "FW_GUIDANCE_TEST";
  case MissionPhase::FW_ENTRY: return "FW_ENTRY";
  case MissionPhase::SURVEY: return "SURVEY";
  case MissionPhase::FW_RETURN: return "FW_RETURN";
  case MissionPhase::MC_HOME_APPROACH: return "MC_HOME_APPROACH";
  case MissionPhase::STAGE3_COMPLETE:
    return "STAGE3_COMPLETE";
  case MissionPhase::MC_LANDING: return "MC_LANDING";
  case MissionPhase::TOUCHDOWN_CONFIRM: return "TOUCHDOWN_CONFIRM";
  case MissionPhase::FLIGHT_STOP: return "FLIGHT_STOP";
  case MissionPhase::ENGINE_STOP: return "ENGINE_STOP";
  case MissionPhase::COMPLETE: return "COMPLETE";
  default:
    return "FAILED";
  }
}
} // namespace vtol_mission
