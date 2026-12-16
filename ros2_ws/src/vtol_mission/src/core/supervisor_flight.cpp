#include "vtol_mission/core.hpp"
#include <cmath>
#include <stdexcept>
namespace vtol_mission {
namespace {
bool positive(double x) { return std::isfinite(x) && x > 0; }
double angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
} // namespace
double resolve_takeoff_height(const FlightConfig &c) {
  auto h = c.user_takeoff_m ? c.user_takeoff_m : c.default_takeoff_m;
  if (!h || !positive(*h))
    throw std::invalid_argument("takeoff_height_missing_or_invalid");
  return *h;
}
void MissionSupervisor::enter(MissionPhase p, double now) {
  phase_ = p;
  phase_started_s_ = now;
  stable_since_sim_s_.reset();
  forward_previous_.reset();
}
void MissionSupervisor::fail(const std::string &why) {
  phase_ = MissionPhase::FAILED;
  failure_ = why;
  finish_transition(false, why.find("abort") != std::string::npos, why,
                    last_step_s_);
  // No automatic source switch, stop/disarm, retry, or transition lock
  // clearing.
}
void MissionSupervisor::request_mode(ModeRequest mode, double now) {
  if (next_id_ > UINT32_MAX) {
    fail("request_id_exhausted");
    return;
  }
  flight_command_.request_id =
      flight_ids_->start(static_cast<uint32_t>(next_id_++), mode);
  flight_command_.mode_request = mode;
  phase_started_s_ = now;
}
std::string MissionSupervisor::start(const FlightConfig &c,
                                     const FlightEvidence &e,
                                     const VehicleState &s, double now) {
  if (flight_started_)
    return "mission_sequence_already_started";
  if(recon_ && (c.guidance_test || c.operator_handover_test || !c.include_stage3))
    return "recon_requires_normal_stage3_profile_without_test_sequences";
  phase_ = MissionPhase::PRECHECK;
  auto reject = [&](const std::string &why) {
    fail(why);
    return why;
  };
  // A live adapter must supply actual, fresh diagnostics separately from Mock
  // proof.
  if (!e.mock_provenance && !e.live_valid())
    return reject("LIVE_FLIGHT_BLOCKED");
  if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
      s.simulation_reset || !std::isfinite(now))
    return reject("state_not_ready");
  if (!e.reference_ready() ||
      (!e.live_valid() && e.simulation_time_s != s.simulation_time_s))
    return reject("origin_or_evidence_unverified");
  if (s.flight_mode != FlightMode::EngineOff)
    return reject("initial_mode_not_engine_off");
  double height;
  try {
    height = resolve_takeoff_height(c);
  } catch (const std::exception &ex) {
    return reject(ex.what());
  }
  for (double value :
       {c.fw_airspeed_mps, c.fw_l1_m, c.altitude_tolerance_m,
        c.horizontal_tolerance_m, c.vertical_speed_tolerance_mps,
        c.horizontal_speed_tolerance_mps, c.attitude_tolerance_rad,
        c.yaw_tolerance_rad, c.stable_dwell_s, c.request_timeout_s,
        c.takeoff_timeout_s, c.transition_timeout_s,
        c.fw_airspeed_tolerance_mps, c.max_sample_gap_s, c.command_timeout_s}) {
    if (!positive(value))
      return reject("qualification_config_missing_or_invalid");
  }
  if (!std::isfinite(c.forward_settle_s) || c.forward_settle_s<0 ||
      (c.forward_settle_s>0 && (!positive(c.forward_rate_rad_s) ||
       !positive(c.forward_yaw_rad) || !positive(c.forward_vz_mps))))
    return reject("forward_settle_config_invalid");
  if (!std::isfinite(c.fw_eta_rad) || c.request_timeout_s >= 5.0 ||
      c.command_timeout_s >= 0.5 || !c.first_request_id ||
      *c.first_request_id == 0 ||
      uint64_t(*c.first_request_id) + 5 > UINT32_MAX)
    return reject("request_or_watchdog_config_invalid");
  if (c.guidance_test) {
    for (double v : {c.mc_test_distance_m,c.mc_test_yaw_rad,c.fw_test_va_delta_mps,
                     c.fw_test_altitude_delta_m,c.fw_test_eta_rad,c.fw_turn_duration_s,
                     c.guidance_timeout_s,c.test_min_height_m,c.test_cross_track_m})
      if (!positive(v)) return reject("guidance_config_invalid");
    if (!c.include_stage3 || !std::isfinite(c.transition_heading_rad) ||
        c.mc_test_yaw_rad>3.141592653589793 || c.fw_test_eta_rad>.5235987756 ||
        !std::isfinite(c.test_min_ne_m) || !std::isfinite(c.test_max_ne_m) ||
        c.test_min_ne_m>=0 || c.test_max_ne_m<=c.mc_test_distance_m ||
        c.fw_airspeed_mps<18 || c.fw_airspeed_mps+c.fw_test_va_delta_mps>25 ||
        c.fw_test_va_delta_mps<=2*c.fw_airspeed_tolerance_mps ||
        c.fw_test_altitude_delta_m<=2*c.altitude_tolerance_m || height<c.test_min_height_m)
      return reject("guidance_envelope_invalid");
  }
  flight_command_ = {0,         ModeRequest::NONE, s.north_m,         s.east_m,
                     s.down_m,  s.yaw_rad,         c.fw_airspeed_mps, -s.down_m,
                     c.fw_l1_m, c.fw_eta_rad};
  try {
    encode_command(flight_command_);
  } catch (const std::exception &) {
    return reject("initial_target_invalid");
  }
  home_ = flight_command_;
  target_down_m_ = s.down_m - height;
  if (!std::isfinite(target_down_m_))
    return reject("target_overflow");
  flight_config_ = c;
  flight_started_ = true;
  if (e.live_valid() && e.control_source() && *e.control_source() == 1) {
    authority_requested_ = true;
    authority_accepted_ = true;
  }
  failure_.clear();
  next_id_ = *c.first_request_id;
  flight_ids_.emplace(*c.first_request_id - 1);
  flight_epoch_ = s.epoch;
  last_sequence_ = s.sequence;
  last_sample_sim_s_ = s.simulation_time_s;
  last_command_sent_s_ = last_step_s_ = now;
  enter(MissionPhase::AUTHORITY_PREPARE, now);
  return {};
}
void MissionSupervisor::command_sent(double now) {
  if (!flight_started_ || !std::isfinite(now) || now < last_command_sent_s_)
    return;
  last_command_sent_s_ = now;
  ++sent_count_;
  if ((flight_command_.mode_request == ModeRequest::REQUEST_FW ||
       flight_command_.mode_request == ModeRequest::REQUEST_MC) &&
      (transitions_.empty() ||
       transitions_.back().request_id != flight_command_.request_id)) {
    TransitionRecord record;
    record.request = flight_command_.mode_request;
    record.request_id = flight_command_.request_id;
    record.request_steady_s = now;
    record.samples.push_back(metric_state_);
    transitions_.push_back(record);
  }
}
// Operator-confirmed pad landing, not a contact sensor or general RTB planner.
bool MissionSupervisor::landing_candidate(const VehicleState &s) const {
  return s.telemetry_valid && s.telemetry_recent && !s.simulation_paused &&
      !s.simulation_reset && s.epoch == flight_epoch_ &&
      s.flight_mode == FlightMode::MCMode && mc_stable(s) &&
      std::abs(s.down_m - home_.down_m) <= .15 &&
      std::hypot(s.north_m-home_.north_m,s.east_m-home_.east_m) <= .5;
}
std::string MissionSupervisor::request_landing(const VehicleState &s, double now) {
  if (phase_ != MissionPhase::STAGE2_COMPLETE || !s.telemetry_valid ||
      !s.telemetry_recent || s.simulation_paused || s.simulation_reset ||
      s.epoch != flight_epoch_ || s.flight_mode != FlightMode::MCMode ||
      !std::isfinite(now) || now < last_step_s_ ||
      std::hypot(s.north_m-home_.north_m,s.east_m-home_.east_m) > .5)
    return "landing_requires_stage2_hover_over_home";
  flight_command_.north_m=home_.north_m;
  flight_command_.east_m=home_.east_m;
  flight_command_.yaw_rad=home_.yaw_rad;
  flight_command_.down_m=s.down_m;
  flight_command_.mode_request=ModeRequest::NONE;
  flight_command_.request_id=0;
  landing_last_sim_s_=s.simulation_time_s;
  enter(MissionPhase::MC_LANDING,now);
  return {};
}
std::string MissionSupervisor::confirm_touchdown(const VehicleState &s,double now) {
  if (phase_ != MissionPhase::TOUCHDOWN_CONFIRM || !landing_candidate(s) ||
      !std::isfinite(now) || now < last_step_s_)
    return "operator_contact_and_stable_home_state_required";
  enter(MissionPhase::FLIGHT_STOP,now);
  request_mode(ModeRequest::FLIGHT_STOP,now);
  return {};
}
bool MissionSupervisor::mc_stable(const VehicleState &s) const {
  const auto &c = flight_config_;
  return std::abs(s.down_m - flight_command_.down_m) <=
             c.altitude_tolerance_m &&
         std::hypot(s.north_m - flight_command_.north_m,
                    s.east_m - flight_command_.east_m) <=
             c.horizontal_tolerance_m &&
         std::abs(s.vd_mps) <= c.vertical_speed_tolerance_mps &&
         std::hypot(s.vn_mps, s.ve_mps) <= c.horizontal_speed_tolerance_mps &&
         std::abs(s.roll_rad) <= c.attitude_tolerance_rad &&
         std::abs(s.pitch_rad) <= c.attitude_tolerance_rad &&
         std::abs(angle(s.yaw_rad - flight_command_.yaw_rad)) <=
             c.yaw_tolerance_rad;
}
bool MissionSupervisor::dwell(bool good, const VehicleState &s) {
  if (!good) {
    stable_since_sim_s_.reset();
    return false;
  }
  if (!stable_since_sim_s_)
    stable_since_sim_s_ = s.simulation_time_s;
  return s.simulation_time_s - *stable_since_sim_s_ >=
         flight_config_.stable_dwell_s;
}
bool MissionSupervisor::forward_settled(const VehicleState &s) {
  if (flight_config_.forward_settle_s==0) return dwell(mc_stable(s),s);
  bool rates_ok=false;
  if(forward_previous_) {
    const auto &p=*forward_previous_;
    const double dt=s.simulation_time_s-p.simulation_time_s;
    // Euler-angle differences are observed rates, not body gyro measurements.
    rates_ok=dt>0 && dt<=flight_config_.max_sample_gap_s &&
        std::abs(angle(s.pitch_rad-p.pitch_rad)/dt)<=flight_config_.forward_rate_rad_s &&
        std::abs(angle(s.yaw_rad-p.yaw_rad)/dt)<=flight_config_.forward_rate_rad_s;
  }
  forward_previous_=s;
  const bool good=mc_stable(s) && rates_ok &&
      std::abs(s.vd_mps)<=flight_config_.forward_vz_mps &&
      std::abs(angle(s.yaw_rad-flight_command_.yaw_rad))<=flight_config_.forward_yaw_rad;
  if(!good) {stable_since_sim_s_.reset();return false;}
  if(!stable_since_sim_s_) stable_since_sim_s_=s.simulation_time_s;
  return s.simulation_time_s-*stable_since_sim_s_>=flight_config_.forward_settle_s;
}
void MissionSupervisor::capture_mc_hold(const VehicleState &s) {
  flight_command_.request_id=0;flight_command_.mode_request=ModeRequest::NONE;
  flight_command_.north_m=s.north_m;flight_command_.east_m=s.east_m;
  flight_command_.down_m=s.down_m;flight_command_.yaw_rad=s.yaw_rad;
  flight_command_.altitude_m=-s.down_m;
}
std::string MissionSupervisor::resume_hold(const VehicleState &s,const FlightEvidence &e,double now) {
  if (phase_!=MissionPhase::MANUAL_PAUSED || !s.telemetry_valid || !s.telemetry_recent ||
      s.simulation_paused || s.simulation_reset || s.epoch!=flight_epoch_ ||
      (s.flight_mode!=FlightMode::MCMode && s.flight_mode!=FlightMode::FWMode) || flight_intent_.pending() ||
      !std::isfinite(now) || now<last_step_s_ ||
      !e.control_source() || *e.control_source()!=1 || !e.reference_ready() ||
      !e.delivery_ready() || (!e.mock_provenance && !e.live_valid()))
    return "resume_requires_fresh_MC_or_FW_and_Mission_confirmation";
  if(s.flight_mode==FlightMode::FWMode && (!std::isfinite(s.airspeed_mps) || s.airspeed_mps<8 || s.airspeed_mps>25))
    return "resume_FW_airspeed_outside_existing_command_range";
  capture_mc_hold(s);
  if(s.flight_mode==FlightMode::FWMode) {
    flight_command_.airspeed_mps=s.airspeed_mps;flight_command_.l1_eta_rad=0;
  }
  standby_mode_=s.flight_mode;
  last_command_sent_s_=now;last_step_s_=now;
  last_sequence_=s.sequence;last_sample_sim_s_=s.simulation_time_s;
  failed_back_hold_=false;failed_fw_hold_=false;failure_.clear();
  // Explicit resume captures current MC position/Yaw or FW altitude/Va.
  enter(MissionPhase::STANDBY,now);
  return {};
}
std::string MissionSupervisor::continue_after_handover(const VehicleState &s,const FlightEvidence &e,double now) {
  if(!flight_config_.operator_handover_test || phase_!=MissionPhase::STANDBY ||
      !s.telemetry_valid || !s.telemetry_recent || s.simulation_paused || s.simulation_reset ||
      s.epoch!=flight_epoch_ || s.flight_mode!=standby_mode_ || flight_intent_.pending() ||
      !e.control_source() || *e.control_source()!=1 || !e.delivery_ready() ||
      !e.reference_ready() || (!e.mock_provenance && !e.live_valid()) ||
      !std::isfinite(now) || now<last_step_s_)
    return "handover_continue_not_ready";
  if(s.flight_mode==FlightMode::MCMode) {
    capture_mc_hold(s);
    flight_command_.yaw_rad=angle(flight_config_.transition_heading_rad+
        (flight_config_.transition_heading_relative?home_.yaw_rad:0.));
    flight_command_.airspeed_mps=flight_config_.fw_airspeed_mps;
    enter(MissionPhase::FORWARD_TRANSITION_PREPARE,now);
  } else if(s.flight_mode==FlightMode::FWMode) {
    flight_command_.airspeed_mps=flight_config_.fw_airspeed_mps;
    flight_command_.l1_eta_rad=0;
    enter(MissionPhase::BACK_TRANSITION_PREPARE,now);
  } else return "stable_MC_or_FW_required";
  return {};
}
MissionAction MissionSupervisor::advance(const VehicleState &s,
                                         const FlightEvidence &e, double now) {
  MissionAction result;
  if (flight_started_)
    flight_intent_.observe(s);
  if (!flight_started_ || phase_ == MissionPhase::MANUAL_PAUSED)
    return result;
  const bool usable=s.telemetry_valid && s.telemetry_recent && !s.simulation_paused &&
      !s.simulation_reset && s.epoch==flight_epoch_;
  if (phase_!=MissionPhase::AUTHORITY_PREPARE && phase_!=MissionPhase::AUTHORITY_ACQUIRE &&
      usable && e.control_source() && *e.control_source()==0 &&
      !transitioning(s.flight_mode) && !flight_intent_.pending()) {
    failed_back_hold_=false;failed_fw_hold_=false;
    phase_=MissionPhase::MANUAL_PAUSED;
    failure_=e.source?"manual_source_observed":"manual_source_acknowledged";
    return result;
  }
  if (phase_==MissionPhase::FAILED) {
    // Spatial test failure in FW stops progression, not valid setpoint delivery.
    // This is not a return path; the operator must end the test or take over.
    if(failed_fw_hold_) {
      if(!usable || s.flight_mode!=FlightMode::FWMode || !e.control_source() ||
         *e.control_source()!=1 || !e.delivery_ready() || !e.reference_ready() ||
         (!e.mock_provenance && !e.live_valid()) || !std::isfinite(now) ||
         now<last_step_s_ || now-last_command_sent_s_>=flight_config_.command_timeout_s ||
         s.sequence<last_sequence_ || s.simulation_time_s<last_sample_sim_s_) {
        failed_fw_hold_=false;return result;
      }
      last_step_s_=now;last_sequence_=s.sequence;last_sample_sim_s_=s.simulation_time_s;
      result.command=flight_command_;return result;
    }
    // Only a spatial test-limit failure during an already observed back
    // transition retains NONE output. It never resumes the test or clears FAIL.
    if (!failed_back_hold_) return result;
    if (!usable || !e.control_source() || *e.control_source()!=1 ||
        !e.delivery_ready() || (!e.mock_provenance && !e.live_valid()) ||
        !e.reference_ready() || !std::isfinite(now) || now<last_step_s_ ||
        now-last_command_sent_s_>=flight_config_.command_timeout_s ||
        (s.flight_mode!=FlightMode::MCTransition && s.flight_mode!=FlightMode::MCMode)) {
      failed_back_hold_=false; return result;
    }
    if (s.flight_mode==FlightMode::MCTransition &&
        now-phase_started_s_>=flight_config_.transition_timeout_s) {
      failed_back_hold_=false;return result;
    }
    if (!failed_back_captured_) {
      capture_mc_hold(s);
      if(s.flight_mode==FlightMode::MCMode) failed_back_captured_=true;
    }
    last_step_s_=now;
    result.command=flight_command_;
    return result;
  }
  if (!std::isfinite(now) || now < last_step_s_) {
    fail("steady_clock_regressed");
    return result;
  }
  last_step_s_ = now;
  if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
      s.simulation_reset || s.epoch != flight_epoch_) {
    fail("telemetry_invalid_stale_pause_or_reset");
    return result;
  }
  if ((!e.mock_provenance && !e.live_valid()) || !e.reference_ready() ||
      (!e.live_valid() && e.simulation_time_s != s.simulation_time_s)) {
    fail("evidence_missing_or_stale");
    return result;
  }
  if (now - last_command_sent_s_ >= flight_config_.command_timeout_s) {
    fail("command_publication_stalled");
    return result;
  }
  const bool new_sample = s.sequence > last_sequence_;
  if (s.sequence < last_sequence_ || s.simulation_time_s < last_sample_sim_s_) {
    fail("state_regressed");
    return result;
  }
  if (new_sample && s.simulation_time_s - last_sample_sim_s_ >
                        flight_config_.max_sample_gap_s)
    stable_since_sim_s_.reset();
  if (new_sample) {
    last_sequence_ = s.sequence;
    last_sample_sim_s_ = s.simulation_time_s;
  }
  metric_state_ = s;
  if (new_sample)
    sample_transition(s, now);
  if (flight_config_.guidance_test &&
      (phase_!=MissionPhase::STANDBY || s.flight_mode==FlightMode::FWMode)) {
    const double dn=s.north_m-home_.north_m, de=s.east_m-home_.east_m;
    const double heading=flight_config_.transition_heading_rad+
        (flight_config_.transition_heading_relative?home_.yaw_rad:0.);
    const double cross=-dn*std::sin(heading)+de*std::cos(heading);
    const bool cross_out=std::abs(cross)>flight_config_.test_cross_track_m;
    const bool area_out=dn<flight_config_.test_min_ne_m || dn>flight_config_.test_max_ne_m ||
        de<flight_config_.test_min_ne_m || de>flight_config_.test_max_ne_m;
    if(cross_out || area_out) {
      const bool captured_back_hold=phase_==MissionPhase::MC_STABILIZE_AFTER_BACK &&
          s.flight_mode==FlightMode::MCMode;
      const bool back=((phase_==MissionPhase::BACK_TRANSITION && seen_transition_) ||
          captured_back_hold) &&
          (s.flight_mode==FlightMode::MCTransition || s.flight_mode==FlightMode::MCMode) &&
          e.control_source() && *e.control_source()==1 && e.delivery_ready();
      fail(cross_out?"test_cross_track_exceeded":"test_flight_area_exceeded");
      if(s.flight_mode==FlightMode::FWMode && e.control_source() &&
          *e.control_source()==1 && e.delivery_ready()) {
        failed_fw_hold_=true;
        flight_command_.request_id=0;flight_command_.mode_request=ModeRequest::NONE;
        flight_command_.l1_eta_rad=0;
        result.command=flight_command_;
      }
      if(back) {
        failed_back_hold_=true;failed_back_captured_=s.flight_mode==FlightMode::MCMode;
        if(!captured_back_hold) capture_mc_hold(s);
        result.command=flight_command_;
      }
      return result;
    }
    if ((transitioning(s.flight_mode) || s.flight_mode==FlightMode::FWMode) &&
        home_.down_m-s.down_m<flight_config_.test_min_height_m) {
      fail("test_transition_altitude_margin_lost"); return result;
    }
  }
  const bool authority_phase = phase_ == MissionPhase::AUTHORITY_PREPARE ||
                               phase_ == MissionPhase::AUTHORITY_ACQUIRE;
  if (!authority_phase && (!e.control_source() || *e.control_source() != 1)) {
    if (e.control_source() && *e.control_source() == 0 &&
        !transitioning(s.flight_mode) && !flight_intent_.pending()) {
      phase_ = MissionPhase::MANUAL_PAUSED;
      failure_ =
          e.source ? "manual_source_observed" : "manual_source_acknowledged";
    } else
      fail("source_unverified_or_changed_during_transition");
    return result;
  }
  if (!authority_phase && !e.delivery_ready()) {
    fail("command_receipt_lost");
    return result;
  }
  if (authority_phase &&
      now - phase_started_s_ >= flight_config_.request_timeout_s) {
    fail("authority_timeout");
    return result;
  }
  switch (phase_) {
  case MissionPhase::AUTHORITY_PREPARE:
    if (s.flight_mode != FlightMode::EngineOff) {
      fail("mode_changed_before_authority");
      break;
    }
    if (sent_count_ > 0 && e.delivery_ready() && new_sample)
      enter(MissionPhase::AUTHORITY_ACQUIRE, now);
    break;
  case MissionPhase::AUTHORITY_ACQUIRE:
    if (s.flight_mode != FlightMode::EngineOff) {
      fail("mode_changed_before_engine_start");
      break;
    }
    if (!authority_requested_) {
      result.request_mission_authority = true;
      authority_requested_ = true;
    }
    if (authority_accepted_ && !*authority_accepted_) {
      fail("authority_rejected");
      break;
    }
    if (authority_accepted_ && *authority_accepted_ && e.control_source() &&
        *e.control_source() == 1 && new_sample) {
      enter(MissionPhase::ENGINE_START, now);
      request_mode(ModeRequest::ENGINE_START, now);
    }
    break;
  case MissionPhase::ENGINE_START:
  case MissionPhase::FLIGHT_START: {
    const bool engine = phase_ == MissionPhase::ENGINE_START;
    const auto source = engine ? FlightMode::EngineOff : FlightMode::Idle;
    const auto target = engine ? FlightMode::Idle : FlightMode::MCMode;
    if (now - phase_started_s_ >= flight_config_.request_timeout_s) {
      fail("mode_request_timeout_no_auto_retry");
      break;
    }
    if (s.flight_mode == target && new_sample) {
      if (engine) {
        enter(MissionPhase::FLIGHT_START, now);
        request_mode(ModeRequest::FLIGHT_START, now);
      } else {
        enter(MissionPhase::MC_TAKEOFF, now);
        flight_command_.request_id = 0;
        flight_command_.mode_request = ModeRequest::NONE;
        flight_command_.north_m = s.north_m;
        flight_command_.east_m = s.east_m;
        flight_command_.yaw_rad = recon_ ? angle(flight_config_.transition_heading_rad) : s.yaw_rad;
        target_down_m_ = s.down_m - resolve_takeoff_height(flight_config_);
        flight_command_.down_m = target_down_m_;
        flight_command_.altitude_m = -target_down_m_;
      }
    } else if (s.flight_mode != source) {
      fail("unexpected_flight_mode");
    }
    break;
  }
  case MissionPhase::MC_TAKEOFF:
  case MissionPhase::MC_STABILIZE:
    if (s.flight_mode != FlightMode::MCMode) {
      fail("unexpected_takeoff_mode");
      break;
    }
    if (now - phase_started_s_ >= flight_config_.takeoff_timeout_s) {
      fail("takeoff_stabilization_timeout");
      break;
    }
    if (new_sample) {
      if (mc_stable(s) && phase_ == MissionPhase::MC_TAKEOFF)
        phase_ = MissionPhase::MC_STABILIZE;
      if (dwell(mc_stable(s), s)) {
        stage2_complete_ = true;
        enter(MissionPhase::STAGE2_COMPLETE, now);
      }
    }
    break;
  case MissionPhase::STAGE2_COMPLETE:
    if (s.flight_mode != FlightMode::MCMode) {
      fail("mode_changed_after_stage2");
      break;
    }
    if (flight_config_.operator_handover_test) {
      standby_mode_=FlightMode::MCMode;enter(MissionPhase::STANDBY,now);
    } else if (flight_config_.guidance_test)
      begin_guidance(false,s,now);
    else if (flight_config_.include_stage3)
      enter(MissionPhase::FORWARD_TRANSITION_PREPARE, now);
    break;
  case MissionPhase::MC_GUIDANCE_TEST:
    advance_guidance(false,s,now,new_sample);
    break;
  case MissionPhase::FW_GUIDANCE_TEST:
    advance_guidance(true,s,now,new_sample);
    break;
  case MissionPhase::FORWARD_TRANSITION_PREPARE:
  case MissionPhase::BACK_TRANSITION_PREPARE: {
    const bool forward = phase_ == MissionPhase::FORWARD_TRANSITION_PREPARE;
    if ((!e.final_source_lock_verified && !e.ros_transition_policy_ready) ||
        !e.corridor_verified || !e.airspeed_freshness_verified) {
      fail("transition_qualification_unverified");
      break;
    }
    if (s.flight_mode != (forward ? FlightMode::MCMode : FlightMode::FWMode)) {
      fail("wrong_transition_source_mode");
      break;
    }
    if (now - phase_started_s_ >= (flight_config_.guidance_test ? flight_config_.guidance_timeout_s : flight_config_.takeoff_timeout_s)) {
      fail("transition_preparation_timeout");
      break;
    }
    // Mission stability only. Simulink alone owns its Guard/debounce/yaw-rate
    // decision.
    const bool fixed_recon=recon_&&(std::isfinite(recon_->fixed_altitude_world_z)||std::isfinite(recon_->cruise_world_z));
    if(!forward&&fixed_recon)flight_command_.airspeed_mps=std::max(20.,recon_->config.airspeed_mps);
    const bool back_ready=(!fixed_recon||s.airspeed_mps>=18)&&fw_stable(s) && (!flight_config_.guidance_test ||
        (s.airspeed_mps>=18 && std::abs(s.roll_rad)<.13962634 && std::abs(s.vd_mps)<.5));
    if (new_sample && (forward ? forward_settled(s) : dwell(back_ready,s))) {
      auto op = forward ? ModeRequest::REQUEST_FW : ModeRequest::REQUEST_MC;
      flight_intent_.begin(op,
                           s); // lock BEFORE creating/publishing the request
      enter(forward ? MissionPhase::FORWARD_TRANSITION
                    : MissionPhase::BACK_TRANSITION,
            now);
      seen_transition_ = false;
      request_mode(op, now);
    }
    break;
  }
  case MissionPhase::FORWARD_TRANSITION:
  case MissionPhase::BACK_TRANSITION: {
    const bool forward = phase_ == MissionPhase::FORWARD_TRANSITION;
    const auto trans =
        forward ? FlightMode::FWTransition : FlightMode::MCTransition;
    const auto source = forward ? FlightMode::MCMode : FlightMode::FWMode;
    const auto target = forward ? FlightMode::FWMode : FlightMode::MCMode;
    if ((!e.final_source_lock_verified && !e.ros_transition_policy_ready) ||
        !e.corridor_verified || !e.airspeed_freshness_verified) {
      fail("transition_qualification_lost");
      break;
    }
    if (forward && seen_transition_ &&
        (s.forward_transition_phase == 3 || s.forward_transition_phase == 5 ||
         s.flight_mode == source)) {
      fail("forward_abort_observed");
      break;
    }
    if (now - phase_started_s_ >= (seen_transition_
                                       ? flight_config_.transition_timeout_s
                                       : flight_config_.request_timeout_s)) {
      fail(seen_transition_ ? "transition_timeout"
                            : "transition_guard_wait_timeout");
      break;
    }
    if (s.flight_mode == trans && new_sample) {
      if (!seen_transition_)
        phase_started_s_ = now;
      seen_transition_ = true;
      // Keep the inactive MC target near the aircraft throughout back transition;
      // capture once more on the first observed MCMode sample below.
      if (!forward) capture_mc_hold(s);
      flight_command_.mode_request = ModeRequest::NONE;
      flight_command_.request_id = 0;
    } else if (s.flight_mode == target && new_sample) {
      if (!seen_transition_) {
        fail("transition_entry_not_observed");
        break;
      }
      finish_transition(true, false, "COMPLETED", now);
      flight_command_.mode_request = ModeRequest::NONE;
      flight_command_.request_id = 0;
      if (forward)
        enter(MissionPhase::FW_STABILIZE, now);
      else {
        // Capture exactly once at observed MC return; never reuse the old
        // takeoff position.
        capture_mc_hold(s);
        enter(MissionPhase::MC_STABILIZE_AFTER_BACK, now);
      }
    } else if (s.flight_mode != source && s.flight_mode != trans) {
      fail("unexpected_transition_mode");
    } else if (seen_transition_ && s.flight_mode == source) {
      fail("unexpected_transition_return");
    }
    break;
  }
  case MissionPhase::FW_STABILIZE:
    if (s.flight_mode != FlightMode::FWMode) {
      fail("fw_mode_lost");
      break;
    }
    if (!e.airspeed_freshness_verified) {
      fail("airspeed_freshness_unverified");
      break;
    }
    if (now - phase_started_s_ >= (flight_config_.guidance_test ? flight_config_.guidance_timeout_s : flight_config_.takeoff_timeout_s)) {
      fail("fw_stabilization_timeout");
      break;
    }
    if (new_sample && dwell(fw_stable(s), s)) {
      if (flight_config_.operator_handover_test) {
        standby_mode_=FlightMode::FWMode;enter(MissionPhase::STANDBY,now);
      } else if (flight_config_.guidance_test) begin_guidance(true,s,now);
      else if(recon_) begin_recon_route(false,s,now);
      else enter(MissionPhase::BACK_TRANSITION_PREPARE, now);
    }
    break;
  case MissionPhase::MC_STABILIZE_AFTER_BACK:
    if (s.flight_mode != FlightMode::MCMode) {
      fail("mc_return_mode_lost");
      break;
    }
    if (now - phase_started_s_ >= (flight_config_.guidance_test ? flight_config_.guidance_timeout_s : flight_config_.takeoff_timeout_s)) {
      fail("mc_return_stabilization_timeout");
      if(recon_){failed_back_hold_=true;failed_back_captured_=true;}
      break;
    }
    if (new_sample && dwell(mc_stable(s), s)) {
      if(recon_) {recon_last_sim_=s.simulation_time_s;enter(MissionPhase::MC_HOME_APPROACH,now);}
      else enter(MissionPhase::STAGE3_COMPLETE, now);
    }
    break;
  case MissionPhase::FW_ENTRY:
  case MissionPhase::SURVEY:
  case MissionPhase::FW_RETURN:
  case MissionPhase::MC_HOME_APPROACH:
    advance_recon(s,now,new_sample);
    break;
  case MissionPhase::MC_LANDING:
  case MissionPhase::TOUCHDOWN_CONFIRM:
    if (s.flight_mode != FlightMode::MCMode) {
      fail("landing_mode_changed"); break;
    }
    if (new_sample) {
      const double dt=std::max(0.,std::min(.2,s.simulation_time_s-landing_last_sim_s_));
      landing_last_sim_s_=s.simulation_time_s;
      // 0.3 m/s target descent; pause descent if the aircraft lags the target.
      if (phase_ == MissionPhase::MC_LANDING &&
          std::abs(s.down_m-flight_command_.down_m)<.5)
        flight_command_.down_m=std::min(home_.down_m,flight_command_.down_m+.3*dt);
      flight_command_.altitude_m=-flight_command_.down_m;
      if (phase_ == MissionPhase::MC_LANDING &&
          flight_command_.down_m >= home_.down_m && dwell(landing_candidate(s),s))
        enter(MissionPhase::TOUCHDOWN_CONFIRM,now);
    }
    // Keep NONE at the pad until an explicit operator contact confirmation.
    break;
  case MissionPhase::FLIGHT_STOP:
  case MissionPhase::ENGINE_STOP: {
    const bool stop_flight=phase_==MissionPhase::FLIGHT_STOP;
    const auto expected=stop_flight?FlightMode::Idle:FlightMode::EngineOff;
    const auto before=stop_flight?FlightMode::MCMode:FlightMode::Idle;
    if (now-phase_started_s_>=flight_config_.request_timeout_s) {
      fail("stop_request_timeout"); break;
    }
    if (new_sample && s.flight_mode==expected) {
      if (stop_flight) {
        enter(MissionPhase::ENGINE_STOP,now);
        request_mode(ModeRequest::ENGINE_STOP,now);
      } else {
        flight_command_.mode_request=ModeRequest::NONE;
        flight_command_.request_id=0;
        enter(MissionPhase::COMPLETE,now);
      }
    } else if (s.flight_mode!=before) fail("unexpected_stop_mode");
    break;
  }
  case MissionPhase::COMPLETE:
    if (s.flight_mode!=FlightMode::EngineOff) fail("mode_changed_after_shutdown");
    break;
  case MissionPhase::STANDBY:
    if(s.flight_mode!=standby_mode_) fail("mode_changed_during_operator_hold");
    break;
  case MissionPhase::STAGE3_COMPLETE:
    if (s.flight_mode != FlightMode::MCMode)
      fail("mode_changed_after_stage3");
    // Continue the captured MC hold. No landing/stop/disarm is generated.
    break;
  default:
    fail("unimplemented_sequence_phase");
    break;
  }
  if ((phase_ != MissionPhase::FAILED || failed_fw_hold_ || failed_back_hold_) && phase_ != MissionPhase::MANUAL_PAUSED)
    result.command = flight_command_;
  return result;
}
bool MissionSupervisor::fw_stable(const VehicleState &s) const {
  return std::abs(s.airspeed_mps - flight_command_.airspeed_mps) <=
             flight_config_.fw_airspeed_tolerance_mps &&
         std::abs(-s.down_m - flight_command_.altitude_m) <=
             flight_config_.altitude_tolerance_m &&
         std::abs(s.vd_mps) <= flight_config_.vertical_speed_tolerance_mps &&
         std::abs(s.roll_rad) <= flight_config_.attitude_tolerance_rad &&
         std::abs(s.pitch_rad) <= flight_config_.attitude_tolerance_rad;
}
void MissionSupervisor::sample_transition(const VehicleState &s, double now) {
  if (transitions_.empty() || transitions_.back().finished)
    return;
  auto &r = transitions_.back();
  r.samples.push_back(s);
  const auto expected = r.request == ModeRequest::REQUEST_FW
                            ? FlightMode::FWTransition
                            : FlightMode::MCTransition;
  if (!r.entry_index && s.flight_mode == expected) {
    r.entry_index = r.samples.size() - 1;
    r.entry_steady_s = now;
  }
}
void MissionSupervisor::finish_transition(bool complete, bool abort,
                                          const std::string &why, double now) {
  if (transitions_.empty() || transitions_.back().finished)
    return;
  auto &r = transitions_.back();
  r.finished = true;
  r.completed = complete;
  r.aborted = abort;
  r.outcome = why;
  r.finish_steady_s = now;
}
} // namespace vtol_mission
