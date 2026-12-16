#include "vtol_mission/mission_node.hpp"
#include <cmath>
#include <stdexcept>
namespace vtol_mission {
bool MissionNode::relay_delivery_recent() const {
  return relay_count_ > live_relay_baseline_ &&
         steady_now() - relay_received_s_ < .5;
}
FlightEvidence MissionNode::live_evidence() const {
  FlightEvidence e;
  const auto s = state();
  if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
      s.simulation_reset)
    return e;
  if (service_profile_) {
    e.live_service_feedback_valid = true;
    // Relative target capture needs current local state, not a WGS84 origin.
    // Neither origin_valid nor actual Source is claimed to be observed.
    e.local_reference_ready = s.epoch == live_epoch_;
    e.relay_delivery_ready = relay_delivery_recent();
    if (!uncertain_)
      e.acknowledged_source = acknowledged_source_;
    e.ros_transition_policy_ready = true;
  } else {
    const auto d = diagnostics_.snapshot(steady_now());
    if (!d || d->flight_mode != static_cast<uint8_t>(s.flight_mode))
      return e;
    e.live_diagnostics_valid = true;
    e.origin_verified = d->origin_valid && s.epoch == live_epoch_ &&
                        d->origin_enu == live_origin_;
    e.command_received = d->received && d->recent && d->command_ready &&
                         d->rx_count > live_rx_baseline_;
    e.source = d->active_source;
    e.final_source_lock_verified =
        d->transition_locked == transitioning(s.flight_mode);
  }
  e.corridor_verified = live_corridor_reviewed_;
  e.airspeed_freshness_verified = live_airspeed_reviewed_;
  return e;
}
std::string MissionNode::begin_live_acquisition() {
  const auto s = state();
  const bool resume=supervisor_.phase()==MissionPhase::MANUAL_PAUSED;
  const bool retry_initial=!supervisor_.sequence_started() && !live_acquire_pending_ &&
      !live_error_.empty() && !uncertain_;
  if ((!resume && supervisor_.sequence_started()) || (live_stream_ && !retry_initial) || busy_ || uncertain_ ||
      !s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
      s.simulation_reset || (resume ? (s.flight_mode!=FlightMode::MCMode && s.flight_mode!=FlightMode::FWMode) ||
          supervisor_.transition_pending() || !live_evidence().control_source() ||
          *live_evidence().control_source()!=0 : s.flight_mode!=FlightMode::EngineOff) ||
      commands_->subscribers() == 0)
    return resume?"resume_requires_fresh_manual_MC_or_FW_relay":"acquire_requires_fresh_engineoff_relay";
  const auto d = diagnostics_.snapshot(steady_now());
  if (!service_profile_ && (!d || (resume ? !d->origin_valid || d->transition_locked : !ground_state_ok())))
    return "diagnostics_not_ready";
  const auto &c = sequence_config_;
  live_hold_ = {0,         ModeRequest::NONE, s.north_m,         s.east_m,
                s.down_m,  s.yaw_rad,         c.fw_airspeed_mps, -s.down_m,
                c.fw_l1_m, c.fw_eta_rad};
  try {
    encode_command(live_hold_);
  } catch (const std::exception &) {
    return "valid_hold_config_required";
  }
  if (c.fw_airspeed_mps <= 0 || c.fw_l1_m <= 0)
    return "positive_FW_hold_fields_required";
  if(resume && s.flight_mode==FlightMode::FWMode) {
    if(!std::isfinite(s.airspeed_mps) || s.airspeed_mps<8 || s.airspeed_mps>25)
      return "resume_FW_airspeed_outside_existing_command_range";
    live_hold_.airspeed_mps=s.airspeed_mps;live_hold_.l1_eta_rad=0;
  }
  live_resume_mode_=s.flight_mode;
  live_epoch_ = s.epoch;
  if (d && !service_profile_) {
    live_origin_ = d->origin_enu;
    live_rx_baseline_ = d->rx_count;
  }
  live_relay_baseline_ = relay_count_;
  live_resume_pending_ = resume;
  live_acquire_pending_ = true;
  live_acquire_sent_ = false;
  live_acquire_reply_.reset();
  live_acquire_deadline_ = steady_now() + 4.;
  live_error_.clear();
  live_stream_ = true;
  return {};
}
void MissionNode::configure_live_sequence() {
  if (mock_io_ || !forwarding_)
    throw std::invalid_argument(
        "live requires real I/O and wrapper forwarding");
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  live_authorized_ =
      declare_parameter("stage23.live.flight_authorized", false, ro);
  live_auto_acquire_ = declare_parameter("stage23.live.auto_acquire", true, ro);
  live_corridor_reviewed_ =
      declare_parameter("stage23.live.corridor_reviewed", false, ro);
  live_airspeed_reviewed_ =
      declare_parameter("stage23.live.airspeed_timing_reviewed", false, ro);
  configure_flight_config();
  timed_fw_manual_s_=declare_parameter("stage23.test.fw_manual_duration_s",0.,ro);
  if(!std::isfinite(timed_fw_manual_s_) || timed_fw_manual_s_<0 || timed_fw_manual_s_>5 ||
      (timed_fw_manual_s_>0 && (!sequence_config_.operator_handover_test ||
       !sequence_config_.guidance_test || !sequence_config_.include_stage3)))
    throw std::invalid_argument("timed_FW_test_requires_handover_guidance_and_duration_up_to_5s");
  timed_fw_state_=timed_fw_manual_s_>0?"waiting_for_FW":"disabled";
  live_sequence_ = true;
  wrapper_client_ =
      create_client<Bool>(get_parameter("wrapper_service").as_string());
  performance_ = create_publisher<std_msgs::msg::String>(
      declare_parameter(
          "stage23.performance_topic",
          std::string("/tiltrotor/mission/transition_performance"), ro),
      10);
  acquire_live_ = create_service<std_srvs::srv::Trigger>(
      declare_parameter("stage23.acquire_service",
                        std::string("/tiltrotor/mission/acquire_authority"),
                        ro),
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr res) {
        live_auto_attempted_ = true;
        const auto why = begin_live_acquisition();
        res->success = why.empty();
        res->message =
            why.empty() ? "NONE_preparation_started_no_engine_start" : why;
      });
  start_sequence_ = create_service<std_srvs::srv::Trigger>(
      declare_parameter("stage23.start_service",
                        std::string("/tiltrotor/mission/start"), ro),
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (!live_authorized_) {
          res->message = "explicit_flight_authorization_required";
          return;
        }
        if(recon_enabled_ && (!supervisor_.recon_configured() || !recon_origin_ ||
            steady_now()-recon_odom_received_>.5)) {
          res->message="configured_mission_and_current_coordinate_alignment_required";return;
        }
        if(recon_enabled_&&recon_require_world_identity_){try{require_active_terrain(recon_root_,recon_terrain_profile_);}catch(const std::exception&e){res->message=e.what();return;}}
        const auto e = live_evidence();
        const auto source = e.control_source();
        if (!live_stream_ || live_acquire_pending_ || !live_error_.empty() ||
            !e.live_valid() || !e.reference_ready() || !e.delivery_ready() ||
            !source || *source != 1 || !context().mission_prepared) {
          res->message = "Mission_confirmation_and_command_delivery_required";
          return;
        }
        if (!service_profile_) {
          const auto d = diagnostics_.snapshot(steady_now());
          if (!d || !sequence_config_.first_request_id ||
              *sequence_config_.first_request_id <= d->processed_high_water ||
              *sequence_config_.first_request_id <= d->last_received_id) {
            res->message = "request_id_must_exceed_observed_high_water";
            return;
          }
        }
        if (sequence_config_.include_stage3 &&
            (!live_corridor_reviewed_ || !live_airspeed_reviewed_)) {
          res->message = "transition_space_and_airspeed_timing_review_required";
          return;
        }
        const bool continuation=supervisor_.sequence_started() && supervisor_.phase()==MissionPhase::STANDBY;
        const auto why = continuation ? supervisor_.continue_after_handover(state(),e,steady_now()) :
            supervisor_.start(sequence_config_, e, state(), steady_now());
        res->success = why.empty();
        res->message = why.empty() ? "LIVE_SEQUENCE_EXPLICITLY_STARTED" : why;
      });
  auto landing_request = [this](bool confirm, std_srvs::srv::Trigger::Response::SharedPtr res) {
    const auto e=live_evidence();
    if (!live_authorized_ || !live_stream_ || busy_ || uncertain_ ||
        !e.live_valid() || !e.delivery_ready() || !e.control_source() ||
        *e.control_source()!=1 || !live_error_.empty()) {
      res->message="live_landing_state_not_ready"; return;
    }
    const auto why=confirm?supervisor_.confirm_touchdown(state(),steady_now()):
                           supervisor_.request_landing(state(),steady_now());
    res->success=why.empty();
    res->message=why.empty()?(confirm?"OPERATOR_TOUCHDOWN_CONFIRMED":"PAD_DESCENT_REQUESTED"):why;
  };
  land_service_=create_service<std_srvs::srv::Trigger>("/tiltrotor/mission/land",
      [landing_request](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res){landing_request(false,res);});
  touchdown_service_=create_service<std_srvs::srv::Trigger>("/tiltrotor/mission/confirm_touchdown",
      [landing_request](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res){landing_request(true,res);});
  live_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                  [this] { tick_live_sequence(); });
}
// One-shot, explicitly enabled SITL trial. Ordinary Manual Override is unchanged.
// Reuses the wrapper, current-target acquisition and existing reverse FSM.
void MissionNode::tick_timed_fw_handover(const VehicleState &s,double now) {
  if(timed_fw_manual_s_<=0 || timed_fw_done_ || !supervisor_.sequence_started()) return;
  if(!timed_fw_origin_) timed_fw_origin_=s;
  if(!timed_fw_requested_ && !timed_fw_notice_sim_ &&
      (supervisor_.phase()!=MissionPhase::STANDBY || s.flight_mode!=FlightMode::FWMode)) return;
  auto abort=[&](const std::string &why) {
    timed_fw_done_=true;timed_fw_state_="aborted_"+why;
    // Cancel only an unsent timed acquisition. An already forwarded request
    // has an outcome to observe; never pretend it was undone.
    if(timed_fw_resuming_ && live_acquire_pending_ && !live_acquire_sent_) {
      live_acquire_pending_=false;live_resume_pending_=false;
      live_stream_=false;prepared_valid_=false;
    }
    RCLCPP_ERROR(get_logger(),"Timed FW trial stopped: %s; no queued source request",why.c_str());
  };
  const auto &c=sequence_config_;const auto &o=*timed_fw_origin_;
  const auto e=live_evidence();const auto source=e.control_source();
  if(!live_authorized_ || !s.telemetry_valid || !s.telemetry_recent ||
      s.simulation_paused || s.simulation_reset || s.epoch!=o.epoch ||
      !e.live_valid() || !e.reference_ready() || uncertain_) {abort("state_unavailable");return;}
  if(s.flight_mode!=FlightMode::FWMode || context().transition_intent_pending ||
      supervisor_.phase()==MissionPhase::FAILED) {abort("mode_or_transition_changed");return;}
  const double dn=s.north_m-o.north_m,de=s.east_m-o.east_m;
  const double heading=c.transition_heading_rad+(c.transition_heading_relative?o.yaw_rad:0.);
  // Retain 200m from the rectangular boundary for the remaining trial; this is
  // an operational reservation, not a measured reverse-transition envelope.
  const bool space=dn>=c.test_min_ne_m+200 && de>=c.test_min_ne_m+200 &&
      dn<=c.test_max_ne_m && de<=c.test_max_ne_m &&
      std::abs(-dn*std::sin(heading)+de*std::cos(heading))<=c.test_cross_track_m &&
      o.down_m-s.down_m>=c.test_min_height_m+5;
  if(!space) {abort("space_or_height_margin");return;}
  if(!timed_fw_requested_) {
    if(!source || *source!=1 || !live_stream_ || !live_error_.empty() ||
        !e.delivery_ready() || !context().mission_prepared) {abort("mission_not_ready");return;}
    const auto &target=supervisor_.target();
    const bool stable=std::abs(s.vd_mps)<=c.vertical_speed_tolerance_mps &&
        std::abs(s.roll_rad)<=c.attitude_tolerance_rad &&
        std::abs(s.pitch_rad)<=c.attitude_tolerance_rad &&
        std::abs(-s.down_m-target.altitude_m)<=c.altitude_tolerance_m &&
        std::abs(s.airspeed_mps-target.airspeed_mps)<=c.fw_airspeed_tolerance_mps;
    if(!stable) {timed_fw_notice_sim_.reset();timed_fw_state_="waiting_for_FW_stability";return;}
    if(!timed_fw_notice_sim_) {
      timed_fw_notice_sim_=s.simulation_time_s;timed_fw_state_="manual_in_3_sim_seconds";
      RCLCPP_WARN(get_logger(),"FW MANUAL IN 3 SIM SECONDS: prepare for %.1fs small joystick test",timed_fw_manual_s_);
    }
    if(s.simulation_time_s-*timed_fw_notice_sim_<3) return;
    if(busy_ || !wrapper_client_->service_is_ready()) {abort("wrapper_unavailable_or_busy");return;}
    timed_fw_requested_=true;timed_fw_deadline_=now+4.;timed_fw_state_="requesting_manual";
    auto req=std::make_shared<Bool::Request>();req->data=false;
    wrapper_client_->async_send_request(req,[this](rclcpp::Client<Bool>::SharedFuture f) {
      try {timed_fw_reply_=f.get()->success;} catch(const std::exception &) {timed_fw_reply_=false;}
    });
    return;
  }
  if(!timed_fw_resuming_) {
    if(timed_fw_reply_ && !*timed_fw_reply_) {abort("manual_rejected_or_unknown");return;}
    if(!timed_fw_reply_ || !*timed_fw_reply_ || !source || *source!=0 ||
        supervisor_.phase()!=MissionPhase::MANUAL_PAUSED) {
      if(now>=timed_fw_deadline_) abort("manual_confirmation_timeout");
      return;
    }
    if(!timed_fw_manual_sim_) {
      timed_fw_manual_sim_=s.simulation_time_s;timed_fw_state_="manual_window";
      RCLCPP_WARN(get_logger(),"FW_MANUAL_WINDOW_OPEN: %.1f simulation seconds, then automatic resume",timed_fw_manual_s_);
    }
    timed_fw_remaining_s_=std::max(0.,timed_fw_manual_s_-(s.simulation_time_s-*timed_fw_manual_sim_));
    if(timed_fw_remaining_s_>0) return;
    if(busy_) {abort("authority_busy_at_resume");return;}
    const auto why=begin_live_acquisition();
    if(!why.empty()) {abort(why);return;}
    timed_fw_resuming_=true;timed_fw_state_="resuming_current_FW_targets";
    RCLCPP_WARN(get_logger(),"FW_MANUAL_WINDOW_CLOSED: joystick neutral; preparing automatic reverse transition");
    return;
  }
  if(!live_error_.empty()) {abort(live_error_);return;}
  if(live_acquire_pending_ || live_resume_pending_) return;
  if(busy_ || !source || *source!=1 || !e.delivery_ready() ||
      supervisor_.phase()!=MissionPhase::STANDBY) {abort("resume_not_confirmed");return;}
  const auto why=supervisor_.continue_after_handover(s,e,now);
  if(!why.empty()) {abort(why);return;}
  timed_fw_done_=true;timed_fw_state_="back_preparation_started";
  RCLCPP_INFO(get_logger(),"Automatic FW resumed; existing reverse preparation/FSM now active");
}
void MissionNode::tick_live_sequence() {
  if(recon_enabled_ && !supervisor_.recon_configured()) return;
  const auto s = state();
  const double now = steady_now();
  tick_timed_fw_handover(s,now);
  if (!live_stream_ && live_auto_acquire_ && !live_auto_attempted_) {
    if (!s.telemetry_valid || !s.telemetry_recent || s.simulation_paused ||
        s.simulation_reset || s.flight_mode != FlightMode::EngineOff) {
      first_live_state_s_ = 0;
      return;
    }
    if (first_live_state_s_ == 0)
      first_live_state_s_ = now;
    if (now - first_live_state_s_ < .5 || commands_->subscribers() == 0 ||
        !wrapper_client_->service_is_ready() || !backend_->service_is_ready())
      return;
    // One automatic initial acquisition only. Manual override never reacquires.
    live_auto_attempted_ = true;
    live_error_ = begin_live_acquisition();
  }
  if (!live_stream_)
    return;
  const auto e = live_evidence();
  const auto source = e.control_source();
  if (e.live_valid())
    live_coherent_s_ = now;
  if (!e.live_valid() && s.telemetry_valid && s.telemetry_recent &&
      !s.simulation_paused && now - live_coherent_s_ < .15)
    return;
  if (!e.live_valid() || !e.reference_ready() ||
      commands_->subscribers() == 0) {
    live_error_ = "live_state_or_relay_unavailable";
    live_stream_ = false;
    prepared_valid_ = false;
    return;
  }
  if (!supervisor_.sequence_started() || live_resume_pending_) {
    if (s.flight_mode != (live_resume_pending_?live_resume_mode_:FlightMode::EngineOff)) {
      live_error_ = "unexpected_mode_before_start";
      live_stream_ = false;
      prepared_valid_ = false;
      return;
    }
    if (!live_acquire_pending_ && source && *source == 0) {
      live_stream_ = false;
      prepared_valid_ = false;
      return;
    }
    if(live_resume_pending_) {
      // Follow the actual manual state while preparing the handover; no old target.
      live_hold_.north_m=s.north_m;live_hold_.east_m=s.east_m;
      live_hold_.down_m=s.down_m;live_hold_.yaw_rad=s.yaw_rad;live_hold_.altitude_m=-s.down_m;
      if(s.flight_mode==FlightMode::FWMode) {
        if(s.airspeed_mps<8 || s.airspeed_mps>25) {
          live_error_="resume_FW_airspeed_outside_existing_command_range";
          live_stream_=false;prepared_valid_=false;live_resume_pending_=false;return;
        }
        live_hold_.airspeed_mps=s.airspeed_mps;live_hold_.l1_eta_rad=0;
      }
    }
    prepare_command(live_hold_);
    publish_prepared_command();
    if (live_acquire_pending_) {
      if (now >= live_acquire_deadline_) {
        live_error_ = "authority_acquire_timeout";
        live_acquire_pending_ = false;
      } else if (e.delivery_ready() && !live_acquire_sent_) {
        if (source && *source == 1)
          live_acquire_pending_ = false;
        else if (wrapper_client_->service_is_ready()) {
          live_acquire_sent_ = true;
          auto req = std::make_shared<Bool::Request>();
          req->data = true;
          wrapper_client_->async_send_request(
              req, [this](rclcpp::Client<Bool>::SharedFuture f) {
                try {
                  live_acquire_reply_ = f.get()->success;
                  if (!*live_acquire_reply_) {
                    live_error_ = "authority_wrapper_rejected";
                    live_acquire_pending_ = false;
                  }
                } catch (const std::exception &) {
                  live_error_ = "authority_response_unknown";
                  live_acquire_pending_ = false;
                }
              });
        }
      } else if (live_acquire_sent_ && live_acquire_reply_.value_or(false) &&
                 !busy_ && source && *source == 1 && live_error_.empty())
        live_acquire_pending_ = false;
    }
    if (!live_acquire_pending_ && source && *source == 1 && live_error_.empty()) {
      if(live_resume_pending_) {
        live_error_=supervisor_.resume_hold(s,e,now);
        if(recon_resume_pending_ && live_error_.empty()) {
          live_error_=supervisor_.activate_recon_resume(s,now);
          recon_resume_pending_=false;
        }
        live_resume_pending_=false;
      } else supervisor_.await_explicit_start();
    }
    if(live_resume_pending_ && !live_error_.empty()) {
      live_resume_pending_=false;live_stream_=false;prepared_valid_=false;
    }
    return;
  }
  // Never initiate a transition while a source service is in flight.
  if (busy_) {
    // Keep the current NONE target at 10Hz during a source request, without
    // advancing the mission or creating a new mode request.
    auto hold=supervisor_.target();hold.request_id=0;hold.mode_request=ModeRequest::NONE;
    prepare_command(hold);
    if(publish_prepared_command())supervisor_.command_sent(now);
    return;
  }
  const auto action = supervisor_.advance(s, e, now);
  if (action.command) {
    prepare_command(*action.command);
    if (publish_prepared_command())
      supervisor_.command_sent(now);
  }
  if(supervisor_.phase()==MissionPhase::FAILED) live_error_=supervisor_.failure_reason();
  if (supervisor_.phase() == MissionPhase::MANUAL_PAUSED ||
      (supervisor_.phase() == MissionPhase::FAILED && !supervisor_.failed_back_hold_active() && !supervisor_.failed_fw_hold_active())) {
    live_error_ = supervisor_.failure_reason();
    live_stream_ = false;
    prepared_valid_ = false;
  }
  std_msgs::msg::String report;
  report.data = transition_metrics_json(supervisor_.transition_records());
  performance_->publish(report);
}
} // namespace vtol_mission
