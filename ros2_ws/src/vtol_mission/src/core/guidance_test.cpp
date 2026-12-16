#include "vtol_mission/core.hpp"
#include <cmath>
namespace vtol_mission {
namespace { double wrap(double a) {return std::atan2(std::sin(a),std::cos(a));} }
const char *MissionSupervisor::guidance_step() const {
  static const char *mc[]={"MC_INITIAL_HOLD","MC_YAW_PLUS","MC_YAW_RETURN","MC_NORTH","MC_EAST","MC_CURRENT_HOLD","MC_TRANSITION_HEADING"};
  static const char *fw[]={"FW_VA_UP","FW_VA_RETURN","FW_ALT_UP","FW_ALT_RETURN","FW_ETA_POSITIVE","FW_NEUTRAL_AFTER_POSITIVE","FW_ETA_NEGATIVE","FW_NEUTRAL_AFTER_NEGATIVE"};
  if(phase_==MissionPhase::MC_GUIDANCE_TEST && guidance_index_<7)return mc[guidance_index_];
  if(phase_==MissionPhase::FW_GUIDANCE_TEST && guidance_index_<8)return fw[guidance_index_];
  return "NONE";
}
void MissionSupervisor::begin_guidance(bool fw,const VehicleState &s,double now) {
  enter(fw?MissionPhase::FW_GUIDANCE_TEST:MissionPhase::MC_GUIDANCE_TEST,now);
  guidance_index_=0;
  guidance_base_=flight_command_;
  if(!fw) {
    guidance_base_.north_m=s.north_m;guidance_base_.east_m=s.east_m;
    guidance_base_.down_m=s.down_m;guidance_base_.yaw_rad=s.yaw_rad;
    guidance_base_.altitude_m=-s.down_m;
  }
  set_guidance_target(fw,s,now);
}
void MissionSupervisor::set_guidance_target(bool fw,const VehicleState &s,double now) {
  phase_started_s_=now;stable_since_sim_s_.reset();
  guidance_sim_start_=s.simulation_time_s;guidance_course_start_=s.ground_course_rad;
  flight_command_=guidance_base_;flight_command_.request_id=0;
  flight_command_.mode_request=ModeRequest::NONE;
  const auto &c=flight_config_;
  if(!fw) {
    if(guidance_index_==1)flight_command_.yaw_rad=wrap(guidance_base_.yaw_rad+c.mc_test_yaw_rad);
    if(guidance_index_>=3)flight_command_.north_m+=c.mc_test_distance_m;
    if(guidance_index_>=4)flight_command_.east_m+=c.mc_test_distance_m;
    if(guidance_index_>=5) {
      flight_command_.north_m=s.north_m;flight_command_.east_m=s.east_m;
      flight_command_.down_m=s.down_m;flight_command_.yaw_rad=s.yaw_rad;
      flight_command_.altitude_m=-s.down_m;
    }
    if(guidance_index_==6)flight_command_.yaw_rad=wrap(c.transition_heading_rad+(c.transition_heading_relative?home_.yaw_rad:0.));
  } else {
    if(guidance_index_==0)flight_command_.airspeed_mps+=c.fw_test_va_delta_mps;
    if(guidance_index_==2)flight_command_.altitude_m+=c.fw_test_altitude_delta_m;
    flight_command_.l1_eta_rad=guidance_index_==4?c.fw_test_eta_rad:
                              guidance_index_==6?-c.fw_test_eta_rad:0.;
  }
}
void MissionSupervisor::advance_guidance(bool fw,const VehicleState &s,double now,bool new_sample) {
  if(s.flight_mode!=(fw?FlightMode::FWMode:FlightMode::MCMode)) {
    fail("guidance_flight_mode_changed");return;
  }
  if(now-phase_started_s_>=flight_config_.guidance_timeout_s) {
    fail(std::string("guidance_timeout_")+guidance_step());return;
  }
  if(!new_sample)return;
  bool good=false;
  const bool turn=fw && (guidance_index_==4 || guidance_index_==6);
  if(turn) {
    const auto &c=flight_config_;
    if(std::abs(s.airspeed_mps-flight_command_.airspeed_mps)>2.5 ||
       std::abs(-s.down_m-flight_command_.altitude_m)>5 || std::abs(s.roll_rad)>.31415927) {
      fail("FW_turn_speed_altitude_or_roll_limit");return;
    }
    if(s.simulation_time_s-guidance_sim_start_<c.fw_turn_duration_s)return;
    const double sign=guidance_index_==4?1.:-1.;
    // Positive eta -> positive bank -> increasing NED course. Not heading hold.
    good=sign*s.roll_rad>.008726646 &&
         sign*wrap(s.ground_course_rad-guidance_course_start_)>.017453293;
    if(!good) {fail("FW_eta_response_not_observed");return;}
  } else good=dwell(fw?fw_stable(s):mc_stable(s),s);
  if(!good)return;
  guidance_pass_mask_|=1u<<(guidance_index_+(fw?7:0));
  ++guidance_index_;
  if(guidance_index_==(fw?8u:7u)) {
    enter(fw?MissionPhase::BACK_TRANSITION_PREPARE:MissionPhase::FORWARD_TRANSITION_PREPARE,now);
    return;
  }
  set_guidance_target(fw,s,now);
}
} // namespace vtol_mission
