#include "vtol_mission/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace vtol_mission {
double MissionSupervisor::recon_scan_progress() const {
 if(!recon_)return 0;
 double total=0,done=0;
 for(size_t i=0;i+1<recon_->scan.route.size();++i){
  const auto &a=recon_->scan.route[i],&b=recon_->scan.route[i+1];
  if(!a.scan||!b.scan||a.lane!=b.lane)continue;
  const double d=std::hypot(b.world.x-a.world.x,b.world.y-a.world.y);
  total+=d;if(i<recon_saved_scan_segment_)done+=d;
 }
 return total>0?std::clamp(done/total,0.,1.):0;
}
void MissionSupervisor::fail_recon_hold(const std::string &reason,const VehicleState&s){
 fail(reason); // Stop mission progress, never claim route/terrain safety.
 flight_command_.request_id=0;flight_command_.mode_request=ModeRequest::NONE;
 if(s.flight_mode==FlightMode::FWMode){
  failed_fw_hold_=true;flight_command_.l1_eta_rad=0;
  flight_command_.altitude_m=-s.down_m;
 }else if(s.flight_mode==FlightMode::MCMode){
  capture_mc_hold(s);failed_back_hold_=true;failed_back_captured_=true;
 }
}
std::string MissionSupervisor::apply_recon(std::shared_ptr<const ReconMission> m){
 if(recon_||flight_started_)return "mission_already_locked";
 if(!m||!m->frame||!m->terrain||m->scan.route.size()<2||m->return_route.size()<2||
    m->lookahead_m<20||m->altitude_slew_mps<=0||m->terrain_lookahead_m<=0||m->minimum_agl_m<=0||
    m->mc_approach_speed_mps<=0||m->transition_reserve_m<=0)return "invalid_recon_plan";
 recon_=std::move(m);return {};
}
void MissionSupervisor::begin_recon_route(bool returning,const VehicleState&s,double now){
 try{
  recon_returning_=returning;auto w=recon_->frame->ned_to_world({s.north_m,s.east_m,s.down_m});
  const auto &route=returning?recon_->return_route:recon_->scan.route;
  // Current observed transition endpoint, not predicted position, drives entry.
  const double course=std::atan2(s.vn_mps,s.ve_mps);
  const bool continuous_return=returning && std::hypot(w.x-route.front().world.x,w.y-route.front().world.y)<recon_->lookahead_m &&
      std::cos(course-route.front().heading)>.5;
  // Scan and return were planned as one continuous path. Do not reconnect to
  // the just-passed exit behind the aircraft and accidentally insert a loop.
  if(continuous_return)recon_active_route_=route;
  else recon_active_route_=recon_reentry(*recon_,{w.x,w.y,course},route,w.z);
  if(recon_active_route_.front().world.z>w.z+flight_config_.altitude_tolerance_m)throw std::runtime_error("entry altitude cannot meet terrain profile");
  recon_segment_=0;recon_last_sim_=s.simulation_time_s;
  enter(returning?MissionPhase::FW_RETURN:MissionPhase::FW_ENTRY,now);
 }catch(const std::exception&e){fail_recon_hold(std::string("recon_entry_failed:")+e.what(),s);}
}
std::string MissionSupervisor::prepare_recon_resume(const VehicleState&s,bool scan){
 const bool auto_rtb=!scan&&(phase_==MissionPhase::SURVEY||phase_==MissionPhase::FW_ENTRY||phase_==MissionPhase::MC_TAKEOFF||phase_==MissionPhase::MC_STABILIZE);
 if(!recon_||(!auto_rtb&&phase_!=MissionPhase::MANUAL_PAUSED)||!s.telemetry_valid||!s.telemetry_recent||s.simulation_paused||s.simulation_reset||s.epoch!=flight_epoch_)
  return "resume_requires_paused_valid_mission";
 if(scan&&s.flight_mode!=FlightMode::FWMode)return "continue_scan_requires_FWMode";
 if(s.flight_mode!=FlightMode::MCMode&&s.flight_mode!=FlightMode::FWMode)return "resume_requires_stable_mode";
 if(scan&&recon_returning_)return "scan_already_exited";
 try{
  recon_resume_route_.clear();recon_resume_return_=!scan;
  if(s.flight_mode==FlightMode::FWMode){
   auto w=recon_->frame->ned_to_world({s.north_m,s.east_m,s.down_m});
   const auto &base=scan?recon_->scan.route:recon_->return_route;
   size_t first=scan?std::min(recon_saved_scan_segment_,base.size()-2):base.size()-2;
   // Resume the first unfinished scan, not a discarded pre-scan transit loop.
   if(scan)while(first+1<base.size()&&!base[first].scan)++first;
   if(first+1>=base.size())throw std::runtime_error("no unfinished scan segment");
   // Staged descent needs the validated return corridor, not a two-point
   // shortcut that leaves no distance to descend before reverse transition.
   if(!scan&&std::isfinite(recon_->cruise_world_z))first=0;
   std::vector<RoutePoint> remaining(base.begin()+first,base.end());
   recon_resume_route_=recon_reentry(*recon_,{w.x,w.y,std::atan2(s.vn_mps,s.ve_mps)},remaining,w.z);
   if(!scan&&recon_resume_route_.back().world.z>base.back().world.z+.5)throw std::runtime_error("insufficient descent distance before reverse transition");
   if(recon_resume_route_.front().world.z>w.z+flight_config_.altitude_tolerance_m)throw std::runtime_error("reentry requires higher altitude before Mission acquisition");
  }
 }catch(const std::exception&e){return std::string("resume_path_unavailable:")+e.what();}
 return {};
}
std::string MissionSupervisor::request_recon_rtb(const VehicleState&s,double now){
 auto why=prepare_recon_resume(s,false);if(!why.empty())return why;
 if(phase_==MissionPhase::MANUAL_PAUSED)return "manual_RTB_requires_authority_acquisition";
 if(s.flight_mode==FlightMode::MCMode){capture_mc_hold(s);recon_returning_=true;enter(MissionPhase::MC_STABILIZE_AFTER_BACK,now);}
 else {recon_active_route_=std::move(recon_resume_route_);recon_segment_=0;recon_returning_=true;enter(MissionPhase::FW_RETURN,now);}
 recon_last_sim_=s.simulation_time_s;return {};
}
std::string MissionSupervisor::activate_recon_resume(const VehicleState&s,double now){
 if(!recon_||phase_!=MissionPhase::STANDBY)return "resume_hold_not_confirmed";
 if(s.flight_mode==FlightMode::MCMode){
  if(!recon_resume_return_)return "MC_resume_only_RTB";
  // Existing current-position capture is retained until horizontal speed settles.
  recon_returning_=true;enter(MissionPhase::MC_STABILIZE_AFTER_BACK,now);
 }else if(s.flight_mode==FlightMode::FWMode&&!recon_resume_route_.empty()){
  recon_active_route_=std::move(recon_resume_route_);recon_segment_=0;
  recon_returning_=recon_resume_return_;enter(recon_returning_?MissionPhase::FW_RETURN:MissionPhase::FW_ENTRY,now);
 }else return "resume_path_not_prepared";
 recon_last_sim_=s.simulation_time_s;return {};
}
void MissionSupervisor::advance_recon(const VehicleState&s,double now,bool fresh){
 if(!recon_){fail("missing_recon_mission");return;}
 if(!fresh)return;
 double dt=s.simulation_time_s-recon_last_sim_;recon_last_sim_=s.simulation_time_s;
 if(dt<=0||dt>flight_config_.max_sample_gap_s)return;
 auto w=recon_->frame->ned_to_world({s.north_m,s.east_m,s.down_m});
 const auto &m=*recon_;
 if(phase_==MissionPhase::MC_HOME_APPROACH){
  if(s.flight_mode!=FlightMode::MCMode){fail("home_approach_mode_lost");return;}
  // Position targets only, at a bounded rate; existing Simulink position loop
  // owns acceleration, attitude, saturation and actuator control.
  auto home=m.frame->world_to_ned(m.home_world);
  double dn=home.x-flight_command_.north_m,de=home.y-flight_command_.east_m,d=std::hypot(dn,de);
  double error=std::hypot(s.north_m-flight_command_.north_m,s.east_m-flight_command_.east_m);

  // Inspect the actual MC-to-Home corridor, including drift during braking.
  double required_z;
  try{required_z=mc_home_corridor_floor(m,w);}catch(const std::exception&e){fail_recon_hold(e.what(),s);return;}
  const double down=m.frame->world_to_ned({w.x,w.y,required_z}).z;
  // Descend while translating using the already exercised landing rate. Freeze
  // a descending target when vertical tracking lags, rather than chasing height.
  const double delta=down-flight_command_.down_m;
  if(delta<=0||std::abs(s.down_m-flight_command_.down_m)<.5)
   flight_command_.down_m+=std::clamp(delta,-m.altitude_slew_mps*dt,.3*dt);
  flight_command_.altitude_m=-flight_command_.down_m;
  if(w.z>=required_z-.3&&error<2&&d>0){double step=std::min(d,m.mc_approach_speed_mps*dt);flight_command_.north_m+=dn/d*step;flight_command_.east_m+=de/d*step;}
  flight_command_.yaw_rad=s.yaw_rad; // Landing does not require final heading alignment.
  if(dwell(std::hypot(s.north_m-home.x,s.east_m-home.y)<.3&&
      std::hypot(s.vn_mps,s.ve_mps)<flight_config_.horizontal_speed_tolerance_mps&&
      std::abs(s.vd_mps)<flight_config_.vertical_speed_tolerance_mps,s)){
   flight_command_.north_m=home_.north_m;flight_command_.east_m=home_.east_m;
   landing_last_sim_s_=s.simulation_time_s;enter(MissionPhase::MC_LANDING,now);
  }
  return;
 }
 if(s.flight_mode!=FlightMode::FWMode){fail("route_mode_lost");return;}
 auto h=m.terrain->height(w.x,w.y);
 if(!h||w.z-*h<m.minimum_agl_m){fail_recon_hold("terrain_unavailable_or_clearance_lost",s);return;}
 try{
  auto guidance=route_guidance(recon_active_route_,w,{s.ve_mps,s.vn_mps,0},recon_segment_,m.lookahead_m);
  recon_segment_=guidance.segment;recon_remaining_m_=guidance.remaining_m;
  const auto current=recon_active_route_[recon_segment_];
  if(!recon_returning_){
   phase_=current.scan?MissionPhase::SURVEY:MissionPhase::FW_ENTRY;
   if(current.lane>=0){
    // Preserve original scan progress by lane + along-lane position. Re-entry
    // connector samples carry lane=-1 and cannot mark scan progress complete.
    for(size_t i=recon_saved_scan_segment_;i+1<m.scan.route.size();++i){
     auto a=m.scan.route[i],b=m.scan.route[i+1];
     if(a.lane!=current.lane||!a.scan)continue;
     const double dx=b.world.x-a.world.x,dy=b.world.y-a.world.y,length=std::hypot(dx,dy);
     if(length<1e-9||std::abs((w.x-a.world.x)*dy-(w.y-a.world.y)*dx)>length*m.lookahead_m*.5||s.ve_mps*dx+s.vn_mps*dy<=0)continue;
     if((w.x-b.world.x)*(b.world.x-a.world.x)+(w.y-b.world.y)*(b.world.y-a.world.y)>=0)
      recon_saved_scan_segment_=i+1;
    }
   }
  }
  // Keep the L1 and terrain preview continuous across Scan -> Return. The
  // phase boundary is not a waypoint at which a fixed-wing aircraft can stop.
  std::vector<RoutePoint> continuation;
  const std::vector<RoutePoint>* preview=&recon_active_route_;
  if(!recon_returning_ && guidance.remaining_m<std::max({m.lookahead_m,m.terrain_lookahead_m,m.lookahead_m+70.+(m.straight_airspeed_mps*m.straight_airspeed_mps-m.config.airspeed_mps*m.config.airspeed_mps)/(2*m.speed_slew_mps2)})){
   continuation=recon_active_route_;
   continuation.insert(continuation.end(),m.return_route.begin(),m.return_route.end());
   auto next=route_guidance(continuation,w,{s.ve_mps,s.vn_mps,0},recon_segment_,m.lookahead_m);
   guidance.l1_m=next.l1_m;guidance.eta_rad=next.eta_rad;
   preview=&continuation;
  }
  // The offline envelope already anticipates all future terrain. Only compensate
  // configured response delay here; taking the next 200m maximum adds excess height.
  const double planned_z=profile_target(*preview,recon_segment_,w,std::max(m.config.airspeed_mps,m.straight_airspeed_mps)*m.profile_response_s);
  const double local_floor=*h+m.minimum_agl_m+m.tracking_margin_m;
  const double target=-m.frame->world_to_ned({w.x,w.y,std::max(planned_z,local_floor)}).z;
  flight_command_.request_id=0;flight_command_.mode_request=ModeRequest::NONE;
  if(m.straight_airspeed_mps>m.config.airspeed_mps){
   // Same anticipated curvature/rate profile as GUI Preview.
   const auto speeds=route_speed_profile(m,*preview);
   const double speed=std::min(speeds[recon_segment_],speeds[std::min(recon_segment_+1,speeds.size()-1)]);
   flight_command_.airspeed_mps+=std::clamp(speed-flight_command_.airspeed_mps,-m.speed_slew_mps2*dt,m.speed_slew_mps2*dt);
  }else flight_command_.airspeed_mps=m.config.airspeed_mps;
  flight_command_.l1_distance_m=guidance.l1_m;flight_command_.l1_eta_rad=guidance.eta_rad;
  if(m.straight_airspeed_mps<=m.config.airspeed_mps&&std::isfinite(m.fixed_altitude_world_z)&&recon_returning_&&guidance.remaining_m<=300.){
   bool straight=true;const double final_heading=recon_active_route_.back().heading;
   for(size_t i=recon_segment_;i<recon_active_route_.size();++i)
    if(std::cos(recon_active_route_[i].heading-final_heading)<.99999)straight=false;
   if(straight)flight_command_.airspeed_mps=std::max(20.,m.config.airspeed_mps);
  }
  flight_command_.altitude_m+=std::clamp(target-flight_command_.altitude_m,-m.altitude_slew_mps*dt,m.altitude_slew_mps*dt);
  if(guidance.complete){
   if(recon_returning_){flight_command_.l1_eta_rad=0;enter(MissionPhase::BACK_TRANSITION_PREPARE,now);}
   else {
    // L1/altitude already preview the joined return. Keep the same path and
    // cursor: re-entering its old first point reverses descent and can fail.
    recon_saved_scan_segment_=m.scan.route.size()-1;
    recon_active_route_.insert(recon_active_route_.end(),m.return_route.begin(),m.return_route.end());
    recon_returning_=true;
    enter(MissionPhase::FW_RETURN,now);
   }
  }
 }catch(const std::exception&e){fail_recon_hold(std::string("route_guidance_failed:")+e.what(),s);}
}
}
