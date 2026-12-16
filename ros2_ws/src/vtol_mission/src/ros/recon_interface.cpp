#include "vtol_mission/mission_node.hpp"
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cmath>
#include <algorithm>
#include <cstdlib>
#include <sstream>
namespace vtol_mission {
namespace pt=boost::property_tree;
void MissionNode::configure_recon(){
 rcl_interfaces::msg::ParameterDescriptor ro;ro.read_only=true;
 recon_enabled_=declare_parameter("recon.enabled",false,ro);
 if(!recon_enabled_)return;
 recon_root_=declare_parameter("recon.project_root",std::string(std::getenv("PROJECT_ROOT")?std::getenv("PROJECT_ROOT"):""),ro);
 if(recon_root_.empty())throw std::invalid_argument("PROJECT_ROOT or recon.project_root is required");
 recon_require_world_identity_=declare_parameter("recon.require_world_identity",true,ro);
 const char* domain=std::getenv("ROS_DOMAIN_ID");
 if(!recon_require_world_identity_&&(!domain||std::string(domain)!="187"))throw std::invalid_argument("world identity bypass restricted to isolated test Domain187");
 pt::ptree sdf;pt::read_xml(terrain_profile(recon_root_,"alpine").world_file,sdf);auto &g=sdf.get_child("sdf.world.spherical_coordinates");
 if(g.get<double>("heading_deg")!=0||g.get<std::string>("world_frame_orientation")!="ENU")throw std::invalid_argument("unsupported World frame");
 recon_geographic_=std::make_shared<GeographicFrame>(g.get<double>("latitude_deg"),g.get<double>("longitude_deg"),g.get<double>("elevation"),Point3{});
 // One current mission snapshot lets a restarted GUI reattach without replacing it.
 recon_plan_pub_=create_publisher<std_msgs::msg::String>("/tiltrotor/mission/plan",rclcpp::QoS(1).reliable().transient_local());
 gimbal_sub_=create_subscription<sensor_msgs::msg::JointState>("/tiltrotor/joint_states",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::JointState::ConstSharedPtr msg){
  std::array<double,3> angles{};
  const std::array<std::string,3> names{{"gimbal_yaw_joint","gimbal_pitch_joint","gimbal_roll_joint"}};
  for(size_t k=0;k<names.size();++k){
    auto it=std::find(msg->name.begin(),msg->name.end(),names[k]);
    const auto i=std::distance(msg->name.begin(),it);
    if(it==msg->name.end()||size_t(i)>=msg->position.size()||!std::isfinite(msg->position[i])){gimbal_received_=-1;return;}
    angles[k]=msg->position[i];
  }
  gimbal_angles_=angles;gimbal_stamp_=msg->header.stamp.sec+msg->header.stamp.nanosec*1e-9;gimbal_received_=steady_now();
 });
 recon_odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/tiltrotor/odom",rclcpp::SensorDataQoS(),[this](nav_msgs::msg::Odometry::ConstSharedPtr msg){
  const auto s=state();const auto &p=msg->pose.pose.position;
  double stamp=msg->header.stamp.sec+msg->header.stamp.nanosec*1e-9;
  if(!std::isfinite(p.x+p.y+p.z)||!s.telemetry_valid||!s.telemetry_recent||s.simulation_paused||s.simulation_reset)return;
  if(s.epoch!=recon_epoch_){recon_origin_.reset();recon_origin_samples_=0;recon_epoch_=s.epoch;}
  if(std::abs(stamp-s.simulation_time_s)>.1)return;
  recon_world_={p.x,p.y,p.z};recon_odom_received_=steady_now();
  if(recon_origin_||s.flight_mode!=FlightMode::EngineOff||s.sequence==recon_last_sequence_||std::hypot(s.vn_mps,s.ve_mps)>.05||std::abs(s.vd_mps)>.05)return;
  recon_last_sequence_=s.sequence;
  auto gps=recon_geographic_->geodetic_to_world(s.latitude_deg,s.longitude_deg,s.gps_altitude_m);
  if(std::hypot(gps.x-p.x,gps.y-p.y)>.3||std::abs(gps.z-p.z)>.3){recon_origin_samples_=0;return;}
  Point3 origin{p.x-s.east_m,p.y-s.north_m,p.z+s.down_m};
  if(recon_origin_samples_&& (std::hypot(origin.x-recon_candidate_.x,origin.y-recon_candidate_.y)>.01||std::abs(origin.z-recon_candidate_.z)>.01))recon_origin_samples_=0;
  recon_candidate_=origin;if(++recon_origin_samples_>=20)recon_origin_=origin;
 });
 recon_apply_sub_=create_subscription<std_msgs::msg::String>("/tiltrotor/mission/configure",rclcpp::QoS(1).reliable(),[this](std_msgs::msg::String::ConstSharedPtr msg){
  const auto s=state();auto reject=[&](const std::string&why){std_msgs::msg::String out;pt::ptree t;t.put("state","REJECTED");t.put("reason",why);std::ostringstream stream;pt::write_json(stream,t,false);out.data=stream.str();recon_plan_pub_->publish(out);};
  if(supervisor_.recon_configured()||supervisor_.sequence_started()){
    std_msgs::msg::String out;out.data=recon_snapshot_;recon_plan_pub_->publish(out);
    RCLCPP_WARN(get_logger(),"mission_locked: configure ignored; existing plan retained");return;
  }
  if(recon_planning_.valid()){reject("planning_in_progress");return;}
  if(!recon_origin_||steady_now()-recon_odom_received_>.5||!s.telemetry_valid||!s.telemetry_recent||s.simulation_paused||s.flight_mode!=FlightMode::EngineOff){reject("ground_coordinate_calibration_required");return;}
  if(msg->data.size()>131072){reject("mission_payload_too_large");return;}
  try {pt::ptree config;std::istringstream input(msg->data);pt::read_json(input,config);recon_terrain_profile_=config.get<std::string>("terrain_profile","mountain");
   terrain_profile(recon_root_,recon_terrain_profile_);
   if(recon_require_world_identity_)require_active_terrain(recon_root_,recon_terrain_profile_);
  }catch(const std::exception&e){reject(e.what());return;}
  auto origin=*recon_origin_,home=recon_world_;auto root=recon_root_,json=msg->data;
  recon_plan_epoch_=s.epoch;
  recon_planning_=std::async(std::launch::async,[json,root,origin,home]{return prepare_recon_config(json,root,origin,home);});
 });
 auto resume=[this](bool scan,std_srvs::srv::Trigger::Response::SharedPtr res){
  if(!live_sequence_||!live_authorized_||recon_resume_pending_||busy_||uncertain_){res->message="live_resume_not_available";return;}
  if(!scan&&supervisor_.phase()!=MissionPhase::MANUAL_PAUSED){
   const auto evidence=live_evidence();auto source=evidence.control_source();
   if(!source||*source!=1||!evidence.delivery_ready()){res->message="RTB_requires_recent_Mission_delivery";return;}
   auto why=supervisor_.request_recon_rtb(state(),steady_now());res->success=why.empty();res->message=why.empty()?"automatic_RTB_started":why;return;
  }
  auto why=supervisor_.prepare_recon_resume(state(),scan);
  if(why.empty())why=begin_live_acquisition();
  if(why.empty())recon_resume_pending_=true;
  res->success=why.empty();res->message=why.empty()?"prepared_reentry_then_request_Mission":why;
 };
 recon_continue_=create_service<std_srvs::srv::Trigger>("/tiltrotor/mission/continue_scan",[resume](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr res){resume(true,res);});
 recon_rtb_=create_service<std_srvs::srv::Trigger>("/tiltrotor/mission/return_to_base",[resume](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr res){resume(false,res);});
}
void MissionNode::poll_recon(){
 // T2 uses the existing explicit confirm_touchdown service. Position/velocity
 // coincidence alone is not validated ground-contact evidence.
 if(!recon_enabled_||!recon_planning_.valid()||recon_planning_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
 try{
  auto prepared=recon_planning_.get();const auto s=state();
  if(!recon_origin_||s.epoch!=recon_plan_epoch_||!s.telemetry_valid||!s.telemetry_recent||s.simulation_paused||s.flight_mode!=FlightMode::EngineOff||steady_now()-recon_odom_received_>.5)
   throw std::runtime_error("state_changed_during_planning");
  auto why=supervisor_.apply_recon(prepared.mission);if(!why.empty())throw std::runtime_error(why);
  sequence_config_.user_takeoff_m=prepared.takeoff_relative_m;
  sequence_config_.transition_heading_relative=false;sequence_config_.transition_heading_rad=prepared.takeoff_heading_ned;
  sequence_config_.fw_airspeed_mps=std::max(prepared.mission->config.airspeed_mps,prepared.mission->straight_airspeed_mps);sequence_config_.fw_l1_m=prepared.mission->lookahead_m;
  sequence_config_.include_stage3=true;sequence_config_.guidance_test=false;sequence_config_.operator_handover_test=false;
  recon_mission_=prepared.mission;
  recon_snapshot_=prepared.snapshot_json;std_msgs::msg::String out;out.data=recon_snapshot_;recon_plan_pub_->publish(out);
 }catch(const std::exception&e){recon_error_=e.what();pt::ptree t;t.put("state","REJECTED");t.put("reason",recon_error_);std::ostringstream out;pt::write_json(out,t,false);std_msgs::msg::String msg;msg.data=out.str();recon_plan_pub_->publish(msg);}
}
}
