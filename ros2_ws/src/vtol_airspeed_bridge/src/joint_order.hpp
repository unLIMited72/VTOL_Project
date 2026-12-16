#pragma once
#include <sensor_msgs/msg/joint_state.hpp>
#include <unordered_map>
#include <cmath>
#include <stdexcept>
// Frozen main:149 reads zero-based [4,7,10,11,12]. Preserve names and
// associated arrays, never substitute rotor angles for tilt servo positions.
inline sensor_msgs::msg::JointState normalized_joints(const sensor_msgs::msg::JointState &in){
 const size_t n=in.name.size();
 if(in.position.size()!=n||(!in.velocity.empty()&&in.velocity.size()!=n)||(!in.effort.empty()&&in.effort.size()!=n))throw std::invalid_argument("joint array length mismatch");
 std::unordered_map<std::string,size_t> index;
 for(size_t i=0;i<n;++i){if(!index.emplace(in.name[i],i).second||!std::isfinite(in.position[i]))throw std::invalid_argument("duplicate joint or nonfinite position");}
 const std::vector<std::string> required={"base_to_gimbal_joint","gimbal_yaw_joint","gimbal_pitch_joint","gimbal_roll_joint","motor_0_joint","rotor_0_joint","rotor_1_joint","motor_2_joint","rotor_2_joint","rotor_3_joint","left_elevon_joint","right_elevon_joint","elevator_joint"};
 sensor_msgs::msg::JointState out;out.header=in.header;
 auto append=[&](const std::string &name){auto it=index.find(name);if(it==index.end())throw std::invalid_argument("missing required joint: "+name);size_t i=it->second;out.name.push_back(name);out.position.push_back(in.position[i]);if(!in.velocity.empty())out.velocity.push_back(in.velocity[i]);if(!in.effort.empty())out.effort.push_back(in.effort[i]);index.erase(it);};
 for(const auto &name:required)append(name);
 for(const auto &name:in.name)if(index.count(name))append(name);
 return out;
}
