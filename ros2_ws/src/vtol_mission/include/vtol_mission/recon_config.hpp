#pragma once
#include "vtol_mission/recon.hpp"
namespace vtol_mission {
struct PreparedRecon {
 std::shared_ptr<const ReconMission> mission;
 double takeoff_relative_m{},takeoff_heading_ned{};
 std::string snapshot_json;
};
PreparedRecon prepare_recon_config(const std::string &json,const std::string &project_root,
 Point3 measured_origin_world,Point3 home_world,bool offline_audit=false);
}
