#pragma once
#include "vtol_mission/coverage.hpp"
#include <memory>
namespace vtol_mission {
// A prepared mission is immutable after APPLY. Terrain and reference are shared
// read-only with the existing supervisor, not a separate flight controller.
struct ReconMission {
 std::shared_ptr<const TerrainGrid> terrain;
 std::shared_ptr<const GeographicFrame> frame;
 CoverageConfig config;
 CoveragePlan scan;
 std::vector<RoutePoint> return_route;
 Point3 home_world;
 double lookahead_m{90},terrain_lookahead_m{200};
 double altitude_slew_mps{1},minimum_agl_m{30},tracking_margin_m{5};
 double mc_approach_speed_mps{2},home_approach_world_z{};
 double transition_reserve_m{};
 double climb_circle_distance_m{};
 double profile_response_s{2};
 double fixed_altitude_world_z{std::numeric_limits<double>::quiet_NaN()};
 double straight_airspeed_mps{}; // zero retains single-speed missions
 double speed_slew_mps2{0.5};
 double cruise_world_z{std::numeric_limits<double>::quiet_NaN()};
 double transit_agl_m{}; // explicit non-scan terrain target; zero preserves legacy profile
};
double route_duration_s(const ReconMission &,const std::vector<RoutePoint>&);
// Terrain-only floor: never promote measured aircraft altitude into a hold target.
double mc_home_corridor_floor(const ReconMission &,Point3 current);
std::vector<double> route_speed_profile(const ReconMission &,const std::vector<RoutePoint>&);
// Apply a constant altitude only if every one-metre terrain sample clears the floors.
void fixed_route_altitude(const TerrainGrid &,std::vector<RoutePoint>&,double world_z,double transit_agl,double scan_agl);
// Maximum planned scan AGL, including one-metre segment terrain samples.
double maximum_scan_agl(const TerrainGrid &,const std::vector<RoutePoint>&);
// Least altitude envelope above supplied terrain floors with separate climb/descent slopes.
void altitude_profile(std::vector<RoutePoint>&,double climb_slope,double descent_slope);
double profile_target(const std::vector<RoutePoint>&,size_t segment,Point3 position,double ahead_m);
// Raise segment endpoint floors to cover terrain between the 5m route samples.
void raise_route_terrain_floor(const TerrainGrid &,std::vector<RoutePoint> &,double transit_agl,double scan_agl);
// Add terrain-clear, radius-limited climbing circles before a route whose
// vertical envelope cannot be reached directly. Geometry only, not aircraft proof.
std::vector<RoutePoint> recon_climb_entry(const TerrainGrid &,const std::vector<RoutePoint> &,
 double start_world_z,double minimum_agl,double slope,double radius,double sample_m);
// Return through the first scan entry, then reuse the outbound transit in reverse.
std::vector<RoutePoint> recon_return_via_entry(const ReconMission &,RoutePoint reverse_start);
// Prepare a return connector before source acquisition. Explicit Continue or RTB
// changes only the remaining route, never the fixed mission configuration.
std::vector<RoutePoint> recon_reentry(const ReconMission &,PathPose current,
 const std::vector<RoutePoint>&remaining,double current_world_z);
}
