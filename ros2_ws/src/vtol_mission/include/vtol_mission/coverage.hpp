#pragma once
#include "vtol_mission/terrain.hpp"
#include <string>
#include <limits>
namespace vtol_mission {
struct PathPose {double x{},y{},heading{};}; // World XY; heading CCW from +X
struct RoutePoint {Point3 world;double heading{};bool scan{};int lane{-1};};
struct CoverageConfig {
 double agl_m{},airspeed_mps{},radius_m{},bank_limit_rad{};
 double hfov_rad{},vfov_rad{},overlap{},sample_m{5};
 // Optical frame in a level aircraft aligned +World X. Explicitly supplied.
 CameraPose camera;
 double scan_angle_rad{std::numeric_limits<double>::quiet_NaN()};
 double fixed_lane_spacing_m{0}; // zero: camera-derived; positive: explicit survey spacing, no coverage promise
 double boundary_margin_m{0}; // route inset from nominal terrain bounds
 double terrain_connector_weight{0}; // optional geometric transit ranking, never a clearance override
 int row_direction{-1},lane_order{-1}; // -1 compare both; 0 forward/sequential, 1 reverse/interleaved
 bool rectangle_scan{false};
 double roi_margin_m{60}; // includes observed turn overshoot allowance
 bool contour_scan{false};
 double contour_interval_m{10},contour_grid_m{10};
 bool center_footprint_spacing{false}; // configured geometry, never changes FOV
};
struct CoveragePlan {
 std::vector<RoutePoint> route;
 double distance_m{},spacing_m{},coverage_fraction{};
 std::vector<Point3> uncovered_samples;
 double coverage_cell_m{}; // discrete geometric estimate, not acquired imagery
};
// Remove only coincident samples with identical altitude, heading and scan semantics.
void normalize_route(std::vector<RoutePoint>&);
std::vector<RoutePoint> curvature_connector(PathPose from,PathPose to,double radius,double step,const TerrainGrid *terrain=nullptr,double terrain_weight=0,double boundary_margin=0);
CoveragePlan plan_coverage(const TerrainGrid &,const std::vector<Point3> &world_polygon,
 const CoverageConfig &,PathPose entry_pose,bool evaluate_coverage=true);
CoveragePlan plan_contour_coverage(const TerrainGrid &,const std::vector<Point3>&,const CoverageConfig &,PathPose);
void recompute_coverage(const TerrainGrid &,const std::vector<Point3> &,
 const CoverageConfig &,CoveragePlan &);
struct PathGuidance {double l1_m{},eta_rad{};size_t segment{};double remaining_m{};bool complete{};};
// World horizontal velocity must be converted from NED: vx=ve, vy=vn.
PathGuidance route_guidance(const std::vector<RoutePoint> &,Point3 world,Point3 velocity_world,
 size_t previous_segment,double lookahead_m);
}
