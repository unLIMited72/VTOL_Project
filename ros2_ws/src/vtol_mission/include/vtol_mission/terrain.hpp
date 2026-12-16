#pragma once
#include <array>
#include <optional>
#include <string>
#include <vector>
namespace vtol_mission {
struct TerrainProfile {std::string world_file,export_directory;};
TerrainProfile terrain_profile(const std::string &root,const std::string &name);
void require_active_terrain(const std::string &root,const std::string &name);
struct Point3 { double x{}, y{}, z{}; };
// World is ENU at the SDF WGS84 reference. NED origin must be measured,
// never silently inferred from the spawn or landing-pad pose.
class GeographicFrame {
 public:
  GeographicFrame(double latitude_deg, double longitude_deg, double elevation_m,
                  Point3 ned_origin_world);
  Point3 geodetic_to_world(double lat_deg,double lon_deg,double altitude_m) const;
  Point3 world_to_geodetic(Point3 world) const; // latitude, longitude, altitude
  Point3 ned_to_world(Point3 ned) const;
  Point3 world_to_ned(Point3 world) const;
 private:
  Point3 ecef_,origin_;
  double sl_,cl_,so_,co_;
};
class TerrainGrid {
 public:
  TerrainGrid(size_t nx,size_t ny,double xmin,double ymin,double dx,double dy,
              std::vector<double> south_to_north_rows);
  // Existing exported float32 is north-to-south; explicitly flip on loading.
  static TerrainGrid load_export(const std::string &directory);
  std::optional<double> height(double x,double y) const;
  // First terrain intersection; conservative sampling and bisection. No hit
  // is returned when a ray leaves known terrain or exceeds the supplied range.
  std::optional<Point3> intersect(Point3 camera,Point3 direction,double max_range) const;
  double spacing() const;
 private:
  size_t nx_,ny_;double xmin_,ymin_,dx_,dy_;
  std::vector<double> z_;
};
// Optical basis expressed in World: forward/right/down are unit orthogonal axes.
// Caller composes actual body + mount + gimbal orientation; no assumed nadir.
struct CameraPose { Point3 position,forward,right,down; };
// Mount is configured in the level +World-X aircraft frame (forward/left/up).
// Body attitude is aerospace NED roll/pitch/yaw. This does not observe a gimbal.
CameraPose camera_world_pose(const CameraPose &mount,Point3 aircraft_world,
 double roll_rad,double pitch_rad,double yaw_ned_rad);
std::optional<std::vector<Point3>> terrain_footprint(const TerrainGrid &,const CameraPose &,
    double hfov_rad,double vfov_rad,double max_range,int edge_samples=8);
// Current tiltrotor_freeflight RGB camera: Rz(yaw)*Ry(pitch)*Rx(roll),
// pivot (0,0,-0.2), sensor offset (0,0,0.1), optical +X/right -Y/down -Z.
CameraPose observed_rgb_camera_mount(double yaw,double pitch,double roll);
// Visualization only: boundary of image-grid cells whose four rays hit terrain.
// Partial sampled footprint; never used for planning or coverage certification.
std::vector<std::vector<Point3>> terrain_footprint_outline(const TerrainGrid &,const CameraPose &,
    double hfov_rad,double vfov_rad,double max_range,int samples=8);
// Relative altitude command equals World Z - NED-origin World Z.
std::optional<double> terrain_altitude_target(const TerrainGrid &,const GeographicFrame &,
    const std::vector<Point3> &lookahead_world,double agl_m);
}
