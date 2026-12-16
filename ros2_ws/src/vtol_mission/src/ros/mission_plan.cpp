#include "vtol_mission/coverage.hpp"
#include "vtol_mission/recon_config.hpp"
#include <sstream>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <iostream>
using namespace vtol_mission;
namespace pt=boost::property_tree;
pt::ptree point(Point3 p){pt::ptree n;for(double v:{p.x,p.y,p.z}){pt::ptree a;a.put("",v);n.push_back({"",a});}return n;}
Point3 read_point(const pt::ptree&t){std::vector<double> p;for(auto &v:t)p.push_back(v.second.get_value<double>());if(p.size()!=3)throw std::invalid_argument("xyz triple required");return {p[0],p[1],p[2]};}
int main(int argc,char**argv){
 try{
  if(argc!=3)throw std::invalid_argument("usage: mission_plan PROJECT_ROOT CONFIG.json");
  std::string root=argv[1];pt::ptree cfg,sdf;pt::read_json(argv[2],cfg);const auto profile=terrain_profile(root,cfg.get<std::string>("terrain_profile","mountain"));pt::read_xml(profile.world_file,sdf);
  auto &geo=sdf.get_child("sdf.world.spherical_coordinates");
  if(geo.get<std::string>("world_frame_orientation")!="ENU"||geo.get<double>("heading_deg")!=0)throw std::invalid_argument("nonzero World rotation requires explicit frame support");
  auto origin=read_point(cfg.get_child("ned_origin_world"));
  GeographicFrame frame(geo.get<double>("latitude_deg"),geo.get<double>("longitude_deg"),geo.get<double>("elevation"),origin);
  if(cfg.get<bool>("full_mission",false)){
   if(cfg.get<std::string>("polygon_frame","wgs84")=="world"){
    pt::ptree wgs;for(auto &v:cfg.get_child("polygon")){auto p=read_point(v.second);wgs.push_back({"",point(frame.world_to_geodetic(p))});}cfg.put_child("polygon_wgs84",wgs);
   }else if(auto p=cfg.get_child_optional("polygon"))cfg.put_child("polygon_wgs84",*p);
   std::ostringstream input;pt::write_json(input,cfg,false);
   auto result=prepare_recon_config(input.str(),root,origin,read_point(cfg.get_child("home_world")),cfg.get<bool>("offline_audit",false));
   std::cout<<result.snapshot_json;return 0;
  }
  auto terrain=TerrainGrid::load_export(profile.export_directory);std::vector<Point3> polygon;
  const auto format=cfg.get<std::string>("polygon_frame","wgs84");
  if(format!="wgs84"&&format!="world")throw std::invalid_argument("unknown polygon frame");
  for(auto &v:cfg.get_child("polygon")){auto p=read_point(v.second);if(format=="wgs84")p=frame.geodetic_to_world(p.x,p.y,p.z);polygon.push_back(p);}
  CoverageConfig c;c.agl_m=cfg.get<double>("scan_agl_m");c.airspeed_mps=cfg.get<double>("airspeed_mps");c.radius_m=cfg.get<double>("turn_radius_m");c.bank_limit_rad=cfg.get<double>("bank_limit_rad");
  c.hfov_rad=cfg.get<double>("camera.hfov_rad");c.vfov_rad=cfg.get<double>("camera.vfov_rad");c.overlap=cfg.get<double>("camera.side_overlap");c.sample_m=cfg.get<double>("sample_m",5);
  c.camera.position=read_point(cfg.get_child("camera.offset_world_heading_zero"));
  c.camera.forward=read_point(cfg.get_child("camera.forward_world_heading_zero"));c.camera.right=read_point(cfg.get_child("camera.right_world_heading_zero"));c.camera.down=read_point(cfg.get_child("camera.down_world_heading_zero"));
  const auto spacing_reference=cfg.get<std::string>("camera.spacing_reference","near_edge");
 if(spacing_reference!="near_edge"&&spacing_reference!="center")throw std::invalid_argument("unknown camera spacing reference");
 c.center_footprint_spacing=spacing_reference=="center";
 auto entry=read_point(cfg.get_child("entry_pose_xy_heading"));auto plan=plan_coverage(terrain,polygon,c,{entry.x,entry.y,entry.z});
  pt::ptree out,route,uncovered,wgs;out.put("status","PREVIEW_ONLY");out.put("live_ready",false);out.put("coverage_kind","sampled_geometric_not_image_acquisition");
  out.put("coverage_fraction",plan.coverage_fraction);out.put("coverage_cell_m",plan.coverage_cell_m);out.put("distance_m",plan.distance_m);out.put("lane_spacing_m",plan.spacing_m);
  out.put("limitation","Terrain collision alignment, origin, gimbal pose, transition/RTB corridor and vertical performance require validation");
  for(auto p:plan.route){pt::ptree q;q.add_child("world",point(p.world));q.add_child("ned",point(frame.world_to_ned(p.world)));q.put("heading_world_rad",p.heading);q.put("scan",p.scan);q.put("lane",p.lane);route.push_back({"",q});}
  for(auto p:plan.uncovered_samples)uncovered.push_back({"",point(p)});
  for(auto p:polygon)wgs.push_back({"",point(frame.world_to_geodetic(p))});
  out.add_child("route",route);out.add_child("uncovered_samples",uncovered);out.add_child("polygon_wgs84",wgs);pt::write_json(std::cout,out,false);return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
