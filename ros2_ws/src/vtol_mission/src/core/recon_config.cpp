#include "vtol_mission/recon_config.hpp"
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
namespace vtol_mission {
namespace pt=boost::property_tree;
namespace {
constexpr double pi=3.14159265358979323846;
Point3 read3(const pt::ptree&t){std::vector<double>a;for(auto &v:t)a.push_back(v.second.get_value<double>());if(a.size()!=3)throw std::invalid_argument("coordinate triple required");return {a[0],a[1],a[2]};}
pt::ptree point(Point3 p){pt::ptree r;for(double x:{p.x,p.y,p.z}){pt::ptree a;a.put("",x);r.push_back({"",a});}return r;}
double distance(Point3 a,Point3 b){return std::hypot(a.x-b.x,a.y-b.y);}
}
PreparedRecon prepare_recon_config(const std::string &json,const std::string&root,Point3 origin,Point3 home,bool offline_audit){
 pt::ptree c,world;std::istringstream input(json);pt::read_json(input,c);const auto profile=terrain_profile(root,c.get<std::string>("terrain_profile","mountain"));pt::read_xml(profile.world_file,world);
 auto &g=world.get_child("sdf.world.spherical_coordinates");
 if(g.get<std::string>("world_frame_orientation")!="ENU"||g.get<double>("heading_deg")!=0)throw std::invalid_argument("unsupported World alignment");
 if(c.get<bool>("offline_audit",false)&&!offline_audit)throw std::invalid_argument("offline audit configuration cannot be applied");
 auto terrain=std::make_shared<TerrainGrid>(TerrainGrid::load_export(profile.export_directory));
 auto frame=std::make_shared<GeographicFrame>(g.get<double>("latitude_deg"),g.get<double>("longitude_deg"),g.get<double>("elevation"),origin);
 CoverageConfig cfg;cfg.agl_m=c.get<double>("scan_agl_m");cfg.airspeed_mps=c.get<double>("airspeed_mps");cfg.radius_m=c.get<double>("turn_radius_m");
 const double fast=c.get<double>("straight_airspeed_mps",cfg.airspeed_mps),speed_slew=c.get<double>("speed_slew_mps2",.5);
 if(!std::isfinite(fast)||fast<cfg.airspeed_mps||fast>25||!std::isfinite(speed_slew)||speed_slew<=0||speed_slew>1)throw std::invalid_argument("invalid straight speed or acceleration assumption");
 cfg.fixed_lane_spacing_m=c.get<double>("fixed_lane_spacing_m",0.);
 cfg.boundary_margin_m=c.get<double>("terrain_boundary_margin_m",25.);
 if(!std::isfinite(cfg.boundary_margin_m)||cfg.boundary_margin_m<5||cfg.boundary_margin_m>200)throw std::invalid_argument("terrain boundary margin must be5..200m");
 cfg.terrain_connector_weight=c.get<double>("terrain_connector_weight_m_per_m",0);
 if(!std::isfinite(cfg.terrain_connector_weight)||cfg.terrain_connector_weight<0||cfg.terrain_connector_weight>1000)throw std::invalid_argument("invalid terrain connector weight");
 const auto strategy=c.get<std::string>("scan_strategy","lawnmower");
 if(strategy=="auto"){
  std::string reasons;
  // Prefer simple lawn mowing; only fall back to terrain contours when the
  // complete mission fails the same constraints. No polygon-specific branch.
  for(const auto *kind:{"lawnmower","contour"}){
   auto trial=c;trial.put("scan_strategy",kind);
   if(!trial.get_optional<double>("terrain_connector_weight_m_per_m"))trial.put("terrain_connector_weight_m_per_m",20.);
   if(!trial.get_optional<double>("minimum_geometric_coverage"))trial.put("minimum_geometric_coverage",.95);
   std::ostringstream data;pt::write_json(data,trial,false);
   try{return prepare_recon_config(data.str(),root,origin,home,offline_audit);}
   catch(const std::exception&e){reasons+=std::string(kind)+": "+e.what()+"; ";}
  }
  throw std::runtime_error("automatic scan strategy failed: "+reasons);
 }

 if(strategy=="rectangle"){
  std::vector<Point3> corners;for(auto &v:c.get_child("polygon_wgs84")){auto ll=read3(v.second);corners.push_back(frame->geodetic_to_world(ll.x,ll.y,ll.z));}
  if(corners.size()!=4)throw std::invalid_argument("rectangle requires four corners");
  double a=distance(corners[0],corners[1]),b=distance(corners[1],corners[2]);
  if(std::min(a,b)<600.-1e-4||std::max(a,b)<800.-1e-4||std::max(a,b)>2000.+1e-4)
   throw std::invalid_argument("rectangle size: short edge >=600m, long edge >=800m, both <=2000m; terrain/transit feasibility still required");
 }
 if(strategy=="rectangle"&&c.get<bool>("auto_rectangle_radius",true)){
  std::string errors;
  PreparedRecon optimum; double optimum_time=INFINITY; pt::ptree comparisons;
  // Exhaust the bounded radius / entry / return set; retain all safety gates.
  pt::ptree meta;pt::read_json(profile.export_directory+"/metadata.json",meta);std::vector<double> bounds;
  for(auto &v:meta.get_child("nominal_xy_extent_m"))bounds.push_back(v.second.get_value<double>());
  const double west=bounds.at(0)+250,east=bounds.at(1)-250,south=bounds.at(2)+250,north=bounds.at(3)-250;
  // Bounded transit alternatives use existing CSC connectors and all terrain
  // gates. Extra climb/descent distance is outside Scan, never an extra lane turn.
  std::vector<std::vector<Point3>> ins{{},{{west,north,-pi/2},{west,south,0}},{{west,north,-pi/2},{west,south,0},{east,south,pi/2}}};
  std::vector<std::vector<Point3>> outs{{},{{west,south,pi/2},{west,north,0}},{{east,south,pi},{west,south,pi/2},{west,north,0}}};
  for(double r:{100.,95.,90.,85.,81.})for(size_t in=0;in<ins.size();++in)for(size_t out=0;out<outs.size();++out){
   auto trial=c;trial.put("auto_rectangle_radius",false);trial.put("turn_radius_m",r);trial.put("fixed_lane_spacing_m",2*r);
   trial.erase("entry_corridor_world_headings");trial.erase("return_corridor_world_headings");
   trial.put("auto_entry_corridor",false);
   if(in){pt::ptree a;for(auto v:ins[in])a.push_back({"",point(v)});trial.put_child("entry_corridor_world_headings",a);}
   if(out){pt::ptree a;for(auto v:outs[out])a.push_back({"",point(v)});trial.put_child("return_corridor_world_headings",a);}
   std::ostringstream data;pt::write_json(data,trial,false);
   pt::ptree record;record.put("radius_m",r);record.put("entry_corridor",in);record.put("return_corridor",out);
   try{
    auto prepared=prepare_recon_config(data.str(),root,origin,home,offline_audit);
    pt::ptree snap;std::istringstream stream(prepared.snapshot_json);pt::read_json(stream,snap);
    const double time=snap.get<double>("estimated_mission_time_s");
    record.put("valid",true);record.put("estimated_mission_time_s",time);record.put("distance_m",snap.get<double>("distance_m"));record.put("scan_direction_deg",snap.get<double>("config.scan_direction_deg"));
    if(time<optimum_time){optimum_time=time;optimum=std::move(prepared);}
   }catch(const std::exception&e){record.put("valid",false);record.put("reason",e.what());errors+="R"+std::to_string(r)+" entry"+std::to_string(in)+" return"+std::to_string(out)+": "+e.what()+"; ";}
   comparisons.push_back({"",record});
  }
  if(optimum.mission){
   pt::ptree snap;std::istringstream stream(optimum.snapshot_json);pt::read_json(stream,snap);
   snap.put("selection_basis","minimum estimated mission time over enumerated feasible candidates; not global optimum");
   snap.add_child("candidate_comparison",comparisons);std::ostringstream output;pt::write_json(output,snap,false);optimum.snapshot_json=output.str();return optimum;
  }
  throw std::runtime_error("rectangle trajectory infeasible: "+errors);
 }
 if(strategy!="lawnmower"&&strategy!="contour"&&strategy!="rectangle")throw std::invalid_argument("unknown scan strategy");
 cfg.rectangle_scan=strategy=="rectangle";cfg.roi_margin_m=c.get<double>("roi_margin_m",60.);
 if(cfg.rectangle_scan&&(cfg.radius_m<80||cfg.radius_m>100||cfg.airspeed_mps!=16||fast!=20))throw std::invalid_argument("rectangle requires R80..100, straight20/turn16");
 cfg.contour_scan=strategy=="contour";
 cfg.contour_interval_m=c.get<double>("contour_interval_m",10);cfg.contour_grid_m=c.get<double>("contour_grid_m",10);
 cfg.row_direction=c.get<int>("scan_row_direction",-1);cfg.lane_order=c.get<int>("scan_lane_order",-1);
 if(cfg.row_direction < -1||cfg.row_direction>1||cfg.lane_order < -1||cfg.lane_order>1)throw std::invalid_argument("invalid scan lane ordering");
 const auto ceiling=c.get_optional<double>("maximum_scan_agl_m");
 if(ceiling&&(!std::isfinite(*ceiling)||*ceiling<cfg.agl_m))throw std::invalid_argument("maximum scan AGL below requested AGL");
 cfg.bank_limit_rad=pi/10;cfg.hfov_rad=c.get<double>("camera.hfov_rad");cfg.vfov_rad=c.get<double>("camera.vfov_rad");cfg.overlap=c.get<double>("camera.side_overlap");cfg.sample_m=5;
 const auto spacing_reference=c.get<std::string>("camera.spacing_reference","near_edge");
 if(spacing_reference!="near_edge"&&spacing_reference!="center")throw std::invalid_argument("unknown camera spacing reference");
 cfg.center_footprint_spacing=spacing_reference=="center";
 double pitch=c.get<double>("camera.pitch_down_rad");
 if(!std::isfinite(pitch)||pitch<=0||pitch>=pi/2||cfg.airspeed_mps<8||cfg.airspeed_mps>25)throw std::invalid_argument("camera pitch or Va outside interface range");
 cfg.camera={{.1*std::sin(pitch),0,-.2+.1*std::cos(pitch)},{std::cos(pitch),0,-std::sin(pitch)},{0,-1,0},{-std::sin(pitch),0,-std::cos(pitch)}};
 const double forward=c.get<double>("transition.forward_reserve_m"),reverse=c.get<double>("transition.reverse_reserve_m"),brake=c.get<double>("transition.braking_reserve_m"),margin=c.get<double>("transition.margin_m");
 for(double v:{forward,reverse,brake,margin})if(!std::isfinite(v)||v<=0)throw std::invalid_argument("transition and braking reserves must be explicit positive measured/profile values");
 double takeoff=c.get<double>("takeoff_agl_m"),slew=c.get<double>("altitude_slew_mps"),min_agl=c.get<double>("minimum_agl_m");
 if(!std::isfinite(takeoff)||takeoff<=.105||!std::isfinite(slew)||slew<=0||slew>3||!std::isfinite(min_agl)||min_agl<=0||min_agl>cfg.agl_m)throw std::invalid_argument("invalid altitude profile");
 const double tracking=c.get<double>("tracking_clearance_margin_m",5.);
 if(!std::isfinite(tracking)||tracking<=0||min_agl+tracking>cfg.agl_m)throw std::invalid_argument("invalid tracking clearance margin");
 c.put("tracking_clearance_margin_m",tracking);
 const double transit_agl=c.get<double>("transit_agl_m",min_agl+tracking);
 if(!std::isfinite(transit_agl)||transit_agl<min_agl+tracking)throw std::invalid_argument("transit AGL below clearance plus tracking margin");
 const bool same_entry=c.get<bool>("return_via_entry",false);c.put("return_via_entry",same_entry);
 std::vector<Point3> polygon;
 for(auto &v:c.get_child("polygon_wgs84")){auto ll=read3(v.second);auto p=frame->geodetic_to_world(ll.x,ll.y,ll.z);polygon.push_back(p);}
 if(polygon.size()<3)throw std::invalid_argument("polygon required");
 const double required_coverage=c.get<double>("minimum_geometric_coverage",cfg.contour_scan?.995:0.);
 if(!std::isfinite(required_coverage)||required_coverage<0||required_coverage>1)throw std::invalid_argument("invalid coverage requirement");
 const bool evaluate_coverage=c.get<bool>("evaluate_geometric_coverage",true);
 if(!evaluate_coverage&&required_coverage>0)throw std::invalid_argument("coverage requirement cannot be skipped");
 std::string best_issues;
 std::shared_ptr<ReconMission> best;double best_cost=INFINITY,best_heading=0,best_distance=0,best_fw_time=0;
 // Home-relative pad reference uses measured rest height, not spawn Z. Actual
 // pad/collision validation is required before accepting autonomous touchdown.
 double start_z=home.z+takeoff-.105;
 const auto fixed_z=c.get_optional<double>("fixed_altitude_world_z");
 if(fixed_z&&(!std::isfinite(*fixed_z)||std::abs(*fixed_z-start_z)>.5||same_entry||c.get<bool>("allow_climb_circles",false)))throw std::invalid_argument("fixed altitude requires matching takeoff height, direct return and no climb circles");
 const auto cruise=c.get_optional<double>("cruise_world_z");
 const double return_agl=c.get<double>("return_agl_m",takeoff);
 if(cruise&&(fixed_z||same_entry||!std::isfinite(*cruise)||*cruise<start_z||!std::isfinite(return_agl)||return_agl<transit_agl))throw std::invalid_argument("invalid staged cruise/return altitude");
 const double runout=c.get<double>("transition_runout_m",cruise?200.:0.);
 if(!std::isfinite(runout)||runout<0||runout>1000)throw std::invalid_argument("invalid transition runout");
 std::ostringstream rejected;
 // Legacy profiles retain their explicit west departure. New GUI missions may
 // search a bounded set, while every candidate keeps the same terrain gates.
 const double departure=c.get<double>("departure_heading_ned_deg",270.);
 if(!std::isfinite(departure)||departure<0||departure>=360)throw std::invalid_argument("invalid departure heading");
 std::vector<double> headings{pi/2-departure*pi/180};
 if(c.get<bool>("auto_departure_heading",false))
  for(int deg=0;deg<360;deg+=30)if(std::abs(deg-departure)>1e-6)headings.push_back(pi/2-deg*pi/180);
 std::vector<PathPose> staging_poses;
 if(auto stages=c.get_child_optional("entry_corridor_world_headings")){
  if(stages->size()>4)throw std::invalid_argument("entry corridor supports at most four poses");
  for(const auto &v:*stages){auto p=read3(v.second);if(!std::isfinite(p.x+p.y+p.z)||!terrain->height(p.x,p.y))throw std::invalid_argument("invalid entry corridor pose");staging_poses.push_back({p.x,p.y,p.z});}
 }
 if(!staging_poses.empty()&&c.get_child_optional("entry_staging_world_heading"))throw std::invalid_argument("choose one entry corridor representation");
 std::vector<std::vector<PathPose>> entry_choices{staging_poses};
 if(c.get<bool>("auto_entry_corridor",false)){
  if(!staging_poses.empty()||c.get_child_optional("entry_staging_world_heading"))throw std::invalid_argument("auto entry conflicts with explicit staging");
  double loX=INFINITY,hiX=-INFINITY,loY=INFINITY,hiY=-INFINITY;
  for(auto p:polygon){loX=std::min(loX,p.x);hiX=std::max(hiX,p.x);loY=std::min(loY,p.y);hiY=std::max(hiY,p.y);}
  const double ix=std::min(1.5*cfg.radius_m,(hiX-loX)/3),iy=std::min(2*cfg.radius_m/3,(hiY-loY)/3);
  for(auto p:std::vector<PathPose>{{loX+ix,hiY-iy,0},{loX+ix,loY+iy,0},{hiX-ix,hiY-iy,pi},{hiX-ix,loY+iy,pi}})
   if(terrain->height(p.x,p.y))entry_choices.push_back({p});
 }
 std::vector<PathPose> best_entry;
 std::vector<double> scan_angles{0,pi/2};
 for(size_t i=0;i<polygon.size();++i){auto a=polygon[i],b=polygon[(i+1)%polygon.size()];double v=std::atan2(b.y-a.y,b.x-a.x);if(std::none_of(scan_angles.begin(),scan_angles.end(),[&](double x){return std::abs(std::sin(x-v))<1e-5;}))scan_angles.push_back(v);}
 if(auto angle=c.get_optional<double>("scan_direction_deg"))scan_angles={*angle*pi/180};
 if(cfg.contour_scan)scan_angles={0};
 const bool circles=c.get<bool>("allow_climb_circles",false);
 const double response=c.get<double>("profile_response_s",2.);
 if(!std::isfinite(response)||response<0||response>10)throw std::invalid_argument("invalid profile response delay");
 const std::vector<int> row_directions=(cfg.contour_scan||cfg.rectangle_scan)&&cfg.row_direction<0?std::vector<int>{0,1}:std::vector<int>{cfg.row_direction};
 const std::vector<int> initial_directions=cfg.rectangle_scan&&cfg.lane_order<0?std::vector<int>{0,1}:std::vector<int>{cfg.lane_order};
 for(const auto &entry_choice:entry_choices)for(double heading:headings)for(double scan_angle:scan_angles)for(int row_direction:row_directions)for(int initial:initial_directions){
  cfg.row_direction=row_direction;cfg.lane_order=initial;
  staging_poses=entry_choice;
  cfg.scan_angle_rad=scan_angle;
  Point3 start{home.x+forward*std::cos(heading),home.y+forward*std::sin(heading),start_z};
  bool ok=true;for(double d=0;d<=forward;d+=2){auto h=terrain->height(home.x+d*std::cos(heading),home.y+d*std::sin(heading));if(!h||!terrain->height(home.x+d*std::cos(heading)-cfg.boundary_margin_m,home.y+d*std::sin(heading)-cfg.boundary_margin_m)||!terrain->height(home.x+d*std::cos(heading)+cfg.boundary_margin_m,home.y+d*std::sin(heading)+cfg.boundary_margin_m)||start_z-*h<transit_agl){ok=false;break;}}
  if(!ok){rejected<<" heading_world_deg="<<heading*180/pi<<": forward_corridor;";continue;}
  std::string check="coverage_route";
  try{
   std::string issues;
   auto candidate=std::make_shared<ReconMission>();candidate->terrain=terrain;candidate->frame=frame;candidate->config=cfg;candidate->home_world=home;candidate->straight_airspeed_mps=fast;candidate->speed_slew_mps2=speed_slew;if(cruise)candidate->cruise_world_z=*cruise;
   PathPose lead{start.x+runout*std::cos(heading),start.y+runout*std::sin(heading),heading};
   PathPose coverage_start=lead;
   // Optional single terrain corridor staging pose (World x/y/heading radians).
   // It changes transit geometry only; the joined altitude envelope still
   // rejects insufficient climb distance and out-of-map connectors.
   if(auto staging=c.get_child_optional("entry_staging_world_heading")){
    auto pose=read3(*staging);
    if(!std::isfinite(pose.x+pose.y+pose.z)||!terrain->height(pose.x,pose.y))throw std::invalid_argument("invalid entry staging pose");
    coverage_start={pose.x,pose.y,pose.z};
   }
   if(!staging_poses.empty())coverage_start=staging_poses.back();
   candidate->scan=plan_coverage(*terrain,polygon,cfg,coverage_start,false);
   if(c.get_child_optional("entry_staging_world_heading")){
    auto prefix=curvature_connector(lead,coverage_start,cfg.radius_m,cfg.sample_m,terrain.get(),cfg.terrain_connector_weight,cfg.boundary_margin_m);
    prefix.insert(prefix.end(),candidate->scan.route.begin(),candidate->scan.route.end());
    candidate->scan.route=std::move(prefix);
   }
   if(!staging_poses.empty()){
    std::vector<RoutePoint> prefix;PathPose prev=lead;
    for(auto pose:staging_poses){auto leg=curvature_connector(prev,pose,cfg.radius_m,cfg.sample_m,terrain.get(),cfg.terrain_connector_weight,cfg.boundary_margin_m);prefix.insert(prefix.end(),leg.begin(),leg.end());prev=pose;}
    prefix.insert(prefix.end(),candidate->scan.route.begin(),candidate->scan.route.end());candidate->scan.route=std::move(prefix);
   }
   if(runout>0){
    auto prefix=curvature_connector({start.x,start.y,heading},lead,cfg.radius_m,cfg.sample_m,terrain.get(),0,cfg.boundary_margin_m);
    prefix.insert(prefix.end(),candidate->scan.route.begin(),candidate->scan.route.end());candidate->scan.route=std::move(prefix);
   }
   // Best return bearing is selected with the coverage direction. Reverse
   // corridor ends before Home, reserving residual MC braking plus margin.
   double back_heading=heading+pi,reserve=reverse+brake+margin;
   Point3 back{home.x-reserve*std::cos(back_heading),home.y-reserve*std::sin(back_heading),0};
   auto end=candidate->scan.route.back();
   check="return_connector";
   // The frozen back-transition guard requires Va >=18. A fixed 16m/s
   // survey therefore reserves a final 300m straight to accelerate to20.
   const double acceleration_straight=(fixed_z||cruise||fast>cfg.airspeed_mps)&&cfg.airspeed_mps<18?300.:0.;
   PathPose return_join{back.x-acceleration_straight*std::cos(back_heading),back.y-acceleration_straight*std::sin(back_heading),back_heading};
   if(!c.get_child_optional("return_corridor_world_headings"))candidate->return_route=curvature_connector({end.world.x,end.world.y,end.heading},return_join,cfg.radius_m,cfg.sample_m,terrain.get(),cfg.terrain_connector_weight,cfg.boundary_margin_m);
   if(auto stages=c.get_child_optional("return_corridor_world_headings")){
    if(stages->empty()||stages->size()>4)throw std::invalid_argument("return corridor supports1..4poses");
    std::vector<RoutePoint> joined;PathPose prev{end.world.x,end.world.y,end.heading};
    for(const auto &v:*stages){auto q=read3(v.second);if(!std::isfinite(q.x+q.y+q.z))throw std::invalid_argument("invalid return corridor");PathPose next{q.x,q.y,q.z};auto leg=curvature_connector(prev,next,cfg.radius_m,cfg.sample_m,terrain.get(),cfg.terrain_connector_weight,cfg.boundary_margin_m);joined.insert(joined.end(),leg.begin(),leg.end());prev=next;}
    auto tail=curvature_connector(prev,return_join,cfg.radius_m,cfg.sample_m,terrain.get(),cfg.terrain_connector_weight,cfg.boundary_margin_m);joined.insert(joined.end(),tail.begin(),tail.end());candidate->return_route=std::move(joined);
   }
   if(acceleration_straight>0){auto straight=curvature_connector(return_join,{back.x,back.y,back_heading},cfg.radius_m,cfg.sample_m,terrain.get(),0,cfg.boundary_margin_m);candidate->return_route.insert(candidate->return_route.end(),straight.begin(),straight.end());}
   double return_z=0;
   for(auto &p:candidate->return_route){auto h=terrain->height(p.world.x,p.world.y);if(!h){ok=false;break;}p.world.z=*h+cfg.agl_m;return_z=std::max(return_z,p.world.z);}
   if(!ok){rejected<<" heading_world_deg="<<heading*180/pi<<": return_outside_terrain;";continue;}
   auto back_h=terrain->height(back.x,back.y);if(!back_h){rejected<<" heading_world_deg="<<heading*180/pi<<": reverse_start_outside_terrain;";continue;}
   double corridor_z=*back_h+(cruise?transit_agl:cfg.agl_m),reverse_floor=cruise?home.z+return_agl:start_z;
   for(double d=0;d<=reserve;d+=2){auto h=terrain->height(back.x+d*std::cos(back_heading),back.y+d*std::sin(back_heading));if(!h){ok=false;break;}reverse_floor=std::max(reverse_floor,*h+transit_agl);}
   corridor_z=std::max(corridor_z,reverse_floor); // anticipate Home terrain before reverse transition
   if(!ok){rejected<<" heading_world_deg="<<heading*180/pi<<": reverse_corridor;";continue;}
   // Validate climb/descent feasibility as target-rate geometry. It is not an
   // experimentally qualified aircraft performance envelope.
   std::vector<RoutePoint> all=candidate->scan.route;all.insert(all.end(),candidate->return_route.begin(),candidate->return_route.end());
   // Transit may climb from takeoff height to scan AGL. Only imaging lanes
   // require scan AGL; transit must retain minimum terrain clearance.
   for(auto &p:all)if(!p.scan)p.world.z=*terrain->height(p.world.x,p.world.y)+transit_agl;
   all.back().world.z=std::max(all.back().world.z,corridor_z);
   raise_route_terrain_floor(*terrain,all,transit_agl,cfg.agl_m);
   if(fixed_z){fixed_route_altitude(*terrain,all,*fixed_z,transit_agl,cfg.agl_m);candidate->fixed_altitude_world_z=*fixed_z;}
   const double slope=slew/fast;
   altitude_profile(all,slope,slope);
   if(cruise){
    std::vector<double> distance_s(all.size(),0.);
    for(size_t i=1;i<all.size();++i)distance_s[i]=distance_s[i-1]+distance(all[i-1].world,all[i].world);
    // Mandatory terrain envelope is never clipped. Cruise is a desired height,
    // limited by the available climb/descent distance from both endpoints.
    const double terminal=corridor_z;
    for(size_t i=0;i<all.size();++i){
     double desired=std::min({*cruise,start_z+slope*distance_s[i],terminal+slope*std::max(0.,distance_s.back()-distance_s[i]-100.)});
     all[i].world.z=std::max(all[i].world.z,desired);
    }
    altitude_profile(all,slope,slope);
    if(all.back().world.z>terminal+.5)throw std::runtime_error("FW descent cannot reach reviewed reverse altitude");
    for(size_t i=0;i<all.size();++i)if(distance_s.back()-distance_s[i]<100. && std::abs(all[i].world.z-terminal)>.5)throw std::runtime_error("final reverse stabilization straight is not level");
   }
   const size_t original_size=all.size();
   check="climb_entry";
   if(all.front().world.z>start_z+.5&&!circles){if(!offline_audit)throw std::runtime_error("insufficient transit climb distance: start World Z="+std::to_string(start_z)+", required="+std::to_string(all.front().world.z)+", additional climb distance >="+std::to_string((all.front().world.z-start_z)/slope)+"m at planning rate; choose another entry corridor");issues+="insufficient entry climb distance; ";}
   if(all.front().world.z>start_z+.5&&circles)all=recon_climb_entry(*terrain,all,start_z,transit_agl,slope,cfg.radius_m,cfg.sample_m);
   const size_t prefix=all.size()-original_size;
   for(size_t i=1;i<=prefix&&i<all.size();++i)candidate->climb_circle_distance_m+=distance(all[i-1].world,all[i].world);
   all.front().world.z=std::max(all.front().world.z,start_z);
   for(size_t i=1;i<all.size();++i)all[i].world.z=std::max(all[i].world.z,all[i-1].world.z-slope*distance(all[i-1].world,all[i].world));
   if(all.front().world.z>start_z+.5&&!offline_audit)continue; // never silently change takeoff height
   if(cfg.rectangle_scan&&cruise){
    // A climb/descent transit may use the sweep geometry, but imaging Scan is
    // declared only at the selected cruise altitude. No coverage promise.
    for(auto &p:all)if(p.scan&&std::abs(p.world.z-*cruise)>1e-5)p.scan=false;
    bool cruise_lane=false;double straight_length=0;int last_lane=-1;
    for(size_t i=1;i<all.size();++i){
     if(all[i].scan&&all[i-1].scan&&all[i].lane==all[i-1].lane){
      if(last_lane!=all[i].lane)straight_length=0;
      straight_length+=distance(all[i-1].world,all[i].world);last_lane=all[i].lane;
      if(straight_length>=200)cruise_lane=true;
     }else {straight_length=0;last_lane=-1;}
    }
    if(!cruise_lane)throw std::runtime_error("no >=200m Scan straight at selected cruise altitude; longer transit required");
   }
   size_t n=candidate->scan.route.size()+prefix;candidate->scan.route.assign(all.begin(),all.begin()+n);candidate->return_route.assign(all.begin()+n,all.end());
   candidate->profile_response_s=response;candidate->transit_agl_m=transit_agl;candidate->altitude_slew_mps=slew;candidate->minimum_agl_m=min_agl;candidate->tracking_margin_m=tracking;candidate->transition_reserve_m=reserve;candidate->home_approach_world_z=cruise?corridor_z:std::max(corridor_z,return_z);
   if(same_entry){
    check="return_via_entry";auto target=candidate->return_route.back();target.world.z=reverse_floor;
    candidate->return_route=recon_return_via_entry(*candidate,target);
    // Plan scan and the selected return as one continuous vertical envelope.
    // A higher return entry must be anticipated before the final scan finishes.
    auto joined=candidate->scan.route;const size_t scan_size=joined.size();
    joined.insert(joined.end(),candidate->return_route.begin(),candidate->return_route.end());
    for(size_t i=joined.size()-1;i>0;--i)
     joined[i-1].world.z=std::max(joined[i-1].world.z,joined[i].world.z-slope*distance(joined[i-1].world,joined[i].world));
    const size_t before=joined.size();
    if(joined.front().world.z>start_z+.5&&!circles)throw std::runtime_error("entry return requires climb circles");
    if(joined.front().world.z>start_z+.5)
     joined=recon_climb_entry(*terrain,joined,start_z,transit_agl,slope,cfg.radius_m,cfg.sample_m);
    joined.front().world.z=std::max(joined.front().world.z,start_z);
    for(size_t i=1;i<joined.size();++i)
     joined[i].world.z=std::max(joined[i].world.z,joined[i-1].world.z-slope*distance(joined[i-1].world,joined[i].world));
    const size_t split=scan_size+joined.size()-before;
    for(size_t i=1;i<=joined.size()-before&&i<joined.size();++i)candidate->climb_circle_distance_m+=distance(joined[i-1].world,joined[i].world);
    candidate->scan.route.assign(joined.begin(),joined.begin()+split);
    candidate->return_route.assign(joined.begin()+split,joined.end());
   }
   for(const auto *route:{&candidate->scan.route,&candidate->return_route})for(const auto &p:*route)
    if(!terrain->height(p.world.x-cfg.boundary_margin_m,p.world.y-cfg.boundary_margin_m)||!terrain->height(p.world.x+cfg.boundary_margin_m,p.world.y+cfg.boundary_margin_m))throw std::runtime_error("route violates terrain boundary inset");
   normalize_route(candidate->scan.route);normalize_route(candidate->return_route);
   candidate->scan.distance_m=0;for(size_t i=1;i<candidate->scan.route.size();++i)candidate->scan.distance_m+=distance(candidate->scan.route[i-1].world,candidate->scan.route[i].world);
   auto timed=candidate->scan.route;timed.insert(timed.end(),candidate->return_route.begin(),candidate->return_route.end());
   double total_distance=0;for(size_t i=1;i<timed.size();++i)total_distance+=distance(timed[i-1].world,timed[i].world);
   const double fw_time=route_duration_s(*candidate,timed);
   // Common MC/transition terms are explicit planning estimates, not guarantees.
   // MC horizontal approach and descent overlap; final clearance descent remains vertical.
   const double reverse_height=std::max(0.,candidate->return_route.back().world.z-home.z);
   const double clearance=std::min(reverse_height,min_agl+tracking);
   const double mc_time=std::max((brake+margin)/candidate->mc_approach_speed_mps,(reverse_height-clearance)/.3)+clearance/.3;
   const double cost=cfg.rectangle_scan?fw_time+takeoff+25.90+21.30+mc_time+10.:total_distance;
   check="scan_agl_limit";
   const double scan_max=maximum_scan_agl(*terrain,candidate->scan.route);
   if(ceiling&&scan_max>*ceiling+1e-6){std::string reason="scan AGL ceiling infeasible: required "+std::to_string(scan_max)+"m, limit "+std::to_string(*ceiling)+"m; altitude was not clipped";if(!offline_audit)throw std::runtime_error(reason);issues+=reason+"; ";}
   if(cost<best_cost&&!offline_audit&&required_coverage>0){recompute_coverage(*terrain,polygon,candidate->config,candidate->scan);if(candidate->scan.coverage_fraction+1e-9<required_coverage)throw std::runtime_error("geometric coverage below requirement for candidate");}
   if(cost<best_cost){best=candidate;best_cost=cost;best_distance=total_distance;best_fw_time=fw_time;best_heading=heading;best_issues=issues;best_entry=entry_choice;}
  }catch(const std::exception&e){rejected<<" heading_world_deg="<<heading*180/pi<<": "<<check<<": "<<e.what()<<";";continue;}
 }
 if(!best)throw std::runtime_error("no terrain-clear entry/scan/return/transition route at requested takeoff height and reserves;"+rejected.str());
 if(evaluate_coverage)recompute_coverage(*terrain,polygon,best->config,best->scan);

 if(best->scan.coverage_fraction+1e-9<required_coverage){if(!offline_audit)throw std::runtime_error("geometric coverage below requirement");best_issues+="geometric coverage below requirement; ";}
 pt::ptree snapshot,route;snapshot.put("mission_id",c.get<std::string>("mission_id"));snapshot.put("state",offline_audit?"OFFLINE_AUDIT":"CONFIGURED");snapshot.put("live_ready",!offline_audit);snapshot.put("feasibility_issues",best_issues);snapshot.put("scan_strategy",strategy);snapshot.put("coverage_cell_m",best->scan.coverage_cell_m);snapshot.put("uncovered_area_estimate_m2",best->scan.uncovered_samples.size()*best->scan.coverage_cell_m*best->scan.coverage_cell_m);snapshot.put("coverage_method","shared-cell terrain-visible frustum union; sampled, not analytic area");snapshot.put("distance_m",best_distance);
 snapshot.put("estimated_fw_time_s",best_fw_time);if(cfg.rectangle_scan)snapshot.put("estimated_mission_time_s",best_cost);
 snapshot.put("time_estimate_basis","no wind; speed profile with acceleration; MC climb1m/s descent0.3m/s; transitions25.90+21.30s; settling10s; operator delay excluded; planning estimate");
 snapshot.put("altitude_mode",fixed_z?"CONSTANT_WORLD_Z":(cruise?"STAGED_FW_CLIMB_DESCENT":"TERRAIN_PROFILE"));snapshot.put("lane_spacing_m",best->scan.spacing_m);
 snapshot.put("coverage_evaluated",evaluate_coverage);snapshot.put("planned_sampled_coverage",evaluate_coverage?best->scan.coverage_fraction:-1.);snapshot.put("image_coverage","UNVERIFIED");snapshot.put("transition_profile","OPERATOR_SUPPLIED_NOT_UNIVERSAL_ENVELOPE");
 snapshot.put("maximum_planned_scan_agl_m",maximum_scan_agl(*terrain,best->scan.route));
 snapshot.put("climb_circle_distance_m",best->climb_circle_distance_m);snapshot.put("entry_equals_exit",same_entry);snapshot.put("performance_basis","PLANNING_ASSUMPTION_NOT_QUALIFIED");snapshot.put("camera_pose_basis","CONFIGURED_NOT_OBSERVED");
 pt::ptree chosen_entry;for(auto p:best_entry)chosen_entry.push_back({"",point({p.x,p.y,p.heading})});snapshot.add_child("selected_entry_corridor",chosen_entry);
 c.put("departure_heading_ned_deg",std::fmod(450-best_heading*180/pi,360.));
 c.put("scan_row_direction",best->config.row_direction);
 c.put("scan_lane_order",best->config.lane_order);
 c.put("scan_direction_deg",best->config.scan_angle_rad*180/pi);
 for(auto p:best->scan.route)if(p.scan){snapshot.add_child("entry_world",point(p.world));break;}
 pt::ptree polygon_snapshot;for(auto p:polygon)polygon_snapshot.push_back({"",point(p)});snapshot.add_child("polygon_world",polygon_snapshot);snapshot.add_child("config",c);snapshot.add_child("ned_origin_world",point(origin));snapshot.add_child("home_world",point(home));
 auto joined_speed_route=best->scan.route;joined_speed_route.insert(joined_speed_route.end(),best->return_route.begin(),best->return_route.end());auto sv=route_speed_profile(*best,joined_speed_route);const auto rv=std::vector<double>(sv.begin()+best->scan.route.size(),sv.end());size_t si=0,ri=0;
 for(auto p:best->scan.route){pt::ptree q;q.put("airspeed_mps",sv[si++]);q.put("flight_mode","FW");q.add_child("world",point(p.world));q.put("heading_world_rad",p.heading);q.put("terrain_world_z",*terrain->height(p.world.x,p.world.y));q.put("planned_agl_m",p.world.z-*terrain->height(p.world.x,p.world.y));q.put("route_kind",p.scan?"SCAN":"TRANSIT");q.put("scan",p.scan);q.put("lane",p.lane);route.push_back({"",q});}
 for(auto p:best->return_route){pt::ptree q;q.put("airspeed_mps",rv[ri++]);q.put("flight_mode","FW");q.add_child("world",point(p.world));q.put("heading_world_rad",p.heading);q.put("terrain_world_z",*terrain->height(p.world.x,p.world.y));q.put("planned_agl_m",p.world.z-*terrain->height(p.world.x,p.world.y));q.put("route_kind","RETURN");q.put("scan",false);q.put("lane",-1);route.push_back({"",q});}
 pt::ptree corridors;auto home_top=home;home_top.z=start_z;auto back=best->return_route.back().world;
 for(auto p:std::vector<Point3>{home,home_top,best->scan.route.front().world})corridors.push_back({"",point(p)});
 snapshot.add_child("departure_corridor_world",corridors);corridors.clear();
 const double bh=best->return_route.back().heading;
 auto mc=back;mc.x+=reverse*std::cos(bh);mc.y+=reverse*std::sin(bh);
 auto stable=mc;stable.x+=brake*std::cos(bh);stable.y+=brake*std::sin(bh);
 auto home_above=home;home_above.z=back.z;
 // Preview the same concurrent translation/descent policy as the MC supervisor.
 // Braking endpoint is a planning reserve, not a predicted exact stop position.
 const double mc_floor=mc_home_corridor_floor(*best,stable);
 home_above.z=std::max(mc_floor,stable.z-.3*distance(stable,home)/best->mc_approach_speed_mps);
 snapshot.put("mc_approach_policy","terrain-clear concurrent XY/descent0.3mps; final vertical landing; actual braking endpoint observed at runtime");
 for(auto p:std::vector<Point3>{back,mc,stable,home_above,home})corridors.push_back({"",point(p)});
 snapshot.add_child("return_corridor_world",corridors);
 snapshot.put("transition_measurement_basis","20261106_Va20_SINGLE_TRIAL_forward25.90s_345.64m_reverse21.30s_137.75m_max_extent_NOT_UNIVERSAL");
 snapshot.put("takeoff_relative_m",takeoff-.105);snapshot.put("reverse_world_z",back.z);
 snapshot.put("speed_profile_basis","curvature plus planning acceleration envelope; actual Va lag unqualified");
 pt::ptree missing;for(auto p:best->scan.uncovered_samples)missing.push_back({"",point(p)});snapshot.add_child("uncovered_samples",missing);snapshot.add_child("route",route);std::ostringstream out;pt::write_json(out,snapshot,false);
 return {best,takeoff-.105,pi/2-best_heading,out.str()};
}
}
