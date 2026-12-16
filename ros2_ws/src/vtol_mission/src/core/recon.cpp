#include "vtol_mission/recon.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace vtol_mission {
double route_duration_s(const ReconMission&m,const std::vector<RoutePoint>&r){
 auto speeds=route_speed_profile(m,r);double time=0;
 for(size_t i=1;i<r.size();++i){
  double ds=std::hypot(r[i].world.x-r[i-1].world.x,r[i].world.y-r[i-1].world.y);
  if(!std::isfinite(speeds[i]+speeds[i-1])||speeds[i]<=0||speeds[i-1]<=0)throw std::invalid_argument("invalid route speed");
  time+=2*ds/(speeds[i]+speeds[i-1]);
 }
 return time;
}
double mc_home_corridor_floor(const ReconMission&m,Point3 current){
 const double distance=std::hypot(m.home_world.x-current.x,m.home_world.y-current.y);
 const int count=std::max(1,int(std::ceil(distance)));double floor=-INFINITY;
 // Include both endpoints, even at Home. Five-metre lateral drift allowance.
 for(int i=0;i<=count;++i){double u=double(i)/count,x=current.x+u*(m.home_world.x-current.x),y=current.y+u*(m.home_world.y-current.y);
  for(auto offset:std::vector<Point3>{{0,0,0},{5,0,0},{-5,0,0},{0,5,0},{0,-5,0}}){
   auto h=m.terrain->height(x+offset.x,y+offset.y);if(!h)throw std::runtime_error("MC_home_corridor_unknown");
   floor=std::max(floor,*h+m.minimum_agl_m+m.tracking_margin_m);
  }
 }
 return floor;
}

void fixed_route_altitude(const TerrainGrid&t,std::vector<RoutePoint>&route,double z,double transit,double scan){
 if(!std::isfinite(z)||!std::isfinite(transit)||!std::isfinite(scan)||transit<=0||scan<=0)throw std::invalid_argument("invalid fixed altitude");
 auto checked=route;
 for(auto &p:checked)p.world.z=z;
 raise_route_terrain_floor(t,checked,transit,scan);
 for(auto &p:checked)if(p.world.z>z+1e-6)throw std::invalid_argument("fixed altitude below terrain clearance");
 for(auto &p:route)p.world.z=z;
}
double maximum_scan_agl(const TerrainGrid&t,const std::vector<RoutePoint>&route){
 double maximum=0;
 for(size_t i=0;i<route.size();++i){
  const auto&a=route[i];if(!a.scan)continue;
  auto h=t.height(a.world.x,a.world.y);if(!h)throw std::invalid_argument("scan leaves terrain");
  maximum=std::max(maximum,a.world.z-*h);
  if(i+1==route.size()||!route[i+1].scan||route[i+1].lane!=a.lane)continue;
  const auto&b=route[i+1];const int n=std::max(1,int(std::ceil(std::hypot(b.world.x-a.world.x,b.world.y-a.world.y))));
  for(int j=1;j<n;++j){double u=double(j)/n;auto h=t.height(a.world.x+u*(b.world.x-a.world.x),a.world.y+u*(b.world.y-a.world.y));
   if(!h)throw std::invalid_argument("scan leaves terrain");
   maximum=std::max(maximum,a.world.z+u*(b.world.z-a.world.z)-*h);
  }
 }
 return maximum;
}
void altitude_profile(std::vector<RoutePoint>&r,double up,double down){
 if(r.empty()||!std::isfinite(up+down)||up<=0||down<=0)throw std::invalid_argument("invalid altitude slope");
 for(auto &p:r)if(!std::isfinite(p.world.x+p.world.y+p.world.z))throw std::invalid_argument("nonfinite route profile");
 for(size_t i=r.size()-1;i>0;--i){double d=std::hypot(r[i].world.x-r[i-1].world.x,r[i].world.y-r[i-1].world.y);r[i-1].world.z=std::max(r[i-1].world.z,r[i].world.z-up*d);}
 for(size_t i=1;i<r.size();++i){double d=std::hypot(r[i].world.x-r[i-1].world.x,r[i].world.y-r[i-1].world.y);r[i].world.z=std::max(r[i].world.z,r[i-1].world.z-down*d);}
}
double profile_target(const std::vector<RoutePoint>&r,size_t segment,Point3 p,double ahead){
 if(r.size()<2||segment+1>=r.size()||!std::isfinite(ahead)||ahead<0)throw std::invalid_argument("invalid profile query");
 auto a=r[segment].world,b=r[segment+1].world;double dx=b.x-a.x,dy=b.y-a.y,d2=dx*dx+dy*dy;
 double u=d2>1e-12?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/d2,0.,1.):1.;
 Point3 q{a.x+u*dx,a.y+u*dy,a.z+u*(b.z-a.z)};
 for(size_t i=segment+1;i<r.size();++i){b=r[i].world;double d=std::hypot(b.x-q.x,b.y-q.y);if(d>1e-9&&ahead<=d)return q.z+(b.z-q.z)*ahead/d;ahead-=d;q=b;}
 return r.back().world.z;
}
void raise_route_terrain_floor(const TerrainGrid&t,std::vector<RoutePoint>&route,double transit,double scan){
 for(size_t i=1;i<route.size();++i){auto &a=route[i-1],&b=route[i];
  const double agl=a.scan&&b.scan&&a.lane==b.lane?scan:transit;
  const int n=std::max(1,int(std::ceil(std::hypot(b.world.x-a.world.x,b.world.y-a.world.y))));
  double deficit=0;
  for(int k=0;k<=n;++k){double u=double(k)/n;auto h=t.height(a.world.x+u*(b.world.x-a.world.x),a.world.y+u*(b.world.y-a.world.y));
   if(!h)throw std::runtime_error("route segment leaves terrain");
   deficit=std::max(deficit,*h+agl-(a.world.z+u*(b.world.z-a.world.z)));
  }
  a.world.z+=deficit;b.world.z+=deficit;
 }
}

std::vector<RoutePoint> recon_climb_entry(const TerrainGrid&t,const std::vector<RoutePoint>&remaining,
 double start_z,double min_agl,double slope,double radius,double step){
 if(remaining.empty()||!std::isfinite(start_z+min_agl+slope+radius+step)||min_agl<=0||slope<=0||radius<=0||step<=0)
  throw std::invalid_argument("invalid climb entry configuration");
 if(remaining.front().world.z<=start_z+.5)return remaining;
 constexpr double pi=3.14159265358979323846;
 const auto first=remaining.front();
 const int loops=static_cast<int>(std::ceil((first.world.z-start_z)/(2*pi*radius*slope)));
 if(loops>32)throw std::invalid_argument("climb entry exceeds 32 circuits");
 for(int sign:{1,-1}){
  const double cx=first.world.x-sign*radius*std::sin(first.heading),cy=first.world.y+sign*radius*std::cos(first.heading);
  std::vector<RoutePoint> route;bool valid=true;
  const int samples=std::max(8,int(std::ceil(2*pi*radius/step)));
  for(int i=0;i<=loops*samples;++i){
   double yaw=first.heading+sign*2*pi*i/samples;
   Point3 w{cx+sign*radius*std::sin(yaw),cy-sign*radius*std::cos(yaw),0};
   auto h=t.height(w.x,w.y);if(!h){valid=false;break;}w.z=*h+min_agl;
   route.push_back({w,std::atan2(std::sin(yaw),std::cos(yaw)),false,-1});
  }
  if(!valid)continue;
  route.insert(route.end(),remaining.begin(),remaining.end());
  raise_route_terrain_floor(t,route,min_agl,min_agl);
  for(size_t i=route.size()-1;i>0;--i){double d=std::hypot(route[i].world.x-route[i-1].world.x,route[i].world.y-route[i-1].world.y);route[i-1].world.z=std::max(route[i-1].world.z,route[i].world.z-slope*d);}
  if(route.front().world.z>start_z+.5)continue;
  route.front().world.z=std::max(route.front().world.z,start_z);
  for(size_t i=1;i<route.size();++i){double d=std::hypot(route[i].world.x-route[i-1].world.x,route[i].world.y-route[i-1].world.y);route[i].world.z=std::max(route[i].world.z,route[i-1].world.z-slope*d);}
  return route;
 }
 throw std::runtime_error("no terrain-clear climbing circle at transition endpoint");
}


std::vector<RoutePoint> recon_return_via_entry(const ReconMission&m,RoutePoint target){
 const auto &scan=m.scan.route;size_t first=0;
 while(first<scan.size()&&!scan[first].scan)++first;
 if(first==scan.size()||!m.terrain)throw std::invalid_argument("return has no scan entry");
 constexpr double pi=3.14159265358979323846;
 const auto entry=scan[first],end=scan.back();
 auto route=curvature_connector({end.world.x,end.world.y,end.heading},{entry.world.x,entry.world.y,entry.heading+pi},m.config.radius_m,m.config.sample_m,m.terrain.get(),m.config.terrain_connector_weight);
 for(size_t i=first+1;i>0;--i){auto p=scan[i-1];p.heading=std::atan2(std::sin(p.heading+pi),std::cos(p.heading+pi));p.scan=false;p.lane=-1;route.push_back(p);}
 auto tail=route.back();auto link=curvature_connector({tail.world.x,tail.world.y,tail.heading},{target.world.x,target.world.y,target.heading},m.config.radius_m,m.config.sample_m,m.terrain.get(),m.config.terrain_connector_weight);
 route.insert(route.end(),link.begin(),link.end());
 const double floor=m.transit_agl_m>0?m.transit_agl_m:m.minimum_agl_m+m.tracking_margin_m;
 for(auto &p:route){auto h=m.terrain->height(p.world.x,p.world.y);if(!h)throw std::runtime_error("entry return leaves terrain");p.world.z=*h+floor;}
 route.back().world.z=std::max(route.back().world.z,target.world.z);
 raise_route_terrain_floor(*m.terrain,route,floor,floor);
 const double slope=m.altitude_slew_mps/std::max(m.config.airspeed_mps,m.straight_airspeed_mps);
 for(size_t i=route.size()-1;i>0;--i){double d=std::hypot(route[i].world.x-route[i-1].world.x,route[i].world.y-route[i-1].world.y);route[i-1].world.z=std::max(route[i-1].world.z,route[i].world.z-slope*d);}
 // The caller propagates this required departure height into the scan route.
 route.front().world.z=std::max(route.front().world.z,end.world.z);
 for(size_t i=1;i<route.size();++i){double d=std::hypot(route[i].world.x-route[i-1].world.x,route[i].world.y-route[i-1].world.y);route[i].world.z=std::max(route[i].world.z,route[i-1].world.z-slope*d);}
 return route;
}

std::vector<double> route_speed_profile(const ReconMission &m,const std::vector<RoutePoint>&r){
 const double fast=m.straight_airspeed_mps>0?m.straight_airspeed_mps:m.config.airspeed_mps;
 std::vector<double> v(r.size(),fast);
 if(r.size()<2||m.straight_airspeed_mps<=0)return v;
 // Any nontrivial heading curvature uses turn Va. Scan flags alone are not geometry.
 for(size_t i=1;i<r.size();++i){
  const double d=std::hypot(r[i].world.x-r[i-1].world.x,r[i].world.y-r[i-1].world.y);
  const double da=std::abs(std::atan2(std::sin(r[i].heading-r[i-1].heading),std::cos(r[i].heading-r[i-1].heading)));
  if(da>1e-4 && (d<1e-6||da/d>1e-4))v[i]=v[i-1]=m.config.airspeed_mps;
 }
 // L1 begins turning before the geometric corner. Complete deceleration
 // before that lookahead corridor, then enforce the longitudinal rate envelope.
 const auto corner_limits=v;
 for(size_t i=0;i<v.size();++i)if(corner_limits[i]<fast){double back=0.;for(size_t j=i;j>0&&back<m.lookahead_m+40.;--j){back+=std::hypot(r[j].world.x-r[j-1].world.x,r[j].world.y-r[j-1].world.y);v[j-1]=m.config.airspeed_mps;}}
 for(size_t i=v.size()-1;i>0;--i){double d=std::hypot(r[i].world.x-r[i-1].world.x,r[i].world.y-r[i-1].world.y);v[i-1]=std::min(v[i-1],std::sqrt(v[i]*v[i]+2*m.speed_slew_mps2*d));}
 for(size_t i=1;i<v.size();++i){double d=std::hypot(r[i].world.x-r[i-1].world.x,r[i].world.y-r[i-1].world.y);v[i]=std::min(v[i],std::sqrt(v[i-1]*v[i-1]+2*m.speed_slew_mps2*d));}
 return v;
}

std::vector<RoutePoint> recon_reentry(const ReconMission &m,PathPose current,const std::vector<RoutePoint>&remaining,double current_z){
 if(!m.terrain||!m.frame||remaining.empty())throw std::invalid_argument("reentry has no validated route");
 const double floor=m.transit_agl_m>0?m.transit_agl_m:m.minimum_agl_m+m.tracking_margin_m;
 auto target=remaining.front();PathPose destination{target.world.x,target.world.y,target.heading};
 std::vector<RoutePoint> route;
 // Already aligned within the guidance corridor: do not circle back to an
 // almost coincident transition endpoint. No scan point is skipped.
 const bool aligned_start=std::hypot(current.x-destination.x,current.y-destination.y)<=m.lookahead_m*.25 &&
     std::cos(current.heading-destination.heading)>.95;
 auto current_terrain=m.terrain->height(current.x,current.y);
 if(!current_terrain||!std::isfinite(current_z)||current_z-*current_terrain<m.minimum_agl_m+m.tracking_margin_m)
  throw std::invalid_argument("reentry current terrain clearance unavailable");
 try{if(!aligned_start)route=curvature_connector(current,destination,m.config.radius_m,m.config.sample_m,m.terrain.get(),m.config.terrain_connector_weight);}
 catch(const std::runtime_error&){
  // Near the map edge an opposite-heading CSC can leave the map. Try two
  // bounded turn staging points, retaining the same radius and terrain checks.
  double best=INFINITY;
  for(int side:{-1,1})try{
   const double d=2*m.config.radius_m,h=current.heading;
   PathPose via{current.x+d*std::cos(h)-side*d*std::sin(h),current.y+d*std::sin(h)+side*d*std::cos(h),h+3.141592653589793};
   auto a=curvature_connector(current,via,m.config.radius_m,m.config.sample_m,m.terrain.get(),m.config.terrain_connector_weight);
   auto b=curvature_connector(via,destination,m.config.radius_m,m.config.sample_m,m.terrain.get(),m.config.terrain_connector_weight);
   a.insert(a.end(),b.begin(),b.end());double length=0;
   for(size_t i=1;i<a.size();++i)length+=std::hypot(a[i].world.x-a[i-1].world.x,a[i].world.y-a[i-1].world.y);
   if(length<best){best=length;route=std::move(a);}
  }catch(const std::runtime_error&){}
  if(route.empty())throw std::runtime_error("no terrain-bounded reentry connector");
 }
 for(auto &p:route){auto h=m.terrain->height(p.world.x,p.world.y);if(!h)throw std::invalid_argument("reentry leaves terrain");p.world.z=*h+floor;}
 route.insert(route.end(),remaining.begin(),remaining.end());
 if(std::isfinite(m.fixed_altitude_world_z))fixed_route_altitude(*m.terrain,route,m.fixed_altitude_world_z,floor,m.config.agl_m);
 raise_route_terrain_floor(*m.terrain,route,floor,m.config.agl_m);
 const double slope=m.altitude_slew_mps/std::max(m.config.airspeed_mps,m.straight_airspeed_mps);
 for(size_t i=route.size()-1;i>0;--i){double d=std::hypot(route[i].world.x-route[i-1].world.x,route[i].world.y-route[i-1].world.y);route[i-1].world.z=std::max(route[i-1].world.z,route[i].world.z-slope*d);}
 if(!std::isfinite(current_z)||route.front().world.z>current_z+.5)throw std::invalid_argument("insufficient climb distance for reentry");
 route.front().world.z=std::max(route.front().world.z,current_z);
 for(size_t i=1;i<route.size();++i){double d=std::hypot(route[i].world.x-route[i-1].world.x,route[i].world.y-route[i-1].world.y);route[i].world.z=std::max(route[i].world.z,route[i-1].world.z-slope*d);}
 return route;
}
}
