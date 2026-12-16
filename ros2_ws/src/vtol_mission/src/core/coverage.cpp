#include "vtol_mission/coverage.hpp"
#include <boost/geometry.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace vtol_mission {
namespace {
constexpr double pi=3.14159265358979323846;
double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}
double positive(double a){a=std::fmod(a,2*pi);if(a<0)a+=2*pi;return (a<1e-9||2*pi-a<1e-9)?0:a;}
double dist(Point3 a,Point3 b){return std::hypot(a.x-b.x,a.y-b.y);}
Point3 rotate(Point3 p,double a){return {std::cos(a)*p.x-std::sin(a)*p.y,std::sin(a)*p.x+std::cos(a)*p.y,p.z};}
bool inside(Point3 p,const std::vector<Point3>&v){bool yes=false;for(size_t i=0,j=v.size()-1;i<v.size();j=i++)if((v[i].y>p.y)!=(v[j].y>p.y)&&p.x<(v[j].x-v[i].x)*(p.y-v[i].y)/(v[j].y-v[i].y)+v[i].x)yes=!yes;return yes;}
void append(std::vector<RoutePoint>&a,const std::vector<RoutePoint>&b){a.insert(a.end(),b.begin(),b.end());}
double length(const std::vector<RoutePoint>&p){double d=0;for(size_t i=1;i<p.size();++i)d+=dist(p[i-1].world,p[i].world);return d;}
CameraPose pose_at(const CoverageConfig &c,Point3 position,double heading){
 return camera_world_pose(c.camera,position,0,0,pi/2-heading);
}
}
void normalize_route(std::vector<RoutePoint>&r){
 r.erase(std::unique(r.begin(),r.end(),[](const RoutePoint&a,const RoutePoint&b){
  return dist(a.world,b.world)<=1e-4 && std::abs(a.world.z-b.world.z)<=1e-4 &&
   std::abs(wrap(a.heading-b.heading))<=1e-7 && a.scan==b.scan && a.lane==b.lane;
 }),r.end());
}
std::vector<RoutePoint> curvature_connector(PathPose f,PathPose t,double r,double step,const TerrainGrid *terrain,double terrain_weight,double boundary_margin){
 if(!std::isfinite(terrain_weight+boundary_margin)||terrain_weight<0||boundary_margin<0)throw std::invalid_argument("invalid terrain connector weight");
 if(!(r>0)||!std::isfinite(r)||!(step>0)||!std::isfinite(step)||!std::isfinite(f.x+f.y+f.heading+t.x+t.y+t.heading))throw std::invalid_argument("invalid connector input");
 if(std::hypot(f.x-t.x,f.y-t.y)<1e-7&&std::abs(wrap(f.heading-t.heading))<1e-7)return {{{f.x,f.y,0},f.heading,false,-1}};
 std::vector<RoutePoint> best;double cost=INFINITY;
 // All CSC tangent families (LSL, RSR, LSR, RSL). Not claimed globally
 // shortest: CCC families are omitted. Every accepted arc has exact radius r.
 for(int s1:{-1,1})for(int s2:{-1,1}){
  Point3 c1{f.x-s1*r*std::sin(f.heading),f.y+s1*r*std::cos(f.heading),0};
  Point3 c2{t.x-s2*r*std::sin(t.heading),t.y+s2*r*std::cos(t.heading),0};
  double dx=c2.x-c1.x,dy=c2.y-c1.y,d=std::hypot(dx,dy),offset=(s2-s1)*r;
  if(d<1e-8||d<std::abs(offset))continue;
  double h=std::atan2(dy,dx)-std::asin(std::clamp(offset/d,-1.,1.));
  double a1=positive(s1*(h-f.heading)),a2=positive(s2*(t.heading-h)),line=std::sqrt(std::max(0.,d*d-offset*offset));
  double total=r*(a1+a2)+line;if(total>=cost)continue;
  std::vector<RoutePoint> p;
  auto arc=[&](Point3 c,double start,double angle,int s){int n=std::max(1,int(std::ceil(r*angle/step)));for(int i=0;i<=n;++i){double yaw=start+s*angle*i/n;p.push_back({{c.x+s*r*std::sin(yaw),c.y-s*r*std::cos(yaw),0},wrap(yaw),false,-1});}};
  arc(c1,f.heading,a1,s1);auto q=p.back().world;
  int n=std::max(1,int(std::ceil(line/step)));for(int i=1;i<=n;++i)p.push_back({{q.x+line*i/n*std::cos(h),q.y+line*i/n*std::sin(h),0},wrap(h),false,-1});
  arc(c2,h,a2,s2);
  if(dist(p.front().world,{f.x,f.y,0})>1e-5||dist(p.back().world,{t.x,t.y,0})>1e-5)throw std::logic_error("connector endpoint mismatch");
  if(terrain && std::any_of(p.begin(),p.end(),[&](const RoutePoint&q){return !terrain->height(q.world.x-boundary_margin,q.world.y-boundary_margin)||!terrain->height(q.world.x+boundary_margin,q.world.y+boundary_margin);}))continue;
  double score=total;
  if(terrain&&terrain_weight>0){
   const auto first=terrain->height(f.x,f.y),last=terrain->height(t.x,t.y);
   if(!first||!last)continue;
   double peak=std::min(*first,*last);
   for(const auto&q:p)peak=std::max(peak,*terrain->height(q.world.x,q.world.y));
   score+=terrain_weight*std::max(0.,peak-std::min(*first,*last));
  }
  if(score>=cost)continue;
  best=std::move(p);cost=score;
 }
 // If every direct CSC family leaves the terrain, try a bounded two-leg
 // detour. Recursive legs disable this fallback, so search cannot expand.
 if(best.empty()&&terrain&&terrain_weight>0){
  for(int i=0;i<8;++i){double angle=i*3.141592653589793/4;
   PathPose via{(f.x+t.x)/2+3*r*std::cos(angle),(f.y+t.y)/2+3*r*std::sin(angle),std::atan2(t.y-f.y,t.x-f.x)};
   if(!terrain->height(via.x-boundary_margin,via.y-boundary_margin)||!terrain->height(via.x+boundary_margin,via.y+boundary_margin))continue;
   try{auto a=curvature_connector(f,via,r,step,terrain,0,boundary_margin);auto b=curvature_connector(via,t,r,step,terrain,0,boundary_margin);append(a,b);
    double score=length(a),peak=-INFINITY;for(const auto &q:a)peak=std::max(peak,*terrain->height(q.world.x,q.world.y));
    score+=terrain_weight*std::max(0.,peak-std::min(*terrain->height(f.x,f.y),*terrain->height(t.x,t.y)));
    if(score<cost){cost=score;best=std::move(a);}
   }catch(const std::runtime_error&){}
  }
 }
 if(best.empty()){
  if(std::hypot(f.x-t.x,f.y-t.y)<1e-7&&std::abs(wrap(f.heading-t.heading))<1e-7)return {{{f.x,f.y,0},f.heading,false,-1}};
  throw std::runtime_error("no CSC connector from ("+std::to_string(f.x)+","+std::to_string(f.y)+","+std::to_string(f.heading)+") to ("+std::to_string(t.x)+","+std::to_string(t.y)+","+std::to_string(t.heading)+")");
 }
 normalize_route(best);
 return best;
}
CoveragePlan plan_coverage(const TerrainGrid&t,const std::vector<Point3>&poly,const CoverageConfig&c,PathPose entry,bool evaluate_coverage){
 namespace bg=boost::geometry;using P=bg::model::d2::point_xy<double>;bg::model::polygon<P> polygon;
 if(poly.size()<3||poly.size()>256)throw std::invalid_argument("polygon vertex count");
 for(auto p:poly){if(!std::isfinite(p.x+p.y)||!t.height(p.x,p.y))throw std::invalid_argument("polygon outside terrain");polygon.outer().push_back(P(p.x,p.y));}
 bg::correct(polygon);std::string reason;if(!bg::is_valid(polygon,reason)||std::abs(bg::area(polygon))<1)throw std::invalid_argument("invalid polygon: "+reason);
 for(double v:{c.agl_m,c.airspeed_mps,c.radius_m,c.bank_limit_rad,c.hfov_rad,c.vfov_rad,c.sample_m})if(!std::isfinite(v)||v<=0)throw std::invalid_argument("positive finite planner configuration required");
 if(c.bank_limit_rad>=pi/2||c.hfov_rad>=pi||c.vfov_rad>=pi||!std::isfinite(c.overlap)||c.overlap<0||c.overlap>=1||c.sample_m>c.radius_m/10)throw std::invalid_argument("invalid planner geometry");
 if(c.radius_m<c.airspeed_mps*c.airspeed_mps/(9.81*std::tan(c.bank_limit_rad)))throw std::invalid_argument("turn radius exceeds bank capability");
 // Establish spacing from actual supplied optical basis on flat ground. Terrain
 // projection below measures missed cells; it never upgrades an estimate to 100%.
 TerrainGrid flat(2,2,-100000,-100000,200000,200000,{0,0,0,0});
 auto cp=pose_at(c,{0,0,c.agl_m},0);
 // Use the near image edge for conservative lane spacing. An oblique camera's
 // upper rays can be at the horizon; never invent their ground intersections.
 auto edge_ray=[&](double side,double vertical=1.){return Point3{
   cp.forward.x+side*std::tan(c.hfov_rad/2)*cp.right.x+vertical*std::tan(c.vfov_rad/2)*cp.down.x,
   cp.forward.y+side*std::tan(c.hfov_rad/2)*cp.right.y+vertical*std::tan(c.vfov_rad/2)*cp.down.y,
   cp.forward.z+side*std::tan(c.hfov_rad/2)*cp.right.z+vertical*std::tan(c.vfov_rad/2)*cp.down.z};};
 auto left=flat.intersect(cp.position,edge_ray(-1),2500),right=flat.intersect(cp.position,edge_ray(1),2500);
 if(!left||!right)throw std::invalid_argument("camera near edge does not see ground within range");
 double ymin=std::min(left->y,right->y),ymax=std::max(left->y,right->y);
 if(c.center_footprint_spacing){
  auto cl=flat.intersect(cp.position,edge_ray(-1,0),2500),cr=flat.intersect(cp.position,edge_ray(1,0),2500);
  if(!cl||!cr)throw std::invalid_argument("camera center rays do not see ground");
  ymin=std::min(cl->y,cr->y);ymax=std::max(cl->y,cr->y);
 }
 if(!std::isfinite(c.fixed_lane_spacing_m)||c.fixed_lane_spacing_m<0)throw std::invalid_argument("invalid fixed lane spacing");
 double spacing=c.fixed_lane_spacing_m>0?c.fixed_lane_spacing_m:(ymax-ymin)*(1-c.overlap);if(spacing<1)throw std::invalid_argument("lane spacing below 1m");
 CoveragePlan best;best.distance_m=INFINITY;best.spacing_m=spacing;
 if(c.contour_scan){auto result=plan_contour_coverage(t,poly,c,entry);result.spacing_m=spacing;if(evaluate_coverage)recompute_coverage(t,poly,c,result);return result;}
 if(c.rectangle_scan){
  if(poly.size()!=4||!std::isfinite(c.roi_margin_m)||c.roi_margin_m<40)
   throw std::invalid_argument("rectangle requires four corners and >=40m tracking margin");
  const double angle=c.scan_angle_rad;
  double lx=INFINITY,hx=-INFINITY,ly=INFINITY,hy=-INFINITY;
  std::vector<Point3> corners;
  for(auto p:poly){auto q=rotate(p,-angle);corners.push_back(q);lx=std::min(lx,q.x);hx=std::max(hx,q.x);ly=std::min(ly,q.y);hy=std::max(hy,q.y);}
  for(auto q:corners)if(std::min(std::abs(q.x-lx),std::abs(q.x-hx))>.05||std::min(std::abs(q.y-ly),std::abs(q.y-hy))>.05)
   throw std::invalid_argument("scan direction must align with rectangle edges");
  if(std::min(hx-lx,hy-ly)<600.-1e-4||std::max(hx-lx,hy-ly)<800.-1e-4||std::max(hx-lx,hy-ly)>2000.+1e-4)
   throw std::invalid_argument("rectangle dimensions outside600/800..2000m operating limits");
  const double margin=c.roi_margin_m,r=c.radius_m,gap=2*r;
  const double x0=lx+margin+r,x1=hx-margin-r;
  const int count=int(std::floor((hy-ly-2*margin)/gap+1e-8))+1;
  if(x1-x0<300||count<2||count>100)
   throw std::invalid_argument("rectangle too small for one U-turn per lane and speed-change straight");
  const double y0=(ly+hy-gap*(count-1))/2;
  best.spacing_m=gap;
  for(int reverse:{0,1})for(int initial:{0,1}){
   if((c.row_direction>=0&&reverse!=c.row_direction)||(c.lane_order>=0&&initial!=c.lane_order))continue;
   std::vector<RoutePoint> route;bool valid=true;
   for(int row=0;row<count;++row){
    const int direction=((row+initial)%2)?-1:1;
    double y=y0+(reverse?count-1-row:row)*gap;
    double start=direction>0?x0:x1,end=direction>0?x1:x0;
    auto p=rotate({start,y,0},angle);double h=wrap(angle+(direction>0?0:pi));
    if(row==0){try{append(route,curvature_connector(entry,{p.x,p.y,h},r,c.sample_m,&t,c.terrain_connector_weight,c.boundary_margin_m));}catch(...){valid=false;break;}}
    int n=std::max(1,int(std::ceil((x1-x0)/c.sample_m)));
    for(int j=0;j<=n;++j)route.push_back({rotate({start+(end-start)*j/n,y,0},angle),h,true,row});
    if(row+1<count){
     double vertical=reverse?-1.:1.,cy=y+vertical*r;
     int nturn=std::max(8,int(std::ceil(pi*r/c.sample_m)));
     for(int j=1;j<=nturn;++j){double a=pi*j/nturn;
      auto q=rotate({end+direction*r*std::sin(a),cy-vertical*r*std::cos(a),0},angle);
      double yaw=wrap(angle+std::atan2(vertical*std::sin(a),direction*std::cos(a)));
      route.push_back({q,yaw,false,-1});
     }
    }
   }
   for(auto &p:route){auto z=t.height(p.world.x,p.world.y);
    if(!z||!t.height(p.world.x-c.boundary_margin_m,p.world.y-c.boundary_margin_m)||!t.height(p.world.x+c.boundary_margin_m,p.world.y+c.boundary_margin_m)){valid=false;break;}p.world.z=*z+c.agl_m;}
   double d=length(route);if(valid&&!route.empty()&&d<best.distance_m){best.route=std::move(route);best.distance_m=d;}
  }
  if(best.route.empty())throw std::runtime_error("no terrain-bounded rectangle entry");
  if(evaluate_coverage)recompute_coverage(t,poly,c,best);
  return best;
 }
 std::vector<double> angles{0,pi/2};for(size_t i=0;i<poly.size();++i){auto a=poly[i],b=poly[(i+1)%poly.size()];angles.push_back(std::atan2(b.y-a.y,b.x-a.x));}
 if(std::isfinite(c.scan_angle_rad))angles={c.scan_angle_rad};
 for(double angle:angles)for(bool reverse:{false,true})for(bool interleave:{false,true}) {
  if((c.row_direction>=0&&reverse!=bool(c.row_direction))||(c.lane_order>=0&&interleave!=bool(c.lane_order)))continue;
  std::vector<Point3> rotated;double lo=INFINITY,hi=-INFINITY;
  for(auto p:poly){p=rotate(p,-angle);rotated.push_back(p);lo=std::min(lo,p.y);hi=std::max(hi,p.y);}
  int count=std::max(1,int(std::ceil((hi-lo)/spacing-1e-9)));if(count>2000)throw std::invalid_argument("too many lanes");
  double gap=(hi-lo)/count;
  std::vector<int> rows;const int stride=interleave?std::max(1,int(std::ceil(2*c.radius_m/gap))):1;
  for(int offset=0;offset<std::min(stride,count);++offset)for(int j=offset;j<count;j+=stride)rows.push_back(j);
  std::vector<RoutePoint> route;PathPose prev=entry;bool valid=true;int lane=0;
  for(int row=0;row<count&&valid;++row){double y=lo+gap*((reverse?count-1-rows[row]:rows[row])+.5);std::vector<double> xs;
   for(size_t i=0;i<rotated.size();++i){auto a=rotated[i],b=rotated[(i+1)%rotated.size()];if((a.y<=y&&b.y>y)||(b.y<=y&&a.y>y))xs.push_back(a.x+(y-a.y)*(b.x-a.x)/(b.y-a.y));}
   std::sort(xs.begin(),xs.end());if(xs.size()%2){valid=false;break;}
   bool backward=row%2;for(size_t k=0;k<xs.size();k+=2){size_t ix=backward?xs.size()-2-k:k;double x1=xs[ix],x2=xs[ix+1];if(backward)std::swap(x1,x2);
    const double near_offset=std::max(0.,.5*(left->x+right->x));
    x1+=(backward?1.:-1.)*(near_offset+c.sample_m);
    auto p=rotate({x1,y,0},angle),q=rotate({x2,y,0},angle);double heading=wrap(angle+(backward?pi:0));
    try {append(route,curvature_connector(prev,{p.x,p.y,heading},c.radius_m,c.sample_m,&t,c.terrain_connector_weight,c.boundary_margin_m));}catch(...){valid=false;break;}
    int n=std::max(1,int(std::ceil(dist(p,q)/c.sample_m)));for(int i=0;i<=n;++i)route.push_back({{p.x+(q.x-p.x)*i/n,p.y+(q.y-p.y)*i/n,0},heading,true,lane});
    ++lane;prev={q.x,q.y,heading};
   }
  }
  for(auto &p:route){auto h=t.height(p.world.x,p.world.y);if(!h||!t.height(p.world.x-c.boundary_margin_m,p.world.y-c.boundary_margin_m)||!t.height(p.world.x+c.boundary_margin_m,p.world.y+c.boundary_margin_m)){valid=false;break;}p.world.z=*h+c.agl_m;}
  double d=length(route);if(valid&&!route.empty()&&d<best.distance_m){best.distance_m=d;best.route=std::move(route);}
 }
 if(best.route.empty())throw std::runtime_error("no route fits known terrain including turns");
 if(evaluate_coverage)recompute_coverage(t,poly,c,best);
 return best;
}
void recompute_coverage(const TerrainGrid&t,const std::vector<Point3>&poly,const CoverageConfig&c,CoveragePlan&best){
 // Discrete coverage grid with terrain-ray projected polygons. Turns are not
 // scan coverage. Image receipt, occlusion inside footprints and sub-cell holes
 // remain separate from this geometric boundary projection estimate.
 double xmin=INFINITY,xmax=-INFINITY,ymin=INFINITY,ymax=-INFINITY;
 for(auto p:poly){xmin=std::min(xmin,p.x);xmax=std::max(xmax,p.x);ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);}
 best.coverage_cell_m=std::max(2.,std::min(best.spacing_m/4,c.sample_m));std::vector<Point3> cells;
 for(double y=ymin+best.coverage_cell_m/2;y<ymax;y+=best.coverage_cell_m)for(double x=xmin+best.coverage_cell_m/2;x<xmax;x+=best.coverage_cell_m)if(inside({x,y,0},poly))cells.push_back({x,y,*t.height(x,y)});
 std::vector<bool> covered(cells.size(),false);
 for(size_t k=0;k<best.route.size();++k){const auto&p=best.route[k];if(!p.scan)continue;
  double roll=0;
  if(c.contour_scan&&k+1<best.route.size()&&best.route[k+1].scan&&best.route[k+1].lane==p.lane){
   double ds=dist(p.world,best.route[k+1].world);
   if(ds>1e-6)roll=-std::atan(c.airspeed_mps*c.airspeed_mps*wrap(best.route[k+1].heading-p.heading)/(9.81*ds));
  }
  const auto camera=camera_world_pose(c.camera,p.world,roll,0,pi/2-p.heading);
  for(size_t i=0;i<cells.size();++i)if(!covered[i]){
   Point3 d{cells[i].x-camera.position.x,cells[i].y-camera.position.y,cells[i].z-camera.position.z};
   auto dot=[](Point3 a,Point3 b){return a.x*b.x+a.y*b.y+a.z*b.z;};
   double depth=dot(d,camera.forward),range=std::sqrt(dot(d,d));
   if(depth<=0||range>2500||std::abs(dot(d,camera.right))>depth*std::tan(c.hfov_rad/2)||
      std::abs(dot(d,camera.down))>depth*std::tan(c.vfov_rad/2))continue;
   auto first=t.intersect(camera.position,d,range+.01);
   if(first&&std::sqrt(std::pow(first->x-cells[i].x,2)+std::pow(first->y-cells[i].y,2)+std::pow(first->z-cells[i].z,2))<.05)covered[i]=true;
  }
 }

 best.uncovered_samples.clear();
 for(size_t i=0;i<cells.size();++i)if(!covered[i])best.uncovered_samples.push_back(cells[i]);
 best.coverage_fraction=cells.empty()?0:1.-double(best.uncovered_samples.size())/cells.size();
}
PathGuidance route_guidance(const std::vector<RoutePoint>&r,Point3 p,Point3 v,size_t segment,double lookahead){
 if(r.size()<2||segment>=r.size()-1||!std::isfinite(lookahead)||lookahead<=0||!std::isfinite(p.x+p.y+v.x+v.y)||std::hypot(v.x,v.y)<.1)throw std::invalid_argument("guidance state unavailable");
 // Old recorded routes can still end in repeated samples. Recover the last
 // meaningful horizontal segment without discarding a vertical-only maneuver.
 size_t end=r.size()-1;
 while(end>0 && dist(r[end-1].world,r[end].world)<=1e-4){
  if(std::abs(r[end-1].world.z-r[end].world.z)>1e-4)
   throw std::invalid_argument("vertical-only terminal FW segment");
  --end;
 }
 if(end==0)throw std::invalid_argument("route has no horizontal segment");
 segment=std::min(segment,end-1);
 // Advance only after crossing the segment end plane in its direction. Avoid
 // nearest-point jumps to an adjacent scan lane at close spacing.
 while(segment+1<end){
  auto a=r[segment].world,b=r[segment+1].world;double dx=b.x-a.x,dy=b.y-a.y;
  if(dx*dx+dy*dy<1e-10){++segment;continue;}
  const double cross=std::abs((p.x-a.x)*dy-(p.y-a.y)*dx)/std::hypot(dx,dy);
  if(cross<=lookahead*.5&&(p.x-b.x)*dx+(p.y-b.y)*dy>=0&&v.x*dx+v.y*dy>0)++segment;else break;
 }
 auto a=r[segment].world,b=r[segment+1].world;double dx=b.x-a.x,dy=b.y-a.y,l2=dx*dx+dy*dy;
 double u=l2>0?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/l2,0.,1.):1.;
 Point3 q{a.x+u*dx,a.y+u*dy,0};double left=lookahead;size_t i=segment+1;
 while(i<=end){double d=dist(q,r[i].world);if(d>=left){q.x+=(r[i].world.x-q.x)*left/d;q.y+=(r[i].world.y-q.y)*left/d;break;}left-=d;q=r[i].world;++i;}
 // Keep a finite forward lookahead at the final waypoint. Chasing the point
 // itself drives L1 distance to zero and can reverse bank before the crossing.
 // Completion still uses the real endpoint, not this steering extension.
 if(i>end && left>0){
  const auto &tail=r[end].world,&before=r[end-1].world;
  const double d=dist(tail,before);
  q.x+=left*(tail.x-before.x)/d;q.y+=left*(tail.y-before.y)/d;
 }
 double actual=dist(p,q);double eta=wrap(std::atan2(q.x-p.x,q.y-p.y)-std::atan2(v.x,v.y)); // NED clockwise
 double remaining=(1-u)*std::sqrt(l2);for(size_t j=segment+2;j<=end;++j)remaining+=dist(r[j-1].world,r[j].world);
 const double cross=l2>0?std::abs((p.x-a.x)*dy-(p.y-a.y)*dx)/std::sqrt(l2):dist(p,b);
 bool complete=cross<=lookahead*.5&&segment+1==end&&(p.x-b.x)*dx+(p.y-b.y)*dy>=0&&v.x*dx+v.y*dy>0&&dist(p,b)<lookahead;
 return {std::max(actual,1.),eta,segment,remaining,complete};
}
}
