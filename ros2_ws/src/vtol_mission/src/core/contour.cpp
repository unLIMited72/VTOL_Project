#include "vtol_mission/coverage.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
namespace vtol_mission {
namespace {
double distance(Point3 a,Point3 b){return std::hypot(a.x-b.x,a.y-b.y);}
double wrap(double x){return std::atan2(std::sin(x),std::cos(x));}
bool inside(Point3 p,const std::vector<Point3>&v){bool yes=false;for(size_t i=0,j=v.size()-1;i<v.size();j=i++)if((v[i].y>p.y)!=(v[j].y>p.y)&&p.x<(v[j].x-v[i].x)*(p.y-v[i].y)/(v[j].y-v[i].y)+v[i].x)yes=!yes;return yes;}
using Key=std::pair<long long,long long>;
Key key(Point3 p){return {std::llround(p.x*100000),std::llround(p.y*100000)};}
}
CoveragePlan plan_contour_coverage(const TerrainGrid&t,const std::vector<Point3>&poly,const CoverageConfig&c,PathPose entry){
 if(poly.size()<3||!std::isfinite(c.contour_interval_m+c.contour_grid_m)||c.contour_interval_m<2||c.contour_interval_m>100||c.contour_grid_m<2||c.contour_grid_m>40)throw std::invalid_argument("invalid contour discretization");
 double xmin=INFINITY,xmax=-INFINITY,ymin=INFINITY,ymax=-INFINITY,zmin=INFINITY,zmax=-INFINITY;
 for(auto p:poly){xmin=std::min(xmin,p.x);xmax=std::max(xmax,p.x);ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);}
 const int nx=std::ceil((xmax-xmin)/c.contour_grid_m),ny=std::ceil((ymax-ymin)/c.contour_grid_m);
 if(nx<1||ny<1||nx*ny>1000000)throw std::invalid_argument("contour grid too large or empty");
 std::vector<Point3> grid;
 for(int j=0;j<=ny;++j)for(int i=0;i<=nx;++i){Point3 p{xmin+(xmax-xmin)*i/nx,ymin+(ymax-ymin)*j/ny,0};auto z=t.height(p.x,p.y);if(!z)throw std::invalid_argument("contour terrain unavailable");p.z=*z;grid.push_back(p);if(inside(p,poly)){zmin=std::min(zmin,*z);zmax=std::max(zmax,*z);}}
 std::vector<std::vector<Point3>> lanes;
 // Marching triangles gives unambiguous connected level sets, including saddles.
 // Polygon clipping is done after resampling. Flat regions are reported by the
 // common uncovered-cell union, never silently assumed covered by an isoline.
 for(double level=std::floor(zmin/c.contour_interval_m)*c.contour_interval_m+c.contour_interval_m*.5;level<=zmax;level+=c.contour_interval_m){
  std::vector<Point3> nodes;std::vector<std::vector<int>> adj;std::map<Key,int> ids;
  auto id=[&](Point3 p){auto k=key(p);auto it=ids.find(k);if(it!=ids.end())return it->second;int n=nodes.size();ids[k]=n;nodes.push_back(p);adj.emplace_back();return n;};
  auto triangle=[&](Point3 a,Point3 b,Point3 d){Point3 v[]{a,b,d};std::vector<Point3> hits;for(int e=0;e<3;++e){auto p=v[e],q=v[(e+1)%3];if((p.z<=level&&q.z>level)||(q.z<=level&&p.z>level)){double u=(level-p.z)/(q.z-p.z);hits.push_back({p.x+u*(q.x-p.x),p.y+u*(q.y-p.y),level});}}if(hits.size()==2){int x=id(hits[0]),y=id(hits[1]);if(x!=y){adj[x].push_back(y);adj[y].push_back(x);}}};
  for(int j=0;j<ny;++j)for(int i=0;i<nx;++i){int k=j*(nx+1)+i;auto a=grid[k],b=grid[k+1],d=grid[k+nx+1],e=grid[k+nx+2];triangle(a,b,e);triangle(a,e,d);}
  std::vector<bool> used(nodes.size());
  std::vector<int> starts;for(size_t i=0;i<nodes.size();++i)if(adj[i].size()==1)starts.push_back(i);for(size_t i=0;i<nodes.size();++i)starts.push_back(i);
  for(int start:starts){if(used[start])continue;std::vector<Point3> raw;int cur=start;while(cur>=0&&!used[cur]){used[cur]=true;raw.push_back(nodes[cur]);int next=-1;for(int v:adj[cur])if(!used[v]){next=v;break;}cur=next;}
   if(raw.size()<3)continue;
   // Uniform arclength samples, followed by local smoothing; clearance is later
   // recomputed from actual terrain, not from the extracted contour elevation.
   std::vector<Point3> q{raw.front()};double carry=0;
   for(size_t i=1;i<raw.size();++i){auto a=raw[i-1],b=raw[i];double ds=distance(a,b);if(ds<1e-9)continue;double x=c.sample_m-carry;for(;x<=ds;x+=c.sample_m){double u=x/ds;q.push_back({a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),level});}carry=ds-(x-c.sample_m);}
   for(int pass=0;pass<20;++pass){auto old=q;for(size_t i=1;i+1<q.size();++i){q[i].x=(old[i-1].x+2*old[i].x+old[i+1].x)/4;q[i].y=(old[i-1].y+2*old[i].y+old[i+1].y)/4;}}
   std::vector<Point3> run;
   auto flush=[&](){double len=0;for(size_t i=1;i<run.size();++i)len+=distance(run[i-1],run[i]);if(run.size()>=3&&len>=50)lanes.push_back(run);run.clear();};
   for(size_t i=0;i<q.size();++i){bool ok=inside(q[i],poly)&&t.height(q[i].x-c.boundary_margin_m-c.radius_m,q[i].y-c.boundary_margin_m-c.radius_m)&&t.height(q[i].x+c.boundary_margin_m+c.radius_m,q[i].y+c.boundary_margin_m+c.radius_m);if(i>0&&i+1<q.size()){double a=distance(q[i-1],q[i]),b=distance(q[i],q[i+1]);double h1=std::atan2(q[i].y-q[i-1].y,q[i].x-q[i-1].x),h2=std::atan2(q[i+1].y-q[i].y,q[i+1].x-q[i].x);ok=ok&&a>1e-5&&b>1e-5&&std::abs(wrap(h2-h1))<=std::min(a,b)/c.radius_m*.95;}
    if(!ok){flush();continue;}run.push_back(q[i]);}
   flush();
  }
 }
 if(lanes.empty())throw std::runtime_error("no contour fragments satisfy turn radius; uncovered terrain requires another scan family");
 // Visit height bands monotonically, selecting a directed terrain-cost connector
 // for each fragment. Full mission profile still validates climb/descent/RTB.
 std::sort(lanes.begin(),lanes.end(),[](const auto&a,const auto&b){return a.front().z<b.front().z;});
 if(c.row_direction==1)std::reverse(lanes.begin(),lanes.end());
 // A small set of intermediate valley candidates complements the four CSC
 // families. Every leg retains the exact radius and heightmap bounds check.
 auto connect=[&](PathPose from,PathPose to){
  std::vector<RoutePoint> best;double best_cost=INFINITY;
  auto consider=[&](std::vector<RoutePoint> path){
   double len=0,peak=std::min(*t.height(from.x,from.y),*t.height(to.x,to.y));
   for(size_t i=0;i<path.size();++i){auto h=t.height(path[i].world.x,path[i].world.y);if(!h)return;peak=std::max(peak,*h);if(i)len+=distance(path[i-1].world,path[i].world);}
   double cost=len+c.terrain_connector_weight*(peak-std::min(*t.height(from.x,from.y),*t.height(to.x,to.y)));
   if(cost<best_cost){best_cost=cost;best=std::move(path);}
  };
  try{consider(curvature_connector(from,to,c.radius_m,c.sample_m,&t,c.terrain_connector_weight,c.boundary_margin_m));}catch(const std::runtime_error&){}
  if(c.terrain_connector_weight>0){
   const double mx=(from.x+to.x)/2,my=(from.y+to.y)/2;
   for(double angle:{0.,1.5707963267948966,3.141592653589793,4.71238898038469}){
    PathPose via{mx+3*c.radius_m*std::cos(angle),my+3*c.radius_m*std::sin(angle),0};
    if(!t.height(via.x,via.y))continue;
    via.heading=std::atan2(to.y-from.y,to.x-from.x);
    try{auto a=curvature_connector(from,via,c.radius_m,c.sample_m,&t,c.terrain_connector_weight,c.boundary_margin_m);auto b=curvature_connector(via,to,c.radius_m,c.sample_m,&t,c.terrain_connector_weight,c.boundary_margin_m);a.insert(a.end(),b.begin(),b.end());consider(std::move(a));}catch(const std::runtime_error&){}
   }
  }
  if(best.empty())throw std::runtime_error("no terrain contour connector");
  return best;
 };
 CoveragePlan out;PathPose prev=entry;int lane=0;
 for(auto q:lanes){std::vector<RoutePoint> connector;bool reverse=false;double best=INFINITY;
  for(bool rev:{false,true}){auto a=rev?q.back():q.front(),b=rev?q[q.size()-2]:q[1];double h=std::atan2(b.y-a.y,b.x-a.x);try{auto path=connect(prev,{a.x,a.y,h});double len=0;for(size_t i=1;i<path.size();++i)len+=distance(path[i-1].world,path[i].world);double peak=std::min(*t.height(prev.x,prev.y),*t.height(a.x,a.y));for(const auto &v:path)peak=std::max(peak,*t.height(v.world.x,v.world.y));double score=len+c.terrain_connector_weight*(peak-std::min(*t.height(prev.x,prev.y),*t.height(a.x,a.y)));if(score<best){best=score;connector=std::move(path);reverse=rev;}}catch(const std::runtime_error&){} }
  if(connector.empty())continue;
  if(reverse)std::reverse(q.begin(),q.end());
  out.route.insert(out.route.end(),connector.begin(),connector.end());
  for(size_t i=0;i<q.size();++i){auto a=i+1<q.size()?q[i]:q[i-1],b=i+1<q.size()?q[i+1]:q[i];double h=std::atan2(b.y-a.y,b.x-a.x);out.route.push_back({q[i],h,true,lane});}
  auto last=out.route.back();prev={last.world.x,last.world.y,last.heading};++lane;
 }
 if(out.route.empty())throw std::runtime_error("contour connectors leave known terrain");
 for(auto&p:out.route)p.world.z=*t.height(p.world.x,p.world.y)+c.agl_m;
 normalize_route(out.route);for(size_t i=1;i<out.route.size();++i)out.distance_m+=distance(out.route[i-1].world,out.route[i].world);
 return out;
}
}
