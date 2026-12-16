#include "vtol_mission/terrain.hpp"
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
namespace vtol_mission {
namespace {
constexpr double pi=3.14159265358979323846, a=6378137., e2=6.6943799901413165e-3;
bool finite(Point3 p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z);}
Point3 add(Point3 p,Point3 q){return {p.x+q.x,p.y+q.y,p.z+q.z};}
Point3 mul(Point3 p,double v){return {p.x*v,p.y*v,p.z*v};}
double dot(Point3 p,Point3 q){return p.x*q.x+p.y*q.y+p.z*q.z;}
Point3 ecef(double lat,double lon,double h){
 if(!std::isfinite(lat)||!std::isfinite(lon)||!std::isfinite(h)||std::abs(lat)>90||std::abs(lon)>180)
  throw std::invalid_argument("invalid WGS84 coordinate");
 double l=lat*pi/180,o=lon*pi/180,n=a/std::sqrt(1-e2*std::sin(l)*std::sin(l));
 return {(n+h)*std::cos(l)*std::cos(o),(n+h)*std::cos(l)*std::sin(o),(n*(1-e2)+h)*std::sin(l)};
}
}
GeographicFrame::GeographicFrame(double lat,double lon,double h,Point3 origin):
 ecef_(ecef(lat,lon,h)),origin_(origin),sl_(std::sin(lat*pi/180)),cl_(std::cos(lat*pi/180)),
 so_(std::sin(lon*pi/180)),co_(std::cos(lon*pi/180)) {
 if(!finite(origin))throw std::invalid_argument("NED origin required");
}
Point3 GeographicFrame::geodetic_to_world(double lat,double lon,double h) const {
 auto p=add(ecef(lat,lon,h),mul(ecef_,-1));
 return {-so_*p.x+co_*p.y,-sl_*co_*p.x-sl_*so_*p.y+cl_*p.z,cl_*co_*p.x+cl_*so_*p.y+sl_*p.z};
}
Point3 GeographicFrame::world_to_geodetic(Point3 w) const {
 if(!finite(w))throw std::invalid_argument("nonfinite World position");
 auto p=add(ecef_,{-so_*w.x-sl_*co_*w.y+cl_*co_*w.z,co_*w.x-sl_*so_*w.y+cl_*so_*w.z,cl_*w.y+sl_*w.z});
 double r=std::hypot(p.x,p.y),lat=std::atan2(p.z,r*(1-e2));
 for(int i=0;i<15;++i){double n=a/std::sqrt(1-e2*std::sin(lat)*std::sin(lat));lat=std::atan2(p.z+e2*n*std::sin(lat),r);}
 double n=a/std::sqrt(1-e2*std::sin(lat)*std::sin(lat));
 double h=r*std::cos(lat)+p.z*std::sin(lat)-n*(1-e2*std::sin(lat)*std::sin(lat));
 return {lat*180/pi,std::atan2(p.y,p.x)*180/pi,h};
}
Point3 GeographicFrame::ned_to_world(Point3 p) const {return {origin_.x+p.y,origin_.y+p.x,origin_.z-p.z};}
Point3 GeographicFrame::world_to_ned(Point3 p) const {return {p.y-origin_.y,p.x-origin_.x,origin_.z-p.z};}
TerrainGrid::TerrainGrid(size_t nx,size_t ny,double xmin,double ymin,double dx,double dy,std::vector<double> z):
 nx_(nx),ny_(ny),xmin_(xmin),ymin_(ymin),dx_(dx),dy_(dy),z_(std::move(z)) {
 if(nx<2||ny<2||nx>100000||ny>100000||z_.size()!=nx*ny||!std::isfinite(xmin)||!std::isfinite(ymin)||
    !std::isfinite(dx)||!std::isfinite(dy)||dx<=0||dy<=0||
    !std::all_of(z_.begin(),z_.end(),[](double v){return std::isfinite(v);}))
  throw std::invalid_argument("invalid terrain grid");
}
TerrainGrid TerrainGrid::load_export(const std::string &dir) {
 boost::property_tree::ptree m;boost::property_tree::read_json(dir+"/metadata.json",m);
 std::vector<double> dims,ext;
 for(auto &v:m.get_child("image_size"))dims.push_back(v.second.get_value<double>());
 for(auto &v:m.get_child("nominal_xy_extent_m"))ext.push_back(v.second.get_value<double>());
 if(dims.size()!=2||ext.size()!=4||dims[0]<2||dims[1]<2||dims[0]>10000||dims[1]>10000||
    std::floor(dims[0])!=dims[0]||std::floor(dims[1])!=dims[1])throw std::runtime_error("unsupported terrain metadata");
 size_t nx=dims[0],ny=dims[1];std::ifstream f(dir+"/height_world_z.float32",std::ios::binary|std::ios::ate);
 if(!f||f.tellg()!=std::streamoff(nx*ny*4))throw std::runtime_error("terrain binary length mismatch");
 f.seekg(0);std::vector<unsigned char> bytes(nx*ny*4);f.read(reinterpret_cast<char*>(bytes.data()),bytes.size());
 if(!f)throw std::runtime_error("terrain read failed");
 std::vector<double> z(nx*ny);
 for(size_t y=0;y<ny;++y)for(size_t x=0;x<nx;++x){
  size_t i=(y*nx+x)*4;uint32_t bits=uint32_t(bytes[i])|(uint32_t(bytes[i+1])<<8)|(uint32_t(bytes[i+2])<<16)|(uint32_t(bytes[i+3])<<24);
  float v;std::memcpy(&v,&bits,4);z[(ny-1-y)*nx+x]=v;
 }
 return {nx,ny,ext[0],ext[2],(ext[1]-ext[0])/(nx-1),(ext[3]-ext[2])/(ny-1),std::move(z)};
}
std::optional<double> TerrainGrid::height(double x,double y) const {
 double u=(x-xmin_)/dx_,v=(y-ymin_)/dy_;
 // Only absorb sub-micrometre WGS84 roundtrip error at the exact grid edge.
 if(!std::isfinite(u)||!std::isfinite(v)||u < -1e-6/dx_||v < -1e-6/dy_||u>nx_-1+1e-6/dx_||v>ny_-1+1e-6/dy_)return {};
 u=std::clamp(u,0.,double(nx_-1));v=std::clamp(v,0.,double(ny_-1));
 size_t i=std::min(size_t(u),nx_-2),j=std::min(size_t(v),ny_-2);double fx=u-i,fy=v-j;
 return (1-fy)*((1-fx)*z_[j*nx_+i]+fx*z_[j*nx_+i+1])+fy*((1-fx)*z_[(j+1)*nx_+i]+fx*z_[(j+1)*nx_+i+1]);
}
double TerrainGrid::spacing()const{return std::min(dx_,dy_);}
std::optional<Point3> TerrainGrid::intersect(Point3 p,Point3 d,double range) const {
 if(!finite(p)||!finite(d)||!std::isfinite(range)||range<=0||range>100000)return {};
 double norm=std::sqrt(dot(d,d));if(norm<1e-12)return {};d=mul(d,1/norm);
 auto ground=height(p.x,p.y);if(!ground||p.z<=*ground)return {};
 double step=std::min(1.,spacing()/8),lo=0;
 for(double t=std::min(step,range);;t=std::min(t+step,range)) {
  auto q=add(p,mul(d,t));auto h=height(q.x,q.y);if(!h)return {};
  if(q.z<=*h){double hi=t;for(int i=0;i<32;++i){double mid=(lo+hi)/2;auto c=add(p,mul(d,mid));auto z=height(c.x,c.y);if(!z)return {};if(c.z>*z)lo=mid;else hi=mid;}return add(p,mul(d,(lo+hi)/2));}
  if(t>=range)break;
  lo=t;
 }
 return {};
}
CameraPose camera_world_pose(const CameraPose &mount,Point3 position,double roll,double pitch,double yaw){
 if(!std::isfinite(position.x+position.y+position.z+roll+pitch+yaw))throw std::invalid_argument("nonfinite camera body pose");
 const double sr=std::sin(roll),cr=std::cos(roll),sp=std::sin(pitch),cp=std::cos(pitch),sy=std::sin(yaw),cy=std::cos(yaw);
 auto rotate=[&](Point3 q){
  const double x=q.x,y=-q.y,z=-q.z; // configured FLU -> body FRD
  const double north=cp*cy*x+(sr*sp*cy-cr*sy)*y+(cr*sp*cy+sr*sy)*z;
  const double east=cp*sy*x+(sr*sp*sy+cr*cy)*y+(cr*sp*sy-sr*cy)*z;
  const double down=-sp*x+sr*cp*y+cr*cp*z;
  return Point3{east,north,-down};
 };
 auto offset=rotate(mount.position);
 return {{position.x+offset.x,position.y+offset.y,position.z+offset.z},rotate(mount.forward),rotate(mount.right),rotate(mount.down)};
}
std::optional<std::vector<Point3>> terrain_footprint(const TerrainGrid &t,const CameraPose &c,double hf,double vf,double range,int samples){
 if(!std::isfinite(hf)||!std::isfinite(vf)||hf<=0||vf<=0||hf>=pi||vf>=pi||samples<1||samples>128)return {};
 for(auto v:{c.forward,c.right,c.down})if(!finite(v)||std::abs(dot(v,v)-1)>1e-6)return {};
 if(std::abs(dot(c.forward,c.right))+std::abs(dot(c.forward,c.down))+std::abs(dot(c.right,c.down))>1e-6)return {};
 std::vector<Point3> result;
 std::array<std::array<double,2>,4> corners{{{-1,-1},{1,-1},{1,1},{-1,1}}};
 for(size_t i=0;i<4;++i)for(int k=0;k<samples;++k){double u=double(k)/samples;auto b=corners[(i+1)%4];auto a=corners[i];
  auto ray=add(c.forward,add(mul(c.right,((1-u)*a[0]+u*b[0])*std::tan(hf/2)),mul(c.down,((1-u)*a[1]+u*b[1])*std::tan(vf/2))));
  auto p=t.intersect(c.position,ray,range);if(!p)return {};result.push_back(*p);
 }
 return result;
}
CameraPose observed_rgb_camera_mount(double yaw,double pitch,double roll){
 if(!std::isfinite(yaw+pitch+roll))throw std::invalid_argument("invalid gimbal joints");
 auto rotate=[&](Point3 p){
  Point3 r{p.x,std::cos(roll)*p.y-std::sin(roll)*p.z,std::sin(roll)*p.y+std::cos(roll)*p.z};
  Point3 q{std::cos(pitch)*r.x+std::sin(pitch)*r.z,r.y,-std::sin(pitch)*r.x+std::cos(pitch)*r.z};
  return Point3{std::cos(yaw)*q.x-std::sin(yaw)*q.y,std::sin(yaw)*q.x+std::cos(yaw)*q.y,q.z};
 };
 return {add(Point3{0,0,-.2},rotate({0,0,.1})),rotate({1,0,0}),rotate({0,-1,0}),rotate({0,0,-1})};
}
std::vector<std::vector<Point3>> terrain_footprint_outline(const TerrainGrid &t,const CameraPose &c,double hf,double vf,double range,int n){
 std::vector<std::vector<Point3>> edges;
 if(n<2||n>32||!std::isfinite(hf+vf+range)||hf<=0||vf<=0||hf>=pi||vf>=pi||range<=0)return edges;
 for(auto v:{c.forward,c.right,c.down})if(!finite(v)||std::abs(dot(v,v)-1)>1e-6)return edges;
 if(std::abs(dot(c.forward,c.right))+std::abs(dot(c.forward,c.down))+std::abs(dot(c.right,c.down))>1e-6)return edges;
 std::vector<std::optional<Point3>> hits((n+1)*(n+1));
 auto idx=[&](int x,int y){return y*(n+1)+x;};
 for(int y=0;y<=n;++y)for(int x=0;x<=n;++x){
  auto ray=add(c.forward,add(mul(c.right,(2.*x/n-1)*std::tan(hf/2)),mul(c.down,(2.*y/n-1)*std::tan(vf/2))));
  hits[idx(x,y)]=t.intersect(c.position,ray,range);
 }
 auto valid=[&](int x,int y){return x>=0&&y>=0&&x<n&&y<n&&hits[idx(x,y)]&&hits[idx(x+1,y)]&&hits[idx(x+1,y+1)]&&hits[idx(x,y+1)];};
 auto edge=[&](int x,int y,int xx,int yy){edges.push_back({*hits[idx(x,y)],*hits[idx(xx,yy)]});};
 for(int y=0;y<n;++y)for(int x=0;x<n;++x)if(valid(x,y)){
  if(!valid(x,y-1))edge(x,y,x+1,y);
  if(!valid(x+1,y))edge(x+1,y,x+1,y+1);
  if(!valid(x,y+1))edge(x+1,y+1,x,y+1);
  if(!valid(x-1,y))edge(x,y+1,x,y);
 }
 return edges;
}
std::optional<double> terrain_altitude_target(const TerrainGrid &t,const GeographicFrame &f,const std::vector<Point3> &path,double agl){
 if(path.empty()||!std::isfinite(agl)||agl<=0)return {};
 double z=-INFINITY;
 for(auto p:path){auto h=t.height(p.x,p.y);if(!h)return {};z=std::max(z,*h+agl);}
 return -f.world_to_ned({path[0].x,path[0].y,z}).z;
}
}
