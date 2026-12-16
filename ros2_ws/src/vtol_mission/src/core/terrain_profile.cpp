#include "vtol_mission/terrain.hpp"
#include <boost/property_tree/json_parser.hpp>
#include <openssl/evp.h>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <stdexcept>
#include <filesystem>
namespace vtol_mission {
namespace {
std::string hash(const std::string&path){
 std::ifstream f(path,std::ios::binary);if(!f)throw std::runtime_error("terrain asset missing: "+path);
 auto ctx=EVP_MD_CTX_new();if(!ctx)throw std::runtime_error("hash allocation failed");EVP_DigestInit_ex(ctx,EVP_sha256(),nullptr);
 char buf[65536];while(f){f.read(buf,sizeof(buf));EVP_DigestUpdate(ctx,buf,f.gcount());}unsigned char digest[32];unsigned int n;EVP_DigestFinal_ex(ctx,digest,&n);EVP_MD_CTX_free(ctx);
 std::ostringstream out;for(unsigned i=0;i<n;++i)out<<std::hex<<std::setw(2)<<std::setfill('0')<<int(digest[i]);return out.str();
}
}
TerrainProfile terrain_profile(const std::string&root,const std::string&name){
 if(name!="mountain"&&name!="rolling"&&name!="rolling_ridges"&&name!="mountain_demo"&&name!="alpine")throw std::invalid_argument("unknown terrain profile");
 boost::property_tree::ptree manifest;boost::property_tree::read_json(root+"/config/terrain_profiles.json",manifest);const auto&p=manifest.get_child(name);
 for(const auto&item:p.get_child("hashes")){auto path=std::filesystem::path(item.first);if(path.is_absolute()||item.first.find("..")!=std::string::npos)throw std::invalid_argument("invalid terrain asset path");if(hash(root+"/"+item.first)!=item.second.get_value<std::string>())throw std::runtime_error("World/Terrain asset hash mismatch: "+item.first);}
 return {root+"/"+p.get<std::string>("world"),root+"/"+p.get<std::string>("terrain_dir")};
}
void require_active_terrain(const std::string&root,const std::string&name){
 const auto profile=terrain_profile(root,name);
 boost::property_tree::ptree state;boost::property_tree::read_json(root+"/.runtime/processes.json",state);
 if(state.get<std::string>("terrain_profile","mountain")!=name)throw std::runtime_error("active World and Mission terrain profile mismatch");
 for(const auto&r:state.get_child("processes"))if(r.second.get<std::string>("name")=="gazebo"){
  auto pid=r.second.get<unsigned>("pid");std::ifstream f("/proc/"+std::to_string(pid)+"/cmdline",std::ios::binary);std::string cmd((std::istreambuf_iterator<char>(f)),{});for(char&c:cmd)if(c==0)c=' ';
  std::ifstream stat("/proc/"+std::to_string(pid)+"/stat");std::string line;std::getline(stat,line);auto end=line.rfind(')');if(end==std::string::npos)break;std::istringstream fields(line.substr(end+2));std::string token,start;for(int i=0;i<=19;++i){fields>>token;if(i==19)start=token;}
  if(cmd==r.second.get<std::string>("cmd")&&start==r.second.get<std::string>("start")&&cmd.find(std::filesystem::path(profile.world_file).filename().string())!=std::string::npos)return;
 }
 throw std::runtime_error("live launcher World identity unavailable; Mission not permitted");
}
}
