// Offline original convex-proxy queries of every emitted analytic 1 ms state.
#include "target_sequence_config.h"
#include <microi_mpc/collision/collision_query.h>
#include <microi_mpc/collision/scene_loader.h>
#include <mora/common/logger_helper.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <limits>
#include <chrono>
using namespace microi_mpc;
using Json=nlohmann::json;
Json read(const char* p){std::ifstream f(p);Json j;f>>j;return j;}
JointPosition joint(const Json& a){JointPosition q{};if(a.size()!=6)throw std::runtime_error("six axes required");for(int j=0;j<6;++j)q[j]=a[j];return q;}
int main(int argc,char** argv){
 if(argc!=4)return 2;
 Json report={{"passed",false},{"transport","none"},{"sample_period_s",.001},
  {"scope","original virtual convex-proxy audit after simulation; no continuous collision or physical geometry certificate"}};
 try{
  mora::SetLoggerLevel(mora::LogLevel::kSilence);
  const auto request=read(argv[1]),result=read(argv[2]);
  if(result.at("tcp_connection_attempted")!=false)throw std::runtime_error("requires offline recording");
  collision::SceneLoaderOptions options;options.load_flange_tools=false;
  auto scene=collision::SceneLoader::load(request.at("scene_dir"),0,options);
  if(!scene)throw std::runtime_error(scene.message);
  auto config=experiment::targetSequenceConfig(request);
  collision::CollisionQuery query;
  auto loaded=query.initialize(std::move(scene.value),config.collision);if(!loaded)throw std::runtime_error(loaded.message);
  double min_env=INFINITY,min_self=INFINITY;std::size_t samples=0;Json first_failure=nullptr;
  auto q=joint(result.at("initial_state").at("q"));auto v=joint(result.at("initial_state").at("v"));
  auto a=joint(result.at("initial_state").at("a"));Json targets=Json::object();
  const auto began=std::chrono::steady_clock::now();
  for(const auto& step:result.at("trace")){
   const auto u=joint(step.at("jerk"));const int index=step.at("target_index");const auto key=std::to_string(index+1);
   if(!targets.contains(key))targets[key]={{"minimum_environment_h_m",nullptr},{"minimum_self_h_m",nullptr},{"samples",0}};
   for(int ms=1;ms<=16;++ms){
    auto pose=q;const double t=ms*.001;
    for(int j=0;j<6;++j)pose[j]+=v[j]*t+a[j]*t*t/2+u[j]*t*t*t/6;
    std::vector<collision::ContactRow> rows;auto found=query.query(pose,rows,false);
    if(!found || query.coverageTruncated())throw std::runtime_error("failed/truncated original query");
    double env=INFINITY,self=INFINITY;
    for(const auto& row:rows){if(row.is_self_collision)self=std::min(self,row.h);else env=std::min(env,row.h);}
    min_env=std::min(min_env,env);min_self=std::min(min_self,self);++samples;
    auto& entry=targets[key];entry["samples"]=entry["samples"].get<int>()+1;
    if(std::isfinite(env) && (entry["minimum_environment_h_m"].is_null() || env<entry["minimum_environment_h_m"].get<double>()))entry["minimum_environment_h_m"]=env;
    if(std::isfinite(self) && (entry["minimum_self_h_m"].is_null() || self<entry["minimum_self_h_m"].get<double>()))entry["minimum_self_h_m"]=self;
    if((env < -1e-5 || self < -1e-5) && first_failure.is_null())first_failure={{"sample",samples},{"target",index+1}};
   }
   q=joint(step.at("q"));v=joint(step.at("v"));a=joint(step.at("a"));
  }
  report.update({{"passed",first_failure.is_null() && samples>0},{"samples",samples},
   {"minimum_environment_h_m",std::isfinite(min_env)?Json(min_env):Json(nullptr)},
   {"minimum_self_h_m",std::isfinite(min_self)?Json(min_self):Json(nullptr)},
   {"first_failure",first_failure},{"targets",targets},
   {"environment_activation_m",.06},{"self_activation_m",.02},
   {"null_scope","no reported contact within activation distance"},
   {"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()}});
 }catch(const std::exception& e){report["error"]=e.what();}
 std::ofstream(argv[3])<<report.dump(2)<<'\n';std::cout<<report.dump()<<'\n';return report["passed"]==true?0:1;
}
