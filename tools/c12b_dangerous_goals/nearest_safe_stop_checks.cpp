#include "nearest_safe_stop.h"
#include <functional>
#include <iostream>

using namespace microi_mpc;
using namespace microi_mpc::experiment;
namespace
{
    void check(bool condition, const char* message)
    {if(!condition)throw std::runtime_error(message);}
    template<class Function> void rejects(Function function)
    {bool rejected=false;try{function();}catch(const std::exception&){rejected=true;}check(rejected,"invalid proposal accepted");}
    JointPosition point(double value){JointPosition q{};q[0]=value;return q;}
    using Profile=std::vector<reference::MirFrame>;
    Profile mockProfile(const reference::MirFrame& seed, const std::vector<double>& positions)
    {
        Profile frames;
        for(std::size_t i=0;i<positions.size();++i)
        {reference::MirFrame f;f.time_s=i*.001;f.position=point(positions[i]);frames.push_back(f);}
        frames.front()=seed;return frames;
    }
}
int main()
{
    try
    {
        robot_model::JointLimit limits;limits.dof=1;limits.position_min[0]=-1;limits.position_max[0]=1;
        limits.velocity_max[0]=100;limits.acceleration_max[0]=1000;limits.jerk_max[0]=1e6;
        reference::MirFrame seed;NearestStopConfig config;
        // Mock plans isolate search and rejection semantics. Actual MIR state
        // propagation and model geometry are checked in full integration runs.
        const auto raw=mockProfile(seed,{0,.01,.02,.03,.04});
        const auto clearance=[](const JointPosition& q){return q[0]==.02 || q[0]==.04 ? -.001 : .01;};
        auto planner=[&](const JointPosition& q)
        {return Result<Profile>::success(q[0]==.04 ? raw : mockProfile(seed,{0,q[0]}));};
        auto selected=selectNearestSafeStop(seed,point(.04),limits,config,planner,clearance);
        check(selected.first_blocked_index==2 && selected.selected_index==1,"crossed first blocked prefix into a later safe island");
        check(selected.candidates_tested==1 && selected.position[0]==.01,"did not select latest admissible prefix point");
        auto shallow_start=[](const JointPosition& q)
        {return q[0]==0 ? .0004 : q[0]==.02 || q[0]==.04 ? -.001 : .01;};
        selected=selectNearestSafeStop(seed,point(.04),limits,config,planner,shallow_start);
        check(selected.selected_index==1,"applied endpoint reserve to a hard-feasible initial state");
        auto detour=[&](const JointPosition& q)
        {return Result<Profile>::success(q[0]==.04 ? raw : q[0]==.01 ? mockProfile(seed,{0,.02,.01}) : mockProfile(seed,{0,0}));};
        selected=selectNearestSafeStop(seed,point(.04),limits,config,detour,clearance);
        check(selected.selected_index==0 && selected.candidates_tested==2,"safe endpoint hid an unsafe regenerated parking trajectory");
        rejects([&]{selectNearestSafeStop(seed,point(.04),limits,config,planner,
            [](const JointPosition&){return std::numeric_limits<double>::quiet_NaN();});});
        auto moving=seed;moving.velocity[0]=.1;moving.acceleration[0]=.2;
        const auto moving_raw=mockProfile(moving,{0,.01,.02,.03,.04});
        auto zeroed=[&](const JointPosition& q)
        {return Result<Profile>::success(q[0]==.04 ? moving_raw : mockProfile(seed,{0,q[0]}));};
        rejects([&]{selectNearestSafeStop(moving,point(.04),limits,config,zeroed,clearance);});
        auto broken=raw;broken.back().velocity[0]=.1;
        auto missing_rest=[&](const JointPosition&){return Result<Profile>::success(broken);};
        rejects([&]{selectNearestSafeStop(seed,point(.04),limits,config,missing_rest,clearance);});
        auto bounded=config;bounded.maximum_candidates=1;
        rejects([&]{selectNearestSafeStop(seed,point(.04),limits,bounded,detour,clearance);});
        std::cout<<"Nearest-stop checks passed: first prefix, replan rejection, unknown geometry, state preservation, terminal rest and bounded failure.\n";
        return 0;
    }
    catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
