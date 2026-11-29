// Offline-only target sequencing: retain requested unsafe goals for diagnostics.
// The existing MPC hard gates decide every executable analytic cubic.
#include "experimental_bspline_provider.h"
#include "target_sequence_config.h"
#include "safe_stop.h"
#include "nearest_safe_stop.h"
#include <microi_mpc/runtime/microi_mpc_runtime.h>
#include <microi_mpc/reference/mir_p2p.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <mora/common/logger_helper.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace microi_mpc;
using Json = nlohmann::json;
namespace fs = std::filesystem;
namespace
{
    using Clock=std::chrono::steady_clock;
    bool inline_original_geometry=false;
    std::size_t original_query_count=0,online_model_query_count=0;
    struct SavedProfile
    {
        std::string filename;
        std::vector<reference::MirFrame> frames;
        std::vector<double> clearances;
        bool parking=false;
    };
    struct SavedCommand {double time_s;std::size_t target_index;reference::MirFrame frame;};
    struct DeferredEvidence {std::vector<SavedProfile> profiles;std::vector<SavedCommand> commands;};
    volatile std::sig_atomic_t cancelled = 0;
    void cancel(int) { cancelled = 1; }
    void require(bool value, const std::string& message)
    { if (!value) throw std::runtime_error(message); }
    template<class T> T checked(Result<T> r)
    { require(bool(r), r.message); return std::move(r.value); }
    void checked(Result<void> r) { require(bool(r), r.message); }
    Json read(const fs::path& path)
    { std::ifstream f(path); require(f.good(), "cannot read " + path.string()); return Json::parse(f); }
    JointPosition joint(const Json& v)
    {
        require(v.is_array() && v.size() == 6, "expected six joint values [rad]");
        JointPosition q{};
        for(int j=0;j<6;++j)
        { require(v[j].is_number() && std::isfinite(v[j].get<double>()), "nonfinite joint"); q[j]=v[j]; }
        return q;
    }
    Json six(const JointPosition& q) { return std::vector<double>(q.begin(), q.begin()+6); }
    double norm(const JointPosition& q) { return jointMaxAbsDiff(q, {}); }
    Json finite(double x) { return std::isfinite(x) ? Json(x) : Json(nullptr); }
    Json state(MicroiMPC& c)
    { return {{"q",six(c.estimator().commandPosition())},{"v",six(c.estimator().commandVelocity())},
              {"a",six(c.estimator().commandAcceleration())}}; }
    mora::Vector3 tcp(collision::CollisionQuery& query, const JointPosition& q)
    {
        mora::JointArray joints(6); for(int j=0;j<6;++j) joints[j]=q[j];
        const auto& robot=query.scene().robot;
        return (robot->GetUserFrame()*robot->ComputeFK(joints)).translation();
    }
    struct Geometry
    {
        double model=INFINITY, environment=INFINITY, self=INFINITY;
        Json json() const
        { return {{"model_h_m",finite(model)},{"original_environment_h_m",finite(environment)},
                  {"original_self_h_m",finite(self)}}; }
    };
    Geometry originalGeometry(collision::CollisionQuery& auditor,const JointPosition& q)
    {
        ++original_query_count;
        Geometry g;
        std::vector<collision::ContactRow> rows;checked(auditor.query(q,rows,false));
        require(!auditor.coverageTruncated(),"original geometry query truncated");
        for(const auto& row:rows)
            if(row.is_self_collision)g.self=std::min(g.self,row.h);
            else g.environment=std::min(g.environment,row.h);
        return g;
    }
    Geometry geometry(experiment::BsplineProvider& provider, collision::CollisionQuery& auditor,
                      const JointPosition& q)
    {
        std::vector<cbf::CbfRow> model_rows;
        ++online_model_query_count;
        Geometry g;g.model=checked(provider.queryClearance(auditor,q,model_rows));
        if(inline_original_geometry)
        {const auto original=originalGeometry(auditor,q);g.environment=original.environment;g.self=original.self;}
        return g;
    }
    bool safe(const Geometry& g, double tolerance)
    { return std::isfinite(g.model) && g.model>=-tolerance &&
             g.environment>=-tolerance && g.self>=-tolerance; }

    void writeProfile(const fs::path& path, const std::vector<reference::MirFrame>& frames,
                      const std::vector<double>& clearances)
    {
        std::ofstream file(path);file<<std::setprecision(17)<<"time_s";
        for(const auto* key:{"q","v","a","j"})for(int j=1;j<=6;++j)file<<','<<key<<j;
        file<<",checked_clearance_h_m\n";
        for(std::size_t k=0;k<frames.size();++k)
        {
            const auto& f=frames[k];file<<f.time_s;
            for(const auto* values:{&f.position,&f.velocity,&f.acceleration,&f.jerk})
                for(int j=0;j<6;++j)file<<','<<(*values)[j];
            file<<',';if(k<clearances.size())file<<clearances[k];file<<'\n';
        }
        file.close();require(file.good(),"cannot save MIR profile "+path.string());
    }

    void run(const Json& request, const fs::path& directory, Json& report,DeferredEvidence& evidence)
    {
        require(request.value("robot_transport",std::string("disabled"))=="disabled" &&
                !request.contains("controller_ip") && !request.contains("tcp_port"),
                "dangerous-goal experiment is offline-only; robot transport is forbidden");
        constexpr double dt=.016;
        const auto start=joint(request.at("start"));
        const auto& targets=request.at("targets");
        require(targets.is_array() && !targets.empty(), "empty target sequence");
        const auto unsafe_policy=request.value("unsafe_goal_policy",std::string("direct"));
        require(unsafe_policy=="nearest_safe_point" || unsafe_policy=="direct","unknown unsafe-goal policy");
        const bool nearest_enabled=unsafe_policy=="nearest_safe_point";
        require(request.value("self_backend",std::string("shua"))=="shua" &&
                request.value("environment_query_mode",std::string("pure_bspline"))=="pure_bspline",
                "online geometry requires SHUA self and pure B-spline environment queries");
        const auto original_policy=request.value("original_geometry_policy",std::string("deferred"));
        require(original_policy=="deferred" || original_policy=="inline","unknown original geometry policy");
        inline_original_geometry=original_policy=="inline";
        const auto update_policy=request.value("stop_update_policy",std::string("once"));
        require(update_policy=="once" || update_policy=="each_cycle","unknown stop update policy");
        MicroiMPC controller;checked(controller.loadRobotModel(request.at("arm_urdf")));
        auto limits=controller.model().jointLimit();
        for(int j=0;j<6;++j)limits.velocity_max[j]*=.5;
        controller.model().setJointLimit(limits);
        auto config=experiment::targetSequenceConfig(request);
        require(config.mpc.horizon==32 && config.collision.safe_distance_m==.030 &&
                config.cbf.prediction.environment_clearance_reduction_m==0 &&
                config.reference_strategy==reference::ReferenceStrategy::kMir,
                "experiment requires N32, MIR direct and uniform 30 mm clearance");
        checked(controller.configure(config));
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        checked(controller.loadScene(request.at("scene_dir"),options));
        auto provider=std::make_shared<experiment::BsplineProvider>(request);
        checked(controller.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        collision::CollisionQuery auditor;
        checked(auditor.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"),0,options)),config.collision));
        const double tolerance=config.cbf.prediction.tolerance_m;
        experiment::NearestStopConfig stop_config;
        stop_config.geometry_tolerance_m=tolerance;
        stop_config.endpoint_reserve_m=request.value("nearest_stop_reserve_m",.0005);
        require(std::isfinite(stop_config.endpoint_reserve_m) && stop_config.endpoint_reserve_m>0 &&
                stop_config.endpoint_reserve_m<=.005,"nearest stop reserve must lie in (0, 5 mm]");
        std::vector<bool> endpoint_safe;
        report["endpoint_geometry"]=Json::array();
        for(const auto& target:targets)
        {
            const auto goal=joint(target.at("position"));
            for(int j=0;j<6;++j)require(goal[j]>=limits.position_min[j] && goal[j]<=limits.position_max[j],
                                        "goal outside joint position limits");
            const auto g=geometry(*provider,auditor,goal);
            endpoint_safe.push_back(safe(g,tolerance));
            auto entry=g.json();entry["name"]=target.at("name");entry["position"]=six(goal);
            const auto p=tcp(auditor,goal);entry["tcp_m"]={p.x(),p.y(),p.z()};
            report["endpoint_geometry"].push_back(entry);
            const auto mode=target.value("acceptance_mode",std::string("reach"));
            require(mode=="reach" || mode=="safe_stop","unknown target acceptance mode");
            const bool dangerous=mode=="safe_stop";
            if(dangerous)
                require(g.model<-tolerance && (!inline_original_geometry || g.environment<-tolerance),
                        "declared dangerous target must violate the selected online geometry");
            else require(safe(g,tolerance), "ordinary target violates clearance");
        }
        if(request.value("inspect_only",false)) {report["passed"]=true;return;}
        require(safe(geometry(*provider,auditor,start),tolerance), "initial state violates clearance");
        controller.reset(start);
        if(request.contains("diagnostic_start_state"))
        {
            const auto& s=request.at("diagnostic_start_state");
            controller.estimator().setCommandState(joint(s.at("q")),joint(s.at("v")),joint(s.at("a")));
        }
        const bool defer_warmup=nearest_enabled && !endpoint_safe.front();
        if(!defer_warmup)
        {
            checked(controller.updateTarget(joint(targets.front().at("position"))));
            for(int i=0;i<2;++i)checked(controller.prepareStep());
        }
        const int maximum=request.value("maximum_cycles_per_target",1250);
        const int minimum_approach_cycles=request.value("minimum_response_cycles",30);
        const int near_dwell=request.value("safe_stop_dwell_cycles",20);
        const double drift=request.value("safe_stop_drift_rad",.0001);
        const double v_tolerance=request.value("settle_velocity_rad_s",.0002);
        const double a_tolerance=request.value("settle_acceleration_rad_s2",.001);
        const double position_tolerance=request.value("settle_position_rad",.0001);
        const int exact_dwell=request.value("settle_cycles",5);
        require(maximum>0 && near_dwell>=20 && minimum_approach_cycles>=near_dwell &&
                drift>0 && drift<=.0001 &&
                v_tolerance>0 && v_tolerance<=.0002 && a_tolerance>0 && a_tolerance<=.001 &&
                position_tolerance>0 && position_tolerance<=.0001 && exact_dwell>=5,
                "invalid settling configuration");
        report.update({{"segments",Json::array()},{"trace",Json::array()},
            {"configuration",{{"horizon",32},{"prediction_horizon_s",.512},{"control_period_s",dt},
                {"motion_limit_scales",{{"velocity",.5},{"acceleration",1.},{"jerk",1.}}},
                {"environment_clearance_m",.030},{"self_clearance_m",.001},
                {"prediction_samples_per_segment",config.cbf.prediction.segment_samples},
                {"realtime_deadline_enforced",false},
                {"timing_scope","prepareStep wall time excludes dense 1 ms audit and commit; functional offline test"},
                {"goal_error_is_diagnostic_only",true},{"tcp_distance_is_diagnostic_only",true},
                {"safe_stop_dwell_cycles",near_dwell},{"minimum_response_cycles",minimum_approach_cycles},
                {"safe_stop_velocity_rad_s",v_tolerance},{"safe_stop_acceleration_rad_s2",a_tolerance},
                {"jerk_has_only_physical_limit",true},{"safe_stop_drift_rad",drift},
                {"unsafe_goal_policy",unsafe_policy},{"nearest_stop_reserve_m",stop_config.endpoint_reserve_m},
                {"original_geometry_policy",original_policy},{"online_geometry","spheres/B-spline + SHUA"},
                {"near_stationary_cost_tolerance",config.cbf.prediction.near_stationary_cost_tolerance}}}});
        report["configuration"]["hpipm_inset_tolerance_fraction"]=config.mpc.hpipm_inset_tolerance_fraction;
        report["stop_updates"]=Json::array();
        report["cycle_attempts"]=Json::array();
        report["stop_update_policy"]=request.value("stop_update_policy",std::string("once"));
        report["simulation_clock_scope"]="16ms command propagation; no wall-time pacing, transport or deadline";
        std::size_t samples=0;double minimum_model=INFINITY,minimum_environment=INFINITY,minimum_self=INFINITY;
        for(std::size_t index=0;index<targets.size();++index)
        {
            const auto& target=targets[index];const auto goal=joint(target.at("position"));
            const bool dangerous=target.value("acceptance_mode",std::string("reach"))=="safe_stop";
            const auto goal_tcp=tcp(auditor,goal);const auto initial=state(controller);
            auto execution_goal=goal;
            Json nearest{{"enabled",false},{"reason",endpoint_safe[index]?"safe endpoint bypass":"direct comparison policy"}};
            double cycle_selection_ms=0;
            const bool each_cycle=request.value("stop_update_policy",std::string("once"))=="each_cycle";
            auto reselect_stop=[&](int selection_cycle)
            {
                const auto begin=std::chrono::steady_clock::now();
                const auto selection_state=state(controller);
                    reference::MirFrame seed;
                    seed.position=controller.estimator().commandPosition();
                    seed.velocity=controller.estimator().commandVelocity();
                    seed.acceleration=controller.estimator().commandAcceleration();
                    reference::MirPlanOptions mir;mir.dt=stop_config.sample_period_s;mir.speed_scale=1.;mir.hold_seconds=0.;
                    mir.start_velocity=seed.velocity;mir.start_acceleration=seed.acceleration;
                    auto selected=experiment::selectNearestSafeStop(seed,goal,limits,stop_config,
                        [&](const JointPosition& point){return reference::mirPlanStates({seed.position,point},limits,mir);},
                        [&](const JointPosition& point)
                        {
                            require(!cancelled,"nearest stop cancelled");
                            const auto g=geometry(*provider,auditor,point);
                            return std::min({g.model,g.environment,g.self});
                        });
                    execution_goal=selected.position;
                    const std::string raw_file="nearest_stop_"+std::to_string(index+1)+"_update_"+std::to_string(selection_cycle)+"_raw.csv";
                    const std::string stop_file="nearest_stop_"+std::to_string(index+1)+"_update_"+std::to_string(selection_cycle)+"_parking.csv";
                    const auto endpoint=geometry(*provider,auditor,execution_goal);
                    nearest={{"enabled",true},{"position_rad",six(execution_goal)},{"initial_state",selection_state},
                        {"selected_raw_index",selected.selected_index},
                        {"selected_raw_time_s",selected.raw_profile[selected.selected_index].time_s},
                        {"first_blocked_raw_index",selected.first_blocked_index},
                        {"first_blocked_raw_time_s",selected.raw_profile[selected.first_blocked_index].time_s},
                        {"first_blocked_raw_h_m",selected.raw_prefix_clearances.back()},
                        {"raw_samples",selected.raw_profile.size()},{"raw_prefix_queries",selected.raw_prefix_clearances.size()},
                        {"candidates_tested",selected.candidates_tested},{"rejected_candidates",selected.rejected_candidates},
                        {"parking_samples",selected.stop_profile.size()},
                        {"parking_duration_s",selected.stop_profile.back().time_s},
                        {"parking_minimum_h_m",*std::min_element(selected.stop_clearances.begin(),selected.stop_clearances.end())},
                        {"parking_terminal_velocity",six(selected.stop_profile.back().velocity)},
                        {"parking_terminal_acceleration",six(selected.stop_profile.back().acceleration)},
                        {"endpoint_geometry",endpoint.json()},{"endpoint_reserve_m",stop_config.endpoint_reserve_m},
                        {"raw_profile_csv",raw_file},{"parking_profile_csv",stop_file},
                        {"frozen_for_target",!each_cycle},{"sampling_period_s",.001},
                        {"scope","MIR parking reference checked on 1 ms grid; actual MPC cubics checked before every commit"}};
                    nearest["preparation_ms"]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
                    evidence.profiles.push_back({raw_file,std::move(selected.raw_profile),std::move(selected.raw_prefix_clearances),false});
                    evidence.profiles.push_back({stop_file,std::move(selected.stop_profile),std::move(selected.stop_clearances),true});
                    nearest["preparation_ms"]=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();

                cycle_selection_ms=nearest.at("preparation_ms");
                nearest["update_cycle"]=selection_cycle;
                Json event{{"target_index",index},{"target_cycle",selection_cycle},
                    {"global_cycle",report["trace"].size()},{"requested_goal",six(goal)},
                    {"selection",nearest},{"state_unchanged",state(controller)==selection_state}};
                require(event.at("state_unchanged"),"reselection modified command state");
                report["stop_updates"].push_back(event);
            };
            if(nearest_enabled && !endpoint_safe[index])
            {
                const auto selection_attempt_started=Clock::now();
                try {reselect_stop(0);}
                catch(const std::exception& error)
                {
                    report["failure"]=error.what();
                    report["failed_reselection"]={{"target_index",index},{"cycle",0},{"state",state(controller)},
                        {"message",error.what()},{"committed_state_unchanged",state(controller)==initial}};
                    report["cycle_attempts"].push_back({{"target_index",index},{"cycle",0},{"committed",false},
                        {"phase","selection"},{"full_online_ms",std::chrono::duration<double,std::milli>(Clock::now()-selection_attempt_started).count()}});
                    break;
                }
            }
            checked(controller.updateTarget(execution_goal));
            if(index==0 && defer_warmup)
            {for(int i=0;i<2;++i)checked(controller.prepareStep());checked(controller.updateTarget(execution_goal));}
            std::deque<JointPosition> history;int settled=0;bool accepted=false;
            experiment::SafeStopAcceptance stop(minimum_approach_cycles,near_dwell,drift,v_tolerance,a_tolerance,tolerance);
            Json segment{{"index",index},{"name",target.at("name")},{"goal",six(goal)},
                {"acceptance_mode",dangerous?"safe_stop":"reach"},{"initial_state",initial},
                {"execution_goal_rad",six(execution_goal)},{"nearest_safe_stop",nearest},
                {"start_cycle",report["trace"].size()},{"accepted",false}};
            std::cout<<"Target "<<index+1<<'/'<<targets.size()<<' '<<target.at("name")<<std::endl;
            for(int cycle=0;cycle<maximum && !cancelled;++cycle)
            {
                const auto online_started=Clock::now();
                if(cycle>0)cycle_selection_ms=0;
                if(cycle>0 && each_cycle && nearest_enabled && !endpoint_safe[index])
                {
                    const auto prior=state(controller);
                    try {reselect_stop(cycle);checked(controller.updateTarget(execution_goal));}
                    catch(const std::exception& error)
                    {
                        report["failure"]=error.what();
                        report["failed_reselection"]={{"target_index",index},{"cycle",cycle},{"state",state(controller)},
                            {"message",error.what()},{"committed_state_unchanged",state(controller)==prior}};
                        report["cycle_attempts"].push_back({{"target_index",index},{"cycle",cycle},{"committed",false},
                            {"phase","selection"},{"full_online_ms",std::chrono::duration<double,std::milli>(Clock::now()-online_started).count()}});
                        break;
                    }
                }
                const auto q0=controller.estimator().commandPosition(),v0=controller.estimator().commandVelocity(),
                           a0=controller.estimator().commandAcceleration();
                const auto begin=std::chrono::steady_clock::now();
                const auto step=controller.prepareStep();
                const double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
                if(!step)
                {
                    require(controller.estimator().commandPosition()==q0 && controller.estimator().commandVelocity()==v0 &&
                            controller.estimator().commandAcceleration()==a0,"failed proposal changed command");
                    report["failure"]=step.message;report["failed_attempt"]={{"target_index",index},{"cycle",cycle},
                        {"elapsed_ms",elapsed},{"state",state(controller)},{"committed_state_unchanged",true}};
                    report["cycle_attempts"].push_back({{"target_index",index},{"cycle",cycle},{"committed",false},
                        {"phase","MPC"},{"full_online_ms",std::chrono::duration<double,std::milli>(Clock::now()-online_started).count()+
                         (cycle==0?cycle_selection_ms:0.)}});break;
                }
                const auto& out=step.value;const auto analytic=safety::checkCubicSegment(limits,q0,v0,a0,out.jerk,dt);
                require(controller.goal()==execution_goal,"execution goal changed during target");
                require(analytic.valid,"analytic command bounds: "+analytic.message());
                Geometry end_geometry;
                experiment::SafeStopObservation observation;
                observation.minimum_model_h=observation.minimum_original_environment_h=observation.minimum_original_self_h=INFINITY;
                // Validate before committing; no physically impossible zeroing of
                // velocity/acceleration is used to produce a stop certificate.
                std::vector<std::pair<reference::MirFrame,Geometry>> frames;
                for(int ms=1;ms<=16;++ms)
                {
                    const double t=ms*.001;reference::MirFrame f;f.position=q0;f.velocity=v0;f.acceleration=a0;f.jerk=out.jerk;
                    for(int j=0;j<6;++j)
                    {f.position[j]+=v0[j]*t+a0[j]*t*t/2+out.jerk[j]*t*t*t/6;
                     f.velocity[j]+=a0[j]*t+out.jerk[j]*t*t/2;f.acceleration[j]+=out.jerk[j]*t;}
                    const auto g=geometry(*provider,auditor,f.position);
                    if(!safe(g,tolerance))
                    {
                        report["failed_dense_sample"]={{"target_index",index},{"cycle",cycle},{"offset_ms",ms},
                            {"q",six(f.position)},{"geometry",g.json()},{"state_before",state(controller)},
                            {"candidate_jerk",six(out.jerk)},{"committed_state_unchanged",true}};
                        throw std::runtime_error("dense first-segment geometry rejected before commit");
                    }
                    observation.maximum_velocity=std::max(observation.maximum_velocity,norm(f.velocity));
                    observation.maximum_acceleration=std::max(observation.maximum_acceleration,norm(f.acceleration));
                    observation.maximum_jerk=std::max(observation.maximum_jerk,norm(f.jerk));
                    observation.minimum_model_h=std::min(observation.minimum_model_h,g.model);
                    observation.minimum_original_environment_h=std::min(observation.minimum_original_environment_h,g.environment);
                    observation.minimum_original_self_h=std::min(observation.minimum_original_self_h,g.self);
                    frames.emplace_back(f,g);end_geometry=g;
                }
                checked(controller.commitStep(out));
                const auto q=controller.estimator().commandPosition(),v=controller.estimator().commandVelocity(),
                           a=controller.estimator().commandAcceleration();
                const double error=jointMaxAbsDiff(q,goal);
                history.push_back(q);if(history.size()>static_cast<std::size_t>(near_dwell))history.pop_front();
                double maximum_drift=0;
                for(const auto& point:history)maximum_drift=std::max(maximum_drift,jointMaxAbsDiff(point,q));
                observation.position_drift=maximum_drift;
                observation.complete_dense_audit=true;
                observation.physical_limits_verified=analytic.valid;
                const bool safe_stopped=stop.observe(observation);
                if(dangerous)settled=stop.stableCycles();
                else settled=norm(v)<=v_tolerance && norm(a)<=a_tolerance && error<=position_tolerance ? settled+1 : 0;
                const double online_ms=std::chrono::duration<double,std::milli>(Clock::now()-online_started).count()+
                    (cycle==0 ? cycle_selection_ms : 0.);
                report["cycle_attempts"].push_back({{"target_index",index},{"cycle",cycle},{"committed",true},
                    {"selection_ms",cycle_selection_ms},{"reference_mpc_ms",elapsed},{"full_online_ms",online_ms}});
                const double tcp_error=(tcp(auditor,q)-goal_tcp).norm();
                report["trace"].push_back({{"target_index",index},{"cycle",report["trace"].size()},
                    {"elapsed_ms",elapsed},{"q",six(q)},{"v",six(v)},{"a",six(a)},{"jerk",six(out.jerk)},
                    {"goal_error_rad",error},{"tcp_goal_error_m",tcp_error},{"position_drift_rad",maximum_drift},
                    {"executed_maximum_velocity_rad_s",observation.maximum_velocity},
                    {"executed_maximum_acceleration_rad_s2",observation.maximum_acceleration},
                    {"executed_maximum_jerk_rad_s3",observation.maximum_jerk},
                    {"physical_limits_verified",analytic.valid},
                    {"executed_minimum_model_h_m",observation.minimum_model_h},
                    {"geometry",end_geometry.json()},{"settled_cycles",settled},
                    {"geometry_iterations",out.geometry_iterations},{"nonlinear_restorations",out.nonlinear_restorations}});
                report["trace"].back()["inset_bound_violation_qva"]=out.inset_bound_violation;
                report["trace"].back()["execution_goal_unchanged"]=true;
                report["trace"].back()["full_online_ms"]=online_ms;
                report["trace"].back()["validation_commit_ms"]=online_ms-cycle_selection_ms-elapsed;
                report["trace"].back()["execution_goal_rad"]=six(execution_goal);
                report["trace"].back()["reselection_ms"]=cycle_selection_ms;
                report["trace"].back()["selection_plus_prepare_ms"]=cycle_selection_ms+elapsed;

                for(const auto& item:frames)
                {
                    ++samples;evidence.commands.push_back({samples*.001,index,item.first});
                    minimum_model=std::min(minimum_model,item.second.model);
                    minimum_environment=std::min(minimum_environment,item.second.environment);
                    minimum_self=std::min(minimum_self,item.second.self);
                }
                if(cycle%50==0)std::cout<<"  cycle "<<cycle<<" error "<<error<<" v "<<norm(v)<<" a "<<norm(a)
                    <<" h "<<end_geometry.model<<std::endl;
                if(dangerous ? safe_stopped : settled>=exact_dwell) {accepted=true;break;}
            }
            segment.update({{"end_cycle",report["trace"].size()},{"accepted",accepted},{"final_state",state(controller)},
                {"goal_error_rad",jointMaxAbsDiff(controller.estimator().commandPosition(),goal)},
                {"tcp_goal_error_m",(tcp(auditor,controller.estimator().commandPosition())-goal_tcp).norm()},
                {"execution_goal_error_rad",jointMaxAbsDiff(controller.estimator().commandPosition(),execution_goal)},
                {"settled_cycles",settled}});
            report["segments"].push_back(segment);
            if(!accepted){if(!report.contains("failure"))report["failure"]=cancelled?"cancelled":"target did not settle";break;}
            std::cout<<"  accepted safe stop"<<std::endl;
        }
        report["passed"]=report["segments"].size()==targets.size() &&
            std::all_of(report["segments"].begin(),report["segments"].end(),[](const auto& s){return s.at("accepted").template get<bool>();});
        report["cycles"]=report["trace"].size();report["final_state"]=state(controller);
        report["dense_audit"]={{"samples",samples},{"sample_period_s",.001},{"before_commit",true},
            {"minimum_model_h_m",finite(minimum_model)},{"minimum_original_environment_h_m",finite(minimum_environment)},
            {"minimum_original_self_h_m",finite(minimum_self)},
            {"original_before_commit",inline_original_geometry},
            {"scope",inline_original_geometry?"dual model sampled checks before commit":"sphere/field + SHUA sampled checks before commit; original geometry deferred"}};
        report["original_geometry_queries_during_online"]=original_query_count;
        report["model_queries_during_online"]=online_model_query_count;
        report["online_timing_scope"]="selection + MIR/MPC + analytic limits + 16 model samples + commit/settling; excludes warmup, FK diagnostics, JSON/CSV and original audits; first cycle includes target preparation";
    }

    void finalize(const Json& request,const fs::path& directory,Json& report,const DeferredEvidence& evidence)
    {
        if(report.contains("trace"))report["cycles"]=report["trace"].size();
        report["online_passed"]=report.value("passed",false);
        report["original_geometry_queries_during_online"]=original_query_count;
        const auto io_started=Clock::now();
        std::ofstream csv(directory/"actual_1ms.csv");csv<<std::setprecision(17)<<"time_s,target_index";
        for(const auto* key:{"q","v","a","j"})for(int j=1;j<=6;++j)csv<<','<<key<<j;csv<<'\n';
        for(const auto& command:evidence.commands)
        {
            csv<<command.time_s<<','<<command.target_index;
            const auto& f=command.frame;
            for(const auto* values:{&f.position,&f.velocity,&f.acceleration,&f.jerk})
                for(int j=0;j<6;++j)csv<<','<<(*values)[j];
            csv<<'\n';
        }
        csv.close();require(csv.good(),"cannot save deferred command evidence");
        for(const auto& profile:evidence.profiles)
            writeProfile(directory/profile.filename,profile.frames,profile.clearances);
        std::ofstream updates(directory/"stop_updates.jsonl");
        if(report.contains("stop_updates"))for(const auto& update:report.at("stop_updates"))updates<<update.dump()<<'\n';
        updates.close();require(updates.good(),"cannot save deferred stop updates");
        report["evidence_io_ms"]=std::chrono::duration<double,std::milli>(Clock::now()-io_started).count();
        if(!report.contains("endpoint_geometry"))return;
        std::cout<<"Online work finished; original-proxy audit after evidence storage, command samples "
                 <<evidence.commands.size()<<std::endl;

        // Original convex distances are evaluated only after all online work.
        // A separate MORA scene keeps this audit out of online kinematic caches.
        const auto started=Clock::now();const auto before=original_query_count;
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        collision::CollisionQuery auditor;
        const auto config=experiment::targetSequenceConfig(request);
        checked(auditor.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"),0,options)),config.collision));
        double environment=INFINITY,self=INFINITY,parking_environment=INFINITY,parking_self=INFINITY;
        bool passed=true;
        Json first_failure;
        const auto inspect=[&](const JointPosition& q,const std::string& where,double& min_env,double& min_self)
        {
            const auto g=originalGeometry(auditor,q);
            min_env=std::min(min_env,g.environment);min_self=std::min(min_self,g.self);
            if(g.environment < -config.cbf.prediction.tolerance_m || g.self < -config.cbf.prediction.tolerance_m)
            {passed=false;if(first_failure.is_null())first_failure={{"where",where},{"q",six(q)},{"geometry",g.json()}};}
            return g;
        };
        std::size_t parking_samples=0;
        for(std::size_t index=0;index<report["endpoint_geometry"].size();++index)
        {
            auto& endpoint=report["endpoint_geometry"][index];
            const auto g=originalGeometry(auditor,joint(endpoint.at("position")));
            endpoint["original_environment_h_m"]=finite(g.environment);endpoint["original_self_h_m"]=finite(g.self);
            endpoint["original_checked_after_online"]=true;
            if(request["targets"][index].value("acceptance_mode",std::string("reach"))=="reach" &&
               (g.environment < -config.cbf.prediction.tolerance_m || g.self < -config.cbf.prediction.tolerance_m))passed=false;
        }
        std::ofstream original(directory/"original_command_audit.csv");original<<std::setprecision(17)<<"time_s,target_index,environment_h_m,self_h_m\n";
        for(const auto& command:evidence.commands)
        {
            const auto g=inspect(command.frame.position,"command "+std::to_string(command.time_s),environment,self);
            original<<command.time_s<<','<<command.target_index<<',';
            if(std::isfinite(g.environment))original<<g.environment;original<<',';
            if(std::isfinite(g.self))original<<g.self;original<<'\n';
        }
        original.close();require(original.good(),"cannot save original command audit");
        std::ofstream parking(directory/"original_parking_audit.csv");parking<<std::setprecision(17)<<"profile,time_s,environment_h_m,self_h_m\n";
        for(const auto& profile:evidence.profiles)if(profile.parking)
            for(const auto& frame:profile.frames)
            {
                ++parking_samples;
                const auto g=inspect(frame.position,profile.filename+" at "+std::to_string(frame.time_s),parking_environment,parking_self);
                parking<<profile.filename<<','<<frame.time_s<<',';
                if(std::isfinite(g.environment))parking<<g.environment;parking<<',';
                if(std::isfinite(g.self))parking<<g.self;parking<<'\n';
            }
        parking.close();require(parking.good(),"cannot save original parking audit");
        report["original_geometry_audit"]={{"performed",true},{"complete",true},{"passed",passed},
            {"after_online",true},{"sample_period_s",.001},{"command_samples",evidence.commands.size()},
            {"parking_samples",parking_samples},{"queries",original_query_count-before},
            {"minimum_environment_h_m",finite(environment)},{"minimum_self_h_m",finite(self)},
            {"minimum_parking_environment_h_m",finite(parking_environment)},{"minimum_parking_self_h_m",finite(parking_self)},
            {"first_failure",first_failure},
            {"elapsed_ms",std::chrono::duration<double,std::milli>(Clock::now()-started).count()},
            {"scope","original convex-proxy audit after simulation; no online veto, continuous collision or hardware certificate"}};
        if(report.contains("dense_audit"))
        {
            report["dense_audit"]["minimum_original_environment_h_m"]=finite(environment);
            report["dense_audit"]["minimum_original_self_h_m"]=finite(self);
        }
        report["passed"]=report.value("online_passed",false) && passed;
    }
}
int main(int argc,char** argv)
{
    std::signal(SIGINT,cancel);std::signal(SIGTERM,cancel);mora::SetLoggerLevel(mora::LogLevel::kSilence);
    if(argc!=3){std::cerr<<"usage: c12b_dangerous_goals REQUEST OUTPUT_DIRECTORY\n";return 2;}
    Json report{{"schema","microimpc.c12b-dangerous-goals-simulation.v1"},{"passed",false},{"robot_transport_opened",false}};
    DeferredEvidence evidence;Json request;
    try {request=read(argv[1]);run(request,fs::path(argv[2]),report,evidence);}
    catch(const std::exception& e){report["failure"]=e.what();}
    try {finalize(request,fs::path(argv[2]),report,evidence);}
    catch(const std::exception& e)
    {report["passed"]=false;report["original_geometry_audit"]={{"performed",false},{"complete",false},{"passed",false},{"error",e.what()}};}
    std::ofstream(fs::path(argv[2])/"result.json")<<report.dump(2)<<'\n';
    return report.at("passed").get<bool>()?0:1;
}
