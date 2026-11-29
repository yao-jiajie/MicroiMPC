// C12B command-open-loop cabinet driver. The approved QP20 runtime is linked
// unchanged. Python configures and postchecks; all timed work and wire I/O are C++.
#include "experimental_bspline_provider.h"
#include "target_sequence_config.h"
#include "caller_affinity.h"
#include "query_realtime.h"
#include "cpu_residency.h"
#include "damping_feedback_cost.h"
#include "merit_globalization.h"
#include "safe_stop.h"
#include "stream_observer.h"
#include <microi_mpc/runtime/realtime_loop.h>
#include <microi_mpc/transport/recording_transport.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <mora/common/logger_helper.h>
#include <openssl/evp.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <thread>
using namespace microi_mpc;
using Json=nlohmann::json;
namespace fs=std::filesystem;
#include "hardware_support.h"
using namespace native_helpers;
namespace microi_mpc::experiment {void setQp20CorrectionPolicy(bool,bool) noexcept;}
namespace
{
    using Clock=std::chrono::steady_clock;
    constexpr std::size_t kMaximumCycles=62000;
    constexpr int kControllerCacheLowerLimit=10;
    double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
    double norm(const JointPosition& q) {return jointMaxAbsDiff(q,{});}
    struct Cycle
    {
        std::uint32_t seq=0;std::size_t target=0;JointPosition q0{},v0{},a0{},jerk{},q{},v{},a{};
        double solve_ms=0,work_ms=0,ack_ms=0,cycle_ms=0,budget_ms=0,prediction_h=0,drift=0;
        int geometry_iterations=0,stable=0;bool accepted=false,rows=false;
    };
    std::vector<transport::RealtimeCommand> packet(const JointPosition& q,const JointPosition& v,
        const JointPosition& a,const JointPosition& jerk,std::uint32_t seq,bool hold=false)
    {
        std::vector<transport::RealtimeCommand> result(16);
        for(int i=0;i<16;++i)
        {
            const double t=hold?0:(i+1)*.001;auto& p=result[i];p.position=q;p.velocity=v;p.acceleration=a;
            p.seq=seq;p.time_from_start_s=(seq*16.+i)*.001;
            p.trajectory_time_stamp=transport::secondsToTrajTime(0.);
            for(int j=0;j<6;++j)
            {p.position[j]+=v[j]*t+a[j]*t*t/2+jerk[j]*t*t*t/6;
             p.velocity[j]+=a[j]*t+jerk[j]*t*t/2;p.acceleration[j]+=jerk[j]*t;}
        }
        return result;
    }
    void run(const Json& request,const Json& session,bool validate,const fs::path& directory,Json& out)
    {
        require(session.at("schema")=="microimpc.c12b-dangerous-hardware.v1","unknown session");
        const std::string mode=session.at("transport");const bool tcp=mode!="recording",hardware=mode=="agilebot";
        require(mode=="recording" || mode=="mock" || hardware,"unknown transport");
        require(!session.contains("controller_fifo_packets"),"obsolete playback-packet to RPC mapping");
        const auto cache_value=session.value("controller_cache_frames",Json(kControllerCacheLowerLimit));
        require(cache_value.is_number_integer() && cache_value==kControllerCacheLowerLimit,
            "controller cache lower limit must be integer 10");
        const fs::path task_path=session.at("task_file");require(sha(task_path)==session.at("task_sha256"),"task changed");
        const auto task=read(task_path);const auto start=joint(task.at("start"));
        const int count=session.at("target_count");require(count==1 || count==17 || count==18 || count==27,"unsupported prefix");
        require(task.at("targets").size()==27 && request.at("targets")==task.at("targets") &&
            jointMaxAbsDiff(joint(request.at("start")),start)==0,"wrong target configuration");
        require(sha(session.at("approved_report_path").get<std::string>())==session.at("approved_report_sha256"),"approval report changed");
        const auto approved=read(session.at("approved_report_path").get<std::string>());
        require(approved.at("passed")==true && approved.at("audit_passed")==true &&
            approved.at("task").at("sha256")==session.at("task_sha256"),"offline evidence does not match targets");
        auto expected=read(session.at("approved_request_path").get<std::string>());
        require(sha(session.at("approved_request_path").get<std::string>())==session.at("approved_request_sha256") &&
            request==expected,"request differs from approved QP20 experiment");
        require(!request.contains("feedback_control") && request.at("max_solver_iterations")==20 &&
            request.at("dangerous_max_solver_iterations")==20 && request.at("segment_samples")==4 &&
            request.at("safe_distance_m")==.030 && request.at("field_shift_m")==.0001 &&
            request.at("unsafe_goal_policy")=="direct" && request.at("latency_primal_checkpoint")==8 &&
            request.at("latency_rows_hold")==4,"unsafe runtime configuration");
        auto controller=std::make_unique<MicroiMPC>();checked(controller->loadRobotModel(request.at("arm_urdf")));
        auto limits=controller->model().jointLimit();require(limits.dof==6,"expected C12B six-axis model");
        for(int j=0;j<6;++j)limits.velocity_max[j]*=.5;controller->model().setJointLimit(limits);
        auto config=experiment::targetSequenceConfig(request);
        const auto execution_cpus=experiment::requestedQueryCpus(request);
        config.mpc.hpipm_primal_check_after=8;config.mpc.hpipm_primal_check_interval=4;
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        auto provider=std::make_shared<experiment::BsplineProvider>(request);
        experiment::DampingFeedbackCost damping{0,20,100};experiment::DampingFeedbackCostScope cost_scope(damping);
        checked(controller->configure(config));checked(controller->loadScene(request.at("scene_dir"),options));
        checked(controller->setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        // Build the second cost workspace before entering cabinet trajectory mode.
        auto danger=std::make_unique<MicroiMPC>();checked(danger->loadRobotModel(request.at("arm_urdf")));
        danger->model().setJointLimit(limits);auto future=config;
        future.mpc.hpipm_primal_check_after=future.mpc.hpipm_primal_check_interval=0;
        future.cbf.prediction.near_stationary_cost_tolerance=.0002;
        {experiment::DampingFeedbackCostScope scope({.001,20,100});checked(danger->configure(future));
         checked(danger->loadScene(request.at("scene_dir"),options));
         checked(danger->setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));}
        for(const auto& target:task.at("targets"))
        {const auto q=joint(target.at("position"));for(int j=0;j<6;++j)
            require(q[j]>=limits.position_min[j] && q[j]<=limits.position_max[j],"goal outside physical bounds");}
        controller->reset(start);checked(controller->updateTarget(joint(task.at("targets").front().at("position"))));
        std::optional<experiment::CallerAffinity> affinity;
        for(int i=0;i<2;++i){checked(controller->prepareStep());if(i==0)affinity.emplace(request);}
        require(safety::checkAnalyticState(limits,start,{},{},{}).valid,"invalid initial rest command");
        out.update({{"prepared",true},{"group","open_loop"},{"feedback_control","disabled"},
            {"target_count",count},{"horizon",32},{"prediction_horizon_s",.512},{"native_qp_cap",20},
            {"control_period_s",.016},{"motion_limit_scales",{{"velocity",.5},{"acceleration",1},{"jerk",1}}},
            {"runtime_geometry","sphere/field + SHUA, complete 4N candidate checks"},
            {"original_geometry_audit",{{"performed",false},{"scope","separate offline command audit"}}},
            {"removed_online_checks",{"original MORA audit","duplicate endpoint queries","per-cycle objective diagnostics"}},
            {"segments",Json::array()},{"initial_command_rad",six(start)},
            {"cache_configuration",{{"requested_value",kControllerCacheLowerLimit},
                {"rpc_required",tcp},{"rpc_attempted",false},{"rpc_succeeded",false},
                {"parameter","trajectory_fifo/trajectory_control_fifo_lower_limit"},
                {"scope","cabinet lower limit; not playback packet capacity or occupancy telemetry"}}}});
        if(validate)return;
        const int mock_fifo=session.value("mock_fifo",3);
        require(!session.contains("mock_fifo") || mode=="mock","mock FIFO is loopback-only");
        require(mock_fifo==2 || mock_fifo==3 || mock_fifo==4 || mock_fifo==16 || mock_fifo==64,"invalid loopback FIFO");
        ClockedRecording recording(64);
        transport::AgilebotClientConfig cfg;cfg.controller_ip=session.value("controller_ip",std::string{});
        cfg.tcp_port=session.value("tcp_port",5604);cfg.ack_timeout_s=.020;cfg.use_rpc=tcp;cfg.rpc_port=session.value("rpc_port",5600);
        cfg.fifo_size=kControllerCacheLowerLimit; // independent of loopback FIFO capacity
        require(!hardware || (cfg.controller_ip=="10.27.1.2" && cfg.tcp_port==5604),"wrong cabinet address");
        require(mode!="mock" || cfg.controller_ip=="127.0.0.1","mock requires loopback");
        transport::AgilebotRealtimeClient client(cfg);
        c12b_test::StreamObserver observed(tcp?static_cast<transport::RealtimeTransport&>(client):recording,0,2,true);
        bool trajectory_entered=false;
        struct Cleanup
        {
            transport::AgilebotRealtimeClient& client;c12b_test::StreamObserver& observer;const fs::path& directory;bool& entered;
            ~Cleanup(){if(client.connected())try{if(entered){static_cast<void>(observer.sendStop());
                static_cast<void>(client.exitTrajectoryControl());}static_cast<void>(client.disconnect());}catch(...){}
                try{observer.write(directory);}catch(...){} }
        } cleanup{client,observed,directory,trajectory_entered};
        std::vector<Cycle> trace;trace.reserve(kMaximumCycles);
        std::vector<transport::RealtimeCommand> points;points.reserve(16);
        std::uint32_t seq=0;std::size_t target_index=0;int target_cycles=0,settled=0,row_countdown=0,overrun_run=0;
        bool complete=false;int maximum_overrun_run=0;std::deque<JointPosition> history;
        bool cycle_active=false,cycle_committed=false;const char* stage="startup";
        std::uint32_t cycle_seq=0;double cycle_budget=0;Clock::time_point cycle_begin{};
        JointPosition cycle_q{},cycle_v{},cycle_a{};
        experiment::SafeStopAcceptance stop(200,200,.0001,.0002,.001,1e-5);
        out["phase_transitions"]=Json::array();
        try
        {
            experiment::CpuResidency residency(true,execution_cpus,660,&cancelled);
            experiment::QueryRealtimeSchedule schedule(request,6,mode);
            // No asset loading or solver initialization after this freshness check.
            if(hardware)freshCommand(session,start);
            if(tcp)
            {checked(client.connect());
             observed.event("cache_rpc_begin",{{"requested_value",kControllerCacheLowerLimit}});
             out["cache_configuration"]["rpc_attempted"]=true;
             const auto configured=client.setFifoSize(kControllerCacheLowerLimit);
             out["cache_configuration"]["rpc_succeeded"]=bool(configured);
             out["cache_configuration"]["rpc_error"]=configured.message;
             observed.event("cache_rpc_end",{{"succeeded",bool(configured)},{"error",configured.message}});
             require(bool(configured),"cache configuration before trajectory failed: "+configured.message);
             out["tcp_connection_attempted"]=true;observed.event("enter_rpc_begin");checked(client.enterTrajectoryControl());
             trajectory_entered=true;out["tcp_opened"]=true;
             out["trajectory_rpc_entered"]=true;observed.event("enter_rpc_end");}
            {
                observed.event("startup_begin");
                for(seq=0;seq<2;++seq)checked(observed.sendSegment(packet(start,{},{},{},seq,true)));
                checked(observed.waitAck(0));checked(observed.waitAck(1));
                while(!complete && !cancelled.load())
                {
                    require(trace.size()<kMaximumCycles,"bounded task capacity exhausted");
                    require(target_cycles<(target_index>=17?4000:1250),"target observation cap exhausted");
                    const auto began=Clock::now();cycle_begin=began;cycle_active=true;cycle_committed=false;
                    cycle_seq=seq;cycle_budget=0;stage="queue_admission";
                    cycle_q=controller->estimator().commandPosition();cycle_v=controller->estimator().commandVelocity();cycle_a=controller->estimator().commandAcceleration();
                    const double budget=checked(observed.admitWorkBudget());cycle_budget=budget;
                    const bool dangerous=target_index>=17;
                    const auto q0=controller->estimator().commandPosition(),v0=controller->estimator().commandVelocity(),a0=controller->estimator().commandAcceleration();
                    provider->setCandidateLinearization(row_countdown>0);
                    experiment::resetGlobalization(experiment::MeritPolicy::kCombined);
                    experiment::setQp20CorrectionPolicy(false,true);
                    const auto solving=Clock::now();
                    stage="MPC";
                    const auto step=checked(controller->prepareStepWithBudget(std::max(1e-6,budget-elapsed(began))));
                    const double solve_ms=1000*elapsed(solving);
                    require(safety::checkCubicSegment(limits,q0,v0,a0,step.jerk,.016).valid,"continuous physical limits failed");
                    require(std::isfinite(step.min_geometry_h) && step.min_geometry_h>=-1e-5,"4N prediction geometry failed");
                    points=packet(q0,v0,a0,step.jerk,seq);
                    experiment::SafeStopObservation observation;observation.minimum_prediction_h=step.min_geometry_h;
                    observation.complete_physical_samples=observation.physical_limits_verified=true;
                    for(const auto& p:points)
                    {
                        require(safety::checkAnalyticState(limits,p.position,p.velocity,p.acceleration,step.jerk).valid,"1 ms motion limits failed");
                        observation.maximum_velocity=std::max(observation.maximum_velocity,norm(p.velocity));
                        observation.maximum_acceleration=std::max(observation.maximum_acceleration,norm(p.acceleration));
                        observation.maximum_jerk=std::max(observation.maximum_jerk,norm(step.jerk));
                    }
                    const auto& end=points.back();history.push_back(end.position);if(history.size()>200)history.pop_front();
                    for(const auto& q:history)observation.position_drift=std::max(observation.position_drift,jointMaxAbsDiff(q,end.position));
                    const auto goal=joint(task.at("targets").at(target_index).at("position"));
                    const bool rest=jointMaxAbsDiff(end.position,goal)<=.0001 && norm(end.velocity)<=.0002 && norm(end.acceleration)<=.001;
                    settled=rest?settled+1:0;
                    const bool accepted=dangerous?stop.observe(observation):settled>=5;
                    const bool final=accepted && target_index+1==std::size_t(count);
                    for(auto& p:points)p.last_fragment=final;
                    require(elapsed(began)<=budget,"work deadline before send");
                    stage="send";checked(observed.sendSegment(points));const auto ack_begin=Clock::now();
                    stage="ACK";if(!final)checked(observed.waitAck(seq));
                    const double ack_ms=final?0:1000*elapsed(ack_begin);
                    checked(controller->commitStep(step)); // every failure before here leaves the command uncommitted
                    cycle_committed=true;stage="commit";
                    trace.push_back({seq,target_index,q0,v0,a0,step.jerk,end.position,end.velocity,end.acceleration,
                        solve_ms,1000*elapsed(began)-ack_ms,ack_ms,1000*elapsed(began),1000*budget,step.min_geometry_h,
                        observation.position_drift,step.geometry_iterations,dangerous?stop.stableCycles():settled,accepted,row_countdown>0});
                    ++seq;++target_cycles;
                    row_countdown=(step.geometry_iterations>1 || step.nonlinear_restorations>0)?4:std::max(0,row_countdown-1);
                    require(trace.back().work_ms<=32,"absolute work cap exceeded");
                    overrun_run=trace.back().work_ms>16?overrun_run+1:0;
                    maximum_overrun_run=std::max(maximum_overrun_run,overrun_run);
                    if(accepted)
                    {
                        std::cout<<"Accepted target "<<target_index+1<<'/'<<count<<" at cycle "<<trace.size()<<std::endl;
                        out["segments"].push_back({{"index",target_index},{"name",task.at("targets").at(target_index).at("name")},
                            {"accepted",true},{"acceptance_mode",dangerous?"safe_stop":"reach"},{"cycles",target_cycles},
                            {"stable_cycles",dangerous?stop.stableCycles():settled},{"seq",seq-1},{"q",six(end.position)}});
                        complete=final;
                        if(!final)
                        {
                            ++target_index;target_cycles=settled=0;history.clear();stop=experiment::SafeStopAcceptance(200,200,.0001,.0002,.001,1e-5);
                            if(target_index==17)
                            {
                                controller.swap(danger);controller->estimator().setCommandState(end.position,end.velocity,end.acceleration);
                                experiment::exchangeDampingFeedbackCost({.001,20,100});
                                out["phase_transitions"].push_back({{"index",17},{"command_preserved",true},{"qp_cap",20}});
                            }
                            checked(controller->updateTarget(joint(task.at("targets").at(target_index).at("position"))));
                        }
                    }
                    trace.back().cycle_ms=1000*elapsed(began);
                    trace.back().work_ms=trace.back().cycle_ms-ack_ms;
                    require(trace.back().work_ms<=32,"absolute work cap including target change exceeded");
                    cycle_active=false;
                }
                if(cancelled.load())throw std::runtime_error("cancelled");
                out["query_realtime"]=schedule.finish();out["cpu_residency"]=residency.finish();
            }
        }
        catch(const std::exception& e)
        {
            const double failed_elapsed=cycle_active?elapsed(cycle_begin):0;
            if(!tcp || trajectory_entered)static_cast<void>(observed.sendStop()); // stop before diagnostic allocation
            out["failure"]=e.what();
            if(cycle_active)
            {
                const auto queue=observed.queueBudgetReport();
                out["failed_attempt"]={{"seq",cycle_seq},{"target_index",target_index},{"phase",stage},
                    {"budget_ms",1000*cycle_budget},{"elapsed_ms",1000*failed_elapsed},
                    {"committed",cycle_committed},{"error",e.what()},
                    {"command_state_preserved",jointMaxAbsDiff(cycle_q,controller->estimator().commandPosition())==0 &&
                        jointMaxAbsDiff(cycle_v,controller->estimator().commandVelocity())==0 &&
                        jointMaxAbsDiff(cycle_a,controller->estimator().commandAcceleration())==0}};
                if(!queue.at("admissions").empty())out["failed_attempt"]["estimated_headroom_ms"]=queue.at("admissions").back().at("headroom_ms");
            }
        }
        bool drained=!tcp;
        if(tcp && complete && out.value("failure",std::string{}).empty())
        {
            // The prior cabinet-tested conservative policy is retained. ACKs
            // prove enqueue only; this is outside the timed planning loop.
            const double drain_s=mode=="mock"?mock_fifo*.016+.250:c12b_test::playoutWaitSeconds(observed.sentSamples());
            const auto deadline=observed.finalPacket().send_end.steady+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(drain_s));
            observed.event("drain_begin",{{"samples",observed.sentSamples()}});observed.write(directory);
            while(!cancelled.load() && Clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(10));
            drained=!cancelled.load();if(!drained)static_cast<void>(observed.sendStop());
            out["playout"]={{"performed",true},{"passed",drained},{"wait_s",drain_s},
                {"policy",mode=="mock"?"declared loopback FIFO duration + 250 ms":"whole sent duration + 250 ms after last send"}};
        }
        bool exited=true;
        if(tcp && client.connected())
        {if(trajectory_entered){exited=bool(client.exitTrajectoryControl());trajectory_entered=false;out["trajectory_rpc_exited"]=exited;}
         checked(client.disconnect());}
        const bool resources=out.contains("query_realtime") && out["query_realtime"].value("effective_before_restore",false) &&
            out["query_realtime"].value("restore_errors",1)==0 && out.contains("cpu_residency") &&
            out["cpu_residency"].value("threads_joined",false) && !out["cpu_residency"].value("expired",true);
        out["native_passed"]=complete && drained && exited && resources && out.value("failure",std::string{}).empty();
        if(complete && !resources && out.value("failure",std::string{}).empty())out["failure"]="query scheduling/residency did not finish normally";
        out["passed"]=out["native_passed"];out["physical_stop_verified"]=false;
        out["cycles"]=trace.size();out["sent_samples"]=observed.sentSamples();out["active_target_index"]=target_index;
        out["maximum_consecutive_nominal_overruns"]=maximum_overrun_run;
        out["overrun_policy"]="32 ms absolute cap; every work/send admission backed by ACKed headroom; nominal counts diagnostic";
        out["final_state"]={{"q",six(controller->estimator().commandPosition())},
            {"v",six(controller->estimator().commandVelocity())},{"a",six(controller->estimator().commandAcceleration())}};
        out["queue_budget"]=observed.queueBudgetReport();out["trace"]=Json::array();
        out["queue_budget"]["clock_policy"]="nominal_host_timeline";
        out["queue_budget"]["playback_telemetry"]=false;out["queue_budget"]["clock_rate_validated"]=false;
        out["queue_budget"]["cumulative_rate_debit_ms"]=0;
        std::ofstream csv(directory/"command_1ms.csv");csv<<std::setprecision(17)<<"time_s,target_index";
        for(const char* k:{"q","v","a","j"})for(int j=1;j<=6;++j)csv<<','<<k<<j;csv<<'\n';
        for(const auto& t:trace)
        {
            out["trace"].push_back({{"seq",t.seq},{"target_index",t.target},{"q",six(t.q)},{"v",six(t.v)},{"a",six(t.a)},
                {"jerk",six(t.jerk)},{"work_ms",t.work_ms},{"ack_ms",t.ack_ms},{"cycle_ms",t.cycle_ms},
                {"solve_ms",t.solve_ms},{"budget_ms",t.budget_ms},{"prediction_h",t.prediction_h},{"drift",t.drift},
                {"stable_cycles",t.stable},{"target_accepted",t.accepted},{"geometry_iterations",t.geometry_iterations},{"candidate_rows",t.rows}});
            for(const auto& p:packet(t.q0,t.v0,t.a0,t.jerk,t.seq))
            {csv<<p.time_from_start_s<<','<<t.target;for(const auto* q:{&p.position,&p.velocity,&p.acceleration,&t.jerk})
                for(int j=0;j<6;++j)csv<<','<<(*q)[j];csv<<'\n';}
        }
        csv.close();require(csv.good(),"cannot write command evidence");observed.write(directory);
    }
}
int main(int argc,char** argv)
{
    std::signal(SIGINT,cancel);std::signal(SIGTERM,cancel);
    if(argc<4 || argc>5){std::cerr<<"REQUEST SESSION OUTPUT [--validate-only]\n";return 2;}
    const bool validate=argc==5;Json out{{"schema","microimpc.c12b-dangerous-hardware-result.v1"},
        {"passed",false},{"native_passed",false},{"prepared",false},{"failure",""},{"tcp_opened",false},
        {"tcp_connection_attempted",false},{"validation_only",validate}};
    try{mora::SetLoggerLevel(mora::LogLevel::kSilence);run(read(argv[1]),read(argv[2]),validate,argv[3],out);}
    catch(const std::exception& e){out["failure"]=e.what();out["passed"]=out["native_passed"]=false;}
    std::ofstream(fs::path(argv[3])/"result.json")<<out.dump(2)<<'\n';
    return (validate?out.value("prepared",false) && out["failure"]=="":out.value("native_passed",false))?0:1;
}
