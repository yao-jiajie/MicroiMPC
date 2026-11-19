// Independent, bounded task-prefix cabinet orchestration. The product MIR/MPC/provider
// and RealtimeLoop are reused without changing their control algorithms.
#include "experimental_bspline_provider.h"
#include "target_sequence_config.h"
#include "caller_affinity.h"
#include "query_realtime.h"
#include "cpu_residency.h"
#include "stream_observer.h"
#include <microi_mpc/runtime/realtime_loop.h>
#include <microi_mpc/mpc/hpipm_solver.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <microi_mpc/transport/recording_transport.h>
#include <mora/common/logger_helper.h>
#include <openssl/evp.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <thread>

using namespace microi_mpc;
using Json = nlohmann::json;
namespace fs = std::filesystem;
namespace
{
    std::atomic<bool> cancelled{false};
    void cancel(int) { cancelled.store(true); }
    void require(bool value, const std::string& message)
    { if (!value) throw std::runtime_error(message); }
    template<class T> T checked(Result<T> r)
    { require(bool(r), r.message); return std::move(r.value); }
    void checked(Result<void> r) { require(bool(r), r.message); }
    Json read(const fs::path& path)
    { std::ifstream f(path); require(f.good(), "cannot read " + path.string()); return Json::parse(f); }
    std::string sha(const fs::path& path)
    {
        std::ifstream f(path, std::ios::binary); require(f.good(), "cannot hash " + path.string());
        std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> c(EVP_MD_CTX_new(), EVP_MD_CTX_free);
        require(c && EVP_DigestInit_ex(c.get(), EVP_sha256(), nullptr)==1, "hash initialization");
        std::array<char,65536> bytes;
        while(f.read(bytes.data(), bytes.size()) || f.gcount())
            require(EVP_DigestUpdate(c.get(), bytes.data(), f.gcount())==1, "hash update");
        require(f.eof(), "hash read failed");
        unsigned char digest[EVP_MAX_MD_SIZE]; unsigned size=0;
        require(EVP_DigestFinal_ex(c.get(),digest,&size)==1, "hash finalization");
        std::ostringstream out;
        for(unsigned i=0;i<size;++i) out<<std::hex<<std::setw(2)<<std::setfill('0')<<int(digest[i]);
        return out.str();
    }
    double number(const Json& v)
    { require(v.is_number() && std::isfinite(v.get<double>()), "expected finite number"); return v.get<double>(); }
    JointPosition joint(const Json& v)
    {
        require(v.is_array() && v.size()==6, "expected six joint values");
        JointPosition q{}; for(int j=0;j<6;++j) q[j]=number(v[j]); return q;
    }
    Json six(const JointPosition& q) { return std::vector<double>(q.begin(),q.begin()+6); }
    double now()
    { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
    class ClockedRecording final : public transport::RecordingTransport
    {
        using Clock=std::chrono::steady_clock;
        Clock::time_point origin_{};
        int fifo_=2;
    public:
        explicit ClockedRecording(int fifo=2):fifo_(fifo){}
        Result<void> sendSegment(const std::vector<transport::RealtimeCommand>& points) override
        {
            if(points.front().seq==0)origin_=Clock::now();
            return RecordingTransport::sendSegment(points);
        }
        Result<void> waitAck(std::uint32_t seq) override
        {
            if(seq>=static_cast<std::uint32_t>(fifo_))
            {
                const auto release=origin_+std::chrono::milliseconds(16*(seq-fifo_+1));
                while(Clock::now()<release)
                {
                    if(cancelled.load())return Result<void>::failure(ErrorCode::kTimeout,"cancelled during recording playback wait");
                    std::this_thread::sleep_until(std::min(release,Clock::now()+std::chrono::milliseconds(2)));
                }
            }
            return RecordingTransport::waitAck(seq);
        }
    };
    void freshCommand(const Json& s, const JointPosition& start)
    {
        require(s.at("initial_command_source")=="completed_scene_reset_command", "start must come from the completed reset command");
        const double age=now()-number(s.at("revalidated_unix_s"));
        require(age>=0 && age<=30, "command rest revalidation is stale");
        const fs::path path=s.at("reset_result_path").get<std::string>();
        require(sha(path)==s.at("reset_result_sha256"), "reset result changed");
        const auto reset=read(path);
        require(reset.at("passed")==true && reset.at("operation")=="reset" && reset.at("transport")=="agilebot" &&
            reset.at("trajectory_rpc_exited")==true && reset.at("stop_requested")==false &&
            reset.at("sent_packets").get<int>()>1 &&
            reset.at("acknowledged_packets").get<int>()==reset.at("sent_packets").get<int>()-1 &&
            jointMaxAbsDiff(joint(reset.at("goal_rad")),start)==0, "need a completed hardware reset to this scene start");
        const auto& e=s.at("rest_revalidation");
        for(const char* key:{"rest_status_before","rest_status_after"})
        {
            const auto& status=e.at(key);
            require(status.at("control")==1 && status.at("servo")==1 && status.at("robot")==0, "controller must be enabled and idle");
        }
        const auto& samples=e.at("samples");
        require(samples.is_array() && samples.size()>=6 && samples.size()<=16,"need bounded stationary observations");
        auto low=joint(samples.front().at("q_rad")), high=low;
        double previous=0;
        for(const auto& sample:samples)
        {
            const double time=number(sample.at("observed_unix_s"));
            require(time>=previous && time<=now(),"invalid observation time"); previous=time;
            const auto q=joint(sample.at("q_rad"));
            require(jointMaxAbsDiff(q,start)<=.01*M_PI/180,"feedback does not match the completed reset command");
            for(int j=0;j<6;++j){low[j]=std::min(low[j],q[j]);high[j]=std::max(high[j],q[j]);}
        }
        const double span=previous-number(samples.front().at("observed_unix_s"));
        require(span>=.5 && span<=3 && std::abs(previous-number(s.at("revalidated_unix_s")))<1e-6,"invalid rest observation window");
        require(jointMaxAbsDiff(low,high)<=.01*M_PI/180,"robot is not stationary");
        const fs::path profile=s.at("hardware_profile_path").get<std::string>();
        require(sha(profile)==s.at("hardware_profile_sha256"),"hardware profile changed");
        const auto h=read(profile);
        const double profile_age=now()-number(h.at("observed_unix_s"));
        require(h.at("read_only")==true && h.at("robot").at("robotModel")=="GBT-C12B" &&
            h.at("control_status")==1 && h.at("controller_ip")=="10.27.1.2" &&
            profile_age>=0 && profile_age<=30,"invalid or stale C12B hardware profile");
    }
    void run(const Json& request, const Json& s, bool validate, Json& out, const fs::path& directory)
    {
        require(s.at("schema")=="microimpc.c12b-first-goal-session.v1","unknown session schema");
        const std::string mode=s.at("transport");
        const bool hardware=mode=="agilebot", tcp=mode!="recording";
        require(mode=="recording" || mode=="mock" || hardware,"unknown transport");
        const fs::path task=s.at("task_file").get<std::string>();
        require(sha(task)==s.at("task_sha256"),"task file changed");
        const auto targets=read(task);
        const auto start=joint(targets.at("start"));
        const auto count_json=s.value("target_count",Json(1));
        require(count_json.is_number_integer(),"target count must be an integer");
        const int target_count=count_json.get<int>();
        require(target_count==1 || target_count==2 || target_count==6 || target_count==16 || target_count==17,
            "only the first one, two, six, sixteen or all seventeen targets are permitted");
        const bool split_limits=target_count==6 || target_count==16 || target_count==17;
        const Json seed_reset_targets=Json::array();
        require(s.value("prediction_seed_reset_before_target_indices",Json::array())==seed_reset_targets,
            "numerical seed reset policy changed");
        const Json scales=split_limits?Json{{"velocity",.5},{"acceleration",1.},{"jerk",1.}}:
            Json{{"velocity",.5},{"acceleration",.5},{"jerk",.5}};
        const Json uniform_scale=split_limits?Json(nullptr):Json(.5);
        const double asset_preflight_scale=split_limits?1.:.5;
        const double queued_work_cap_s=number(s.value("queued_work_cap_ms",Json(0)))*.001;
        const bool guarded=queued_work_cap_s>0;
        const bool opportunistic=s.value("allow_queue_overruns",false);
        require(!guarded || !opportunistic,"cannot combine fixed extended work and opportunistic work");
        const auto horizon_json=s.value("horizon",Json(32));
        require(horizon_json.is_number_integer(),"horizon must be an integer");
        const int horizon=horizon_json.get<int>();
        require(horizon==32,"this hardware preparation requires N=32");
        require(queued_work_cap_s==0 || queued_work_cap_s==.032 || queued_work_cap_s==.048 ||
            queued_work_cap_s==.064 || queued_work_cap_s==.080,"unknown queued work cap");
        require(!guarded || target_count==2,"queued-budget experiment only permits the two-target prefix");
        // Restore the original startup/work timing. Extended budgets are
        // available only to recording/loopback experiments.
        require(!hardware || !guarded,
            "hardware requires original two-packet startup and 16 ms work budget");
        const int qp_cap=guarded?64:12;
        Json selected=Json::array();std::vector<JointPosition> goals;
        goals.reserve(target_count);
        for(int i=0;i<target_count;++i)
        {
            const auto& target=targets.at("targets").at(i);
            goals.push_back(joint(target.at("position")));
            selected.push_back({{"name",target.at("name")},{"position",six(goals.back())}});
        }
        const auto& goal=goals.back();
        require(jointMaxAbsDiff(joint(s.at("initial_command_rad")),start)==0,"start differs from scene initial command");
        require(s.at("targets")==selected,"targets must be the exact original task prefix in order");
        require(s.at("speed_scale")==uniform_scale &&
            s.value("motion_limit_scales",Json{{"velocity",.5},{"acceleration",.5},{"jerk",.5}})==scales &&
            number(s.value("asset_preflight_scale",Json(.5)))==asset_preflight_scale &&
            number(s.at("max_duration_s"))==60,"task-prefix limits changed");
        const auto pre=read(s.at("preflight_result").get<std::string>());
        require(sha(s.at("preflight_result").get<std::string>())==s.at("preflight_sha256") &&
            pre.at("prepared")==true && pre.at("failure")=="" && pre.at("horizon")==horizon && pre.at("speed_scale")==asset_preflight_scale,
            "complete model/asset preflight required");
        auto expected=pre.at("effective_request");
        require(expected.at("max_solver_iterations")==8,"asset preflight must use the frozen working_set8 profile");
        // Keep the model/asset preflight frozen. Only the explicit solver cap,
        // scheduling and explicit guarded solver iteration caps differ.
        expected["max_solver_iterations"]=qp_cap;
        expected["runtime_profile"]="c12b_first_goal";
        expected["query_realtime_priority"]=1;
        expected["cpu_residency"]=true;
        expected["capture_thread_scheduler"]=true;
        expected["query_affinity_cpus"]=request.at("query_affinity_cpus");
        if(target_count==17)
        {
            expected["correction_projection_iterations"]=64;
            expected["nonlinear_restoration_steps"]=4;
            expected["restoration_cost_increase_fraction"]=.05;
        }
        if(guarded)expected["prediction_max_iterations"]=12;
        require(request==expected,"request differs from the validated configuration");
        require(jointMaxAbsDiff(joint(request.at("start")),start)==0 && request.at("targets")==s.at("targets"),
            "request does not contain exactly the selected task prefix and scene start");
        require(!request.contains("feedback_control") && request.at("horizon")==horizon && request.at("segment_samples")==4 &&
            request.at("query_workers")==7 && request.at("query_realtime_priority")==1 &&
            request.value("hpipm_primal_check_after",0)==0 &&
            request.value("correction_projection_iterations",0)==(target_count==17?64:0) &&
            request.value("nonlinear_restoration_steps",0)==(target_count==17?4:0) &&
            request.value("restoration_cost_increase_fraction",0.)==(target_count==17?.05:0.) &&
            request.at("max_solver_iterations")==qp_cap && request.at("hpipm_primal_polish_iterations")==32 &&
            request.at("safe_distance_m")==.030 && request.at("terminal_environment_clearance_m")==.030 &&
            request.at("field_shift_m")==.0001 && request.at("rows_per_link")==3 &&
            request.at("self_row_capacity")==12 && request.at("self_backend")=="shua",
            "first-goal MPC configuration changed");
        const auto execution_cpus=experiment::requestedQueryCpus(request);
        const auto manifest=read(request.at("manifest").get<std::string>());
        const fs::path root=request.at("repo_root").get<std::string>();
        const auto model=read(root/manifest.at("sphere_model").get<std::string>());
        require(pre.at("model_identity").at("robot_urdf_sha256")==sha(request.at("arm_urdf").get<std::string>()) &&
            pre.at("model_identity").at("scene_sha256")==sha(root/manifest.at("scene").get<std::string>()) &&
            fs::equivalent((root/manifest.at("scene").get<std::string>()).parent_path(),request.at("scene_dir").get<std::string>()) &&
            pre.at("model_identity").at("field_binding_sha256")==sha(request.at("manifest").get<std::string>()) &&
            pre.at("model_identity").at("sphere_model_sha256")==sha(root/manifest.at("sphere_model").get<std::string>()) &&
            model.at("arm_urdf").get<std::string>().find("c12b")!=std::string::npos,"C12B binding changed after preflight");
        if(hardware) freshCommand(s,start);
        MicroiMPC controller;
        checked(controller.loadRobotModel(request.at("arm_urdf")));
        auto limits=controller.model().jointLimit();
        require(limits.dof==6,"need six C12B joints");
        for(int j=0;j<6;++j)
        {
            require(std::abs(number(pre.at("joint_limits").at("v_max").at(j))-limits.velocity_max[j]*asset_preflight_scale)<1e-12 &&
                std::abs(number(pre.at("joint_limits").at("a_max").at(j))-limits.acceleration_max[j]*asset_preflight_scale)<1e-12 &&
                std::abs(number(pre.at("joint_limits").at("jerk_max").at(j))-limits.jerk_max[j]*asset_preflight_scale)<1e-12,
                "asset preflight bounds do not match the loaded robot model");
            limits.velocity_max[j]*=scales.at("velocity").get<double>();
            limits.acceleration_max[j]*=scales.at("acceleration").get<double>();
            limits.jerk_max[j]*=scales.at("jerk").get<double>();
        }
        controller.model().setJointLimit(limits);
        auto config=experiment::targetSequenceConfig(request);
        require(config.mir.speed_scale==1.,"MIR must use the shared model limits without additional time scaling");
        checked(controller.configure(config));
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        checked(controller.loadScene(request.at("scene_dir"),options));
        auto provider=std::make_shared<experiment::BsplineProvider>(request);
        checked(controller.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        // Check every selected endpoint before opening a cabinet connection.
        // This is a static model check, separate from trajectory acceptance.
        collision::CollisionQuery endpoint_query;
        checked(endpoint_query.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"),0,options)),config.collision));
        out["endpoint_geometry"]=Json::array();
        std::vector<cbf::CbfRow> endpoint_rows;
        for(std::size_t i=0;i<goals.size();++i)
        {
            for(int j=0;j<6;++j)
                require(goals[i][j]>=limits.position_min[j] && goals[i][j]<=limits.position_max[j],
                    "target outside joint position limits");
            const double h=checked(provider->queryClearance(endpoint_query,goals[i],endpoint_rows));
            out["endpoint_geometry"].push_back({{"index",i},{"name",selected.at(i).at("name")},{"minimum_model_h_m",h}});
            require(std::isfinite(h) && h>=-config.cbf.prediction.tolerance_m,
                "selected target violates sphere/field clearance: "+selected.at(i).at("name").get<std::string>());
        }
        controller.reset(start);checked(controller.updateTarget(goals.front()));
        std::optional<experiment::CallerAffinity> affinity;
        for(int i=0;i<2;++i){checked(controller.prepareStep());if(i==0)affinity.emplace(request);}
        out.update({{"prepared",true},{"initial_command_rad",six(start)},{"goal_rad",six(goal)},
            {"target_count",target_count},{"targets",selected},{"target_name",selected.back().at("name")},
            {"speed_scale",uniform_scale},{"mir_limit_scale",uniform_scale},{"mpc_limit_scale",uniform_scale},
            {"motion_limit_scales",scales},{"mir_limit_scales",scales},{"mpc_limit_scales",scales},
            {"asset_preflight_scale",asset_preflight_scale},
            {"asset_preflight_scope","uniform model/asset check; actual MIR/MPC bounds are checked by this adapter"},
            {"maximum_qp_iterations",qp_cap},{"trust_region_rad",.1},
            {"maximum_scp_iterations",config.cbf.prediction.max_iterations},
            {"maximum_backtracking_steps",config.cbf.prediction.backtracking_steps},
            {"maximum_nonlinear_restoration_steps",config.cbf.prediction.nonlinear_restoration_steps},
            {"restoration_cost_increase_fraction",config.cbf.prediction.restoration_cost_increase_fraction},
            {"nominal_work_budget_s",.016},{"non_ack_work_budget_s",guarded?queued_work_cap_s:.016},{"ack_timeout_ms",20},
            {"startup_hold_segments",guarded?8:2},{"startup_trajectory_duration_s",guarded?.128:.032},
            {"fifo_size_rpc_requested",guarded},{"timing_mode",guarded?"extended_ack_reserve":"original_two_packet"},
            {"allow_queue_overruns",opportunistic},{"maximum_opportunistic_work_s",opportunistic?.032:.016},
            {"horizon",horizon},{"prediction_horizon_s",.016*horizon},{"control_period_s",.016},{"feedback_control","disabled"},
            {"group","open_loop"},{"reference","MIR direct, regenerated every cycle from committed command q/v/a"},
            {"collision_model","C12B spheres + virtual CNC B-spline + SHUA self"},
            {"joint_limits",{{"v_max",six(limits.velocity_max)},{"a_max",six(limits.acceleration_max)},{"jerk_max",six(limits.jerk_max)}}}});
        if(validate)return;
        ClockedRecording recording(guarded?10:2);
        transport::AgilebotClientConfig client_config;
        client_config.controller_ip=s.value("controller_ip",std::string());
        client_config.tcp_port=s.value("tcp_port",5604);
        client_config.ack_timeout_s=.020;
        client_config.use_rpc=hardware || s.value("mock_use_rpc",false);
        client_config.rpc_port=s.value("rpc_port",5600);
        require(!hardware || (client_config.controller_ip=="10.27.1.2" && client_config.tcp_port==5604),"unexpected cabinet address");
        require(mode!="mock" || client_config.controller_ip=="127.0.0.1","mock must use loopback");
        transport::AgilebotRealtimeClient client(client_config);
        c12b_test::StreamObserver observed(tcp?static_cast<transport::RealtimeTransport&>(client):recording,
                                         queued_work_cap_s,guarded?8:2,opportunistic);
        bool timing_written=false;
        struct PersistTiming
        {
            c12b_test::StreamObserver& observed;const fs::path& directory;bool& written;
            ~PersistTiming(){if(!written)try{observed.write(directory);}catch(...){}}
        } persist{observed,directory,timing_written};
        struct Cleanup
        {
            transport::AgilebotRealtimeClient& client;
            c12b_test::StreamObserver& observed;
            ~Cleanup()
            {
                if(client.connected())try
                {
                    static_cast<void>(observed.sendStop());observed.event("exception_exit_rpc_begin");
                    const auto exit=client.exitTrajectoryControl();observed.event("exception_exit_rpc_end",{{"succeeded",bool(exit)}});
                    observed.event("exception_disconnect_begin");const auto close=client.disconnect();
                    observed.event("exception_disconnect_end",{{"succeeded",bool(close)}});
                }catch(...){}
            }
        } cleanup{client,observed};
        RealtimeLoopConfig loop;
        loop.period_s=.016;loop.points_per_segment=16;loop.sample_period_s=.001;
        loop.startup_hold_segments=guarded?8:2;loop.use_feedback=false;loop.sleep=tcp;loop.cancel=&cancelled;
        // Finish query scheduling before the separate end-of-stream wait.
        // The wait must not enter a segment's 16 ms computation budget.
        loop.drain_after_last=false;
        loop.segment_wall_budget_s=guarded?queued_work_cap_s:.016;
        loop.max_consecutive_overruns=opportunistic?1:0;loop.max_duration_s=60;
        const auto injected_delays=s.value("mock_admission_delays_ms",Json::object());
        require(injected_delays.is_object() && (injected_delays.empty() || (mode=="mock" && opportunistic)),
            "work-delay injection is loopback-only");
        std::uint32_t admission_seq=2;
        if(opportunistic)loop.admit_work_budget=[&]
        {
            const auto before=c12b_test::Clock::now();auto admitted=observed.admitWorkBudget();
            const auto key=std::to_string(admission_seq++);
            if(admitted && injected_delays.contains(key))
            {
                const double ms=number(injected_delays.at(key));require(ms>=0 && ms<=40,"invalid test delay");
                std::this_thread::sleep_for(std::chrono::duration<double,std::milli>(ms));
                admitted.value-=std::chrono::duration<double>(c12b_test::Clock::now()-before).count();
            }
            return admitted;
        };
        loop.settle_rad=1e-4;loop.settle_velocity_rad_s=2e-4;loop.settle_acceleration_rad_s2=1e-3;loop.settle_cycles=5;
        struct Reached
        {
            std::size_t index;std::uint32_t seq;
            JointPosition q,v,a;
        };
        std::size_t target_index=0;
        std::size_t prediction_seed_resets=0;
        std::vector<Reached> reached;reached.reserve(target_count);
        std::vector<std::size_t> cycle_targets;cycle_targets.reserve(4096);
        auto previous_qp=mpc::hpipmDiagnostics();
        auto previous_geometry=provider->timing();
        loop.is_final_goal=[&] {return target_index+1==goals.size();};
        loop.on_segment=[&](const SegmentDiagnostics& diag)
        {
            cycle_targets.push_back(target_index);
            if(diag.goal_settled)
            {
                // RealtimeLoop invokes this after successful send/ACK and
                // commit. Preserve all q/v/a components at the target switch.
                reached.push_back({target_index,diag.seq,controller.estimator().commandPosition(),
                    controller.estimator().commandVelocity(),controller.estimator().commandAcceleration()});
                if(target_index+1<goals.size())
                {
                    checked(controller.updateTarget(goals[++target_index]));
                }
            }
            previous_qp=mpc::hpipmDiagnostics();previous_geometry=provider->timing();
            if(!diag.last_fragment)checked(observed.admitNextCycle(diag.seq+1));
        };
        loop.before_send=[&]{if(hardware)freshCommand(s,start);if(tcp){out["tcp_connection_attempted"]=true;
            observed.event("connect_begin");checked(client.connect());observed.event("connect_end");out["tcp_opened"]=true;
            observed.event("enter_rpc_begin");checked(client.enterTrajectoryControl());observed.event("enter_rpc_end");
            out["trajectory_rpc_entered"]=client_config.use_rpc;
            if(guarded)
            {
                observed.event("fifo_rpc_begin",{{"fifo_size",10}});checked(client.setFifoSize(10));
                observed.event("fifo_rpc_end");
            }
        }};
        RealtimeLoop runner;
        std::optional<Result<RealtimeLoopResult>> result;
        {
            experiment::CpuResidency residency(true,execution_cpus,90,&cancelled);
            experiment::QueryRealtimeSchedule realtime(request,6,mode);
            observed.event("runner_begin");result=runner.run(controller,observed,loop);
            observed.event("runner_end",{{"succeeded",bool(*result)}});
            out["query_realtime"]=realtime.finish();out["cpu_residency"]=residency.finish();
        }
        bool command_complete=bool(*result) && result->value.settled && !result->value.cancelled && reached.size()==goals.size();
        bool drain_ok=!tcp;
        out["playout"]={{"policy","last successful final send + whole sent duration + 250 ms"},
            {"scope","conservative host-time estimate; no cabinet playback telemetry"},{"required",tcp},
            {"performed",false},{"passed",drain_ok}};
        if(tcp && command_complete)
        {
            const auto& last=observed.finalPacket();
            const double wait=c12b_test::playoutWaitSeconds(observed.sentSamples());
            const auto deadline=last.send_end.steady+std::chrono::duration_cast<c12b_test::Clock::duration>(std::chrono::duration<double>(wait));
            observed.event("drain_begin",{{"samples",observed.sentSamples()},{"wait_after_last_send_s",wait},
                {"deadline_steady_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(deadline.time_since_epoch()).count()}});
            observed.write(directory); // retain the pending wait even if the process is interrupted
            const auto begin=c12b_test::Clock::now();
            while(!cancelled.load() && c12b_test::Clock::now()<deadline)
                std::this_thread::sleep_until(std::min(deadline,c12b_test::Clock::now()+std::chrono::milliseconds(2)));
            drain_ok=!cancelled.load();
            out["playout"].update({{"performed",true},{"passed",drain_ok},{"wait_after_last_send_s",wait},
                {"waited_s",std::chrono::duration<double>(c12b_test::Clock::now()-begin).count()}});
            observed.event("drain_end",{{"succeeded",drain_ok}});
            if(!drain_ok)static_cast<void>(observed.sendStop());
        }
        std::string cleanup_error;
        if(tcp)
        {
            observed.event("exit_rpc_begin");
            const auto exited=client.exitTrajectoryControl();out["trajectory_rpc_exited"]=bool(exited);
            observed.event("exit_rpc_end",{{"succeeded",bool(exited)},{"error",exited.message}});
            observed.event("disconnect_begin");
            const auto disconnected=client.disconnect();
            observed.event("disconnect_end",{{"succeeded",bool(disconnected)},{"error",disconnected.message}});
            if(!exited)cleanup_error="exit trajectory RPC: "+exited.message;
            if(!disconnected)cleanup_error+="; disconnect: "+disconnected.message;
            if(!cleanup_error.empty())out["cleanup_error"]=cleanup_error;
        }
        observed.write(directory);timing_written=true;
        out["failure"]=*result?result->value.message:result->message;
        out["all_reached"]=command_complete;
        out["active_target_index"]=target_index;
        out["prediction_seed_resets_on_goal_change"]=prediction_seed_resets;
        out["prediction_seed_reset_before_target_indices"]=seed_reset_targets;
        out["reached_targets"]=Json::array();
        for(const auto& point:reached)out["reached_targets"].push_back({{"index",point.index},
            {"name",selected.at(point.index).at("name")},{"seq",point.seq},
            {"q",six(point.q)},{"v",six(point.v)},{"a",six(point.a)}});
        if(*result)out["realtime_result"]={{"max_limit_ratio",result->value.max_limit_ratio},
            {"overruns",result->value.overruns},{"max_work_ms",result->value.max_work_ms},
            {"max_ack_ms",result->value.max_ack_ms},{"max_cycle_ms",result->value.max_cycle_ms}};
        out["final_state"]={{"q",six(controller.estimator().commandPosition())},
            {"v",six(controller.estimator().commandVelocity())},{"a",six(controller.estimator().commandAcceleration())}};
        out["samples"]=runner.sent().size();out["packets"]=runner.sent().size()/16;
        out["cycles"]=runner.diagnostics().size();out["trace"]=Json::array();
        out["queue_budget"]=observed.queueBudgetReport();
        out["nominal_work_overruns"]=std::count_if(runner.diagnostics().begin(),runner.diagnostics().end(),
            [](const auto& diag){return diag.work_ms>16;});
        std::size_t cycle_index=0;
        for(const auto& d:runner.diagnostics())out["trace"].push_back({{"seq",d.seq},{"target_index",cycle_targets.at(cycle_index++)},
            {"work_ms",d.work_ms},
            {"cycle_ms",d.cycle_ms},{"solve_ms",d.solve_ms},{"ack_ms",d.ack_ms},{"send_ms",d.send_ms},
            {"effective_work_budget_ms",d.effective_work_budget_ms},{"nominal_work_budget_ms",d.nominal_work_budget_ms},
            {"nonlinear_restorations",d.nonlinear_restorations},
            {"nonlinear_recovery_active",d.nonlinear_recovery_active},
            {"recovery_accepted_without_descent",d.recovery_accepted_without_descent},
            {"settled",d.goal_settled},{"last_fragment",d.last_fragment},{"q",six(d.last_rad)}});
        if(runner.failedAttempt())
        {
            const auto qp=mpc::hpipmDiagnostics();const auto geometry=provider->timing();
            out["failed_attempt"]={{"work_ms",runner.failedAttempt()->work_ms},{"cycle_ms",runner.failedAttempt()->cycle_ms},
                {"qp_calls",qp.calls-previous_qp.calls},{"ipm_calls",qp.ipm_calls-previous_qp.ipm_calls},
                {"ipm_iterations",qp.ipm_iterations-previous_qp.ipm_iterations},
                {"qp_assembly_ms",qp.assembly_ms-previous_qp.assembly_ms},{"qp_ipm_ms",qp.ipm_ms-previous_qp.ipm_ms},
                {"constraint_refinements",qp.constraint_refinements-previous_qp.constraint_refinements},
                {"primal_polish_ms",qp.primal_polish_ms-previous_qp.primal_polish_ms},
                {"geometry_batch_ms",1000*(geometry.batch_wall-previous_geometry.batch_wall)}};
        }
        out["provider"]=provider->statistics();
        out["wire"]=Json::array();
        std::ofstream csv(directory/"command_1ms.csv");csv<<std::setprecision(17)<<"time_s";
        for(const char* field:{"q","v","a"})for(int j=1;j<=6;++j)csv<<','<<field<<j;csv<<'\n';
        for(const auto& p:runner.sent())
        {
            out["wire"].push_back({{"seq",p.seq},{"time_s",p.time_from_start_s},{"q",six(p.position)},
                {"v",six(p.velocity)},{"a",six(p.acceleration)},{"last_fragment",p.last_fragment}});
            csv<<p.time_from_start_s;
            for(const auto* q:{&p.position,&p.velocity,&p.acceleration})for(int j=0;j<6;++j)csv<<','<<(*q)[j];csv<<'\n';
        }
        std::vector<collision::ContactRow> rows;double environment=INFINITY,self=INFINITY;
        const bool audit_performed=command_complete && drain_ok && !cancelled.load();
        if(audit_performed)
        {
            collision::CollisionQuery auditor;
            checked(auditor.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"),0,options)),config.collision));
            for(const auto& p:runner.sent())
            {
                if(cancelled.load())break;
                checked(auditor.query(p.position,rows,false));require(!auditor.coverageTruncated(),"audit truncated");
                for(const auto& r:rows){require(std::isfinite(r.h),"nonfinite geometry audit");auto& d=r.is_self_collision?self:environment;d=std::min(d,r.h);}
            }
        }
        const bool audit=audit_performed && !cancelled.load() &&
            environment>=-config.cbf.prediction.tolerance_m && self>=-config.cbf.prediction.tolerance_m;
        out["original_geometry_audit"]={{"performed",audit_performed},{"passed",audit},{"samples",audit?runner.sent().size():0},
            {"environment_activation_distance_m",config.collision.activation_distance_m},
            {"self_activation_distance_m",config.collision.self_activation_distance_m},
            {"scope","1 ms original convex-proxy queries; null minimum means no pair within the activation distance"},
            {"minimum_environment_h_m",std::isfinite(environment)?Json(environment):Json(nullptr)},
            {"minimum_self_h_m",std::isfinite(self)?Json(self):Json(nullptr)}};
        const auto& rt=out.at("query_realtime");
        const auto& residency=out.at("cpu_residency");
        const bool resources=rt.at("effective_before_restore")==true && rt.at("restore_errors")==0 &&
            residency.at("threads_joined")==true && residency.at("expired")==false;
        out["native_passed"]=command_complete && audit && resources && drain_ok && cleanup_error.empty();
        out["hardware_postcheck_required"]=hardware;
        out["hardware_postcheck_passed"]=hardware?Json(nullptr):Json(false);
        out["passed"]=!hardware && out["native_passed"].get<bool>();
        if(audit_performed && !audit)out["failure"]="post-run original virtual geometry audit failed or interrupted";
        else if(!resources)out["failure"]="own query scheduling/restoration check failed";
        if(!cleanup_error.empty())out["failure"]=out["failure"].get<std::string>()+"; "+cleanup_error;
        if(command_complete && !drain_ok)out["failure"]="cancelled during end-of-stream play-out wait";
        if(out["native_passed"]==true)out["failure"]="";
    }
}
int main(int argc,char** argv)
{
    std::signal(SIGINT,cancel);std::signal(SIGTERM,cancel);
    if(argc<4 || argc>5 || (argc==5 && std::string(argv[4])!="--validate-only"))
    {std::cerr<<"Usage: c12b_first_goal REQUEST SESSION OUTPUT [--validate-only]\n";return 2;}
    Json out{{"schema","microimpc.c12b-first-goal-result.v1"},{"passed",false},{"prepared",false},
        {"tcp_opened",false},{"tcp_connection_attempted",false},{"physical_arrival_verified",false},{"failure",""}};
    const bool validate=argc==5 && std::string(argv[4])=="--validate-only";
    out["validation_only"]=validate;
    try{mora::SetLoggerLevel(mora::LogLevel::kSilence);run(read(argv[1]),read(argv[2]),validate,out,argv[3]);}
    catch(const std::exception& e){out["failure"]=e.what();}
    std::ofstream(fs::path(argv[3])/"result.json")<<out.dump(2)<<'\n';
    return (validate?out["prepared"].get<bool>() && out["failure"]=="":out.value("native_passed",false))?0:1;
}
