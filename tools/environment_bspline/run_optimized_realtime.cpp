#include "feedback_schedule.h"
// Cabinet preparation for real-arm execution against a static VIRTUAL cell.
// The complete control/send/ACK loop is C++; the launcher only prepares inputs.
#include "experimental_bspline_provider.h"
#include "target_sequence_config.h"
#include "caller_affinity.h"
#include "query_realtime.h"
#include "realtime_profile.h"
#include "cpu_residency.h"

#include <microi_mpc/runtime/realtime_loop.h>
#include <microi_mpc/mpc/hpipm_solver.h>
#include <microi_mpc/transport/recording_transport.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <mora/common/logger_helper.h>
#include <openssl/evp.h>

#include <array>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <optional>

using namespace microi_mpc;
using Json = nlohmann::json;
namespace fs = std::filesystem;

namespace
{
    std::atomic<bool> cancelled{false};
    void onSignal(int) { cancelled.store(true); }
    struct ExceptionStop
    {
        transport::AgilebotRealtimeClient& client;
        int exceptions = std::uncaught_exceptions();
        ~ExceptionStop()
        {
            if (std::uncaught_exceptions() > exceptions && client.connected())
            {
                static_cast<void>(client.sendStop());
                static_cast<void>(client.exitTrajectoryControl());
            }
        }
    };
    void require(bool value, const std::string& message)
    {
        if (!value) throw std::invalid_argument(message);
    }
    template <class T>
    T checked(Result<T> result)
    {
        if (!result) throw std::runtime_error(result.message);
        return std::move(result.value);
    }
    void checked(Result<void> result)
    {
        if (!result) throw std::runtime_error(result.message);
    }
    Json read(const fs::path& path)
    {
        std::ifstream stream(path);
        require(stream.good(), "cannot read " + path.string());
        return Json::parse(stream);
    }
    std::string sha256(const fs::path& path)
    {
        std::ifstream stream(path, std::ios::binary);
        require(stream.good(), "cannot hash " + path.string());
        std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
        require(context && EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) == 1, "SHA-256 initialization");
        std::array<char, 65536> bytes{};
        while (stream.read(bytes.data(), bytes.size()) || stream.gcount())
            require(EVP_DigestUpdate(context.get(), bytes.data(), stream.gcount()) == 1, "SHA-256 update");
        require(stream.eof(), "asset read failed: " + path.string());
        unsigned char digest[EVP_MAX_MD_SIZE];
        unsigned int size = 0;
        require(EVP_DigestFinal_ex(context.get(), digest, &size) == 1, "SHA-256 finalization");
        std::ostringstream out;
        for (unsigned int i = 0; i < size; ++i) out << std::hex << std::setw(2) << std::setfill('0') << int(digest[i]);
        return out.str();
    }
    void hashMatches(const fs::path& path, const Json& expected)
    {
        require(sha256(path) == expected.get<std::string>(), "asset hash mismatch: " + path.string());
    }
    JointPosition joint(const Json& value)
    {
        require(value.is_array() && value.size() == 6, "expected six joint values in SI units");
        JointPosition out{};
        for (size_t i = 0; i < 6; ++i)
        {
            require(value[i].is_number() && std::isfinite(value[i].get<double>()), "nonfinite joint value");
            out[i] = value[i].get<double>();
        }
        return out;
    }
    Json array(const JointPosition& q) { return std::vector<double>(q.begin(), q.begin() + 6); }
    Json commandState(MicroiMPC& controller)
    {
        return {{"q", array(controller.estimator().commandPosition())},
                {"v", array(controller.estimator().commandVelocity())},
                {"a", array(controller.estimator().commandAcceleration())}};
    }
    Json verifyAssets(const Json& request)
    {
        const fs::path root = request.at("repo_root").get<std::string>();
        const fs::path manifest_path = request.at("manifest").get<std::string>();
        const auto manifest = read(manifest_path);
        const auto model_path = root / manifest.at("sphere_model").get<std::string>();
        hashMatches(model_path, manifest.at("sphere_model_sha256"));
        const auto model = read(model_path);
        const auto scene = root / manifest.at("scene").get<std::string>();
        const auto arm = root / model.at("arm_urdf").get<std::string>();
        require(fs::equivalent(arm, request.at("arm_urdf").get<std::string>()) &&
                    fs::equivalent(scene.parent_path(), request.at("scene_dir").get<std::string>()),
                "request robot/scene differs from the sphere-field binding");
        hashMatches(scene, manifest.at("scene_sha256"));
        hashMatches(arm, model.at("arm_urdf_sha256"));
        for (const auto& object : manifest.at("objects"))
        {
            hashMatches(root / object.at("mesh").get<std::string>(), object.at("mesh_sha256"));
            hashMatches(root / object.at("urdf").get<std::string>(), object.at("urdf_sha256"));
        }
        const auto field = root / manifest.at("cache_directory").get<std::string>();
        hashMatches(field / "field.json", manifest.at("field_metadata_sha256"));
        hashMatches(field / "controls.float64.bin", manifest.at("control_data_sha256"));
        hashMatches(request.at("reference_points_binary").get<std::string>(), manifest.at("query_data_sha256"));
        const fs::path tiles_path = request.at("tile_metadata").get<std::string>();
        const auto tiles = read(tiles_path);
        require(tiles.at("control_data_sha256") == manifest.at("control_data_sha256") &&
                    tiles.at("field_metadata_sha256") == manifest.at("field_metadata_sha256"),
                "selection tile identity");
        hashMatches(tiles_path.parent_path() / tiles.at("data_file").get<std::string>(), tiles.at("data_sha256"));
        if (request.contains("tiled_controls"))
        {
            const fs::path path = request.at("tiled_controls").get<std::string>();
            const auto tiled = read(path);
            require(tiled.at("source_data_sha256") == manifest.at("control_data_sha256") &&
                        tiled.at("source_metadata_sha256") == manifest.at("field_metadata_sha256") &&
                        tiled.at("bitwise_round_trip").get<bool>(),
                    "tiled field identity");
            hashMatches(path.parent_path() / tiled.at("data_file").get<std::string>(), tiled.at("data_sha256"));
        }
        return {{"robot_urdf_sha256", sha256(arm)},
                {"scene_sha256", sha256(scene)},
                {"sphere_model_sha256", sha256(model_path)},
                {"field_binding_sha256", sha256(manifest_path)}};
    }
    void verifyFreshCommand(const Json& session)
    {
        require(
            session.at("initial_command_source") == "controller_accepted_command_at_rest",
            "hardware startup needs the controller's accepted command at rest, not servo feedback or offline START");
        const double stamp = session.at("initial_command_unix_s").get<double>();
        const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        require(std::isfinite(stamp) && stamp <= now + .5 && now - stamp <= 30,
                "initial accepted-command snapshot is stale (maximum age 30 seconds)");
    }
    Json verifyHardwareModel(const Json& session, const fs::path& urdf, const robot_model::RobotModelAdapter& model)
    {
        const fs::path path = session.at("hardware_profile_path").get<std::string>();
        hashMatches(path, session.at("hardware_profile_sha256"));
        const auto profile = read(path);
        require(profile.at("schema") == "microimpc.agilebot-hardware.v1" && profile.at("read_only") == true,
                "require a read-only hardware profile");
        const double stamp = profile.at("observed_unix_s").get<double>();
        const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        require(std::isfinite(stamp) && stamp <= now + .5 && now - stamp <= 30,
                "hardware profile is stale; repeat read-only inspection");
        require(profile.at("controller_ip") == session.at("controller_ip"), "hardware profile controller IP differs");
        const auto name = profile.at("robot").at("robotModel").get<std::string>();
        require(name == "GBT-C12A" || name == "GBT-C12B", "unsupported cabinet robot identity");
        const auto expected = name == "GBT-C12A" ? "Agilebot_GBT_C12A" : "Agilebot_GBT_C12B";
        require(model.moraRobot()->GetRobotName() == expected,
                "connected cabinet model does not match loaded URDF; do not reuse another robot's sphere binding");
        const auto& physical = profile.at("limits");
        const auto& limits = model.jointLimit();
        require(physical.at("dof") == limits.dof, "hardware/model axis count differs");
        for (std::size_t axis = 0; axis < limits.dof; ++axis)
        {
            for (const auto* field : {"position_min", "position_max", "velocity_max", "acceleration_max", "jerk_max"})
                require(physical.at(field).size() == limits.dof && physical.at(field).at(axis).is_number() &&
                            std::isfinite(physical.at(field).at(axis).get<double>()), "invalid cabinet limits");
            require(limits.position_min[axis] >= physical.at("position_min").at(axis).get<double>() - 1e-9 &&
                        limits.position_max[axis] <= physical.at("position_max").at(axis).get<double>() + 1e-9 &&
                        limits.velocity_max[axis] <= physical.at("velocity_max").at(axis).get<double>() + 1e-9 &&
                        limits.acceleration_max[axis] <= physical.at("acceleration_max").at(axis).get<double>() + 1e-9 &&
                        limits.jerk_max[axis] <= physical.at("jerk_max").at(axis).get<double>() + 1e-9,
                    "model bounds exceed the cabinet's current physical limits");
        }
        if (name == "GBT-C12B")
        {
            const auto source = read(urdf.parent_path() / "model_source.json");
            const auto proof = read(urdf.parent_path() / "mora_validation.json");
            hashMatches(urdf, source.at("urdf_sha256"));
            hashMatches(urdf, proof.at("urdf_sha256"));
            hashMatches(urdf.parent_path() / "fk_validation.json", proof.at("fk_capture_sha256"));
            require(proof.at("passed") == true && proof.at("hardware_profile_sha256") == source.at("hardware_profile_sha256") &&
                        source.at("robot_hardware") == profile.at("robot").at("robotHardware") &&
                        source.at("controller_version") == profile.at("controller_version") && source.at("dh") == profile.at("dh"),
                    "C12B FK proof, hardware revision, software version or DH differs");
        }
        return {{"robot_model", name}, {"profile_sha256", sha256(path)}, {"limits_within_controller", true},
                {"control_status", profile.at("control_status")}, {"general_version", profile.at("general_version")}};
    }
    void run(const Json& request, const Json& session, bool validate_only, Json& result)
    {
        require(session.at("schema") == "microimpc.virtual-realtime-session.v1", "unsupported session schema");
        require(session.at("environment_mode") == "virtual" && session.at("virtual_scene_frame") == "robot_base",
                "this entry requires static virtual obstacles expressed in the robot-base frame");
        const auto mode = session.at("transport").get<std::string>();
        require(mode == "recording" || mode == "mock" || mode == "agilebot", "unknown transport mode");
        const bool hardware = mode == "agilebot";
        require(
            !hardware || !request.contains("feedback_control"),
            "feedback experiment is mock-only until hardware timestamp and servo-model identification are validated");
        if (request.contains("feedback_control") &&
            request.at("feedback_control").value("mode", std::string("disabled")) != "disabled")
            require(mode == "mock" && session.value("use_feedback", false) &&
                        session.value("trajectory_clock_verified", false),
                    "feedback control requires mock UDP and an explicitly verified trajectory clock");
        const double queued_work_cap = session.value("queued_work_cap_s", 0.0);
        require(std::isfinite(queued_work_cap) && queued_work_cap >= 0 &&
                    (queued_work_cap == 0 || (queued_work_cap >= .016 && queued_work_cap <= .032)),
                "queued work cap must be zero or in [0.016, 0.032] seconds");
        require(queued_work_cap == 0 || (mode == "mock" && session.value("use_feedback", false) &&
                    session.value("trajectory_clock_verified", false) && request.contains("feedback_control") &&
                    request.at("feedback_control").value("mode", std::string()) == "closed_loop" &&
                    !session.value("feedback_fault_probe", false)),
                "queued work cap requires mock closed-loop feedback and a verified clock; not a fault-isolation probe");
        const bool tcp = mode != "recording";
        const bool low_latency = experiment::lowLatencyProfile(request, mode);
        require(!request.contains("cpu_residency_duty_percent") || request.at("cpu_residency_duty_percent").is_number_integer(),
                "CPU residency duty must be an integer percent");
        const int residency_duty = request.value("cpu_residency_duty_percent",100);
        require(residency_duty >= 1 && residency_duty <= 100,"CPU residency duty must be in 1..100 percent");
        require(residency_duty == 100 || (mode == "mock" &&
                    request.value("runtime_profile",std::string()) == "feedback_low_latency"),
                "reduced CPU residency duty requires the mock feedback_low_latency profile");
        const int feedback_cpu = session.value("feedback_receiver_cpu", -1);
        if(session.contains("feedback_receiver_realtime_priority") &&
           !session.at("feedback_receiver_realtime_priority").is_number_integer())
            throw std::invalid_argument("feedback receiver priority must be an integer");
        const int feedback_priority=session.value("feedback_receiver_realtime_priority",0);
        require(feedback_cpu >= -1 && feedback_cpu < CPU_SETSIZE, "invalid feedback receiver CPU");
        if (feedback_cpu >= 0)
        {
            cpu_set_t allowed;
            CPU_ZERO(&allowed);
            require(feedback_cpu < CPU_SETSIZE &&
                        pthread_getaffinity_np(pthread_self(), sizeof(allowed), &allowed) == 0 &&
                        CPU_ISSET(feedback_cpu, &allowed),
                    "feedback receiver CPU is outside the original allowed mask");
        }
        const auto execution_cpus = experiment::requestedQueryCpus(request);
        result["runtime_profile"] = request.value("runtime_profile", std::string("baseline"));
        const bool feedback_shared_cpu=experiment::validateFeedbackSchedule(request,session,mode,execution_cpus);
        result["validation_only"] = validate_only;
        result["query_realtime"] = {{"enabled", false}};
        result["cpu_residency"] = {{"enabled", false}, {"requested", low_latency}, {"threads_joined", true}};
        const auto start = joint(session.at("initial_command_rad"));
        require(jointMaxAbsValue(joint(session.at("initial_velocity_rad_s"))) == 0 &&
                    jointMaxAbsValue(joint(session.at("initial_acceleration_rad_s2"))) == 0,
                "initial command must be at rest for startup hold packets");
        const double speed = session.value("speed_scale", .1);
        const double max_step = session.value("maximum_target_step_rad", .05);
        const double max_duration = session.value("max_duration_s", 30.0);
        require(std::isfinite(speed) && speed > 0 && speed <= 1 && std::isfinite(max_step) && max_step > 0 &&
                    std::isfinite(max_duration) && max_duration > 0 && max_duration <= 600,
                "invalid session limits");
        const auto& targets = session.at("targets");
        require(targets.is_array() && !targets.empty() && targets.size() <= 64, "provide 1..64 explicit joint targets");
        std::vector<JointPosition> goals;
        auto previous = start;
        for (const auto& target : targets)
        {
            auto q = joint(target.at("position"));
            require(jointMaxAbsDiff(q, previous) <= max_step, "target exceeds session's maximum joint step");
            goals.push_back(q);
            previous = q;
        }
        const int query_workers = request.value("query_workers", 0);
        const int qp_iterations = request.value("max_solver_iterations", 0);
        const int repair_iterations = request.value("hpipm_primal_polish_iterations", 0);
        const bool virtual_capped = !hardware && (qp_iterations == 7 || qp_iterations == 8) &&
                                    repair_iterations >= 32 && repair_iterations <= 128;
        const bool augmented_experiment = mode == "mock" && request.contains("feedback_control") &&
            request.at("feedback_control").value("mode", std::string()) == "closed_loop";
        // The baseline remains frozen. Only an explicit complete low-latency
        // profile admits the measured four-lane/checkpoint combination online.
        require(request.value("horizon", 0) == 32 &&
                    (query_workers == 7 || (low_latency && query_workers == 4) ||
                     (!hardware && query_workers >= 1 && query_workers <= 8)) &&
                    (!hardware || request.value("query_hedge_us", 0) == 0) &&
                    ((qp_iterations == 8 && repair_iterations == 32) || virtual_capped) &&
                    (!hardware || !request.value("hpipm_capped_hessian_repair", false)) &&
                    request.value("hpipm_speed_mode", false) && request.value("hpipm_constraint_generation", false) &&
                    (augmented_experiment || request.value("hpipm_lqr_row_hint", false)) && request.value("accept_primal_feasible_qp", false),
                "request must use working_set8 or the virtual bounded7/8 profile");
        require(!hardware || (request.value("clearance_validation", true) &&
                              request.value("candidate_rows_below_m", -1.0) == -1.0),
                "experimental candidate rows require a virtual session");
        require(!hardware || request.value("hpipm_geometry_backoff_m", 0.0) == 0.0,
                "experimental geometry backoff requires a virtual session");
        require(!hardware || low_latency || request.value("hpipm_primal_check_after", 0) == 0,
                "experimental primal checkpoint requires a virtual session");
        const auto identity = verifyAssets(request);
        result["model_identity"] = identity;
        if (hardware)
        {
            require(session.at("model_identity") == identity, "operator model identity does not match loaded assets");
            for (const auto* key : {"robot_model_confirmed", "identity_joint_mapping_confirmed",
                                    "bare_flange_confirmed", "virtual_base_frame_confirmed", "trajectory_mode_ready"})
                require(session.value(key, false), std::string("confirm hardware session field: ") + key);
        }
        MicroiMPC controller;
        checked(controller.loadRobotModel(request.at("arm_urdf").get<std::string>()));
        if (hardware)
        {
            result["hardware_model_check"] = verifyHardwareModel(session, request.at("arm_urdf").get<std::string>(), controller.model());
            require(validate_only || result.at("hardware_model_check").at("control_status") != 2,
                    "cabinet is in ESTOP; no trajectory connection opened");
        }
        auto limits = controller.model().jointLimit();
        require(limits.dof == 6, "Agilebot transport requires six joints");
        for (size_t j = 0; j < limits.dof; ++j)
        {
            limits.velocity_max[j] *= speed;
            limits.acceleration_max[j] *= speed;
            limits.jerk_max[j] *= speed;
        }
        controller.model().setJointLimit(limits);
        auto config = experiment::targetSequenceConfig(request);
        checked(controller.configure(config));
        require(safety::checkAnalyticState(limits, start, {}, {}, {}).valid, "initial command exceeds physical limits");
        for (const auto& q : goals)
            require(safety::checkAnalyticState(limits, q, {}, {}, {}).valid, "target exceeds physical joint limits");
        collision::SceneLoaderOptions scene_options;
        scene_options.load_flange_tools = false;
        checked(controller.loadScene(request.at("scene_dir").get<std::string>(), scene_options));
        auto provider = std::make_shared<experiment::BsplineProvider>(request);
        checked(controller.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        if(config.feedback.qp_parallel_rows && config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop)
            checked(controller.setFeedbackStageExecutor([provider](std::size_t count,const mpc::FeedbackStageTask& task)
            {provider->runStageTasks(count,task);}));
        controller.reset(start);
        checked(controller.updateTarget(goals.front()));
        result["initial_state"] = commandState(controller);
        if (config.feedback.mode == estimation::FeedbackControlMode::kClosedLoop)
        {
            estimation::ServoPredictionState warm;
            warm.valid = true;
            warm.version = 1;
            warm.internal_position = warm.position = start;
            warm.fixed_prefix = {start};
            warm.fixed_prefix_velocity = {{}};
            checked(controller.setServoPrediction(warm));
        }
        std::optional<experiment::CallerAffinity> caller_affinity;
        for (int i = 0; i < 2; ++i)
        {
            checked(controller.prepareStep());
            if (i == 0) caller_affinity.emplace(request);
        }
        result["speed_scale"] = speed;
        result["joint_limits"] = {{"dof", limits.dof},
                                  {"q_min", array(limits.position_min)},
                                  {"q_max", array(limits.position_max)},
                                  {"v_max", array(limits.velocity_max)},
                                  {"a_max", array(limits.acceleration_max)},
                                  {"jerk_max", array(limits.jerk_max)}};
        result["horizon"] = config.mpc.horizon;
        result["control_period_s"] = config.control_period;
        result["prediction_sampling"] = experiment::predictionSamplingSummary(
            config.mpc.horizon, config.cbf.prediction.segment_samples, config.control_period,
            config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop ? config.feedback.execution_segment_samples : 0,
            config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop ? 2 : 1);
        const bool closed = config.feedback.mode == estimation::FeedbackControlMode::kClosedLoop;
        result["prediction_sampling"]["trajectory_roles"] = closed ? 2 : 1;
        result["prediction_sampling"]["scope"] =
            "future knots/interiors PER trajectory role; closed loop checks command and actual, plus fixed prefix";
        result["feedback_solver_effective"] = {
            {"enabled", closed},
            {"state_dimension", 4 * limits.dof},
            {"input_dimension", limits.dof},
            {"riccati_algorithm", "classical"},
            {"native_mode", config.mpc.hpipm_speed_mode ? "SPEED" : "BALANCE"},
            {"mu0", config.mpc.hpipm_mu0 > 0 ? config.mpc.hpipm_mu0 : .1},
            {"state_scaling", config.mpc.hpipm_state_scaling},
            {"geometry_row_scale", config.feedback.qp_geometry_row_scale},
            {"factored_geometry", config.feedback.qp_factored_geometry},
            {"velocity_coordinates", config.feedback.qp_velocity_coordinates},
            {"seed_repair_budget", config.feedback.qp_seed_repair_budget},
            {"condensed_horizon", config.feedback.qp_condensed_horizon > 0 ? config.feedback.qp_condensed_horizon : config.mpc.horizon},
            {"extend_terminal_jerk", config.feedback.extend_terminal_jerk},
            {"refresh_stationary_seed", config.feedback.refresh_stationary_seed},
            {"reuse_geometry_storage", config.feedback.reuse_geometry_storage},
            {"qp_feasibility_proposals", config.feedback.qp_feasibility_proposals},
            {"candidate_geometry_rows", config.feedback.candidate_geometry_rows},
            {"relinearize_first_improvement", config.feedback.relinearize_first_improvement},
            {"qp_joint_row_repair", config.feedback.qp_joint_row_repair},
            {"qp_riccati_metric", config.feedback.qp_riccati_metric},
            {"qp_parallel_rows", config.feedback.qp_parallel_rows},
            {"slack_initialization_override",config.feedback.qp_slack_initialization},
            {"execution_segment_samples",config.feedback.execution_segment_samples},
            {"geometry_backoff_m",config.mpc.hpipm_geometry_backoff_m},
            {"tail_affine_clearance_guard_m",config.feedback.qp_tail_clearance_guard_m},
            {"merit_tail_clearance_reserve",config.feedback.merit_tail_clearance_reserve},
            {"tail_guard_scope","stages 1..N-1 affine rows only; first segment and nonlinear acceptance retain declared clearance"},
            {"fresh_interior_floor",config.feedback.qp_slack_initialization==3 ? 1e-8 : 0},
            {"fresh_interior_requires_feasible_native_primal",true},
            {"fresh_interior_multiplier_rule","mode 3 only: mu0/max(1,t); current native rows; no old duals"},
            {"stationary_seed_rule", {{"max_command_velocity_rad_s",.01},{"max_command_acceleration_rad_s2",.02},
                                      {"min_actual_goal_error_rad",.01}}},
            {"terminal_seed_rule", config.feedback.extend_terminal_jerk ? "previous_jerk_projected_into_command_endpoint_boxes" : "zero_jerk"},
            {"reuse_rows", config.feedback.qp_reuse_rows},
            {"mask_redundant_sides", config.feedback.qp_mask_redundant_sides},
            {"checkpoint_repair_projection_budget", std::min(32, config.mpc.hpipm_primal_polish_iterations)},
            {"checkpoint_repair_projection_chunk", config.feedback.qp_joint_row_repair ? 16 : 8},
            {"joint_repair_plane_capacity", config.feedback.qp_joint_row_repair ? 16 : 0},
            {"constraint_generation", config.mpc.hpipm_constraint_generation},
            {"constraint_selection", "anchor clearance plus retained violated original rows"},
            {"reference_row_hint", config.mpc.hpipm_reference_row_hint},
            {"lqr_row_hint", config.mpc.hpipm_lqr_row_hint && config.feedback.qp_lqr_seed},
            {"hint_cap_per_stage", 8},
            {"reference_row_hint_cap_per_stage", 8},
            {"constraint_margin_m", config.mpc.hpipm_constraint_margin_m},
            {"maximum_qp_iterations", config.feedback.maximum_qp_iterations},
            {"qp_warm_start", config.feedback.qp_warm_start},
            {"qp_lqr_seed", config.feedback.qp_lqr_seed},
            {"qp_primal_check_after", config.feedback.qp_primal_check_after},
            {"maximum_scp_iterations", config.cbf.prediction.max_iterations},
            {"maximum_backtracking_steps", config.cbf.prediction.backtracking_steps},
            {"accept_primal_feasible_qp", config.cbf.prediction.accept_primal_feasible_qp},
            {"geometry_margin_m", config.feedback.geometry_margin_m},
            {"position_uncertainty_rad", config.feedback.position_uncertainty_rad}};
        result["prepared"] = true;
        result["feedback_control"] = request.value("feedback_control", Json{{"mode", "disabled"}});
        result["feedback_scope"] = "identified first-order servo plus observed bias; mock/virtual validation only";
        if (validate_only) return;

        transport::RecordingTransport recorder;
        transport::AgilebotClientConfig client_config;
        client_config.controller_ip = session.value("controller_ip", std::string());
        const int tcp_port = session.value("tcp_port", int(constants::kAgilebotTrajectoryPort));
        const int udp_port = session.value("udp_port", int(constants::kAgilebotFeedbackPort));
        require(tcp_port >= 1 && tcp_port <= 65535 && udp_port >= 0 && udp_port <= 65535, "invalid TCP/UDP port");
        client_config.tcp_port = static_cast<uint16_t>(tcp_port);
        client_config.udp_port = static_cast<uint16_t>(udp_port);
        client_config.ack_timeout_s = session.value("ack_timeout_s", .020);
        require(std::isfinite(client_config.ack_timeout_s) && client_config.ack_timeout_s > 0 &&
                    client_config.ack_timeout_s <= .1,
                "ACK timeout must be in (0, 0.1] seconds");
        if (mode == "mock") require(client_config.controller_ip == "127.0.0.1", "mock transport is loopback only");
        if (hardware) require(!client_config.controller_ip.empty(), "provide a hardware controller IPv4 address");
        transport::AgilebotRealtimeClient client(client_config);
        ExceptionStop exception_stop{client};
        transport::RealtimeTransport& bus = tcp ? static_cast<transport::RealtimeTransport&>(client)
                                                : static_cast<transport::RealtimeTransport&>(recorder);
        RealtimeLoopConfig loop;
        loop.period_s = .016;
        loop.points_per_segment = 16;
        loop.sample_period_s = .001;
        loop.verify_micro_trajectory = true;
        loop.segment_wall_budget_s = .016;
        loop.max_consecutive_overruns = 0;
        loop.queued_work_cap_s = queued_work_cap;
        if (queued_work_cap > 0) loop.max_consecutive_overruns = 1;
        loop.max_duration_s = max_duration;
        loop.settle_rad = 1e-4;
        loop.settle_velocity_rad_s = 2e-4;
        loop.settle_acceleration_rad_s2 = 1e-3;
        loop.settle_cycles = 5;
        loop.startup_hold_segments = 2;
        if (session.value("feedback_fault_probe", false))
        {
            require(mode == "mock" && config.feedback.mode != estimation::FeedbackControlMode::kDisabled &&
                        std::all_of(goals.begin(), goals.end(),
                                    [&](const auto& q) { return jointMaxAbsDiff(q, start) == 0; }),
                    "feedback fault isolation requires a mock and stationary targets");
            loop.check_settle = false;
            loop.startup_hold_segments = 8;
            loop.segment_wall_budget_s = .100;
        }
        result["non_ack_work_budget_s"] = loop.segment_wall_budget_s;
        result["queued_work_budget"] = {{"enabled", queued_work_cap > 0}, {"cap_s", queued_work_cap},
            {"clock_guard_s", .005}, {"send_reserve_s", .003},
            {"maximum_consecutive_nominal_overruns", loop.max_consecutive_overruns},
            {"scope", "ACKed history tail minus conservative host/feedback progress; mock verified-clock experiment"}};
        result["startup_hold_segments"] = loop.startup_hold_segments;
        result["feedback_fault_probe"] = session.value("feedback_fault_probe", false);
        loop.use_feedback = session.value("use_feedback", false);
        loop.feedback_receiver_cpu = feedback_cpu;
        loop.feedback_receiver_realtime_priority = feedback_priority;
        if(feedback_priority) loop.feedback_receiver_setup=[feedback_shared_cpu]
        {
            try { experiment::authorizeFeedbackReceiverRealtime(feedback_shared_cpu); return Result<void>::success(); }
            catch(const std::exception& e) { return Result<void>::failure(ErrorCode::kSessionNotReady,e.what()); }
        };
        result["feedback_receiver"] = {{"enabled", config.feedback.mode != estimation::FeedbackControlMode::kDisabled},
                                       {"requested_cpu", feedback_cpu},
                                       {"requested_priority",feedback_priority},
                                       {"shared_query_cpu",feedback_shared_cpu},
                                       {"scheduling", feedback_priority ? "SCHED_RR" : "SCHED_OTHER"},
                                       {"verification","receiver checks requested policy/priority at startup; mismatch rejects"}};
        require(config.feedback.mode == estimation::FeedbackControlMode::kDisabled ||
                    (mode == "mock" && loop.use_feedback && session.value("trajectory_clock_verified", false)),
                "feedback control requires mock UDP and an explicitly verified trajectory clock");
        loop.sleep = tcp;
        loop.cancel = &cancelled;
        size_t index = 0;
        int target_cycles = 0;
        std::vector<size_t> reached;
        reached.reserve(goals.size());
        auto previous_qp = mpc::hpipmDiagnostics();
        auto previous_feedback_qp = controller.feedbackQpDiagnostics();
        const auto qp_begin = previous_qp;
        auto previous_geometry = provider->timing();
        loop.is_final_goal = [&] { return index + 1 == goals.size(); };
        loop.on_segment = [&](const SegmentDiagnostics& diag)
        {
            if (diag.goal_settled)
            {
                reached.push_back(index);
                if (index + 1 < goals.size())
                {
                    ++index;
                    checked(controller.updateTarget(goals[index]));
                }
                target_cycles = 0;
            }
            else if (++target_cycles >= 450)
                throw std::runtime_error("target cycle limit");
            previous_qp = mpc::hpipmDiagnostics();
            previous_feedback_qp = controller.feedbackQpDiagnostics();
            previous_geometry = provider->timing();
        };
        loop.before_send = [&]
        {
            if (hardware) verifyFreshCommand(session);
            if (tcp)
            {
                result["tcp_connection_attempted"] = true;
                checked(client.connect());
                if (loop.use_feedback) checked(client.subscribeJointStream());
                checked(client.enterTrajectoryControl());
                result["tcp_opened"] = true;
                result["robot_transport_opened"] = hardware;
            }
        };
        RealtimeLoop runner;
        experiment::CpuResidency residency(low_latency, execution_cpus, max_duration + 30, &cancelled, residency_duty);
        const auto run_result = [&]
        {
            try
            {
                experiment::QueryRealtimeSchedule realtime(
                    request, query_workers - int(request.value("query_caller_participates", false)), mode);
                auto outcome = runner.run(controller, bus, loop);
                result["query_realtime"] = realtime.finish();
                result["cpu_residency"] = residency.finish();
                return outcome;
            }
            catch (...)
            {
                result["cpu_residency"] = residency.finish();
                throw;
            }
        }();
        const auto qp_end = mpc::hpipmDiagnostics();
        const auto augmented = controller.feedbackQpDiagnostics();
        result["feedback_qp_totals"] = {
            {"scope", "augmented backend including warmup; original qp_totals excludes this backend"},
            {"calls", augmented.calls},
            {"iterations", augmented.iterations},
            {"ipm_calls", augmented.ipm_calls},
            {"primal_checks", augmented.primal_checks},
            {"primal_early_stops", augmented.primal_early_stops},
            {"continuations", augmented.continuations},
            {"lqr_accepts", augmented.lqr_accepts},
            {"constraint_refinements", augmented.constraint_refinements},
            {"full_fallbacks", augmented.full_fallbacks},
            {"repair_projections", augmented.repair_projections},
            {"seed_repair_projections", augmented.seed_repair_projections},
            {"seed_repair_successes", augmented.seed_repair_successes},
            {"native_view_creates", augmented.native_view_creates},
            {"native_view_reuses", augmented.native_view_reuses},
            {"stationary_seed_refreshes", augmented.stationary_seed_refreshes},
            {"infeasible_anchor_proposals", augmented.infeasible_anchor_proposals},
            {"fresh_interior_starts",augmented.fresh_interior_starts},
            {"fresh_interior_fallbacks",augmented.fresh_interior_fallbacks},
            {"metric_riccati_directions",augmented.metric_riccati_directions},
            {"metric_dense_directions",augmented.metric_dense_directions},
            {"parallel_row_batches",augmented.parallel_row_batches},
            {"parallel_row_worker_cpu_ms",augmented.parallel_row_worker_cpu_ms},
            {"native_voluntary_switches", augmented.native_voluntary_switches},
            {"native_involuntary_switches", augmented.native_involuntary_switches},
            {"ipm_voluntary_switches", augmented.ipm_voluntary_switches},
            {"ipm_involuntary_switches", augmented.ipm_involuntary_switches},
            {"cpu_counter_failures", augmented.cpu_counter_failures},
            {"seed_repair_ms", augmented.seed_repair_ms},
            {"condensing_ms", augmented.condensing_ms},
            {"expansion_ms", augmented.expansion_ms},
            {"row_hint_matches", augmented.row_hint_matches},
            {"masked_sides", augmented.masked_sides},
            {"repair_ms", augmented.repair_ms},
            {"checkpoint_ms", augmented.checkpoint_ms},
            {"last_checkpoint_rejection", augmented.last_checkpoint_rejection},
            {"assembly_ms", augmented.assembly_ms},
            {"assembly_rows_ms", augmented.assembly_rows_ms},
            {"assembly_seed_ms", augmented.assembly_seed_ms},
            {"assembly_selection_ms", augmented.assembly_selection_ms},
            {"assembly_native_ms", augmented.assembly_native_ms},
            {"assembly_native_cpu_ms", augmented.assembly_native_cpu_ms},
            {"assembly_phase_cpu_ms",augmented.assembly_phase_cpu_ms},
            {"assembly_phase_voluntary_switches",augmented.assembly_phase_voluntary_switches},
            {"assembly_phase_involuntary_switches",augmented.assembly_phase_involuntary_switches},
            {"ipm_cpu_ms", augmented.ipm_cpu_ms},
            {"ipm_ms", augmented.ipm_ms},
            {"original_rows", augmented.original_rows},
            {"selected_rows", augmented.selected_rows}};
        result["qp_totals"] = {
            {"scope", "since external warmup, includes RealtimeLoop startup"},
            {"calls", qp_end.calls - qp_begin.calls},
            {"ipm_calls", qp_end.ipm_calls - qp_begin.ipm_calls},
            {"ipm_ms", qp_end.ipm_ms - qp_begin.ipm_ms},
            {"primal_checks", qp_end.primal_checks - qp_begin.primal_checks},
            {"primal_early_stops", qp_end.primal_early_stops - qp_begin.primal_early_stops},
            {"primal_continuations", qp_end.primal_continuations - qp_begin.primal_continuations},
            {"primal_descent_rejections", qp_end.primal_descent_rejections - qp_begin.primal_descent_rejections},
            {"primal_preserved_small_interior",
             qp_end.primal_preserved_small_interior - qp_begin.primal_preserved_small_interior},
            {"primal_check_ms", qp_end.primal_check_ms - qp_begin.primal_check_ms},
            {"repair_projections", qp_end.primal_polish_projections - qp_begin.primal_polish_projections},
            {"metric_projections",
             qp_end.primal_polish_metric_projections - qp_begin.primal_polish_metric_projections}};
        const bool scheduler_valid = !result["query_realtime"].at("enabled").get<bool>() ||
                                     (result["query_realtime"].at("effective_before_restore").get<bool>() &&
                                      result["query_realtime"].at("restore_errors") == 0);
        const bool residency_valid =
            !low_latency ||
            (!result["cpu_residency"].at("expired").get<bool>() &&
             std::all_of(result["cpu_residency"].at("workers").begin(), result["cpu_residency"].at("workers").end(),
                         [](const auto& worker) { return worker.at("timing_valid").template get<bool>(); }));
        result["final_state"] = commandState(controller);
        result["all_reached"] = run_result && run_result.value.settled && reached.size() == goals.size() &&
                                scheduler_valid && residency_valid;
        result["reached_target_indices"] = reached;
        result["failure"] =
            run_result ? (result.at("all_reached").get<bool>() ? "" : run_result.value.message) : run_result.message;
        if (!scheduler_valid) result["failure"] = "query real-time scheduling was demoted or could not restore";
        if (!residency_valid) result["failure"] = "CPU residency expired or its resource accounting failed";
        const auto diagnostic = [](const SegmentDiagnostics& d) -> Json
        {
            return {{"seq", d.seq},
                    {"points", d.points},
                    {"last_fragment", d.last_fragment},
                    {"goal_settled", d.goal_settled},
                    {"solve_ms", d.solve_ms},
                    {"fill_ms", d.plan_ms},
                    {"solver_converged", d.solver_converged},
                    {"gate_ms", d.gate_ms},
                    {"send_ms", d.send_ms},
                    {"ack_ms", d.ack_ms},
                    {"callback_ms", d.callback_ms},
                    {"work_ms", d.work_ms},
                    {"nominal_work_budget_ms", d.nominal_work_budget_ms},
                    {"effective_work_budget_ms", d.effective_work_budget_ms},
                    {"confirmed_queue_headroom_ms", d.confirmed_queue_headroom_ms},
                    {"queue_headroom_before_send_ms", d.queue_headroom_before_send_ms},
                    {"cycle_ms", d.cycle_ms},
                    {"feedback_version", d.feedback_version},
                    {"feedback_age_ms", d.feedback_age_ms},
                    {"feedback_prefix_ms", d.feedback_prefix_ms},
                    {"feedback_bias", array(d.feedback_bias)},
                    {"feedback_position", array(d.feedback_position)},
                    {"limit_ratio", d.max_limit_ratio}};
        };
        result["trace"] = Json::array();
        for (const auto& d : runner.diagnostics()) result["trace"].push_back(diagnostic(d));
        result["failed_attempt"] = runner.failedAttempt() ? diagnostic(*runner.failedAttempt()) : Json(nullptr);
        result["failed_attempt_timing_scope"] =
            "failed attempt, includes failure/stop handling; a callback failure can follow send/commit; completed phase measurements retained";
        if (runner.failedAttempt())
        {
            const auto qp = mpc::hpipmDiagnostics();
            const auto feedback_qp = controller.feedbackQpDiagnostics();
            const auto geometry = provider->timing();
            result["failed_attempt_phases"] = {
                {"scope", "query/QP counter differences since the preceding on_segment callback"},
                {"geometry_batch_ms", 1000 * (geometry.batch_wall - previous_geometry.batch_wall)},
                {"geometry_minor_faults", geometry.minor_faults - previous_geometry.minor_faults},
                {"geometry_major_faults", geometry.major_faults - previous_geometry.major_faults},
                {"geometry_voluntary_switches", geometry.voluntary_switches - previous_geometry.voluntary_switches},
                {"geometry_involuntary_switches", geometry.involuntary_switches - previous_geometry.involuntary_switches},
                {"geometry_caller_work_ms", 1000*(geometry.caller_work - previous_geometry.caller_work)},
                {"geometry_caller_cpu_ms", 1000*(geometry.caller_cpu - previous_geometry.caller_cpu)},
                {"geometry_critical_cpu_ms", 1000 * (geometry.critical_cpu - previous_geometry.critical_cpu)},
                {"geometry_critical_wake_ms", 1000 * (geometry.critical_wake - previous_geometry.critical_wake)},
                {"geometry_critical_environment_ms",
                 1000 * (geometry.critical_environment - previous_geometry.critical_environment)},
                {"geometry_critical_self_ms", 1000 * (geometry.critical_self - previous_geometry.critical_self)},
                {"qp_assembly_ms", qp.assembly_ms - previous_qp.assembly_ms},
                {"feedback_qp_calls", feedback_qp.calls - previous_feedback_qp.calls},
                {"feedback_qp_iterations", feedback_qp.iterations - previous_feedback_qp.iterations},
                {"feedback_qp_ipm_calls", feedback_qp.ipm_calls - previous_feedback_qp.ipm_calls},
                {"feedback_qp_original_rows", feedback_qp.original_rows - previous_feedback_qp.original_rows},
                {"feedback_qp_selected_rows", feedback_qp.selected_rows - previous_feedback_qp.selected_rows},
                {"feedback_qp_constraint_refinements", feedback_qp.constraint_refinements - previous_feedback_qp.constraint_refinements},
                {"feedback_qp_full_fallbacks", feedback_qp.full_fallbacks - previous_feedback_qp.full_fallbacks},
                {"feedback_qp_repair_projections", feedback_qp.repair_projections - previous_feedback_qp.repair_projections},
                {"feedback_qp_seed_repair_projections", feedback_qp.seed_repair_projections - previous_feedback_qp.seed_repair_projections},
                {"feedback_qp_seed_repair_successes", feedback_qp.seed_repair_successes - previous_feedback_qp.seed_repair_successes},
                {"feedback_qp_native_view_creates", feedback_qp.native_view_creates - previous_feedback_qp.native_view_creates},
                {"feedback_qp_native_view_reuses", feedback_qp.native_view_reuses - previous_feedback_qp.native_view_reuses},
                {"feedback_stationary_seed_refreshes", feedback_qp.stationary_seed_refreshes - previous_feedback_qp.stationary_seed_refreshes},
                {"feedback_infeasible_anchor_proposals", feedback_qp.infeasible_anchor_proposals - previous_feedback_qp.infeasible_anchor_proposals},
                {"feedback_fresh_interior_starts",feedback_qp.fresh_interior_starts-previous_feedback_qp.fresh_interior_starts},
                {"feedback_fresh_interior_fallbacks",feedback_qp.fresh_interior_fallbacks-previous_feedback_qp.fresh_interior_fallbacks},
                {"feedback_metric_riccati_directions",feedback_qp.metric_riccati_directions-previous_feedback_qp.metric_riccati_directions},
                {"feedback_metric_dense_directions",feedback_qp.metric_dense_directions-previous_feedback_qp.metric_dense_directions},
                {"feedback_parallel_row_batches",feedback_qp.parallel_row_batches-previous_feedback_qp.parallel_row_batches},
                {"feedback_parallel_row_worker_cpu_ms",feedback_qp.parallel_row_worker_cpu_ms-previous_feedback_qp.parallel_row_worker_cpu_ms},
                {"feedback_qp_native_voluntary_switches", feedback_qp.native_voluntary_switches - previous_feedback_qp.native_voluntary_switches},
                {"feedback_qp_native_involuntary_switches", feedback_qp.native_involuntary_switches - previous_feedback_qp.native_involuntary_switches},
                {"feedback_qp_ipm_voluntary_switches", feedback_qp.ipm_voluntary_switches - previous_feedback_qp.ipm_voluntary_switches},
                {"feedback_qp_ipm_involuntary_switches", feedback_qp.ipm_involuntary_switches - previous_feedback_qp.ipm_involuntary_switches},
                {"feedback_qp_cpu_counter_failures", feedback_qp.cpu_counter_failures - previous_feedback_qp.cpu_counter_failures},
                {"feedback_qp_seed_repair_ms", feedback_qp.seed_repair_ms - previous_feedback_qp.seed_repair_ms},
                {"feedback_qp_condensing_ms", feedback_qp.condensing_ms - previous_feedback_qp.condensing_ms},
                {"feedback_qp_expansion_ms", feedback_qp.expansion_ms - previous_feedback_qp.expansion_ms},
                {"feedback_qp_row_hint_matches", feedback_qp.row_hint_matches - previous_feedback_qp.row_hint_matches},
                {"feedback_qp_masked_sides", feedback_qp.masked_sides - previous_feedback_qp.masked_sides},
                {"feedback_qp_repair_ms", feedback_qp.repair_ms - previous_feedback_qp.repair_ms},
                {"feedback_qp_checkpoint_ms", feedback_qp.checkpoint_ms - previous_feedback_qp.checkpoint_ms},
                {"feedback_qp_assembly_ms", feedback_qp.assembly_ms - previous_feedback_qp.assembly_ms},
                {"feedback_qp_assembly_rows_ms", feedback_qp.assembly_rows_ms - previous_feedback_qp.assembly_rows_ms},
                {"feedback_qp_assembly_seed_ms", feedback_qp.assembly_seed_ms - previous_feedback_qp.assembly_seed_ms},
                {"feedback_qp_assembly_selection_ms", feedback_qp.assembly_selection_ms - previous_feedback_qp.assembly_selection_ms},
                {"feedback_qp_assembly_native_ms", feedback_qp.assembly_native_ms - previous_feedback_qp.assembly_native_ms},
                {"feedback_qp_assembly_native_cpu_ms", feedback_qp.assembly_native_cpu_ms - previous_feedback_qp.assembly_native_cpu_ms},
                {"feedback_qp_ipm_cpu_ms", feedback_qp.ipm_cpu_ms - previous_feedback_qp.ipm_cpu_ms},
                {"feedback_qp_ipm_ms", feedback_qp.ipm_ms - previous_feedback_qp.ipm_ms},
                {"qp_metric_projections",
                 qp.primal_polish_metric_projections - previous_qp.primal_polish_metric_projections},
                {"qp_ipm_ms", qp.ipm_ms - previous_qp.ipm_ms},
                {"qp_primal_polish_ms", qp.primal_polish_ms - previous_qp.primal_polish_ms},
                {"qp_primal_checks", qp.primal_checks - previous_qp.primal_checks},
                {"qp_primal_early_stops", qp.primal_early_stops - previous_qp.primal_early_stops},
                {"qp_primal_continuations", qp.primal_continuations - previous_qp.primal_continuations},
                {"qp_primal_descent_rejections", qp.primal_descent_rejections - previous_qp.primal_descent_rejections},
                {"qp_primal_preserved_small_interior",
                 qp.primal_preserved_small_interior - previous_qp.primal_preserved_small_interior},
                {"qp_primal_check_ms", qp.primal_check_ms - previous_qp.primal_check_ms},
                {"qp_ipm_calls", qp.ipm_calls - previous_qp.ipm_calls},
                {"qp_full_fallbacks", qp.constraint_full_fallbacks - previous_qp.constraint_full_fallbacks}};
        if(result.contains("failed_attempt_phases"))
        {
            auto& phases=result["failed_attempt_phases"];
            for(int phase=0;phase<3;++phase)
            {
                phases["assembly_phase_cpu_ms"].push_back(
                    feedback_qp.assembly_phase_cpu_ms[phase]-previous_feedback_qp.assembly_phase_cpu_ms[phase]);
                phases["assembly_phase_voluntary_switches"].push_back(
                    feedback_qp.assembly_phase_voluntary_switches[phase]-previous_feedback_qp.assembly_phase_voluntary_switches[phase]);
                phases["assembly_phase_involuntary_switches"].push_back(
                    feedback_qp.assembly_phase_involuntary_switches[phase]-previous_feedback_qp.assembly_phase_involuntary_switches[phase]);
            }
        }
        }
        result["wire"] = Json::array();
        for (const auto& p : runner.sent())
            result["wire"].push_back({{"seq", p.seq},
                                      {"time_s", p.time_from_start_s},
                                      {"last_fragment", p.last_fragment},
                                      {"q", array(p.position)},
                                      {"v", array(p.velocity)},
                                      {"a", array(p.acceleration)}});
        result["provider"] = provider->statistics();
        if (tcp)
        {
            checked(client.exitTrajectoryControl());
            checked(client.disconnect());
        }
        if (session.value("audit_original_geometry", false))
        {
            // Post-run virtual-geometry audit: outside control timing and
            // after the transport is closed. It cannot change sent commands.
            collision::CollisionQuery auditor;
            checked(auditor.initialize(
                checked(collision::SceneLoader::load(request.at("scene_dir").get<std::string>(), 0, scene_options)),
                config.collision));
            std::vector<collision::ContactRow> rows;
            double environment = INFINITY, self = INFINITY;
            for (const auto& point : runner.sent())
            {
                checked(auditor.query(point.position, rows, false));
                require(!auditor.coverageTruncated(), "post-run geometry audit was truncated");
                for (const auto& row : rows)
                {
                    require(std::isfinite(row.h), "nonfinite post-run geometry clearance");
                    auto& minimum = row.is_self_collision ? self : environment;
                    minimum = std::min(minimum, row.h);
                }
            }
            const bool passed =
                environment >= -config.cbf.prediction.tolerance_m && self >= -config.cbf.prediction.tolerance_m;
            result["original_geometry_audit"] = {
                {"passed", passed},
                {"samples", runner.sent().size()},
                {"scope", "post-run 1 ms samples against original VIRTUAL MORA geometry; outside cycle timing"},
                {"minimum_environment_h_m", std::isfinite(environment) ? Json(environment) : Json(nullptr)},
                {"minimum_self_h_m", std::isfinite(self) ? Json(self) : Json(nullptr)}};
            if (!passed && result.at("failure") == "")
                result["failure"] = "post-run original virtual geometry audit failed";
        }
    }
}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3 || argc > 4 || (argc == 4 && std::string(argv[3]) != "--validate-only"))
    {
        std::cerr << "run_optimized_realtime REQUEST.json SESSION.json [--validate-only]\n";
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    Json session,
        result{
            {"schema", "microimpc.virtual-realtime-result.v1"},
            {"environment_mode", "virtual"},
            {"scope", "real-arm-ready C++ stream with virtual obstacle constraints; no physical obstacle validation"},
            {"robot_transport_opened", false},
            {"tcp_opened", false},
            {"tcp_connection_attempted", false},
            {"prepared", false},
            {"all_reached", false},
            {"failure", ""}};
    try
    {
        session = read(argv[2]);
        const auto request = read(argv[1]);
        result["effective_request"] = request;
        result["session"] = session;
        mora::SetLoggerLevel(mora::LogLevel::kSilence);
        run(request, session, argc == 4, result);
    }
    catch (const std::exception& e)
    {
        result["failure"] = e.what();
    }
    const auto output = session.value("output_json", std::string("optimized_realtime_result.json"));
    std::ofstream stream(output);
    if (!stream)
    {
        std::cerr << "cannot write result " << output << '\n';
        return 1;
    }
    stream << result.dump(2) << '\n';
    std::cout << result.value("failure", "") << '\n';
    return result.at("failure") == "" ? 0 : 1;
}
