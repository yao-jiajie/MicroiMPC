// Offline, caller-side stop-at-target execution for the sphere/B-spline group.
#include "experimental_bspline_provider.h"
#include "query_thread_stats.h"

#include <microi_mpc/mpc/hpipm_solver.h>
#include <microi_mpc/runtime/microi_mpc_runtime.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <microi_mpc/reference/mir_p2p.h>
#include <mora/common/logger_helper.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <ctime>

using namespace microi_mpc;
using Json = nlohmann::json;

namespace
{
    // Optional experiment metadata, collected after warm-up and outside the
    // timed control cycles. Do not change scheduler policy or global settings.
    Json threadSchedulers()
    {
        Json records = Json::array();
        for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task"))
        {
            Json record{{"tid", entry.path().filename().string()}};
            std::ifstream file(entry.path() / "sched");
            std::string line;
            while (std::getline(file, line))
                for (const char* key : {"uclamp.min", "uclamp.max", "effective uclamp.min", "effective uclamp.max", "policy", "prio"})
                {
                    if (line.compare(0, std::char_traits<char>::length(key), key) != 0) continue;
                    const auto separator = line.find(':');
                    if (separator != std::string::npos)
                        record[key] = std::stoll(line.substr(separator + 1));
                }
            records.push_back(std::move(record));
        }
        return records;
    }
    double threadCpuSeconds()
    {
        timespec value{};
        if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value))
            throw std::runtime_error("thread CPU clock failed");
        return value.tv_sec + value.tv_nsec * 1e-9;
    }
    template <class T> T checked(Result<T> result)
    {
        if (!result) throw std::runtime_error(result.message);
        return std::move(result.value);
    }
    void checked(Result<void> result)
    {
        if (!result) throw std::runtime_error(result.message);
    }
    JointPosition joint(const Json& values)
    {
        if (!values.is_array() || values.size() != 6)
            throw std::invalid_argument("each C12A target needs six joint positions [rad]");
        JointPosition result{};
        for (size_t j = 0; j < 6; ++j)
        {
            if (!values[j].is_number() || !std::isfinite(values[j].get<double>()))
                throw std::invalid_argument("joint positions must be finite numbers [rad]");
            result[j] = values[j].get<double>();
        }
        return result;
    }
    Json array(const JointPosition& values)
    {
        return std::vector<double>(values.begin(), values.begin() + 6);
    }
    Json state(MicroiMPC& controller)
    {
        return {{"q", array(controller.estimator().commandPosition())},
                {"v", array(controller.estimator().commandVelocity())},
                {"a", array(controller.estimator().commandAcceleration())}};
    }
    double maxAbs(const JointPosition& values) { return jointMaxAbsDiff(values, {}); }

    Json worldTcp(collision::CollisionQuery& query, const JointPosition& q)
    {
        mora::JointArray joints(6);
        for (int j = 0; j < 6; ++j) joints[j] = q[j];
        const auto& robot = query.scene().robot;
        const mora::SE3 pose = robot->GetUserFrame() * robot->ComputeFK(joints);
        const auto p = pose.translation();
        return {p.x(), p.y(), p.z()};
    }

    Json run(const Json& request)
    {
        constexpr double dt = .016;
        const int horizon = request.value("horizon", 32);
        const int maximum = request.value("maximum_cycles_per_target", 1250);
        const int settle_cycles = request.value("settle_cycles", 3);
        const double position_tolerance = request.value("settle_position_rad", .001);
        const double velocity_tolerance = request.value("settle_velocity_rad_s", .002);
        const double acceleration_tolerance = request.value("settle_acceleration_rad_s2", .01);
        const double cycle_budget_s = request.value("prediction_wall_budget_s", 0.0);
        if (horizon <= 0 || maximum <= 0 || settle_cycles <= 0 ||
            !std::isfinite(position_tolerance) || position_tolerance <= 0 ||
            !std::isfinite(velocity_tolerance) || velocity_tolerance <= 0 ||
            !std::isfinite(acceleration_tolerance) || acceleration_tolerance <= 0)
            throw std::invalid_argument("invalid horizon, cycle limit or settling thresholds");
        if (!std::isfinite(cycle_budget_s) || cycle_budget_s < 0)
            throw std::invalid_argument("invalid control cycle wall budget");
        const auto& targets = request.at("targets");
        if (!targets.is_array() || targets.empty()) throw std::invalid_argument("targets must not be empty");
        const auto start = joint(request.at("start"));
        auto provider = std::make_shared<experiment::BsplineProvider>(request);
        MicroiMPC controller;
        checked(controller.loadRobotModel(request.at("arm_urdf")));
        MicroiMPCConfig config;
        config.control_period = config.mpc.dt = dt;
        config.reference_strategy = reference::ReferenceStrategy::kMir;
        config.mir.mode = reference::MirTrackingMode::kDirect;
        config.mpc.qp_backend = mpc::QpBackend::kHpipm;
        config.mpc.horizon = horizon;
        config.mpc.weight_tracking = 20;
        config.mpc.weight_track_velocity = 2;
        config.mpc.weight_track_acceleration = .5;
        // An instantaneous MIR jerk at a switch is not the constant jerk of
        // the executed 16 ms cubic. State tracking remains active at rest.
        config.mpc.weight_track_jerk = request.value("weight_track_jerk", 0.0);
        config.mpc.solver_eps_abs = config.mpc.solver_eps_rel = 1e-6;
        config.mpc.max_solver_iterations = request.value("max_solver_iterations", 30);
        config.mpc.hpipm_riccati_algorithm = -1;
        config.mpc.hpipm_mu0 = request.value("hpipm_mu0", .1);
        config.mpc.hpipm_split_step = request.value("hpipm_split_step", 1);
        config.mpc.hpipm_speed_mode = request.value("hpipm_speed_mode", false);
        config.mpc.hpipm_scp_hot_start = request.value("hpipm_scp_hot_start", false);
        config.mpc.hpipm_scp_hot_start_max_violation = request.value("hpipm_scp_hot_start_max_violation", 1e-3);
        config.mpc.hpipm_primal_polish_iterations = request.value("hpipm_primal_polish_iterations", 0);
        config.mpc.hpipm_inset_tolerance_fraction = request.value("hpipm_inset_tolerance_fraction", 0.0);
        config.mpc.hpipm_condensed_horizon = request.value("hpipm_condensed_horizon", 0);
        config.mpc.hpipm_dual_warm_start = request.value("hpipm_dual_warm_start", false);
        config.mpc.hpipm_hot_start = request.value("hpipm_hot_start", false);
        config.mpc.hpipm_state_scaling = request.value("hpipm_state_scaling", false);
        config.mpc.hpipm_reachable_screening = true;
        config.mpc.hpipm_constraint_generation = request.value("hpipm_constraint_generation", true);
        config.mpc.hpipm_lqr_row_hint = request.value("hpipm_lqr_row_hint", config.mpc.hpipm_constraint_generation);
        config.mpc.hpipm_constraint_max_refinements = request.value("hpipm_constraint_max_refinements", 1);
        config.mpc.hpipm_reference_row_hint = request.value("hpipm_reference_row_hint", false);
        config.mpc.hpipm_constraint_margin_m = request.value("hpipm_constraint_margin_m", .005);
        config.cbf.enabled = config.cbf.prediction.enabled = true;
        config.cbf.max_rows = request.at("bspline_row_capacity");
        config.cbf.prediction.segment_samples = 4;
        config.cbf.prediction.early_accept = true;
        config.cbf.prediction.compact_qp = true;
        config.cbf.prediction.feasibility_recovery = true;
        config.cbf.prediction.backtracking_steps = request.value("backtracking_steps", 0);
        config.cbf.prediction.correction_projection_iterations = request.value("correction_projection_iterations", 0);
        config.cbf.prediction.near_stationary_cost_tolerance = request.value("near_stationary_cost_tolerance", 0.0);
        config.cbf.prediction.step_tolerance_rad = request.value("step_tolerance_rad", config.cbf.prediction.step_tolerance_rad);
        config.cbf.barrier_length_scale_m = request.value("barrier_length_scale_m", config.cbf.barrier_length_scale_m);
        config.cbf.prediction.trust_region_rad = request.value("trust_region_rad", .1);
        config.cbf.prediction.reuse_feasible_seed = request.value("reuse_feasible_seed", false);
        config.cbf.prediction.terminal_rest = request.value("terminal_rest", false);
        config.cbf.prediction.accept_primal_feasible_qp = request.value("accept_primal_feasible_qp", false);
        config.cbf.prediction.seed_tail_steps = request.value("seed_tail_steps", 0);
        config.cbf.prediction.max_iterations = request.value("prediction_max_iterations",
                                                             config.cbf.prediction.reuse_feasible_seed ? 1 : 3);
        const int candidate_row_cycles = request.value("candidate_row_cycles", 0);
        const bool candidate_rows_after_retry = request.value("candidate_rows_after_retry", false);
        if (candidate_row_cycles < 0) throw std::invalid_argument("negative candidate row cycle count");
        config.collision.safe_distance_m = request.at("safe_distance_m");
        const double terminal_clearance = request.value("terminal_environment_clearance_m", config.collision.safe_distance_m);
        if (!std::isfinite(terminal_clearance) || terminal_clearance < 0 ||
            terminal_clearance > config.collision.safe_distance_m)
            throw std::invalid_argument("terminal environment clearance must be within [0, initial clearance]");
        config.cbf.prediction.environment_clearance_reduction_m = config.collision.safe_distance_m - terminal_clearance;
        config.cbf.prediction.environment_clearance_full_steps = request.value("environment_clearance_full_steps", 1);
        config.collision.activation_distance_m = .060;
        config.collision.self_activation_distance_m = .020;
        config.collision.max_rows = config.collision.max_rows_per_group = 4096;
        checked(controller.configure(config));
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        checked(controller.loadScene(request.at("scene_dir"), options));
        checked(controller.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        controller.reset(start);

        // An independent scene keeps the offline audit outside provider caches.
        collision::CollisionQuery auditor;
        checked(auditor.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"), 0, options)),
                                   config.collision));
        std::vector<cbf::CbfRow> model_rows;
        const auto& limits = controller.model().jointLimit();
        if (request.value("audit_unfiltered_reference", false))
        {
            Json references = Json::array();
            std::vector<collision::ContactRow> rows;
            reference::MirRealtimeSource::Config mir;
            // Coarse offline candidate screening may use up to one control
            // interval; the final sequence audit explicitly requests 1 ms.
            mir.dt = request.value("reference_audit_sample_period_s", .001);
            if (!std::isfinite(mir.dt) || mir.dt <= 0 || mir.dt > dt)
                throw std::invalid_argument("invalid unfiltered reference audit sampling period");
            mir.horizon = static_cast<int>(std::ceil(8.0 / mir.dt));
            mir.speed_scale = 1.0;
            mir.mode = reference::MirTrackingMode::kDirect;
            reference::MirRealtimeSource source(limits, mir);
            for (const auto& target : targets)
            {
                const auto from = joint(target.at("start"));
                const auto goal = joint(target.at("position"));
                const auto velocity = target.contains("start_velocity") ? joint(target.at("start_velocity")) : JointPosition{};
                const auto acceleration = target.contains("start_acceleration") ? joint(target.at("start_acceleration")) : JointPosition{};
                source.reset();
                const auto window = checked(source.trackTo(goal, {}, {}, from, velocity, acceleration, 1));
                Json item{{"name", target.at("name")}, {"environment_collision", false},
                          {"minimum_environment_distance_until_witness_m", nullptr}, {"witness", nullptr}};
                double minimum = INFINITY;
                size_t sampled = 0;
                bool arrived = false;
                for (const auto& frame : window.samples)
                {
                    checked(auditor.query(frame.position, rows, false));
                    if (auditor.coverageTruncated()) throw std::runtime_error("unfiltered reference audit truncated");
                    ++sampled;
                    const collision::ContactRow* closest = nullptr;
                    for (const auto& row : rows)
                        if (!row.is_self_collision && (!closest || row.h < closest->h)) closest = &row;
                    if (closest)
                    {
                        const double distance = closest->h + config.collision.safe_distance_m;
                        minimum = std::min(minimum, distance);
                        if (distance < -1e-5)
                        {
                            item["environment_collision"] = true;
                            item["witness"] = {{"time_s", frame.time_s}, {"q", array(frame.position)},
                                {"pair", closest->pair_key}, {"signed_distance_m", distance},
                                {"world_tcp_m", worldTcp(auditor, frame.position)}};
                            break;
                        }
                    }
                    arrived = jointMaxAbsDiff(frame.position, goal) < 1e-9 &&
                              maxAbs(frame.velocity) < 1e-9 && maxAbs(frame.acceleration) < 1e-9;
                    if (arrived) break;
                }
                if (!item["environment_collision"].get<bool>() && !arrived)
                    throw std::runtime_error("unfiltered MIR audit horizon ended before arrival");
                item["samples_checked"] = sampled;
                if (std::isfinite(minimum)) item["minimum_environment_distance_until_witness_m"] = minimum;
                references.push_back(item);
            }
            return {{"inspection_only", true}, {"references", references}, {"sample_period_s", mir.dt},
                {"scope", "original MORA whole-robot environment checks of unfiltered direct MIR; first penetration witness, not a global penetration maximum"},
                {"robot_transport_opened", false}};
        }
        if (request.value("screen_transitions", false))
        {
            // Isolated offline candidate trials. These resets never occur in
            // the sequence below; final adoption requires its continuous run
            // and independent original-geometry 1 ms audit.
            Json trials = Json::array();
            for (const auto& target : targets)
            {
                const auto from = joint(target.at("start"));
                const auto goal = joint(target.at("position"));
                // reset() updates the command but deliberately retains the
                // solver workspace. Reconfigure isolated trials so a failed
                // trial's shifted jerk seed cannot affect the next one.
                checked(controller.configure(config));
                checked(controller.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
                controller.reset(from);
                checked(controller.updateTarget(goal));
                Json item{{"name", target.at("name")}, {"passed", false}};
                std::string error;
                int settled = 0, cycles = 0, stagnant = 0;
                double previous_error = INFINITY;
                for (; cycles < maximum; ++cycles)
                {
                    const auto step = controller.computeStep();
                    if (!step) { error = step.message; break; }
                    const double distance = jointMaxAbsDiff(controller.estimator().commandPosition(), goal);
                    const double v = maxAbs(controller.estimator().commandVelocity());
                    const double a = maxAbs(controller.estimator().commandAcceleration());
                    const bool at_rest = distance <= position_tolerance && v <= velocity_tolerance && a <= acceleration_tolerance;
                    settled = at_rest ? settled + 1 : 0;
                    if (settled >= settle_cycles) { ++cycles; break; }
                    stagnant = cycles > 80 && previous_error - distance < 1e-5 && v < .005 ? stagnant + 1 : 0;
                    previous_error = distance;
                    if (stagnant >= 30) { error = "offline candidate screening: no progress"; break; }
                }
                item["passed"] = settled >= settle_cycles;
                item["cycles"] = cycles;
                item["error"] = error.empty() && settled < settle_cycles ? "offline candidate cycle limit" : error;
                item["final_position_error_rad"] = jointMaxAbsDiff(controller.estimator().commandPosition(), goal);
                trials.push_back(item);
                std::cout << "Trial " << trials.size() << '/' << targets.size() << ' ' << target.at("name")
                          << ": " << (settled >= settle_cycles ? "reached" : "rejected") << '\n' << std::flush;
            }
            return {{"inspection_only", true}, {"trials", trials}, {"robot_transport_opened", false},
                    {"scope", "isolated MIR/MPC candidate trials, not a continuous sequence or original-geometry audit"}};
        }
        if (request.value("inspect_reference_edges", false))
        {
            Json edges = Json::array();
            for (const auto& target : targets)
            {
                const auto from = joint(target.at("start"));
                const auto goal = joint(target.at("position"));
                reference::MirPlanOptions options;
                options.dt = dt;
                options.speed_scale = 1.0;
                options.hold_seconds = 0;
                const auto frames = reference::mirPlanStates({from, goal}, limits, options);
                Json item{{"name", target.at("name")}, {"passed", false}};
                double minimum = INFINITY;
                std::string error;
                size_t sampled = 0;
                if (!frames) error = frames.message;
                else for (const auto& frame : frames.value)
                {
                    const auto h = provider->queryClearance(auditor, frame.position, model_rows);
                    ++sampled;
                    if (!h) { error = h.message; break; }
                    minimum = std::min(minimum, h.value);
                    if (h.value < request.value("reference_screen_margin_m", .001))
                    {
                        error = "MIR reference below offline screening margin";
                        break;
                    }
                }
                item["passed"] = error.empty();
                item["error"] = error;
                item["minimum_sampled_model_h_m"] = std::isfinite(minimum) ? Json(minimum) : Json(nullptr);
                item["samples_checked"] = sampled;
                edges.push_back(std::move(item));
            }
            return {{"inspection_only", true}, {"edges", edges}, {"robot_transport_opened", false},
                    {"scope", "offline two-point MIR sample screening, not closed-loop validation"}};
        }
        if (request.value("inspect_only", false))
        {
            Json inspected = Json::array();
            std::vector<collision::ContactRow> original_rows;
            for (const auto& target : targets)
            {
                auto q = joint(target.at("position"));
                Json item{{"name", target.at("name")}};
                // Offline target design only: Cartesian requests are converted
                // by MORA IK and checked before becoming joint-space goals.
                if (target.contains("ik_world_position"))
                {
                    const auto& xyz = target.at("ik_world_position");
                    if (!xyz.is_array() || xyz.size() != 3)
                        throw std::invalid_argument("IK world position needs three coordinates [m]");
                    const mora::Vector3 world{xyz[0].get<double>(), xyz[1].get<double>(), xyz[2].get<double>()};
                    if (!world.allFinite()) throw std::invalid_argument("non-finite IK world position");
                    const auto& robot = auditor.scene().robot;
                    const mora::Vector3 user = robot->GetUserFrame().inverse() * world;
                    mora::JointArray seed(6), solution;
                    for (int j = 0; j < 6; ++j) seed[j] = q[j];
                    mora::OrientationConstraintParams orientation{};
                    orientation.type = mora::OrientationConstraintType::kFullFree;
                    const auto status = robot->ComputeIKWithOrientationConstraint(user, orientation, seed, &solution);
                    item["ik_status"] = static_cast<unsigned>(status);
                    item["requested_world_tcp_m"] = xyz;
                    if (status != mora::IKStatus::kSuccess || solution.size() != 6 || !solution.allFinite())
                    {
                        item["error"] = "MORA IK failed: " + mora::IKStatusToMsg(status);
                        inspected.push_back(std::move(item));
                        continue;
                    }
                    for (int j = 0; j < 6; ++j) q[j] = solution[j];
                    const auto actual = worldTcp(auditor, q);
                    const mora::Vector3 tcp{actual[0].get<double>(), actual[1].get<double>(), actual[2].get<double>()};
                    item["ik_position_error_m"] = (tcp - world).norm();
                    if ((tcp - world).norm() > 1e-4)
                    {
                        item["error"] = "MORA IK FK position mismatch";
                        inspected.push_back(std::move(item));
                        continue;
                    }
                }
                item["position"] = array(q);
                item["world_tcp_m"] = worldTcp(auditor, q);
                bool in_box = true;
                for (size_t j = 0; j < limits.dof; ++j)
                    in_box &= q[j] >= limits.position_min[j] && q[j] <= limits.position_max[j];
                if (!in_box)
                {
                    item["model_h_m"] = nullptr;
                    item["error"] = "target outside joint position limits";
                    inspected.push_back(std::move(item));
                    continue;
                }
                const auto model_h = provider->queryClearance(auditor, q, model_rows);
                item["model_h_m"] = model_h ? Json(model_h.value) : Json(nullptr);
                item["error"] = model_h ? "" : model_h.message;
                if ((model_h && model_h.value >= 0) || request.value("inspect_original_all", false))
                {
                    checked(auditor.query(q, original_rows, false));
                    if (auditor.coverageTruncated()) throw std::runtime_error("target inspection truncated");
                    double h = INFINITY, environment_h = INFINITY, self_h = INFINITY;
                    std::string environment_pair;
                    for (const auto& row : original_rows)
                    {
                        h = std::min(h, row.h);
                        if (row.is_self_collision) self_h = std::min(self_h, row.h);
                        else if (row.h < environment_h) { environment_h = row.h; environment_pair = row.pair_key; }
                    }
                    item["original_h_m"] = std::isfinite(h) ? Json(h) : Json(nullptr);
                    item["original_environment_h_m"] = std::isfinite(environment_h) ? Json(environment_h) : Json(nullptr);
                    item["original_self_h_m"] = std::isfinite(self_h) ? Json(self_h) : Json(nullptr);
                    item["original_environment_pair"] = environment_pair;
                }
                inspected.push_back(std::move(item));
            }
            return {{"inspection_only", true}, {"targets", inspected}, {"robot_transport_opened", false}};
        }
        for (const auto& target : targets)
        {
            const auto goal = joint(target.at("position"));
            for (size_t j = 0; j < limits.dof; ++j)
                if (goal[j] < limits.position_min[j] || goal[j] > limits.position_max[j])
                    throw std::invalid_argument("target outside joint position limits");
            const double h = checked(provider->queryClearance(auditor, goal, model_rows));
            if (h < -config.cbf.prediction.tolerance_m)
                throw std::invalid_argument("target violates sphere/field clearance: " + target.at("name").get<std::string>());
        }
        checked(controller.updateTarget(joint(targets[0].at("position"))));
        Json warmup_ms = Json::array();
        for (int k = 0; k < 2; ++k)
        {
            const auto begin = std::chrono::steady_clock::now();
            checked(controller.prepareStep());
            warmup_ms.push_back(std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now()-begin).count());
        }
        provider->resetStatistics();
        Json result{{"horizon", horizon}, {"control_period_s", dt}, {"start", array(start)},
                    {"initial_state", state(controller)}, {"segments", Json::array()}, {"trace", Json::array()},
                    {"settling", {{"position_rad", position_tolerance}, {"velocity_rad_s", velocity_tolerance},
                                  {"acceleration_rad_s2", acceleration_tolerance}, {"consecutive_cycles", settle_cycles}}},
                    {"all_reached", false}, {"failure", ""}, {"robot_transport_opened", false},
                    {"warmup_elapsed_ms", warmup_ms}, {"control_cycle_budget_s", cycle_budget_s},
                    {"weight_track_jerk", config.mpc.weight_track_jerk},
                    {"inset_tolerance_fraction", config.mpc.hpipm_inset_tolerance_fraction},
                    {"prediction_configuration", {{"step_tolerance_rad",config.cbf.prediction.step_tolerance_rad},
                        {"near_stationary_cost_tolerance",config.cbf.prediction.near_stationary_cost_tolerance},
                        {"barrier_length_scale_m",config.cbf.barrier_length_scale_m},
                        {"max_solver_iterations",config.mpc.max_solver_iterations},
                        {"primal_polish_iterations",config.mpc.hpipm_primal_polish_iterations}}},
                    {"joint_limits", {{"dof", limits.dof}, {"q_min", array(limits.position_min)},
                        {"q_max", array(limits.position_max)}, {"v_max", array(limits.velocity_max)},
                        {"a_max", array(limits.acceleration_max)}, {"jerk_max", array(limits.jerk_max)}}},
                    {"clearance_profile", {{"initial_environment_m", config.collision.safe_distance_m},
                        {"terminal_environment_m", config.collision.safe_distance_m -
                            config.cbf.prediction.environmentClearanceReductionAt(dt * horizon, dt, horizon)},
                        {"full_clearance_until_s", dt * config.cbf.prediction.environment_clearance_full_steps},
                        {"horizon_s", dt * horizon}, {"self_m", constants::kSelfCollisionSafeDistanceM},
                        {"interpolation", "linear_after_full_clearance_interval"}}}};
        std::vector<collision::ContactRow> audit_rows;
        if (request.value("capture_thread_scheduler", false)) result["thread_scheduler"] = threadSchedulers();
        std::vector<double> timings;
        double minimum_h = INFINITY;
        bool failed = false;
        for (size_t target_index = 0; target_index < targets.size(); ++target_index)
        {
            const auto& target = targets[target_index];
            const auto goal = joint(target.at("position"));
            Json segment{{"index", target_index}, {"name", target.at("name")}, {"goal", array(goal)},
                         {"world_tcp_m", worldTcp(auditor, goal)},
                         {"start_cycle", result["trace"].size()}, {"initial_state", state(controller)}};
            int settled = 0, previous_geometry_iterations = 0;
            bool reached = false;
            std::cout << "Target " << target_index + 1 << '/' << targets.size() << ": " << target.at("name") << '\n' << std::flush;
            checked(controller.updateTarget(goal));
            for (int cycle = 0; cycle < maximum; ++cycle)
            {
                const auto q0 = controller.estimator().commandPosition();
                const auto v0 = controller.estimator().commandVelocity();
                const auto a0 = controller.estimator().commandAcceleration();
                const bool candidate_rows = (target_index > 0 && cycle < candidate_row_cycles) ||
                    (candidate_rows_after_retry && previous_geometry_iterations > 1);
                provider->setCandidateLinearization(candidate_rows);
                const auto qp_before = mpc::hpipmDiagnostics();
                const auto geometry_before = provider->timing();
                const auto usage_before = experiment::QueryThreadStats::read();
                const auto cpu_before = threadCpuSeconds();
                const auto begin = std::chrono::steady_clock::now();
                const auto step = [&]() -> Result<ControlStepResult>
                {
                    if (cycle_budget_s == 0) return controller.computeStep();
                    auto prepared = controller.prepareStepWithBudget(cycle_budget_s);
                    if (!prepared) return prepared;
                    const auto committed = controller.commitStep(prepared.value);
                    if (!committed) return Result<ControlStepResult>::failure(committed.code, committed.message);
                    return prepared;
                }();
                const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-begin).count();
                const double main_cpu_ms = (threadCpuSeconds() - cpu_before) * 1000;
                const auto usage = experiment::QueryThreadStats::read() - usage_before;
                const auto geometry_after = provider->timing();
                const auto qp_after = mpc::hpipmDiagnostics();
                if (!step)
                {
                    if (controller.estimator().commandPosition() != q0 ||
                        controller.estimator().commandVelocity() != v0 ||
                        controller.estimator().commandAcceleration() != a0)
                        throw std::runtime_error("rejected cycle changed the committed command state");
                    result["failure"] = step.message;
                    result["failed_cycle"] = {{"cycle", result["trace"].size()}, {"target_index", target_index},
                        {"elapsed_ms", elapsed}, {"main_thread_cpu_ms", main_cpu_ms},
                        {"geometry_batch_ms", (geometry_after.batch_wall - geometry_before.batch_wall) * 1000},
                        {"qp_calls", qp_after.calls - qp_before.calls},
                        {"qp_ipm_calls", qp_after.ipm_calls - qp_before.ipm_calls},
                        {"qp_assembly_ms", qp_after.assembly_ms - qp_before.assembly_ms},
                        {"qp_ipm_ms", qp_after.ipm_ms - qp_before.ipm_ms},
                        {"committed_state_unchanged", true}, {"error", step.message}};
                    failed = true;
                    break;
                }
                timings.push_back(elapsed);
                const auto& out = step.value;
                previous_geometry_iterations = out.geometry_iterations;
                const auto q1 = controller.estimator().commandPosition();
                const auto v1 = controller.estimator().commandVelocity();
                const auto a1 = controller.estimator().commandAcceleration();
                const auto analytic = safety::checkCubicSegment(limits, q0, v0, a0, out.jerk, dt);
                if (!analytic.valid) throw std::runtime_error("committed segment limit audit failed: " + analytic.message());
                double cycle_h = INFINITY, cycle_environment_h = INFINITY, cycle_self_h = INFINITY;
                for (int ms = 1; ms <= 16; ++ms)
                {
                    const double t = ms * .001;
                    auto q = q0;
                    for (size_t j = 0; j < limits.dof; ++j)
                        q[j] += v0[j]*t + a0[j]*t*t/2 + out.jerk[j]*t*t*t/6;
                    checked(auditor.query(q, audit_rows, false));
                    if (auditor.coverageTruncated()) throw std::runtime_error("original-geometry audit truncated");
                    for (const auto& row : audit_rows)
                    {
                        cycle_h = std::min(cycle_h, row.h);
                        if (row.is_self_collision) cycle_self_h = std::min(cycle_self_h, row.h);
                        else cycle_environment_h = std::min(cycle_environment_h, row.h);
                    }
                }
                minimum_h = std::min(minimum_h, cycle_h);
                result["trace"].push_back({{"cycle", result["trace"].size()}, {"target_index", target_index},
                    {"elapsed_ms", elapsed}, {"q", array(q1)}, {"v", array(v1)},
                    {"main_thread_cpu_ms", main_cpu_ms},
                    {"main_thread_minor_faults", usage.minor_faults},
                    {"main_thread_major_faults", usage.major_faults},
                    {"main_thread_voluntary_switches", usage.voluntary},
                    {"main_thread_involuntary_switches", usage.involuntary},
                    {"geometry_batch_ms", (geometry_after.batch_wall - geometry_before.batch_wall) * 1000},
                    {"geometry_critical_fk_ms", (geometry_after.critical_fk - geometry_before.critical_fk) * 1000},
                    {"geometry_critical_environment_ms", (geometry_after.critical_environment - geometry_before.critical_environment) * 1000},
                    {"geometry_critical_self_ms", (geometry_after.critical_self - geometry_before.critical_self) * 1000},
                    {"geometry_critical_cpu_ms", (geometry_after.critical_cpu - geometry_before.critical_cpu) * 1000},
                    {"geometry_finish_spread_ms", (geometry_after.finish_spread - geometry_before.finish_spread) * 1000},
                    {"geometry_minor_faults", geometry_after.minor_faults - geometry_before.minor_faults},
                    {"geometry_major_faults", geometry_after.major_faults - geometry_before.major_faults},
                    {"geometry_involuntary_switches", geometry_after.involuntary_switches - geometry_before.involuntary_switches},
                    {"qp_calls", qp_after.calls - qp_before.calls},
                    {"qp_ipm_calls", qp_after.ipm_calls - qp_before.ipm_calls},
                    {"qp_ipm_iterations", qp_after.ipm_iterations - qp_before.ipm_iterations},
                    {"qp_assembly_ms", qp_after.assembly_ms - qp_before.assembly_ms},
                    {"qp_ipm_ms", qp_after.ipm_ms - qp_before.ipm_ms},
                    {"qp_constraint_scan_ms", qp_after.constraint_scan_ms - qp_before.constraint_scan_ms},
                    {"qp_constraint_selection_ms", qp_after.constraint_selection_ms - qp_before.constraint_selection_ms},
                    {"qp_constraint_refinements", qp_after.constraint_refinements - qp_before.constraint_refinements},
                    {"qp_full_fallbacks", qp_after.constraint_full_fallbacks - qp_before.constraint_full_fallbacks},
                    {"qp_row_slots", qp_after.row_slots},
                    {"qp_warm_start_level", qp_after.warm_start_level},
                    {"qp_warm_start_seed_violation", qp_after.warm_start_seed_violation},
                    {"qp_primal_polish_projections", qp_after.primal_polish_projections-qp_before.primal_polish_projections},
                    {"qp_primal_polish_ms", qp_after.primal_polish_ms-qp_before.primal_polish_ms},
                    {"geometry_projection_calls", qp_after.geometry_projection_calls-qp_before.geometry_projection_calls},
                    {"geometry_projection_ms", qp_after.geometry_projection_ms-qp_before.geometry_projection_ms},
                    {"qp_dual_matches", qp_after.dual_matches-qp_before.dual_matches},
                    {"qp_riccati_algorithm", qp_after.riccati_algorithm},
                    {"candidate_linearization", candidate_rows},
                    {"reused_feasible_seed", out.reused_feasible_seed},
                    {"inset_bound_violation_qva", out.inset_bound_violation},
                    {"projected_geometry_correction", out.projected_geometry_correction},
                    {"seed_tail_restorations", out.seed_tail_restorations},
                    {"world_tcp_m", worldTcp(auditor, q1)},
                    {"a", array(a1)}, {"jerk", array(out.jerk)}, {"nominal_q", array(out.nominal_position)},
                    {"target_sequence", out.target_sequence}, {"command_sequence", out.command_sequence},
                    {"seed_command_sequence", out.seed_command_sequence}, {"min_original_1ms_h_m", cycle_h},
                    {"min_original_environment_1ms_h_m", std::isfinite(cycle_environment_h) ? Json(cycle_environment_h) : Json(nullptr)},
                    {"min_original_self_1ms_h_m", std::isfinite(cycle_self_h) ? Json(cycle_self_h) : Json(nullptr)},
                    {"min_model_h_m", out.min_geometry_h}, {"max_slack", out.max_slack},
                    {"solver_iterations", out.solver_iterations}, {"geometry_iterations", out.geometry_iterations},
                    {"solver_converged", out.solver_converged}, {"solver_status", out.solver_status},
                    {"geometry_queries", out.geometry_queries}, {"working_set_updates", out.working_set_updates},
                    {"geometry_backtracks", out.geometry_backtracks}, {"geometry_step_length", out.geometry_step_length},
                    {"feasibility_restorations", out.feasibility_restorations}});
                if (cycle_h < -config.cbf.prediction.tolerance_m)
                {
                    result["failure"] = "original-geometry 1 ms audit failed";
                    failed = true;
                    break;
                }
                const bool at_rest = jointMaxAbsDiff(q1, goal) <= position_tolerance &&
                    maxAbs(v1) <= velocity_tolerance && maxAbs(a1) <= acceleration_tolerance;
                settled = at_rest ? settled + 1 : 0;
                if (settled >= settle_cycles) { reached = true; break; }
            }
            segment["end_cycle"] = result["trace"].size();
            segment["final_state"] = state(controller);
            segment["reached"] = reached;
            segment["settled_cycles"] = settled;
            result["segments"].push_back(segment);
            if (!reached)
            {
                if (!failed) result["failure"] = "target did not settle within maximum_cycles_per_target";
                break;
            }
            std::cout << "Settled at cycle " << result["trace"].size() << "; q/v/a retained for next target\n" << std::flush;
        }
        result["all_reached"] = result["segments"].size() == targets.size() &&
            std::all_of(result["segments"].begin(), result["segments"].end(), [](const auto& s) {return s.at("reached").template get<bool>();});
        result["final_state"] = state(controller);
        result["min_original_1ms_h_m"] = std::isfinite(minimum_h) ? Json(minimum_h) : Json(nullptr);
        result["cycles"] = timings.size();
        result["max_cycle_ms"] = timings.empty() ? Json(nullptr) : Json(*std::max_element(timings.begin(), timings.end()));
        result["provider"] = provider->statistics();
        return result;
    }
}

int main(int argc, char** argv)
{
    try
    {
        mora::SetLoggerLevel(mora::LogLevel::kSilence);
        if (argc != 2) throw std::invalid_argument("usage: run_target_sequence request.json");
        Json request;
        std::ifstream(argv[1]) >> request;
        const auto result = run(request);
        std::ofstream(request.at("output_json").get<std::string>()) << result.dump(2) << '\n';
        const bool success = result.value("inspection_only", false) || result.at("all_reached").get<bool>();
        return success ? 0 : 1;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
