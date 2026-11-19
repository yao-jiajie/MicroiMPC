// Unpaced feedback simulation. Plant integration and original-geometry audits
// are outside compute timing; this is not a 16 ms cabinet timing test.
#include "experimental_bspline_provider.h"
#include "target_sequence_config.h"
#include "prediction_sampling.h"
#include <microi_mpc/estimation/servo_feedback.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <fstream>
#include <random>
#include <iostream>

using namespace microi_mpc;
using Json = nlohmann::json;
namespace
{
    template <class T>
    T checked(Result<T> r)
    {
        if (!r) throw std::runtime_error(r.message);
        return std::move(r.value);
    }
    void checked(Result<void> r)
    {
        if (!r) throw std::runtime_error(r.message);
    }
    JointPosition joint(const Json& v)
    {
        JointPosition q{};
        for (std::size_t j = 0; j < v.size() && j < q.size(); ++j) q[j] = v[j];
        return q;
    }
    Json array(const JointPosition& q) { return std::vector<double>(q.begin(), q.begin() + 6); }
    void run(const Json& request, Json& result)
    {
        MicroiMPC controller;
        checked(controller.loadRobotModel(request.at("arm_urdf")));
        auto config = experiment::targetSequenceConfig(request);
        auto limits = controller.model().jointLimit();
        if (limits.dof != 6) throw std::invalid_argument("bare six-axis simulation only");
        const auto& plant = request.at("plant");
        const double tau = plant.value("time_constant_s", .008);
        const auto bias = joint(plant.value("bias_rad", Json::array({0, 0, 0, 0, 0, 0})));
        const double noise = plant.value("noise_rad", 0.0), delay = plant.value("measurement_delay_s", .002);
        const auto start = joint(request.at("start"));
        const bool closed = config.feedback.mode == estimation::FeedbackControlMode::kClosedLoop;
        const bool observe = config.feedback.mode != estimation::FeedbackControlMode::kDisabled;
        result["prediction_sampling"]=experiment::predictionSamplingSummary(config.mpc.horizon,
            config.cbf.prediction.segment_samples,config.control_period,
            closed ? config.feedback.execution_segment_samples : 0,closed ? 2 : 1);
        checked(controller.configure(config));
        collision::SceneLoaderOptions scene;
        scene.load_flange_tools = false;
        checked(controller.loadScene(request.at("scene_dir"), scene));
        auto provider = std::make_shared<experiment::BsplineProvider>(request);
        checked(controller.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        if(config.feedback.qp_parallel_rows && config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop)
            checked(controller.setFeedbackStageExecutor([provider](std::size_t count,const mpc::FeedbackStageTask& task)
            {provider->runStageTasks(count,task);}));
        controller.reset(start);
        estimation::AnalyticCommandHistory history(6);
        checked(history.append({0, .031, start, {}, {}, {}}));
        estimation::ServoFeedbackObserver observer(config.feedback, 6, start);
        std::mt19937 rng(7);
        std::normal_distribution<double> normal(0, noise);
        JointPosition z = start, actual = start, velocity{};
        double execution = 0;
        std::deque<transport::JointFeedback> measurements;
        result["actual_samples"] = Json::array();
        auto simulate = [&](int ticks)
        {
            for (int step = 0; step < ticks; ++step)
            {
                const double next = execution + .001;
                auto c0 = checked(history.at(execution)), c1 = checked(history.at(next));
                // Independent RK4 plant; does not call servoCubic().
                for (int j = 0; j < 6; ++j)
                {
                    double jerk = (c1.a[j] - c0.a[j]) / .001;
                    auto rhs = [&](double t, double value)
                    { return (c0.q[j] + c0.v[j] * t + c0.a[j] * t * t / 2 + jerk * t * t * t / 6 - value) / tau; };
                    constexpr double dt = .00025;
                    for (int sub = 0; sub < 4; ++sub)
                    {
                        double t = sub * dt, k1 = rhs(t, z[j]), k2 = rhs(t + dt / 2, z[j] + dt * k1 / 2),
                               k3 = rhs(t + dt / 2, z[j] + dt * k2 / 2), k4 = rhs(t + dt, z[j] + dt * k3);
                        z[j] += dt * (k1 + 2 * k2 + 2 * k3 + k4) / 6;
                    }
                    actual[j] = z[j] + bias[j];
                    velocity[j] = (c1.q[j] - z[j]) / tau;
                }
                execution = next;
                transport::JointFeedback sample;
                sample.position = actual;
                sample.velocity = velocity;
                sample.has_velocity = true;
                sample.time_stamp = transport::secondsToTrajTime(execution);
                for (int j = 0; j < 6; ++j) sample.position[j] += normal(rng);
                measurements.push_back(sample);
                result["actual_samples"].push_back(
                    {{"time_s", execution}, {"q", array(actual)}, {"v", array(velocity)}});
            }
        };
        simulate(16);
        result["trace"] = Json::array();
        result["reached_target_indices"] = Json::array();
        result["runtime_profile"] = "offline_unpaced_ordinary";
        result["query_realtime_applied"] = false;
        result["cpu_residency_applied"] = false;
        result["initial_state"] = {{"q", array(start)}, {"v", array({})}, {"a", array({})}};
        result["joint_limits"] = {{"dof", 6},
                                  {"q_min", array(limits.position_min)},
                                  {"q_max", array(limits.position_max)},
                                  {"v_max", array(limits.velocity_max)},
                                  {"a_max", array(limits.acceleration_max)},
                                  {"jerk_max", array(limits.jerk_max)}};
        result["control_period_s"] = .016;
        result["timing_scope"] = "unpaced observer/prefix/prepare/commit, excludes plant and post-run original audit";
        int index = 0, settled = 0, cycles = 0, target_cycles = 0;
        const auto& targets = request.at("targets");
        checked(controller.updateTarget(joint(targets.at(0).at("position"))));
        std::string failure;
        bool attempting = false;
        std::chrono::steady_clock::time_point attempt_begin;
        estimation::CommandState attempt_command;
        try
        {
            while (index < int(targets.size()))
            {
                auto begin = std::chrono::steady_clock::now();
                attempting = true;
                attempt_begin = begin;
                attempt_command = {controller.estimator().commandPosition(), controller.estimator().commandVelocity(),
                                   controller.estimator().commandAcceleration()};
                while (!measurements.empty() &&
                       transport::trajTimeToSeconds(measurements.front().time_stamp) <= execution - delay + 1e-10)
                {
                    if (observe) checked(observer.update(measurements.front(), history));
                    measurements.pop_front();
                }
                if (observe) checked(controller.setServoPrediction(checked(observer.atTail(history, delay))));
                auto q0 = controller.estimator().commandPosition(), v0 = controller.estimator().commandVelocity(),
                     a0 = controller.estimator().commandAcceleration();
                auto proposal = checked(controller.prepareStep());
                checked(safety::checkCubicSegment(limits, q0, v0, a0, proposal.jerk, .016).valid
                            ? Result<void>::success()
                            : Result<void>::failure(ErrorCode::kLimitViolation, "offline command segment violation"));
                checked(controller.commitStep(proposal));
                checked(history.append({history.tailTime(), .016, q0, v0, a0, proposal.jerk}));
                const double work =
                    1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
                result["trace"].push_back({{"q", array(proposal.command_rad)},
                                           {"v", array(proposal.velocity)},
                                           {"a", array(proposal.acceleration)},
                                           {"jerk", array(proposal.jerk)},
                                           {"work_ms", work},
                                           {"solver_status", proposal.solver_status},
                                           {"solver_converged", proposal.solver_converged},
                                           {"feedback_bias", array(controller.servoPrediction().bias)},
                                           {"geometry_backtracks", proposal.geometry_backtracks},
                                           {"geometry_step_length", proposal.geometry_step_length},
                                           {"geometry_iterations", proposal.geometry_iterations},
                                           {"geometry_queries", proposal.geometry_queries}});
                attempting = false;
                ++cycles;
                ++target_cycles;
                simulate(16);
                auto goal = joint(targets[index].at("position"));
                auto command_goal = goal;
                if (closed)
                    for (int j = 0; j < 6; ++j) command_goal[j] -= controller.servoPrediction().bias[j];
                const bool at =
                    jointMaxAbsDiff(controller.estimator().commandPosition(), command_goal) < 1e-4 &&
                    jointMaxAbsValue(controller.estimator().commandVelocity()) < 2e-4 &&
                    jointMaxAbsValue(controller.estimator().commandAcceleration()) < 1e-3 &&
                    (!closed || (jointMaxAbsDiff(actual, goal) < 1e-4 && jointMaxAbsValue(velocity) < 2e-4));
                settled = at ? settled + 1 : 0;
                if (settled >= 5)
                {
                    result["reached_target_indices"].push_back(index++);
                    settled = target_cycles = 0;
                    if (index < int(targets.size()))
                        checked(controller.updateTarget(joint(targets[index].at("position"))));
                }
                if (target_cycles >= 500) throw std::runtime_error("feedback target cycle limit");
            }
        }
        catch (const std::exception& e)
        {
            failure = e.what();
            if (attempting)
                result["failed_attempt"] = {
                    {"work_ms",
                     1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - attempt_begin).count()},
                    {"command_unchanged", attempt_command.q == controller.estimator().commandPosition() &&
                                              attempt_command.v == controller.estimator().commandVelocity() &&
                                              attempt_command.a == controller.estimator().commandAcceleration()}};
        }
        result["failure"] = failure;
        result["all_reached"] = failure.empty() && index == int(targets.size());
        result["cycles"] = cycles;
        result["final_actual_position"] = array(actual);
        result["final_command_position"] = array(controller.estimator().commandPosition());
        const auto qp = controller.feedbackQpDiagnostics();
        result["feedback_qp_totals"] = {{"calls", qp.calls},
                                        {"iterations", qp.iterations},
                                        {"ipm_calls", qp.ipm_calls},
                                        {"primal_checks", qp.primal_checks},
                                        {"primal_early_stops", qp.primal_early_stops},
                                        {"continuations", qp.continuations},
                                        {"lqr_accepts", qp.lqr_accepts},
                                        {"constraint_refinements", qp.constraint_refinements},
                                        {"full_fallbacks", qp.full_fallbacks},
                                        {"repair_projections", qp.repair_projections},
                                        {"seed_repair_projections", qp.seed_repair_projections},
                                        {"seed_repair_successes", qp.seed_repair_successes},
                                        {"native_view_creates", qp.native_view_creates},
                                        {"native_view_reuses", qp.native_view_reuses},
                                        {"stationary_seed_refreshes", qp.stationary_seed_refreshes},
                                        {"infeasible_anchor_proposals", qp.infeasible_anchor_proposals},
                                        {"fresh_interior_starts",qp.fresh_interior_starts},
                                        {"fresh_interior_fallbacks",qp.fresh_interior_fallbacks},
            {"metric_riccati_directions",qp.metric_riccati_directions},
            {"metric_dense_directions",qp.metric_dense_directions},
            {"parallel_row_batches",qp.parallel_row_batches},
            {"parallel_row_worker_cpu_ms",qp.parallel_row_worker_cpu_ms},
                                        {"native_voluntary_switches", qp.native_voluntary_switches},
                                        {"native_involuntary_switches", qp.native_involuntary_switches},
                                        {"ipm_voluntary_switches", qp.ipm_voluntary_switches},
                                        {"ipm_involuntary_switches", qp.ipm_involuntary_switches},
                                        {"cpu_counter_failures", qp.cpu_counter_failures},
                                        {"seed_repair_ms", qp.seed_repair_ms},
                                        {"condensing_ms", qp.condensing_ms},
                                        {"expansion_ms", qp.expansion_ms},
                                        {"row_hint_matches", qp.row_hint_matches},
                                        {"masked_sides", qp.masked_sides},
                                        {"repair_ms", qp.repair_ms},
                                        {"checkpoint_ms", qp.checkpoint_ms},
                                        {"assembly_ms", qp.assembly_ms},
                                        {"assembly_rows_ms", qp.assembly_rows_ms},
                                        {"assembly_seed_ms", qp.assembly_seed_ms},
                                        {"assembly_selection_ms", qp.assembly_selection_ms},
                                        {"assembly_native_ms", qp.assembly_native_ms},
                                        {"assembly_native_cpu_ms", qp.assembly_native_cpu_ms},
            {"assembly_phase_cpu_ms",qp.assembly_phase_cpu_ms},
            {"assembly_phase_voluntary_switches",qp.assembly_phase_voluntary_switches},
            {"assembly_phase_involuntary_switches",qp.assembly_phase_involuntary_switches},
                                        {"ipm_cpu_ms", qp.ipm_cpu_ms},
                                        {"ipm_ms", qp.ipm_ms},
                                        {"original_rows", qp.original_rows},
                                        {"selected_rows", qp.selected_rows}};
        collision::CollisionQuery audit;
        checked(audit.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"), 0, scene)),
                                 config.collision));
        double minimum = INFINITY;
        std::vector<collision::ContactRow> rows;
        for (const auto& sample : result["actual_samples"])
        {
            checked(audit.query(joint(sample.at("q")), rows, false));
            if (audit.coverageTruncated()) throw std::runtime_error("truncated offline actual audit");
            for (const auto& row : rows) minimum = std::min(minimum, row.h);
        }
        result["actual_original_geometry_audit"] = {
            {"passed", minimum >= -1e-5},
            {"minimum_h_m", std::isfinite(minimum) ? Json(minimum) : Json(nullptr)},
            {"samples", result["actual_samples"].size()},
            {"scope", "post-run original VIRTUAL MORA geometry at every simulated 1 ms actual state"}};
    }
}  // namespace
int main(int argc, char** argv)
{
    if (argc != 3) return 2;
    Json result = {{"robot_transport_opened", false}};
    try
    {
        std::ifstream input(argv[1]);
        Json request = Json::parse(input);
        run(request, result);
    }
    catch (const std::exception& e)
    {
        result["failure"] = e.what();
        result["all_reached"] = false;
    }
    std::ofstream(argv[2]) << result.dump(2) << '\n';
    return result.value("all_reached", false) ? 0 : 1;
}
