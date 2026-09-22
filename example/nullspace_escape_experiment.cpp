/*
 * microi_mpc - Controlled SGR nullspace cost A/B
 *
 * Compares the original SGR + CBF against the experimental tangent cost on
 * the fixed park-to-load case (the straight line penetrates the machine
 * frame ~37 mm and stalls SGR), with the same direction source (the C12A
 * joint-box centre), the same safety threshold (max_slack > 1 mm stops) and
 * the same motion budget:
 *
 *   baseline  original SGR + CBF, no extra mechanism
 *   cost      NullspaceCostConfig: the SGR setpoint is left alone and a
 *             bounded tangent preference enters the QP as a PSD cost
 *
 * Metrics per run: arrival, per-step barrier h and true clearance, max
 * slack, cross-window jerk, setpoint jumps, solve time, and the applied
 * tangent magnitude. This is the computeStep-level A/B; the full
 * RealtimeLoop pass (1 ms fill, gates, work budget) is the next step.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "scene_dir.h"

namespace
{
    using microi_mpc::JointPosition;

    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;

    enum class Mode
    {
        kBaseline,
        kCost,
    };

    struct ModeOptions
    {
        double cost_gain = 50.0;
        double tangent_step_rad = 1.0e-3;
    };

    const char* modeName(Mode mode)
    {
        switch (mode)
        {
            case Mode::kBaseline:
                return "baseline";
            case Mode::kCost:
                return "cost";
        }
        return "?";
    }

    struct RunResult
    {
        size_t steps = 0;
        double goal_error_rad = 0.0;
        double min_h_m = 1e30;
        double min_clearance_m = 1e30;
        double max_slack_m = 0.0;
        double max_cross_jerk = 0.0;
        double max_setpoint_jump_rad = 0.0;
        double solve_mean_ms = 0.0;
        double solve_max_ms = 0.0;
        double max_tangent_rad = 0.0;
        double progress_percent = 0.0;
        bool settled = false;
        bool safety_stop = false;
    };

    double maxError(const JointPosition& a, const JointPosition& b)
    {
        double error = 0.0;
        for (size_t joint = 0; joint < kAxes; ++joint)
        {
            error = std::max(error, std::abs(a[joint] - b[joint]));
        }
        return error;
    }

    double maxAbsDiff(const JointPosition& a, const JointPosition& b)
    {
        double worst = 0.0;
        for (size_t joint = 0; joint < kAxes; ++joint)
        {
            worst = std::max(worst, std::abs(a[joint] - b[joint]));
        }
        return worst;
    }

    std::optional<RunResult> run(const std::string& scene_dir, Mode mode, const ModeOptions& opts)
    {
        microi_mpc::MicroiMPCConfig config;
        config.control_period = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
        config.mpc.dt = config.control_period;
        config.mpc.horizon = 16;
        config.mpc.polish = false;
        config.cbf.enabled = true;
        config.cbf.max_rows = 12;
        config.collision.safe_distance_m = 0.005;

        const auto limits = microi_mpc::robot_model::getJbtC12aDefaultLimits();
        JointPosition preferred{};
        for (size_t joint = 0; joint < kAxes; ++joint)
        {
            preferred[joint] = 0.5 * (limits.position_min[joint] + limits.position_max[joint]);
        }

        switch (mode)
        {
            case Mode::kBaseline:
                break;
            case Mode::kCost:
                config.nullspace_cost.enabled = true;
                config.nullspace_cost.gain = opts.cost_gain;
                config.nullspace_cost.tangent_step_rad = opts.tangent_step_rad;
                config.nullspace_cost.preferred_position_rad = preferred;
                break;
        }

        microi_mpc::MicroiMPC controller;
        auto configured = controller.configure(config);
        if (!configured)
        {
            std::fprintf(stderr, "configure: %s\n", configured.message.c_str());
            return std::nullopt;
        }
        auto loaded = controller.loadScene(scene_dir);
        if (!loaded)
        {
            std::fprintf(stderr, "scene: %s\n", loaded.message.c_str());
            return std::nullopt;
        }

        const JointPosition start = microi_mpc::planner::defaultC12aPark();
        const JointPosition goal = microi_mpc::planner::defaultC12aLoadGoal();
        const double initial_error = maxError(start, goal);
        controller.reset(start);
        auto goal_set = controller.setGoal(goal);
        if (!goal_set)
        {
            std::fprintf(stderr, "goal: %s\n", goal_set.message.c_str());
            return std::nullopt;
        }

        RunResult result;
        JointPosition command = start;
        JointPosition previous_jerk{};
        JointPosition previous_setpoint = start;
        bool have_previous_jerk = false;
        constexpr size_t kMaxSteps = 1250;
        for (; result.steps < kMaxSteps; ++result.steps)
        {
            auto step = controller.computeStep();
            if (!step)
            {
                std::fprintf(stderr, "step %zu: %s\n", result.steps, step.message.c_str());
                return std::nullopt;
            }
            command = step.value.command_rad;
            result.min_h_m = std::min(result.min_h_m, step.value.min_barrier_h);
            result.max_slack_m = std::max(result.max_slack_m, step.value.max_slack);
            result.max_tangent_rad = std::max(result.max_tangent_rad, step.value.tangent_cost_norm_rad);
            result.solve_mean_ms += step.value.solve_time_ms;
            result.solve_max_ms = std::max(result.solve_max_ms, step.value.solve_time_ms);
            if (have_previous_jerk)
            {
                result.max_cross_jerk = std::max(result.max_cross_jerk, maxAbsDiff(step.value.jerk, previous_jerk));
            }
            previous_jerk = step.value.jerk;
            have_previous_jerk = true;
            JointPosition setpoint{};
            if (controller.reference().get(0, setpoint))
            {
                result.max_setpoint_jump_rad =
                    std::max(result.max_setpoint_jump_rad, maxAbsDiff(setpoint, previous_setpoint));
                previous_setpoint = setpoint;
            }
            auto clearance = controller.barrierClearanceAt(command);
            if (clearance)
            {
                result.min_clearance_m = std::min(result.min_clearance_m, clearance.value.signed_distance_m);
            }
            if (step.value.max_slack > microi_mpc::constants::kBarrierHoldM)
            {
                result.safety_stop = true;
                ++result.steps;
                break;
            }
            if (maxError(command, goal) < microi_mpc::constants::kGoalSettleRad)
            {
                result.settled = true;
                ++result.steps;
                break;
            }
        }
        result.goal_error_rad = maxError(command, goal);
        result.progress_percent = 100.0 * (1.0 - result.goal_error_rad / initial_error);
        result.solve_mean_ms /= static_cast<double>(std::max<size_t>(1, result.steps));
        return result;
    }
}  // namespace

int main(int argc, char** argv)
{
    const std::string requested_scene = argc > 1 ? argv[1] : "";
    const std::string scene_dir = exampleSceneDir(requested_scene);
    if (scene_dir.empty())
    {
        std::fprintf(stderr, "%s\n", sceneDirHint());
        return 2;
    }

    const ModeOptions cost_opts;

    std::printf(
        "mode steps outcome progress_pct goal_err_mrad min_h_mm min_d_mm max_slack_mm "
        "x_jerk setpoint_jump_mrad solve_mean_ms solve_max_ms tang_rad\n");
    bool ok = true;
    {
        const auto result = run(scene_dir, Mode::kBaseline, cost_opts);
        if (!result)
        {
            std::fprintf(stderr, "baseline: run failed\n");
            ok = false;
        }
        else
        {
            const char* outcome = result->settled ? "settled" : (result->safety_stop ? "safety-stop" : "timeout");
            std::printf("%-8s %4zu %-11s %8.3f %9.3f %+7.3f %7.3f %9.6f %7.3f %15.3f %11.3f %11.3f %7.3f\n", "baseline",
                        result->steps, outcome, result->progress_percent, result->goal_error_rad * 1000.0,
                        result->min_h_m * 1000.0, result->min_clearance_m * 1000.0, result->max_slack_m * 1000.0,
                        result->max_cross_jerk, result->max_setpoint_jump_rad * 1000.0, result->solve_mean_ms,
                        result->solve_max_ms, result->max_tangent_rad);
        }
    }
    for (const double gain : {50.0, 500.0})
    {
        ModeOptions opts = cost_opts;
        opts.cost_gain = gain;
        const auto result = run(scene_dir, Mode::kCost, opts);
        if (!result)
        {
            std::fprintf(stderr, "cost(%.0f): run failed\n", gain);
            ok = false;
            continue;
        }
        const char* outcome = result->settled ? "settled" : (result->safety_stop ? "safety-stop" : "timeout");
        std::printf("%-8s %4zu %-11s %8.3f %9.3f %+7.3f %7.3f %9.6f %7.3f %15.3f %11.3f %11.3f %7.3f\n", "cost",
                    result->steps, outcome, result->progress_percent, result->goal_error_rad * 1000.0,
                    result->min_h_m * 1000.0, result->min_clearance_m * 1000.0, result->max_slack_m * 1000.0,
                    result->max_cross_jerk, result->max_setpoint_jump_rad * 1000.0, result->solve_mean_ms,
                    result->solve_max_ms, result->max_tangent_rad);
    }
    return ok ? 0 : 1;
}
