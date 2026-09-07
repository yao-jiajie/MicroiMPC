/*
 * microi_mpc - Controlled SGR nullspace escape experiment
 *
 * Compares direct park-to-load SGR against a joint-centre preference projected
 * through the closest CBF row's nullspace. This intentionally supplies no RRT
 * waypoint or other homotopy hint.
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "scene_dir.h"

namespace
{
    using microi_mpc::JointPosition;

    struct RunResult
    {
        size_t steps = 0;
        double goal_error_rad = 0.0;
        double min_h_m = 1e30;
        double max_slack_m = 0.0;
        double max_bias_rad = 0.0;
        double max_orthogonality_error_m = 0.0;
        double progress_percent = 0.0;
        bool settled = false;
        bool safety_stop = false;
    };

    double maxError(const JointPosition& a, const JointPosition& b)
    {
        double error = 0.0;
        for (size_t joint = 0; joint < microi_mpc::constants::kNumArmAxes; ++joint)
        {
            error = std::max(error, std::abs(a[joint] - b[joint]));
        }
        return error;
    }

    std::optional<RunResult> run(const std::string& scene_dir, double gain)
    {
        microi_mpc::MicroiMPCConfig config;
        config.control_period = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
        config.mpc.dt = config.control_period;
        config.mpc.horizon = 16;
        config.mpc.polish = false;
        config.cbf.enabled = true;
        config.cbf.max_rows = 12;
        config.collision.safe_distance_m = 0.005;
        config.nullspace_escape.enabled = gain > 0.0;
        config.nullspace_escape.gain = gain;

        const auto limits = microi_mpc::robot_model::getJbtC12aDefaultLimits();
        for (size_t joint = 0; joint < microi_mpc::constants::kNumArmAxes; ++joint)
        {
            config.nullspace_escape.preferred_position_rad[joint] =
                0.5 * (limits.position_min[joint] + limits.position_max[joint]);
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
            result.max_bias_rad = std::max(result.max_bias_rad, step.value.nullspace_bias_norm_rad);
            result.max_orthogonality_error_m =
                std::max(result.max_orthogonality_error_m,
                         std::abs(step.value.nullspace_gradient_dot_bias_m));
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

    std::printf("gain result steps progress_pct goal_error_mrad min_h_mm max_slack_mm max_bias_rad max_|gTb|_m\n");
    for (const double gain : {0.0, 0.25, 0.5, 1.0})
    {
        const auto result = run(scene_dir, gain);
        if (!result)
        {
            std::fprintf(stderr, "gain %.2f: run failed\n", gain);
            return 1;
        }
        const char* outcome = result->settled ? "settled" : (result->safety_stop ? "safety-stop" : "timeout");
        std::printf("%.2f %s %zu %.3f %.3f %+.3f %.6f %.6f %.3e\n", gain, outcome, result->steps,
                result->progress_percent, result->goal_error_rad * 1000.0, result->min_h_m * 1000.0,
                result->max_slack_m * 1000.0, result->max_bias_rad, result->max_orthogonality_error_m);
    }
    return 0;
}