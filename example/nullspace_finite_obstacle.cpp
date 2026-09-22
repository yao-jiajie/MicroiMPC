/*
 * microi_mpc - Finite-obstacle experiment: what is the nullspace escape for?
 *
 * The head-on park-to-load case (nullspace_escape_experiment.cpp) shows both
 * experimental mechanisms stop where they should: no local gradient can plan
 * a detour through the machine frame. The honest question left open is what
 * the mechanisms ARE useful for locally. This experiment gives them their
 * best chance: a FINITE box placed on an otherwise clear start-to-goal line,
 * plus a swept direction source (preferred position), so at least one run
 * has the "correct" tangent direction. If a mechanism can locally detour a
 * finite obstacle when told which way to slide, that is its value: executing
 * a given tangent direction safely inside the fast layer. If it cannot even
 * then, the direction source is not the only missing piece.
 *
 * Scenario: start = park, goal = park + (-0.60, +0.50, 0, 0, 0, 0) (straight
 * line clear of the cell, verified by RrtPlanner direct connect). A synthetic
 * box sits on the flange midpoint of that line; placement is probed with MORA
 * distance queries (start / goal clear, some point of the line penetrating).
 * Modes: baseline (box, no mechanism) and cost (NullspaceCostConfig, beta =
 * 50) with a swept direction source. Same safety gate as always:
 * max_slack > 1 mm stops.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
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

    struct Run
    {
        Mode mode;
        double gain = 0.0;
        JointPosition preferred{};
        size_t steps = 0;
        double goal_error_rad = 0.0;
        double min_clearance_m = 1e30;
        double max_slack_m = 0.0;
        double solve_mean_ms = 0.0;
        bool settled = false;
        bool safety_stop = false;
        bool endpoints_hit = false;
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

    double maxError(const JointPosition& a, const JointPosition& b)
    {
        double error = 0.0;
        for (size_t joint = 0; joint < kAxes; ++joint)
        {
            error = std::max(error, std::abs(a[joint] - b[joint]));
        }
        return error;
    }

    microi_mpc::collision::SceneLoaderOptions cellOptions()
    {
        microi_mpc::collision::SceneLoaderOptions options;
        options.excluded_static_pieces = {microi_mpc::constants::kC12aMachineTableDeviceId};
        options.load_flange_tools = false;
        return options;
    }

    bool runOne(const std::string& scene_dir, double box_side_m, const double box_center_m[3], Run* out)
    {
        microi_mpc::MicroiMPCConfig config;
        config.control_period = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
        config.mpc.dt = config.control_period;
        config.mpc.horizon = 16;
        config.mpc.polish = false;
        config.cbf.enabled = true;
        config.cbf.max_rows = 12;
        config.collision.safe_distance_m = 0.005;

        switch (out->mode)
        {
            case Mode::kBaseline:
                break;
            case Mode::kCost:
                config.nullspace_cost.enabled = true;
                config.nullspace_cost.gain = out->gain;
                config.nullspace_cost.tangent_step_rad = 1.0e-3;
                config.nullspace_cost.preferred_position_rad = out->preferred;
                break;
        }

        microi_mpc::MicroiMPC controller;
        auto configured = controller.configure(config);
        if (!configured)
        {
            std::fprintf(stderr, "configure: %s\n", configured.message.c_str());
            return false;
        }
        auto loaded = controller.loadScene(scene_dir, cellOptions());
        if (!loaded)
        {
            std::fprintf(stderr, "scene: %s\n", loaded.message.c_str());
            return false;
        }

        mora::SE3 tf_box = mora::SE3::Identity();
        tf_box.translation() = mora::Vector3(box_center_m[0], box_center_m[1], box_center_m[2]);
        if (box_side_m > 0.0)
        {
            auto box =
                controller.addDynamicBox("finite_probe", Eigen::Vector3d(box_side_m, box_side_m, box_side_m), tf_box);
            if (!box)
            {
                std::fprintf(stderr, "box: %s\n", box.message.c_str());
                return false;
            }
        }

        const JointPosition start = microi_mpc::planner::defaultC12aPark();
        JointPosition goal = start;
        goal[0] -= 0.60;
        goal[1] += 0.50;
        const double initial_error = maxError(start, goal);
        controller.reset(start);

        // Self-validating placement: the box must leave both endpoints clear,
        // otherwise the run would just measure a start/goal collision.
        auto start_clearance = controller.barrierClearanceAt(start);
        auto goal_clearance = controller.barrierClearanceAt(goal);
        if (start_clearance && start_clearance.value.signed_distance_m < 0.005)
        {
            out->endpoints_hit = true;
            return true;
        }
        if (goal_clearance && goal_clearance.value.signed_distance_m < 0.005)
        {
            out->endpoints_hit = true;
            return true;
        }

        auto goal_set = controller.setGoal(goal);
        if (!goal_set)
        {
            std::fprintf(stderr, "goal: %s\n", goal_set.message.c_str());
            return false;
        }

        JointPosition command = start;
        constexpr size_t kMaxSteps = 1250;
        for (; out->steps < kMaxSteps; ++out->steps)
        {
            auto step = controller.computeStep();
            if (!step)
            {
                std::fprintf(stderr, "step %zu: %s\n", out->steps, step.message.c_str());
                return false;
            }
            command = step.value.command_rad;
            out->max_slack_m = std::max(out->max_slack_m, step.value.max_slack);
            out->solve_mean_ms += step.value.solve_time_ms;
            auto clearance = controller.barrierClearanceAt(command);
            if (clearance)
            {
                out->min_clearance_m = std::min(out->min_clearance_m, clearance.value.signed_distance_m);
            }
            if (step.value.max_slack > microi_mpc::constants::kBarrierHoldM)
            {
                out->safety_stop = true;
                ++out->steps;
                break;
            }
            if (maxError(command, goal) < microi_mpc::constants::kGoalSettleRad)
            {
                out->settled = true;
                ++out->steps;
                break;
            }
        }
        out->goal_error_rad = maxError(command, goal);
        out->solve_mean_ms /= static_cast<double>(std::max<size_t>(1, out->steps));
        static_cast<void>(initial_error);
        return true;
    }

    void printRun(const Run& run)
    {
        if (run.endpoints_hit)
        {
            std::printf("%-8s %5.1f %4s %-11s\n", modeName(run.mode), run.gain, "-", "endpoint-hit");
            return;
        }
        const char* outcome = run.settled ? "settled" : (run.safety_stop ? "safety-stop" : "timeout");
        std::printf("%-8s %5.1f %4zu %-11s %8.3f %7.3f %8.6f %6.2f\n", modeName(run.mode), run.gain, run.steps, outcome,
                    run.goal_error_rad * 1000.0, run.min_clearance_m * 1000.0, run.max_slack_m * 1000.0,
                    run.solve_mean_ms);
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

    const JointPosition start = microi_mpc::planner::defaultC12aPark();
    JointPosition goal = start;
    goal[0] -= 0.60;
    goal[1] += 0.50;

    const auto limits = microi_mpc::robot_model::getJbtC12aDefaultLimits();
    JointPosition box_center{};
    for (size_t j = 0; j < kAxes; ++j)
    {
        box_center[j] = 0.5 * (limits.position_min[j] + limits.position_max[j]);
    }

    // Direction sources: the joint-box centre plus axis-aligned offsets around
    // the goal, so at least one run has a tangent direction pointing around
    // the box. Box placements were probed with MORA distance queries (start /
    // goal clear, some point of the straight line penetrating the box).
    std::vector<JointPosition> preferreds;
    preferreds.push_back(box_center);
    for (const int axis : {0, 1, 2})
    {
        for (const double delta : {-0.3, 0.3})
        {
            JointPosition pref = goal;
            pref[axis] += delta;
            preferreds.push_back(pref);
        }
    }

    struct Placement
    {
        double side;
        double center[3];
    };
    const Placement placements[] = {
        {0.08, {-0.394, 0.296, 0.266}},  // blocks mid 25/50/75% of the line
        {0.08, {-0.394, 0.296, 0.366}},  // blocks the end of the line
    };

    bool ok = true;

    {
        std::printf("no box (empty-space reference)\n");
        std::printf("%-8s %5s %4s %-11s %8s %7s %8s %6s\n", "mode", "gain", "steps", "outcome", "goal_err", "min_d",
                    "max_slack", "solve");
        std::printf("%-8s %5s %4s %-11s %8s %7s %8s %6s\n", "", "", "", "", "mrad", "mm", "mm", "ms");
        const double nowhere[3] = {0.0, 0.0, 0.0};
        Run empty{Mode::kBaseline, 0.0, {}, 0, 0.0, 1e30, 0.0, 0.0, false, false, false};
        if (!runOne(scene_dir, 0.0, nowhere, &empty))
        {
            ok = false;
        }
        else
        {
            printRun(empty);
        }
    }

    for (const Placement& placement : placements)
    {
        const double* center = placement.center;
        std::printf("box side %.2f m at (%.3f, %.3f, %.3f)\n", placement.side, center[0], center[1], center[2]);
        std::printf("%-8s %5s %4s %-11s %8s %7s %8s %6s\n", "mode", "gain", "steps", "outcome", "goal_err", "min_d",
                    "max_slack", "solve");
        std::printf("%-8s %5s %4s %-11s %8s %7s %8s %6s\n", "", "", "", "", "mrad", "mm", "mm", "ms");

        Run baseline{Mode::kBaseline, 0.0, {}, 0, 0.0, 1e30, 0.0, 0.0, false, false, false};
        if (!runOne(scene_dir, placement.side, center, &baseline))
        {
            ok = false;
            continue;
        }
        printRun(baseline);

        for (const auto& preferred : preferreds)
        {
            Run cost{Mode::kCost, 50.0, preferred, 0, 0.0, 1e30, 0.0, 0.0, false, false, false};
            if (!runOne(scene_dir, placement.side, center, &cost))
            {
                ok = false;
                continue;
            }
            printRun(cost);
        }
    }
    return ok ? 0 : 1;
}
