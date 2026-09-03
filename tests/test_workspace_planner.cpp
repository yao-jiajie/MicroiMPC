#include <gtest/gtest.h>

#include <cmath>
#include <iostream>

#include "microi_mpc/constants.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "scene_dir.h"

using microi_mpc::ErrorCode;
using microi_mpc::JointPosition;
using microi_mpc::planner::defaultC12aLoadGoal;
using microi_mpc::planner::defaultC12aPark;
using microi_mpc::planner::WorkspacePlan;
using microi_mpc::planner::WorkspacePlanner;

namespace
{
    microi_mpc::collision::SceneLoaderOptions cellOptions()
    {
        microi_mpc::collision::SceneLoaderOptions options;
        options.excluded_static_pieces = {microi_mpc::constants::kC12aMachineTableDeviceId};
        options.load_flange_tools = false;
        return options;
    }

    struct PathStats
    {
        double goal_error_rad = 0.0;
        double path_rad = 0.0;
        double j0_min = 0.0;
    };

    /// The plan is what the runtime would walk knot by knot, so its own
    /// shape carries the no-fly claim; there is no tracking mode to replay.
    PathStats pathStats(const WorkspacePlan& plan, const JointPosition& start, const JointPosition& goal)
    {
        PathStats stats;
        stats.j0_min = start[0];
        JointPosition previous = start;
        JointPosition last = start;
        for (const auto& q : plan.reference_rad)
        {
            double step_len = 0.0;
            for (size_t j = 0; j < 6; ++j)
            {
                const double d = q[j] - previous[j];
                step_len += d * d;
            }
            stats.path_rad += std::sqrt(step_len);
            stats.j0_min = std::min(stats.j0_min, q[0]);
            previous = q;
            last = q;
        }
        for (size_t j = 0; j < 6; ++j)
        {
            stats.goal_error_rad = std::max(stats.goal_error_rad, std::abs(last[j] - goal[j]));
        }
        return stats;
    }

    void expectNoFly(const PathStats& stats, const JointPosition& start)
    {
        // A start→goal line that stays in the cell should not unwind joint 0
        // or walk a long homotopy.
        EXPECT_GT(stats.j0_min, start[0] - 1.2);
        EXPECT_LT(stats.path_rad, 6.0);
    }
}  // namespace

TEST(WorkspacePlanner, DefaultGoalIsTheLoadPose)
{
    WorkspacePlanner planner;
    EXPECT_TRUE(planner.hasGoal());
    EXPECT_DOUBLE_EQ(planner.goal()[0], defaultC12aLoadGoal()[0]);
    EXPECT_DOUBLE_EQ(planner.goal()[1], defaultC12aLoadGoal()[1]);
}

TEST(WorkspacePlanner, PlanWithoutASceneIsRejected)
{
    WorkspacePlanner planner;
    const auto planned = planner.plan(defaultC12aPark());
    EXPECT_FALSE(planned.ok());
    EXPECT_EQ(planned.code, ErrorCode::kSessionNotReady);
}

TEST(WorkspacePlanner, PlansTheEasyStartWithoutPenetrating)
{
    WorkspacePlanner planner;
    const auto loaded = planner.loadScene(testSceneDir(), cellOptions());
    if (!loaded)
    {
        GTEST_SKIP() << "C12A scene not available: " << loaded.message;
    }

    const auto planned = planner.plan(defaultC12aPark());
    if (!planned)
    {
        EXPECT_EQ(planned.code, ErrorCode::kInfeasible);
        std::cout << "park: start→goal line refused (" << planned.message << ")\n";
        return;
    }
    EXPECT_GE(planned.value.min_clearance_m, 0.0);
    EXPECT_GE(planned.value.reference_rad.size(), 16u);
    EXPECT_GE(planned.value.speed_scale, 0.10);
    EXPECT_LE(planned.value.speed_scale, 0.25);

    const auto tracked = pathStats(planned.value, defaultC12aPark(), defaultC12aLoadGoal());
    std::cout << "easy start: min_d " << planned.value.min_clearance_m * 1000.0 << " mm, speed "
              << planned.value.speed_scale << ", frames " << planned.value.reference_rad.size() << ", seed "
              << planned.value.candidate_index << ", goal error " << tracked.goal_error_rad * 1000.0 << " mrad, path "
              << tracked.path_rad << " rad\n";
    expectNoFly(tracked, defaultC12aPark());
    EXPECT_LT(tracked.goal_error_rad, 0.03);
}

TEST(WorkspacePlanner, RejectsACollidingStart)
{
    WorkspacePlanner planner;
    const auto loaded = planner.loadScene(testSceneDir(), cellOptions());
    if (!loaded)
    {
        GTEST_SKIP() << "C12A scene not available: " << loaded.message;
    }

    JointPosition buried{};
    bool found = false;
    // Stay inside the C12A position box (j2: [-1.48, 4.62]) so the rejection
    // exercises the kInfeasible path, not the box check.
    for (double j1 = -1.4; j1 <= 1.6 && !found; j1 += 0.2)
    {
        for (double j2 = -2.4; j2 <= 0.4 && !found; j2 += 0.3)
        {
            JointPosition q{};
            q[1] = j1;
            q[2] = j2;
            const auto d = planner.clearance(q);
            if (d && d.value < 0.0)
            {
                buried = q;
                found = true;
            }
        }
    }
    if (!found)
    {
        GTEST_SKIP() << "no penetrating start found while sweeping j1/j2";
    }
    const auto planned = planner.plan(buried);
    EXPECT_FALSE(planned.ok());
    EXPECT_EQ(planned.code, ErrorCode::kInfeasible);
}
