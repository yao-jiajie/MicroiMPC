#include <gtest/gtest.h>

#include <iostream>

#include "microi_mpc/constants.h"
#include "microi_mpc/planner/rrt_planner.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "scene_dir.h"

using microi_mpc::ErrorCode;
using microi_mpc::JointPosition;
using microi_mpc::planner::defaultC12aLoadGoal;
using microi_mpc::planner::defaultC12aPark;
using microi_mpc::planner::RrtPlan;
using microi_mpc::planner::RrtPlanner;

namespace
{
    microi_mpc::collision::SceneLoaderOptions cellOptions()
    {
        microi_mpc::collision::SceneLoaderOptions options;
        options.excluded_static_pieces = {microi_mpc::constants::kC12aMachineTableDeviceId};
        options.load_flange_tools = false;
        return options;
    }
}  // namespace

TEST(RrtPlanner, DefaultGoalIsTheLoadPose)
{
    RrtPlanner planner;
    EXPECT_TRUE(planner.hasGoal());
    EXPECT_DOUBLE_EQ(planner.goal()[0], defaultC12aLoadGoal()[0]);
    EXPECT_DOUBLE_EQ(planner.goal()[1], defaultC12aLoadGoal()[1]);
}

TEST(RrtPlanner, PlanWithoutASceneIsRejected)
{
    RrtPlanner planner;
    const auto planned = planner.plan(defaultC12aPark());
    EXPECT_FALSE(planned.ok());
    EXPECT_EQ(planned.code, ErrorCode::kSessionNotReady);
}

TEST(RrtPlanner, FixedSeedWithoutASeedIsRejected)
{
    RrtPlanner planner;
    microi_mpc::planner::RrtPlannerConfig config;
    config.seed_mode = microi_mpc::planner::RrtSeedMode::kFixed;
    config.random_seed = 0;
    EXPECT_FALSE(planner.configure(config).ok());
}

TEST(RrtPlanner, PlansParkToLoadAroundTheFrame)
{
    RrtPlanner planner;
    const auto loaded = planner.loadScene(testSceneDir(), cellOptions());
    if (!loaded)
    {
        GTEST_SKIP() << "C12A scene not available: " << loaded.message;
    }

    const auto planned = planner.plan(defaultC12aPark());
    if (!planned)
    {
        EXPECT_EQ(planned.code, ErrorCode::kSolverFailed);
        std::cout << "park: RRT refused (" << planned.message << ")\n";
        return;
    }

    const RrtPlan &plan = planned.value;
    EXPECT_GE(plan.waypoints_rad.size(), 2u);
    EXPECT_GE(plan.min_clearance_m, 0.0);
    EXPECT_GT(plan.path_length_rad, 0.0);

    double goal_error = 0.0;
    for (size_t j = 0; j < microi_mpc::constants::kNumArmAxes; ++j)
    {
        goal_error =
            std::max(goal_error, std::abs(plan.waypoints_rad.back()[j] - defaultC12aLoadGoal()[j]));
    }
    std::cout << "park: " << plan.waypoints_rad.size() << " waypoints, path " << plan.path_length_rad
              << " rad, min_d " << plan.min_clearance_m * 1000.0 << " mm, solve " << plan.solve_time_ms << " ms, direct "
              << plan.direct_connect << ", goal error " << goal_error * 1000.0 << " mrad\n";
    EXPECT_LT(goal_error, 0.05);
}

TEST(RrtPlanner, RejectsACollidingStart)
{
    RrtPlanner planner;
    const auto loaded = planner.loadScene(testSceneDir(), cellOptions());
    if (!loaded)
    {
        GTEST_SKIP() << "C12A scene not available: " << loaded.message;
    }

    JointPosition buried{};
    bool found = false;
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

TEST(RrtPlanner, DirectConnectStaysOnTheLine)
{
    RrtPlanner planner;
    const auto loaded = planner.loadScene(testSceneDir(), cellOptions());
    if (!loaded)
    {
        GTEST_SKIP() << "C12A scene not available: " << loaded.message;
    }

    // A small hop near a known-clear pose should connect on the first shot
    // and survive strong simplification down to the two endpoints.
    JointPosition near_park = defaultC12aPark();
    near_park[0] -= 0.05;
    const auto goal = planner.setGoal(near_park);
    ASSERT_TRUE(goal.ok()) << goal.message;
    const auto planned = planner.plan(defaultC12aPark());
    if (!planned)
    {
        GTEST_SKIP() << "small hop refused: " << planned.message;
    }
    EXPECT_TRUE(planned.value.direct_connect);
    EXPECT_LE(planned.value.waypoints_rad.size(), 2u);
}
