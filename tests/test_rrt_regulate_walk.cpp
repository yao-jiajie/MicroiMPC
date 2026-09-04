#include <gtest/gtest.h>

#include <iostream>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/planner/rrt_planner.h"
#include "microi_mpc/planner/rrt_walk.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "scene_dir.h"

using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::planner::defaultC12aLoadGoal;
using microi_mpc::planner::defaultC12aPark;
using microi_mpc::planner::RrtPlanner;
using microi_mpc::planner::ViaWalkOptions;

namespace
{
    microi_mpc::collision::SceneLoaderOptions cellOptions()
    {
        microi_mpc::collision::SceneLoaderOptions options;
        options.excluded_static_pieces = {microi_mpc::constants::kC12aMachineTableDeviceId};
        options.load_flange_tools = false;
        return options;
    }

    MicroiMPCConfig walkConfig()
    {
        // The cabinet recipe: 16 ms window x 16 = 256 ms lookahead, the
        // configuration the Regulate mode is designed around. A 4 ms offline
        // period shortens the rest-reachable lookahead to 64 ms and the arm
        // crawls at ~1 mrad/s.
        MicroiMPCConfig config;
        config.control_period = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
        config.mpc.dt = config.control_period;
        config.mpc.horizon = 16;
        config.mpc.polish = false;
        config.cbf.enabled = true;
        config.cbf.max_rows = 12;
        // The load pose is ~5.6 mm from a machine wall; the default 15 mm air
        // gap would keep the arm 10 mm short of it forever. Same value as the
        // direct_p2p_cbf case, and the planner's margin must not exceed it or
        // the vias sit inside the barrier.
        config.collision.safe_distance_m = 0.005;
        return config;
    }
}  // namespace

/// The 0.2.0 acceptance case: RRT plans park→load around the machine frame
/// (the straight line penetrates ~37 mm and stalls SGR), then the waypoint
/// chain is walked through the real SCM fast layer one via at a time.
TEST(RrtRegulateWalk, WalksTheRrtChainFromParkToLoad)
{
    const std::string scene_dir = testSceneDir();
    if (scene_dir.empty())
    {
        GTEST_SKIP() << "C12A scene not available";
    }

    microi_mpc::planner::RrtPlannerConfig planner_config;
    planner_config.number_of_multithreading = 1;
    planner_config.seed_mode = microi_mpc::planner::RrtSeedMode::kFixed;
    planner_config.random_seed = 2026;
    planner_config.max_time_s = 8.0;
    // Match the fast layer's air gap: a via with less clearance sits inside
    // the barrier and SCM stalls before it.
    planner_config.safe_distance_m = 0.005;

    RrtPlanner planner;
    const auto configured = planner.configure(planner_config);
    ASSERT_TRUE(configured.ok()) << configured.message;
    const auto loaded = planner.loadScene(scene_dir, cellOptions());
    ASSERT_TRUE(loaded.ok()) << loaded.message;

    const auto planned = planner.plan(defaultC12aPark());
    ASSERT_TRUE(planned.ok()) << planned.message;
    const auto &waypoints = planned.value.waypoints_rad;
    EXPECT_GE(waypoints.size(), 2u);
    std::cout << "RRT: " << waypoints.size() << " waypoints, path " << planned.value.path_length_rad
              << " rad, min_d " << planned.value.min_clearance_m * 1000.0 << " mm, solve "
              << planned.value.solve_time_ms << " ms\n";

    MicroiMPC mpc;
    const auto run_config = walkConfig();
    const auto configured_run = mpc.configure(run_config);
    ASSERT_TRUE(configured_run.ok()) << configured_run.message;
    const auto loaded_run = mpc.loadScene(scene_dir, cellOptions());
    ASSERT_TRUE(loaded_run.ok()) << loaded_run.message;
    mpc.reset(defaultC12aPark());

    ViaWalkOptions walk;
    walk.track_true_clearance = true;
    const auto walked = microi_mpc::planner::walkViaChain(mpc, waypoints, walk);
    ASSERT_TRUE(walked.ok()) << walked.message;

    const auto &result = walked.value;
    std::cout << "walk: " << result.total_steps << " steps, goal error "
              << result.final_goal_error_rad * 1000.0 << " mrad, min h " << result.min_barrier_h * 1000.0
              << " mm, min clearance " << result.min_true_clearance_m * 1000.0 << " mm, slack "
              << result.max_slack_m * 1000.0 << " mm\n";

    // The whole point of the chain: the fast layer must actually arrive at the
    // load pose, not stall at the barrier in front of the frame.
    EXPECT_LT(result.final_goal_error_rad, microi_mpc::constants::kGoalSettleRad);
    // Every via must have been reached (the walk aborts otherwise) and the
    // guarded run must never actually penetrate.
    EXPECT_EQ(result.steps_per_via.size(), waypoints.size());
    EXPECT_GE(result.min_true_clearance_m, 0.0);
    EXPECT_LE(result.max_slack_m, microi_mpc::constants::kBarrierHoldM);
}
