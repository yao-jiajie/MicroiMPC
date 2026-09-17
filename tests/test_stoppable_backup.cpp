#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/reference/stoppable_backup.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::reference::BackupPlan;
using microi_mpc::reference::StoppableBackup;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

TEST(StoppableBackup, RestStateNeedsNoBraking)
{
    const auto limit = getJbtC12aDefaultLimits();
    const StoppableBackup backup;
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    const auto plan = backup.plan(q, v, a, limit);
    EXPECT_TRUE(plan.valid) << plan.message;
    ASSERT_FALSE(plan.samples.empty());
    EXPECT_NEAR(plan.duration_s, 0.0, 1e-9);
    EXPECT_NEAR(plan.samples.back().position[0], q[0], 1e-9);
}

TEST(StoppableBackup, MovingAxisStopsAheadAndAtRest)
{
    const auto limit = getJbtC12aDefaultLimits();
    const StoppableBackup backup;
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    v[0] = 0.2;
    const auto plan = backup.plan(q, v, a, limit);
    EXPECT_TRUE(plan.valid) << plan.message;
    ASSERT_FALSE(plan.samples.empty());
    EXPECT_GT(plan.duration_s, 0.0);
    EXPECT_GT(plan.samples.back().position[0], q[0]);
    EXPECT_LT(plan.samples.back().position[0], 0.05);
    EXPECT_NEAR(plan.samples.back().velocity[0], 0.0, 1e-9);
    EXPECT_NEAR(plan.samples.back().acceleration[0], 0.0, 1e-9);
    EXPECT_LE(plan.max_velocity_ratio, 1.0 + 1e-6);
    EXPECT_LE(plan.max_acceleration_ratio, 1.0 + 1e-6);
    EXPECT_LE(plan.max_jerk_ratio, 1.0 + 1e-6);

    // Backwards motion stops behind the start.
    v[0] = -0.2;
    const auto reverse = backup.plan(q, v, a, limit);
    EXPECT_TRUE(reverse.valid) << reverse.message;
    EXPECT_LT(reverse.samples.back().position[0], q[0]);
}

TEST(StoppableBackup, NonzeroAccelerationIsIncluded)
{
    const auto limit = getJbtC12aDefaultLimits();
    const StoppableBackup backup;
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    v[0] = 0.1;
    a[0] = 1.0;  // still accelerating when the brake is asked for
    const auto plan = backup.plan(q, v, a, limit);
    EXPECT_TRUE(plan.valid) << plan.message;
    ASSERT_FALSE(plan.samples.empty());
    EXPECT_NEAR(plan.samples.back().velocity[0], 0.0, 1e-9);
    // Stopping from an accelerating state must travel at least as far as the
    // stop distance of the entry velocity alone.
    EXPECT_GT(plan.samples.back().position[0], 0.011);
}

TEST(StoppableBackup, RejectsOutOfBoxStartState)
{
    const auto limit = getJbtC12aDefaultLimits();
    const StoppableBackup backup;
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    v[0] = 2.0 * limit.velocity_max[0];
    const auto plan = backup.plan(q, v, a, limit);
    EXPECT_FALSE(plan.valid);
    EXPECT_NE(plan.message.find("velocity"), std::string::npos);
}

// The QP stops at its solver tolerance, so a committed endpoint can sit a few
// eps outside the acceleration box. That is a numerical artifact, not a state
// outside the fallback domain; the rollout clamps it in.
TEST(StoppableBackup, ToleratesSolverToleranceOnTheStartState)
{
    const auto limit = getJbtC12aDefaultLimits();
    const StoppableBackup backup;
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    a[0] = limit.acceleration_max[0] * (1.0 + 1e-6);
    const auto plan = backup.plan(q, v, a, limit);
    EXPECT_TRUE(plan.valid) << plan.message;

    a[0] = limit.acceleration_max[0] * 1.1;  // beyond the tolerance: reject
    const auto rejected = backup.plan(q, v, a, limit);
    EXPECT_FALSE(rejected.valid);
    EXPECT_NE(rejected.message.find("acceleration"), std::string::npos);
}

TEST(StoppableBackup, DurationCapRejectsLongBrakes)
{
    auto limit = getJbtC12aDefaultLimits();
    limit.velocity_max[0] = 2.0;
    StoppableBackup::Config config;
    config.max_duration_s = 1e-6;
    const StoppableBackup backup(config);
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    v[0] = 0.2;
    const auto plan = backup.plan(q, v, a, limit);
    EXPECT_FALSE(plan.valid);
    EXPECT_NE(plan.message.find("duration"), std::string::npos);
}

TEST(StoppableBackup, ValidateRejectsRolloutThatDoesNotEndAtRest)
{
    const auto limit = getJbtC12aDefaultLimits();
    const StoppableBackup backup;
    JointPosition q{};
    JointPosition v{};
    JointPosition a{};
    v[0] = 0.2;
    auto plan = backup.plan(q, v, a, limit);
    ASSERT_TRUE(plan.valid) << plan.message;
    plan.samples.back().velocity[0] = 0.05;
    const auto checked = backup.validate(plan.samples, limit);
    EXPECT_FALSE(checked.valid);
    EXPECT_NE(checked.message.find("rest"), std::string::npos);
}
