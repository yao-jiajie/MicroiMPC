#include <gtest/gtest.h>

#include <cmath>

#include "microi_mpc/reference/nullspace_escape.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfRow;
using microi_mpc::reference::applyNullspaceGoalBias;

TEST(NullspaceEscape, ProjectsPreferenceOrthogonalToBarrierGradient)
{
    JointPosition goal{};
    JointPosition preferred{};
    preferred[0] = 0.4;
    preferred[1] = 0.2;
    preferred[2] = -0.3;

    CbfRow row;
    row.active = true;
    row.grad[0] = 2.0;
    row.grad[1] = 1.0;

    const auto result =
        applyNullspaceGoalBias(goal, preferred, row, microi_mpc::robot_model::getJbtC12aDefaultLimits(), 0.5);

    ASSERT_TRUE(result.applied);
    EXPECT_NEAR(result.gradient_dot_bias_m, 0.0, 1e-15);
    EXPECT_NEAR(2.0 * result.bias_rad[0] + result.bias_rad[1], 0.0, 1e-15);
    EXPECT_NEAR(result.bias_rad[2], -0.15, 1e-15);
}

TEST(NullspaceEscape, UniformBoxScalingPreservesOrthogonality)
{
    const auto limit = microi_mpc::robot_model::getJbtC12aDefaultLimits();
    JointPosition goal{};
    goal[0] = limit.position_max[0] - 0.01;
    JointPosition preferred{};
    preferred[0] = limit.position_max[0];
    preferred[1] = 10.0;

    CbfRow row;
    row.active = true;
    row.grad[0] = 1.0;
    row.grad[1] = 1.0;

    const auto result = applyNullspaceGoalBias(goal, preferred, row, limit, 1.0);

    ASSERT_TRUE(result.applied);
    EXPECT_LE(result.guided_goal_rad[0], limit.position_max[0]);
    EXPECT_LE(result.guided_goal_rad[1], limit.position_max[1]);
    EXPECT_NEAR(result.gradient_dot_bias_m, 0.0, 1e-12);
}

TEST(NullspaceEscape, DisabledGainLeavesGoalUnchanged)
{
    JointPosition goal{};
    goal[0] = 0.2;
    CbfRow row;
    row.active = true;
    row.grad[0] = 1.0;

    const auto result =
        applyNullspaceGoalBias(goal, JointPosition{}, row, microi_mpc::robot_model::getJbtC12aDefaultLimits(), 0.0);

    EXPECT_FALSE(result.applied);
    EXPECT_EQ(result.guided_goal_rad, goal);
}