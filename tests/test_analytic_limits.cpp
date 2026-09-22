#include <gtest/gtest.h>

#include <limits>

#include "microi_mpc/safety/analytic_limits.h"

namespace
{
    microi_mpc::robot_model::JointLimit limits()
    {
        microi_mpc::robot_model::JointLimit l;
        l.dof = 1;
        l.position_min.fill(-10);
        l.position_max.fill(10);
        l.velocity_max.fill(10);
        l.acceleration_max.fill(10);
        l.jerk_max.fill(10);
        return l;
    }
}  // namespace

TEST(AnalyticLimits, RejectsInteriorPositionMaximumWithLegalEndpoints)
{
    auto l = limits();
    l.position_max[0] = 0.2;
    microi_mpc::JointPosition q{}, v{}, a{}, j{};
    v[0] = 1;
    a[0] = -2;
    const auto r = microi_mpc::safety::checkCubicSegment(l, q, v, a, j, 1);
    EXPECT_FALSE(r.valid);
    EXPECT_STREQ(r.quantity, "position");
    EXPECT_DOUBLE_EQ(r.time_s, 0.5);
}

TEST(AnalyticLimits, RejectsInteriorVelocityMaximumWithLegalEndpoints)
{
    auto l = limits();
    l.velocity_max[0] = 0.2;
    microi_mpc::JointPosition q{}, v{}, a{}, j{};
    a[0] = 1;
    j[0] = -2;
    const auto r = microi_mpc::safety::checkCubicSegment(l, q, v, a, j, 1);
    EXPECT_FALSE(r.valid);
    EXPECT_STREQ(r.quantity, "velocity");
    EXPECT_DOUBLE_EQ(r.time_s, 0.5);
}

TEST(AnalyticLimits, ChecksQuadraticVelocityRootsAndInactivePadding)
{
    auto l = limits();
    l.position_max[0] = 0.6;
    microi_mpc::JointPosition q{}, v{}, a{}, j{};
    v[0] = 1;
    j[0] = -2;
    q[1] = std::numeric_limits<double>::quiet_NaN();
    const auto r = microi_mpc::safety::checkCubicSegment(l, q, v, a, j, 1.5);
    EXPECT_FALSE(r.valid);
    EXPECT_STREQ(r.quantity, "position");
    EXPECT_DOUBLE_EQ(r.time_s, 1);
    l.position_max[0] = 1;
    EXPECT_TRUE(microi_mpc::safety::checkCubicSegment(l, q, v, a, j, 1.5).valid);
}

TEST(AnalyticLimits, RejectsNonfiniteAndInvalidInputs)
{
    auto l = limits();
    microi_mpc::JointPosition q{}, v{}, a{}, j{};
    EXPECT_FALSE(microi_mpc::safety::checkCubicSegment(l, q, v, a, j, -1).valid);
    j[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(microi_mpc::safety::checkAnalyticState(l, q, v, a, j).valid);
    j[0] = 0;
    a[0] = 10.00001;
    EXPECT_FALSE(microi_mpc::safety::checkAnalyticState(l, q, v, a, j).valid);
    a[0] = 10;
    EXPECT_TRUE(microi_mpc::safety::checkCubicSegment(l, q, v, a, j, 0).valid);
}
