#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "microi_mpc/constants.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::reference::regulateSetpoint;
using microi_mpc::reference::restReachableInterval;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

// A 64 ms window is far too short to reach a_max: the acceleration alone needs
// a/j = 100 ms to ramp in. What the axis can do rest to rest is the pure jerk
// hop j T^3 / 32, which is 0.49 mrad here against the 6.1 mrad a double
// integrator would promise.
TEST(RegulateSetpoint, ShortHorizonIsCappedByTheJerkBox)
{
    const double a = 6.0;
    const double v = 2.0;
    const double j = 60.0;
    const double T = 0.064;
    const auto reach = restReachableInterval(0.0, v, a, j, T);
    EXPECT_TRUE(reach.can_stop);
    const double expected = j * T * T * T / 32.0;
    EXPECT_NEAR(reach.hi, expected, 1e-12);
    EXPECT_NEAR(reach.lo, -expected, 1e-12);
    EXPECT_LT(reach.hi, a * (0.5 * T) * (0.5 * T));
}

TEST(RegulateSetpoint, LongHorizonHitsTheVelocityBox)
{
    const double a = 6.0;
    const double vmax = 2.0;
    const double j = 60.0;
    const double T = 2.0;
    const auto reach = restReachableInterval(0.0, vmax, a, j, T);
    EXPECT_TRUE(reach.can_stop);
    // Accelerate, coast at vmax, then stop -- the stop costing its jerk ramp.
    const double t_acc = vmax / a;
    const double d_acc = vmax * vmax / (2.0 * a);
    const double t_brake = vmax / a + a / j;
    const double d_brake = d_acc + vmax * a / (2.0 * j);
    const double expected = d_acc + vmax * (T - t_acc - t_brake) + d_brake;
    EXPECT_NEAR(reach.hi, expected, 1e-12);
}

TEST(RegulateSetpoint, JustEnoughTimeToStopIsTheBrakePoint)
{
    const double a = 6.0;
    const double j = 60.0;
    const double vel = 0.3;
    // Below a^2 / j the stop never reaches a_max: the acceleration is a
    // triangle and the stop takes 2 sqrt(v / j).
    const double T = 2.0 * std::sqrt(vel / j);
    const auto reach = restReachableInterval(vel, 2.0, a, j, T);
    ASSERT_TRUE(reach.can_stop);
    const double d_stop = vel * std::sqrt(vel / j);
    EXPECT_NEAR(reach.lo, d_stop, 1e-9);
    EXPECT_NEAR(reach.hi, d_stop, 1e-9);
}

// Above a^2 / j the stop saturates a_max: trapezoid, t_stop = v/a + a/j and
// d_stop = v^2/(2a) + v a/(2j). Closed form per docs/regulate.md section 4.2.
TEST(RegulateSetpoint, TrapezoidStopMatchesClosedForm)
{
    const double a = 6.0;
    const double j = 60.0;
    const double vel = 1.0;  // > a^2 / j = 0.6
    const double t_stop = vel / a + a / j;
    const double d_stop = vel * vel / (2.0 * a) + vel * a / (2.0 * j);

    const auto reach = restReachableInterval(vel, 2.0, a, j, t_stop);
    ASSERT_TRUE(reach.can_stop);
    EXPECT_NEAR(reach.lo, d_stop, 1e-9);
    EXPECT_NEAR(reach.hi, d_stop, 1e-9);

    // One epsilon less time cannot stop any more.
    const auto short_of = restReachableInterval(vel, 2.0, a, j, t_stop - 1e-6);
    EXPECT_FALSE(short_of.can_stop);
}

TEST(RegulateSetpoint, InputVelocityIsClampedToTheBox)
{
    const double a = 6.0;
    const double j = 60.0;
    const double T = 2.0;
    const double vmax = 2.0;
    const auto in_box = restReachableInterval(vmax, vmax, a, j, T);
    const auto over_box = restReachableInterval(3.0 * vmax, vmax, a, j, T);
    EXPECT_NEAR(over_box.hi, in_box.hi, 1e-12);
    EXPECT_NEAR(over_box.lo, in_box.lo, 1e-12);
    EXPECT_EQ(over_box.can_stop, in_box.can_stop);
}

// The interval must always be a valid bracket around the origin, and its
// extent is bounded by coasting the whole horizon at v_max.
TEST(RegulateSetpoint, IntervalIsABracketBoundedByCoasting)
{
    const auto limit = getJbtC12aDefaultLimits();
    std::mt19937 rng(7u);
    std::uniform_real_distribution<double> vel(-2.0, 2.0);
    std::uniform_real_distribution<double> horizon(0.004, 2.0);
    for (int i = 0; i < 200; ++i)
    {
        const double v = vel(rng);
        const double T = horizon(rng);
        for (size_t axis = 0; axis < microi_mpc::constants::kNumArmAxes; ++axis)
        {
            const auto reach = restReachableInterval(v, limit.velocity_max[axis], limit.acceleration_max[axis],
                                                     limit.jerk_max[axis], T);
            EXPECT_LE(reach.lo, reach.hi);
            EXPECT_LE(reach.hi, limit.velocity_max[axis] * T + 1e-9);
            EXPECT_GE(reach.lo, -limit.velocity_max[axis] * T - 1e-9);
        }
    }
}

TEST(RegulateSetpoint, CannotStopCollapsesToTheBrakingPoint)
{
    const double a = 6.0;
    const double j = 60.0;
    const double vel = 1.0;
    const double T = 0.064;
    const auto reach = restReachableInterval(vel, 2.0, a, j, T);
    EXPECT_FALSE(reach.can_stop);
    // Braking as hard as the boxes allow for the whole window, which is less
    // than a full stop and less than coasting.
    const double braked = vel * T - j * T * T * T / 6.0;
    EXPECT_NEAR(reach.lo, braked, 1e-9);
    EXPECT_NEAR(reach.hi, reach.lo, 1e-12);
    EXPECT_LT(reach.hi, vel * T);
}

TEST(RegulateSetpoint, NearGoalIsTheGoalAndFarGoalIsClipped)
{
    const auto limit = getJbtC12aDefaultLimits();
    const double T = 0.512;
    JointPosition q{};
    JointPosition v{};
    JointPosition near{};
    near[0] = 0.002;
    const auto locked = regulateSetpoint(q, v, near, limit, T);
    EXPECT_NEAR(locked[0], near[0], 1e-12);

    JointPosition far{};
    far[0] = 2.0;
    const auto clipped = regulateSetpoint(q, v, far, limit, T);
    const auto reach =
        restReachableInterval(0.0, limit.velocity_max[0], limit.acceleration_max[0], limit.jerk_max[0], T);
    EXPECT_NEAR(clipped[0], reach.hi, 1e-12);
    EXPECT_LT(clipped[0], far[0]);
}

TEST(RegulateSetpoint, AwayVelocityHoldsWhenRestSetIsOnTheWrongSide)
{
    auto limit = getJbtC12aDefaultLimits();
    const double speed = 0.2;
    for (size_t j = 0; j < microi_mpc::constants::kNumArmAxes; ++j)
    {
        limit.velocity_max[j] *= speed;
        limit.acceleration_max[j] *= speed;
        limit.jerk_max[j] *= speed;
    }
    // Long enough that this state can still stop: the whole point is the rest
    // set being on the wrong side, not the axis being uncontrollable.
    const double T = 0.512;
    JointPosition q{};
    JointPosition vel{};
    JointPosition goal{};
    q[1] = 0.9304;
    vel[1] = 0.1342;
    goal[1] = 0.929613;
    const auto reach =
        restReachableInterval(vel[1], limit.velocity_max[1], limit.acceleration_max[1], limit.jerk_max[1], T);
    ASSERT_TRUE(reach.can_stop);
    EXPECT_GT(reach.lo, 0.0);
    const auto held = regulateSetpoint(q, vel, goal, limit, T);
    EXPECT_NEAR(held[1], q[1], 1e-12);
}

TEST(RegulateSetpoint, TowardGoalStillLeadsOnTheReachableSet)
{
    const auto limit = getJbtC12aDefaultLimits();
    const double T = 0.128;
    JointPosition q{};
    JointPosition vel{};
    JointPosition goal{};
    vel[0] = 0.2;
    goal[0] = 2.0;
    const auto lead = regulateSetpoint(q, vel, goal, limit, T);
    const auto reach =
        restReachableInterval(vel[0], limit.velocity_max[0], limit.acceleration_max[0], limit.jerk_max[0], T);
    EXPECT_NEAR(lead[0], q[0] + reach.hi, 1e-12);
    EXPECT_GT(lead[0], q[0]);
}

// Every stage of the window sits on the setpoint, so a point ahead of q asks
// for speed. When the axis cannot stop inside the horizon there is no such
// point worth asking for, and holding q is what asks for the brake.
TEST(RegulateSetpoint, CannotStopHoldsTheCurrentCommand)
{
    auto limit = getJbtC12aDefaultLimits();
    const double T = 0.128;
    JointPosition q{};
    JointPosition vel{};
    JointPosition goal{};
    vel[0] = 1.0;
    goal[0] = -1.0;
    const auto reach =
        restReachableInterval(vel[0], limit.velocity_max[0], limit.acceleration_max[0], limit.jerk_max[0], T);
    ASSERT_FALSE(reach.can_stop);
    const auto held = regulateSetpoint(q, vel, goal, limit, T);
    EXPECT_NEAR(held[0], q[0], 1e-12);
}
