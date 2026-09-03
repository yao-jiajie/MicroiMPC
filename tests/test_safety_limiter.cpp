#include <gtest/gtest.h>

#include "microi_mpc/constants.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/safety/safety_limiter.h"

using microi_mpc::JointPosition;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::safety::SafetyLimiter;

namespace
{
    constexpr double kDt = microi_mpc::constants::kDefaultControlPeriodSeconds;
}

TEST(SafetyLimiterTest, ClampVelocity)
{
    auto limit = getJbtC12aDefaultLimits();
    limit.velocity_max[0] = 100.0;
    limit.acceleration_max[0] = 1e6;  // disable acc limit
    limit.jerk_max[0] = 1e9;          // disable jerk limit
    SafetyLimiter limiter(limit, kDt);

    StateEstimator est(kDt);
    est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});

    JointPosition desired{10.0, 0, 0, 0, 0, 0, 0, 0, 0};
    const auto clamped = limiter.clampCommand(est, desired);
    EXPECT_NEAR(clamped[0], 100.0 * kDt, 1e-6);  // one step at the velocity cap
}

// Being at v_max with a positive acceleration is not jerk-recoverable: the jerk
// box only allows the acceleration to fall by j_max * dt per step, so the
// velocity interval and the jerk interval are disjoint. Clamping the limits one
// after another gave the last one applied -- jerk -- the final say, and the
// command came out above v_max, which is what the drive rejects a command over.
// The projection has to keep the velocity box instead.
TEST(SafetyLimiterTest, VelocityBoxSurvivesAConflictWithTheJerkBox)
{
    const auto limit = getJbtC12aDefaultLimits();
    SafetyLimiter limiter(limit, kDt);

    const double v_max = limit.velocity_max[0];
    const double a = limit.acceleration_max[0];

    // Three commands whose differences put axis 0 at v_max with a = +a_max.
    StateEstimator est(kDt);
    est.reset({});
    JointPosition q{};
    q[0] = (v_max - a * kDt) * kDt;
    est.pushCommand(q);
    q[0] += v_max * kDt;
    est.pushCommand(q);

    ASSERT_NEAR(est.commandVelocity()[0], v_max, 1e-9);
    ASSERT_NEAR(est.commandAcceleration()[0], a, 1e-6);

    JointPosition desired = q;
    desired[0] += 10.0;  // ask for far more than any box allows
    const auto clamped = limiter.clampCommand(est, desired);

    const double velocity = (clamped[0] - q[0]) / kDt;
    EXPECT_LE(velocity, v_max + 1e-9) << "the jerk box was allowed to override the velocity box";
}

// A state that already violates v_max (bad upstream data or a tracking spike)
// must still come out of the projection inside the position and velocity
// boxes. The lower-priority acceleration / jerk boxes are dropped when their
// intervals do not intersect the surviving ones.
TEST(SafetyLimiterTest, InfeasibleSeededVelocityDegradesToPositionAndVelocity)
{
    const auto limit = getJbtC12aDefaultLimits();
    SafetyLimiter limiter(limit, kDt);

    const double v_max = limit.velocity_max[0];

    // Seed a command state whose velocity is 1.5x the box.
    StateEstimator est(kDt);
    JointPosition q{};
    q[0] = 0.3;
    JointPosition v{};
    v[0] = 1.5 * v_max;
    JointPosition acc{};
    est.setCommandState(q, v, acc);
    ASSERT_GT(est.commandVelocity()[0], v_max);

    JointPosition desired = q;
    desired[0] += 1.0;
    const auto clamped = limiter.clampCommand(est, desired);

    const double velocity = (clamped[0] - q[0]) / kDt;
    EXPECT_LE(std::abs(velocity), v_max + 1e-9);
    EXPECT_GE(clamped[0], limit.position_min[0] - 1e-12);
    EXPECT_LE(clamped[0], limit.position_max[0] + 1e-12);
}

TEST(SafetyLimiterTest, SanityCheck)
{
    SafetyLimiter limiter(getJbtC12aDefaultLimits(), kDt);
    JointPosition valid{};
    EXPECT_TRUE(limiter.isSanityValid(valid));
    valid[0] = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(limiter.isSanityValid(valid));
}
