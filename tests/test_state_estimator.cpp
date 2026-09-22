#include <gtest/gtest.h>

#include "microi_mpc/constants.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::estimation::StateEstimator;

namespace
{
    constexpr double kDt = microi_mpc::constants::kDefaultControlPeriodSeconds;
}

TEST(StateEstimatorTest, InitialState)
{
    StateEstimator est(kDt);
    JointPosition initial{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0, 0, 0};
    est.reset(initial);
    const auto q = est.commandPosition();
    EXPECT_DOUBLE_EQ(q[0], 1.0);
    EXPECT_DOUBLE_EQ(q[5], 6.0);
    EXPECT_FALSE(est.hasHistory());
}

TEST(StateEstimatorTest, CommandVelocityAndAcceleration)
{
    StateEstimator est(kDt);
    est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});
    // Steps of dt then 2*dt, so the velocity goes 1 -> 2 rad/s regardless of
    // the period and the acceleration is exactly 1/dt.
    est.pushCommand({kDt, 0, 0, 0, 0, 0, 0, 0, 0});
    est.pushCommand({3.0 * kDt, 0, 0, 0, 0, 0, 0, 0, 0});

    const auto v = est.commandVelocity();
    const auto a = est.commandAcceleration();
    EXPECT_NEAR(v[0], 2.0, 1e-6);
    EXPECT_NEAR(a[0], 1.0 / kDt, 1.0 / kDt * 1e-6);
}

TEST(StateEstimatorTest, SetCommandStateRoundTripsThroughTheDifferences)
{
    StateEstimator est(kDt);
    est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});
    const JointPosition q{0.5, -0.25, 0.125, 0, 0, 0, 0, 0, 0};
    const JointPosition v{1.5, -0.75, 0.25, 0, 0, 0, 0, 0, 0};
    const JointPosition a{-8.0, 4.0, 2.0, 0, 0, 0, 0, 0, 0};
    est.setCommandState(q, v, a);

    // A batch send plays a micro trajectory the estimator never saw, so this
    // is the only way the true boundary state reaches the next window.
    for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
    {
        EXPECT_NEAR(est.commandPosition()[j], q[j], 1e-12) << "axis " << j;
        EXPECT_NEAR(est.commandVelocity()[j], v[j], 1e-9) << "axis " << j;
        EXPECT_NEAR(est.commandAcceleration()[j], a[j], 1e-6) << "axis " << j;
    }
    EXPECT_TRUE(est.hasHistory());
}

TEST(StateEstimatorTest, SetCommandStateKeepsTheServoObservation)
{
    StateEstimator est(kDt);
    est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});
    est.pushServoObservation({0.1, 0, 0, 0, 0, 0, 0, 0, 0}, 42);
    est.setCommandState({0.2, 0, 0, 0, 0, 0, 0, 0, 0}, {}, {});
    EXPECT_NEAR(est.servoPosition()[0], 0.1, 1e-12);
}
