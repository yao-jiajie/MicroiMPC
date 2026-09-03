#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/position_mpc.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::PositionMpc;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{

    /// One playback window, which is what the QP steps at; see test_cbf_mpc.
    constexpr double kDt = 0.032;

    MpcConfig shortHorizonConfig()
    {
        MpcConfig config;
        config.horizon = 5;
        config.dt = kDt;
        config.weight_tracking = 10.0;
        config.weight_velocity = 1.0;
        config.weight_acceleration = 0.1;
        // Box-riding assertions (first step = jerk box cubic) need the
        // unregularized problem.
        config.weight_jerk = 0.0;
        return config;
    }

}  // namespace

// The decision variable is the window's constant jerk, so from rest the first
// command is that cubic evaluated at the end of the window: j T^3 / 6, not the
// j T^3 a third finite difference of a fictitious profile used to give. On a
// 32 ms window that is 546 urad.
TEST(PositionMpcTest, FirstStepFromRestIsTheJerkBoxCubic)
{
    const auto limits = getJbtC12aDefaultLimits();
    const double jerk_step = limits.jerk_max[0] * kDt * kDt * kDt / 6.0;

    ReferenceBuffer ref;
    std::vector<JointPosition> traj(10, {0.05, 0, 0, 0, 0, 0, 0, 0, 0});
    ref.setReference(traj);

    const auto firstStep = [&](int max_iterations, double eps)
    {
        auto config = shortHorizonConfig();
        config.max_solver_iterations = max_iterations;
        config.solver_eps_abs = eps;
        config.solver_eps_rel = eps;
        PositionMpc mpc(config, limits);
        StateEstimator est(config.dt);
        est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});
        auto result = mpc.compute(est, ref, 0);
        EXPECT_TRUE(result.ok()) << result.message;
        return result.value;
    };

    const auto converged = firstStep(20000, 1e-10);
    EXPECT_TRUE(converged.solver_converged);
    EXPECT_NEAR(converged.next_command_rad[0], jerk_step, jerk_step * 1e-3);
    EXPECT_NEAR(converged.next_jerk_rad_s3[0], limits.jerk_max[0], 1e-6);

    // Solving for w / j_max puts the jerk box at |w_tilde| <= 1 whatever the
    // period is, so the real-time cap no longer decides the sign of the first
    // step the way it did when the box was j * dt^3 wide in raw units.
    // ADMM x can still leave that box; the decode clips it, so a capped
    // solve cannot hand the filler a jerk past j_max.
    const auto capped = firstStep(200, 1e-3);
    EXPECT_LE(std::abs(capped.next_jerk_rad_s3[0]), limits.jerk_max[0]);
    EXPECT_LE(std::abs(capped.next_command_rad[0]), jerk_step + 1e-12);
    EXPECT_GT(firstStep(500, 1e-4).next_command_rad[0], 0.0);
}

// polish off + a loose residual is the cabinet path: OSQP's x can sit a few
// percent past |w_tilde| = 1. The decode must still return a box-feasible w
// or the 1 ms gate sees ratio ~1.07 against limit_margin 1.05.
TEST(PositionMpcTest, ClipsAdmmJerkBackToTheBox)
{
    const auto limits = getJbtC12aDefaultLimits();
    auto config = shortHorizonConfig();
    config.polish = false;
    config.max_solver_iterations = 200;
    config.solver_eps_abs = 1e-3;
    config.solver_eps_rel = 1e-3;

    PositionMpc mpc(config, limits);
    StateEstimator est(config.dt);
    est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});

    ReferenceBuffer ref;
    ref.setReference(std::vector<JointPosition>(10, {0.05, 0, 0, 0, 0, 0, 0, 0, 0}));

    auto result = mpc.compute(est, ref, 0);
    ASSERT_TRUE(result.ok()) << result.message;
    for (size_t j = 0; j < microi_mpc::constants::kNumArmAxes; ++j)
    {
        EXPECT_LE(std::abs(result.value.next_jerk_rad_s3[j]), limits.jerk_max[j]) << "axis " << j;
    }
}

// Regulate has no timed reference: the whole window sits on one setpoint and
// the terminal cost wants (v, a) → 0 there. A setpoint the horizon can stop at
// is reached and held.
TEST(PositionMpcTest, ReachesAConstantSetpointAndStops)
{
    auto config = shortHorizonConfig();
    config.horizon = 16;
    config.weight_tracking = 50.0;
    PositionMpc mpc(config, getJbtC12aDefaultLimits());

    StateEstimator est(config.dt);
    est.reset({0, 0, 0, 0, 0, 0, 0, 0, 0});

    constexpr double kTargetRad = 0.02;
    ReferenceBuffer ref;
    ref.setReference(std::vector<JointPosition>(static_cast<size_t>(config.horizon),
                                                JointPosition{kTargetRad, 0, 0, 0, 0, 0, 0, 0, 0}));

    const auto steps = static_cast<size_t>(std::lround(0.8 / config.dt));
    for (size_t k = 0; k < steps; ++k)
    {
        auto result = mpc.compute(est, ref, 0);
        ASSERT_TRUE(result.ok()) << result.message;
        // Commit the end state of the cubic, the way the runtime does: a
        // backward difference of the positions lags it by half a window and
        // the next solve would plan from a state this one never passes through.
        JointPosition v_end{};
        JointPosition a_end{};
        for (size_t j = 0; j < microi_mpc::constants::kNumArmAxes; ++j)
        {
            const double w = result.value.next_jerk_rad_s3[j];
            v_end[j] = est.commandVelocity()[j] + est.commandAcceleration()[j] * config.dt + 0.5 * w * kDt * kDt;
            a_end[j] = est.commandAcceleration()[j] + w * config.dt;
        }
        est.setCommandState(result.value.next_command_rad, v_end, a_end);
    }
    EXPECT_NEAR(est.commandPosition()[0], kTargetRad, 1e-3);
    EXPECT_LT(std::abs(est.commandVelocity()[0]), 0.02);
}
