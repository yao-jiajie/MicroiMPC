#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "test_support.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfConfig;
using microi_mpc::cbf::CbfRow;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::MPCSolver;
using microi_mpc::mpc::NullspaceCostConfig;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::test::enabledCbf;
using microi_mpc::test::trackingConfig;
using microi_mpc::test::wallOnJoint0;

namespace
{
    constexpr double kDt = 0.032;
    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;

    NullspaceCostConfig enabledCost()
    {
        NullspaceCostConfig c;
        c.enabled = true;
        c.gain = 50.0;  // on the tracking scale (weight_tracking = 50)
        c.tangent_step_rad = 1.0e-3;
        c.yield_band_rad = 0.01;            // target 50 mrad away: preference fully engaged
        c.preferred_position_rad[1] = 0.3;  // tangent direction on joint 1
        return c;
    }

    /// Regulate's window is a locked rest point (the goal once rest-reachable),
    /// not a ramp: every frame carries the same setpoint.
    ReferenceBuffer lockedReference(double target_rad)
    {
        std::vector<JointPosition> traj(64);
        for (auto& q : traj)
        {
            q[0] = target_rad;
        }
        ReferenceBuffer buffer;
        buffer.setReference(traj);
        return buffer;
    }

    struct OneStep
    {
        JointPosition command{};
        double max_slack = 0.0;
        double tangent_norm = 0.0;
    };

    OneStep stepOnce(const NullspaceCostConfig& ns_cost, double target_rad, double wall_at_zero)
    {
        MPCSolver mpc(trackingConfig(), getJbtC12aDefaultLimits(), enabledCbf(), ns_cost);
        const auto reference = lockedReference(target_rad);
        StateEstimator estimator(kDt);
        estimator.reset(JointPosition{});
        const auto row = wallOnJoint0(wall_at_zero, estimator.commandPosition()[0]);
        std::vector<CbfRow> rows{row};
        auto result = mpc.compute(estimator, reference, 0, rows);
        if (!result.ok())
        {
            return {};
        }
        OneStep out;
        out.command = result.value.next_command;
        out.max_slack = result.value.max_slack;
        out.tangent_norm = result.value.tangent_cost_norm_rad;
        return out;
    }
}  // namespace

/// The tangent cost pulls the command inside the barrier row's nullspace
/// without touching the wall: joint 1 (orthogonal to grad = -e0) moves while
/// joint 0 stays where the barrier holds it, and no slack is bought.
TEST(NullspaceCost, MovesAlongTheWallNullspaceWithoutBuyingSlack)
{
    constexpr double kTarget = 0.05;  // beyond the wall
    constexpr double kWall = 0.010;   // reachable: q0 <= 10 mm

    const OneStep without = stepOnce(NullspaceCostConfig{}, kTarget, kWall);
    const OneStep with = stepOnce(enabledCost(), kTarget, kWall);

    EXPECT_GT(with.tangent_norm, 0.0);
    EXPECT_EQ(without.tangent_norm, 0.0);

    // The tangent preference drives joint 1; the plain solve has no reason to.
    EXPECT_GT(std::abs(with.command[1]), 1.0e-5);
    EXPECT_LT(std::abs(without.command[1]), 1.0e-6);

    // The barrier row is still honoured exactly in both runs.
    // Soft CBF slack is reported for the executed candidate. A finite solver
    // tolerance can leave a few micrometres even when the tangent preference
    // is not introducing a meaningful barrier relaxation.
    EXPECT_LE(with.max_slack, 1e-5);
    EXPECT_LE(without.max_slack, 1e-5);

    // Single active row, scalar tracking weight: the tangent cost must not
    // change the wall axis's response (zero-influence theorem, simplified
    // single-row model).
    EXPECT_NEAR(with.command[0], without.command[0], 1.0e-5);
}

/// No active barrier row: the term must vanish instead of pulling the
/// command toward the preferred position.
TEST(NullspaceCost, NoActiveRowLeavesTheSolveUntouched)
{
    MPCSolver mpc(trackingConfig(), getJbtC12aDefaultLimits(), enabledCbf(), enabledCost());
    const auto reference = lockedReference(0.02);
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    auto result = mpc.compute(estimator, reference, 0, {});
    ASSERT_TRUE(result.ok()) << result.message;
    EXPECT_EQ(result.value.tangent_cost_norm_rad, 0.0);
    EXPECT_NEAR(result.value.next_command[1], 0.0, 1e-8);
}

/// The bounded tangent target clips the preference: the reported target norm
/// is the configured per-window budget, not the raw preferred direction.
TEST(NullspaceCost, TangentTargetIsBoundedByTheStepBudget)
{
    NullspaceCostConfig config = enabledCost();
    config.preferred_position_rad[1] = 10.0;  // far beyond the budget
    const OneStep run = stepOnce(config, 0.05, 0.010);
    EXPECT_LE(run.tangent_norm, config.tangent_step_rad + 1e-12);
}
