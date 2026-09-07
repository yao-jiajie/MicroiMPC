#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/mpc/position_mpc.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfConfig;
using microi_mpc::cbf::CbfRow;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::NullspaceCostConfig;
using microi_mpc::mpc::PositionMpc;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{
    constexpr double kDt = 0.032;
    constexpr size_t kAxes = microi_mpc::constants::kNumArmAxes;

    MpcConfig trackingConfig()
    {
        MpcConfig c;
        c.horizon = 16;
        c.dt = kDt;
        c.weight_tracking = 50.0;
        c.weight_velocity = 0.05;
        c.weight_acceleration = 0.01;
        c.weight_jerk = 0.0;
        c.solver_eps_abs = 3.0e-5;
        c.solver_eps_rel = 3.0e-5;
        c.solver_warm_start = true;
        c.terminal_weight_factor = 8.0;
        return c;
    }

    CbfConfig enabledCbf()
    {
        CbfConfig c;
        c.enabled = true;
        c.max_rows = 4;
        c.margin_growth_per_step_m = 0.0;
        c.enable_brake_margin = false;
        c.constrained_step_stride = 1;
        c.slack_weight_quadratic = 1.0e5;
        c.slack_weight_linear = 1.0e3;
        return c;
    }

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

    CbfRow wallOnJoint0(double h_at_zero, double q0_now)
    {
        CbfRow row;
        row.h = h_at_zero - q0_now;
        row.grad[0] = -1.0;
        row.active = true;
        row.link_index = 1;
        return row;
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
        PositionMpc mpc(trackingConfig(), getJbtC12aDefaultLimits(), enabledCbf(), ns_cost);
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
        out.command = result.value.next_command_rad;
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
    EXPECT_LT(std::abs(without.command[1]), 1.0e-8);

    // The barrier row is still honoured exactly in both runs.
    EXPECT_LE(with.max_slack, 0.0);
    EXPECT_LE(without.max_slack, 0.0);

    // Single active row, scalar tracking weight: the tangent cost must not
    // change the wall axis's response (zero-influence theorem, simplified
    // single-row model).
    EXPECT_NEAR(with.command[0], without.command[0], 1.0e-5);
}

/// No active barrier row: the term must vanish instead of pulling the
/// command toward the preferred position.
TEST(NullspaceCost, NoActiveRowLeavesTheSolveUntouched)
{
    PositionMpc mpc(trackingConfig(), getJbtC12aDefaultLimits(), enabledCbf(), enabledCost());
    const auto reference = lockedReference(0.02);
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    auto result = mpc.compute(estimator, reference, 0, {});
    ASSERT_TRUE(result.ok()) << result.message;
    EXPECT_EQ(result.value.tangent_cost_norm_rad, 0.0);
    EXPECT_NEAR(result.value.next_command_rad[1], 0.0, 1e-8);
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
