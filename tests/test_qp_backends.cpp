/*
 * microi_mpc - Backend-specific coverage for the two QP solvers.
 *
 * The suite's default is Clarabel. Tests that assert ADMM-specific behaviour
 * (capped iterates, unconverged escalation, timing) pin OSQP through
 * test_support.h; this file covers the default Clarabel path explicitly.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/safety/analytic_limits.h"
#include "test_support.h"

using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::cbf::CbfRow;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::MPCSolver;
using microi_mpc::mpc::QpBackend;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{
    constexpr double kDt = 0.032;
    constexpr int kClarabelSolvedStatus = 1;

    MpcConfig regulateConfig(QpBackend backend)
    {
        MpcConfig config;
        config.horizon = 16;
        config.dt = kDt;
        config.weight_tracking = 50.0;
        config.qp_backend = backend;
        return config;
    }
}  // namespace

TEST(QpBackends, DefaultsAreClarabelWithTightAbsoluteTolerance)
{
    MpcConfig config;
    EXPECT_EQ(config.qp_backend, QpBackend::kClarabel);
    EXPECT_DOUBLE_EQ(config.solver_eps_abs, 1e-6);
    // OSQP-only relative term keeps the ADMM practical stopping point at the
    // 16 ms recipe value and keeps the QP kinematic inset at the 1e-4 scale.
    EXPECT_DOUBLE_EQ(config.solver_eps_rel, 1e-4);
    EXPECT_DOUBLE_EQ(config.clarabel_time_limit_s, 0.0);
}

// All backends must land on the same rest setpoint. The solvers return
// different iterates (ADMM caps, IPM converges), so the assertion is on the
// closed-loop result, not on the raw QP solution.
TEST(QpBackends, AllBackendsReachTheSameRegulateSetpoint)
{
    const auto run = [](QpBackend backend)
    {
        MicroiMPCConfig cfg;
        cfg.control_period = kDt;
        cfg.mpc = regulateConfig(backend);
        MicroiMPC stream;
        EXPECT_TRUE(stream.configure(cfg));
        stream.reset({});
        JointPosition goal{};
        goal[0] = 0.02;
        EXPECT_TRUE(stream.setGoal(goal));
        for (int k = 0; k < 200; ++k)
        {
            const auto step = stream.computeStep();
            EXPECT_TRUE(step.ok()) << step.message;
            if (!step.ok())
            {
                break;
            }
        }
        return stream.estimator().commandPosition();
    };

    const auto osqp = run(QpBackend::kOsqp);
    const auto clarabel = run(QpBackend::kClarabel);
    const auto piqp = run(QpBackend::kPiqp);
    for (const auto* result : {&osqp, &clarabel, &piqp})
    {
        EXPECT_LT(std::abs((*result)[0] - 0.02), 1e-3);
    }
    EXPECT_NEAR(clarabel[0], osqp[0], 1e-4);
    EXPECT_NEAR(piqp[0], osqp[0], 1e-4);
}

// The deep-barrier case that a capped ADMM iterate used to turn into a hard
// kinematic violation. An accurate IPM finds the feasible slack-relaxed plan
// instead, and acceptance must let that plan through with the barrier
// reported as slack, while the decoded cubic stays inside the physical boxes.
TEST(QpBackends, IpmBackendsSolveTheDeepSoftBarrierWithSlack)
{
    const auto limits = getJbtC12aDefaultLimits();
    for (const auto backend : {QpBackend::kClarabel, QpBackend::kPiqp})
    {
        auto cfg = microi_mpc::test::trackingConfig();
        cfg.qp_backend = backend;
        MPCSolver mpc(cfg, limits, microi_mpc::test::enabledCbf());

        StateEstimator estimator(cfg.dt);
        estimator.reset(JointPosition{});

        // h = -0.5 m with grad -1 m/rad cannot be reached within the velocity box
        // in one step; slack is the only feasible relaxation.
        CbfRow row;
        row.h = -0.5;
        row.grad[0] = -1.0;
        row.active = true;

        ReferenceBuffer reference;
        reference.setReference(std::vector<JointPosition>(32, JointPosition{}));

        const auto result = mpc.compute(estimator, reference, 0, {row});
        ASSERT_TRUE(result.ok()) << result.message;
        EXPECT_TRUE(result.value.solver_converged);
        EXPECT_EQ(result.value.solver_status, kClarabelSolvedStatus);
        EXPECT_GT(result.value.max_slack, 0.0);

        const auto checked =
            microi_mpc::safety::checkCubicSegment(limits, estimator.commandPosition(), estimator.commandVelocity(),
                                                  estimator.commandAcceleration(), result.value.next_jerk, cfg.dt);
        EXPECT_TRUE(checked.valid) << checked.message();
    }
}

// Clarabel builds each QP from scratch, so its reported solve is Solved after
// a small number of IPM iterations rather than a capped ADMM count.
TEST(QpBackends, ClarabelReportsSolvedNotCappedIterations)
{
    const auto limits = getJbtC12aDefaultLimits();
    MPCSolver mpc(microi_mpc::test::clarabelConfig(microi_mpc::test::trackingConfig()), limits);

    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(32, JointPosition{}));

    const auto result = mpc.compute(estimator, reference, 0);
    ASSERT_TRUE(result.ok()) << result.message;
    EXPECT_EQ(result.value.solver_status, kClarabelSolvedStatus);
    EXPECT_TRUE(result.value.solver_converged);
    EXPECT_GT(result.value.solver_iterations, 0);
    EXPECT_LT(result.value.solver_iterations, 200);
}

// A wall-clock limit is the real-time guard Clarabel offers that ADMM does
// not: a window that cannot finish in budget fails instead of stretching the
// segment. The tiny limit below trips on the first iteration; the control run
// with a generous limit solves normally.
TEST(QpBackends, ClarabelTimeLimitAbortsInsteadOfReturningACandidate)
{
    const auto limits = getJbtC12aDefaultLimits();
    const auto run = [&](double time_limit_s)
    {
        auto cfg = microi_mpc::test::clarabelConfig(microi_mpc::test::trackingConfig());
        cfg.clarabel_time_limit_s = time_limit_s;
        MPCSolver mpc(cfg, limits);
        StateEstimator estimator(cfg.dt);
        estimator.reset(JointPosition{});
        ReferenceBuffer reference;
        reference.setReference(std::vector<JointPosition>(32, JointPosition{}));
        return mpc.compute(estimator, reference, 0);
    };

    EXPECT_FALSE(run(1e-9).ok());
    const auto control = run(1.0);
    ASSERT_TRUE(control.ok()) << control.message;
    EXPECT_TRUE(control.value.solver_converged);
}

// PIQP, like Clarabel, reports a Solved status (1) after a small number of IPM
// iterations rather than an ADMM iteration-cap candidate.
TEST(QpBackends, PiqpReportsSolvedNotCappedIterations)
{
    const auto limits = getJbtC12aDefaultLimits();
    auto cfg = microi_mpc::test::trackingConfig();
    cfg.qp_backend = QpBackend::kPiqp;
    MPCSolver mpc(cfg, limits);

    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(32, JointPosition{}));

    const auto result = mpc.compute(estimator, reference, 0);
    ASSERT_TRUE(result.ok()) << result.message;
    EXPECT_EQ(result.value.solver_status, kClarabelSolvedStatus);  // PIQP_SOLVED
    EXPECT_TRUE(result.value.solver_converged);
    EXPECT_GT(result.value.solver_iterations, 0);
    EXPECT_LT(result.value.solver_iterations, 200);
}
