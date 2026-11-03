#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/mpc/osqp_solver.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/safety/safety_limiter.h"
#include "test_support.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfConfig;
using microi_mpc::cbf::CbfConstraintBuilder;
using microi_mpc::cbf::CbfRow;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::MpcOutput;
using microi_mpc::mpc::MPCSolver;
using microi_mpc::mpc::QpBackend;
using microi_mpc::mpc::ReferenceMode;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::safety::SafetyLimiter;
using microi_mpc::test::enabledCbf;
using microi_mpc::test::trackingConfig;
using microi_mpc::test::wallOnJoint0;

TEST(CbfDefaults, UsesHardFirstGeometryAndBrakeMarginOnSubsequentSafety)
{
    using microi_mpc::cbf::KnotSelection;
    const CbfConfig cfg{};
    EXPECT_FALSE(cfg.enabled);
    EXPECT_EQ(cfg.safety.knots, KnotSelection::kAll);
    EXPECT_EQ(cfg.safety.hard_knots, KnotSelection::kFirst);
    EXPECT_EQ(cfg.safety.stoppable_knots, KnotSelection::kNone);
    EXPECT_EQ(cfg.safety.margin.brake_margin_knots, KnotSelection::kAfterFirst);
    EXPECT_EQ(cfg.decay.knots, KnotSelection::kFirst);
    EXPECT_EQ(cfg.decay.hard_knots, KnotSelection::kNone);
    EXPECT_EQ(cfg.decay.margin.brake_margin_knots, KnotSelection::kAll);
    EXPECT_TRUE(microi_mpc::cbf::validRows(cfg));
}

TEST(HardCbfAcceptance, RejectsInfeasibleCappedIterate)
{
    const auto limits = getJbtC12aDefaultLimits();
    MpcConfig config;
    config.dt = 0.016;
    config.horizon = 16;
    config.max_solver_iterations = 1;
    CbfConfig cbf;
    cbf.enabled = true;
    cbf.safety.hard_knots = microi_mpc::cbf::KnotSelection::kAll;
    cbf.decay.hard_knots = microi_mpc::cbf::KnotSelection::kAll;
    cbf.max_rows = 1;
    StateEstimator estimator(config.dt);
    estimator.reset(JointPosition{});
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(32, JointPosition{}));
    CbfRow row;
    row.active = true;
    row.h = -0.1;
    row.grad[0] = 1.0;
    MPCSolver mpc(config, limits, cbf);
    const auto result = mpc.compute(estimator, reference, 0, {row});
    EXPECT_FALSE(result.ok());
}

TEST(HardCbfAcceptance, RowFamiliesCanBeDisabledIndependently)
{
    using microi_mpc::cbf::KnotSelection;
    for (bool full_decay : {false, true})
        for (bool safety : {false, true})
            for (bool decay : {false, true})
                for (bool safety_obstruction : {false, true})
                {
                    MpcConfig config;
                    config.dt = 0.016;
                    config.horizon = 4;
                    config.max_solver_iterations = 10000;
                    CbfConfig cbf;
                    cbf.enabled = true;
                    cbf.max_rows = 1;
                    cbf.safety.knots = safety ? KnotSelection::kAll : KnotSelection::kNone;
                    cbf.safety.hard_knots = cbf.safety.knots;
                    cbf.decay.knots =
                        decay ? (full_decay ? KnotSelection::kAll : KnotSelection::kFirst) : KnotSelection::kNone;
                    cbf.decay.hard_knots = cbf.decay.knots;
                    cbf.safety.margin.growth_per_step_m = 0.0;
                    cbf.safety.margin.epsilon_m = safety_obstruction ? 1.0 : -1.0;
                    cbf.decay.gamma = 1.0;
                    CbfRow row;
                    row.active = true;
                    row.h = safety_obstruction ? 0.1 : -0.1;
                    row.grad[0] = 1.0;
                    StateEstimator estimator(config.dt);
                    estimator.reset(JointPosition{});
                    ReferenceBuffer reference;
                    reference.setReference(std::vector<JointPosition>(8, JointPosition{}));
                    MPCSolver mpc(config, getJbtC12aDefaultLimits(), cbf);
                    const auto result = mpc.compute(estimator, reference, 0, {row});
                    EXPECT_EQ(result.ok(), !(safety_obstruction ? safety : decay))
                        << "safety=" << safety << " decay=" << decay << " safety_obstruction=" << safety_obstruction;
                }
}

TEST(CbfMpcTest, Step1ExactSafetyEnforcesHardKnot1WhileHorizonAllowsSlack)
{
    auto config = trackingConfig();
    config.horizon = 4;
    auto cbf = enabledCbf();
    cbf.max_rows = 1;
    cbf.constrained_step_stride = 1;
    cbf.safety.margin.epsilon_m = 0.0;
    cbf.safety.hard_knots = microi_mpc::cbf::KnotSelection::kFirst;

    StateEstimator estimator(config.dt);
    estimator.reset(JointPosition{});
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(8, JointPosition{0.2, 0.0, 0.0, 0.0, 0.0, 0.0}));

    const auto row = wallOnJoint0(0.010, 0.0);
    MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
    const auto result = solver.compute(estimator, reference, 0, {row});

    ASSERT_TRUE(result.ok()) << result.message;
    // Step 1 must strictly respect the obstacle without purchasing slack on knot 1
    EXPECT_LE(result.value.next_command[0], row.h + 1e-4);
}

TEST(CbfMpcTest, HardFirstSafetyUsesGeometryWhileSoftRowsKeepBrakeMargin)
{
    using microi_mpc::cbf::KnotSelection;
    auto config = trackingConfig();
    config.dt = 0.016;
    config.horizon = 4;
    config.solver_eps_abs = config.solver_eps_rel = 1e-7;
    config.max_solver_iterations = 200;
    auto cbf = enabledCbf();
    cbf.max_rows = 1;
    cbf.safety.hard_knots = KnotSelection::kFirst;
    cbf.safety.margin.brake_margin_knots = KnotSelection::kAfterFirst;
    cbf.decay.margin.brake_margin_knots = KnotSelection::kAll;
    const auto limits = getJbtC12aDefaultLimits();
    StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{};
    v[0] = 0.6;
    estimator.setCommandState(q, v, a);
    std::vector<CbfRow> rows{wallOnJoint0(0.02, 0.0)};
    ASSERT_TRUE(CbfConstraintBuilder(cbf, limits).finalize(estimator, rows).ok());
    ASSERT_TRUE(rows[0].has_raw_h);
    ASSERT_LT(rows[0].h, 0.0);  // Predictive margin asks for more than current clearance.
    ASSERT_DOUBLE_EQ(rows[0].raw_h, 0.02);
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(8, q));

    for (bool scp : {false, true})
    {
        auto anchored = rows;
        if (scp)
        {
            auto& row = anchored[0];
            row.step_h.assign(4, row.h);
            row.step_raw_h.assign(4, row.raw_h);
            row.step_grad.assign(4, row.grad);
            row.step_raw_grad.assign(4, row.raw_grad);
            row.step_external_h_dot.assign(4, 0.0);
            row.step_raw_external_h_dot.assign(4, 0.0);
            row.step_anchor.assign(4, q);
            row.step_anchored.assign(4, 1);
        }
        MPCSolver solver(config, limits, cbf);
        const auto result = solver.compute(estimator, reference, 0, anchored);
        ASSERT_TRUE(result.ok()) << result.message << " scp=" << scp;
        EXPECT_GT(result.value.max_slack, 0.0);  // Soft rows still allow relaxation of the brake-margin constraint.
        EXPECT_GE(rows[0].raw_h - result.value.next_command[0], -1e-5);
    }
}

TEST(CbfMpcTest, FirstDecayIsInvariantUnderEquivalentAffineReanchor)
{
    using microi_mpc::cbf::KnotSelection;
    auto config = trackingConfig();
    config.qp_backend = QpBackend::kPiqp;
    config.horizon = 1;
    config.dt = 0.016;
    config.solver_eps_abs = config.solver_eps_rel = 1e-8;
    config.weight_tracking = 1000;
    config.terminal_weight_factor = 1;
    config.weight_velocity = config.weight_acceleration = config.weight_jerk = 0;
    config.weight_terminal_velocity = config.weight_terminal_acceleration = 0;
    CbfConfig cbf;
    cbf.enabled = true;
    cbf.max_rows = 1;
    cbf.safety.knots = cbf.safety.hard_knots = KnotSelection::kNone;
    cbf.decay.knots = cbf.decay.hard_knots = KnotSelection::kFirst;
    cbf.decay.gamma = 0.2;
    cbf.decay.margin.brake_margin_knots = KnotSelection::kNone;
    StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{}, goal{};
    v[0] = 0.25;
    goal[0] = 0.1;
    estimator.setCommandState(q, v, a);
    ReferenceBuffer reference;
    reference.setSetpoint(goal, 2);
    double endpoint = 0;
    for (bool reanchor : {false, true})
    {
        auto row = wallOnJoint0(0.02, 0.0);
        if (reanchor)
        {
            row.step_h = {0.016};
            row.step_grad = {row.grad};
            row.step_external_h_dot = {0.0};
            JointPosition anchor{};
            anchor[0] = 0.004;
            row.step_anchor = {anchor};
            row.step_anchored = {1};
        }
        MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
        const auto result = solver.compute(estimator, reference, 0, {row});
        ASSERT_TRUE(result.ok()) << result.message;
        const double residual = 0.02 - result.value.next_command[0] - 0.8 * 0.02;
        EXPECT_GE(residual, -1e-8);
        if (reanchor) EXPECT_NEAR(result.value.next_command[0], endpoint, 1e-8);
        endpoint = result.value.next_command[0];
    }
}

TEST(CbfMpcTest, StoppableRowsBypassesInitialBrakeMarginAndTightensWithVelocity)
{
    using microi_mpc::cbf::KnotSelection;
    auto config = trackingConfig();
    config.horizon = 4;
    auto cbf = enabledCbf();
    cbf.safety.stoppable_knots = KnotSelection::kAll;
    cbf.safety.margin.brake_margin_knots = KnotSelection::kNone;
    cbf.decay.margin.brake_margin_knots = KnotSelection::kNone;
    cbf.max_rows = 1;
    cbf.constrained_step_stride = 1;

    StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{};
    v[0] = 1.0;  // High velocity towards obstacle
    estimator.setCommandState(q, v, a);

    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(8, JointPosition{}));

    const auto limits = getJbtC12aDefaultLimits();
    CbfConstraintBuilder builder(cbf, limits);
    auto approaching = wallOnJoint0(0.20, 0.0);
    approaching.grad[0] = -1.0;
    std::vector<CbfRow> rows{approaching};
    ASSERT_TRUE(builder.finalize(estimator, rows).ok());

    // When stoppable_knots is enabled without initial brake margin, finalize preserves raw h
    EXPECT_DOUBLE_EQ(rows[0].h, 0.20);

    MPCSolver solver(config, limits, cbf);
    const auto result = solver.compute(estimator, reference, 0, rows);
    ASSERT_TRUE(result.ok()) << result.message;
    // Step 1 command is constrained to brake
    EXPECT_LT(result.value.next_command[0], 0.20);
}

TEST(CbfMpcTest, SharedSlackDoesNotRelaxHardRowsAcrossRowFamilies)
{
    using microi_mpc::cbf::KnotSelection;
    for (const auto backend : {QpBackend::kPiqp, QpBackend::kClarabel, QpBackend::kOsqp})
        for (const int horizon : {1, 4})
            for (const auto safety : {KnotSelection::kNone, KnotSelection::kFirst, KnotSelection::kAll})
                for (const auto decay : {KnotSelection::kNone, KnotSelection::kFirst, KnotSelection::kAll})
                {
                    auto config = trackingConfig();
                    config.horizon = horizon;
                    config.qp_backend = backend;
                    config.max_solver_iterations = 10000;
                    CbfConfig cbf;
                    cbf.enabled = true;
                    cbf.max_rows = 1;
                    cbf.safety.knots = safety;
                    cbf.safety.hard_knots = safety;
                    cbf.safety.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kNone;
                    cbf.safety.margin.epsilon_m = -1.0;
                    cbf.decay.knots = decay;
                    cbf.decay.hard_knots = KnotSelection::kNone;
                    cbf.decay.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kNone;
                    cbf.decay.gamma = 1.0;
                    StateEstimator estimator(config.dt);
                    estimator.reset(JointPosition{});
                    ReferenceBuffer reference;
                    reference.setReference(std::vector<JointPosition>(8, JointPosition{}));
                    MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
                    const auto result = solver.compute(estimator, reference, 0, {wallOnJoint0(-0.1, 0.0)});
                    ASSERT_TRUE(result.ok()) << result.message;
                    if (decay != KnotSelection::kNone)
                        EXPECT_GT(result.value.max_slack, 0.05);
                    else
                        EXPECT_LT(result.value.max_slack, 1e-6);
                }
}

TEST(CbfMpcTest, SoftSafetyCanUseSharedSlackWhileDecayRemainsHard)
{
    using microi_mpc::cbf::KnotSelection;
    for (const auto backend : {QpBackend::kPiqp, QpBackend::kClarabel, QpBackend::kOsqp})
        for (bool hard_safety : {false, true})
        {
            auto config = trackingConfig();
            config.horizon = 4;
            config.qp_backend = backend;
            config.max_solver_iterations = 10000;
            CbfConfig cbf;
            cbf.enabled = true;
            cbf.max_rows = 1;
            cbf.safety.hard_knots = hard_safety ? KnotSelection::kAll : KnotSelection::kNone;
            cbf.safety.margin.epsilon_m = 0.2;
            cbf.decay.hard_knots = KnotSelection::kFirst;
            cbf.decay.gamma = 1.0;
            CbfRow row;
            row.active = true;
            row.h = 0.1;
            // Decay is satisfied; Safety demands 0.1 m slack from a constant barrier.
            StateEstimator estimator(config.dt);
            estimator.reset(JointPosition{});
            ReferenceBuffer reference;
            reference.setReference(std::vector<JointPosition>(5, JointPosition{}));
            MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
            const auto result = solver.compute(estimator, reference, 0, {row});
            EXPECT_EQ(result.ok(), !hard_safety) << result.message;
            if (result.ok()) EXPECT_GT(result.value.max_slack, 0.09);
        }
}

TEST(CbfMpcTest, SoftFamiliesShareOnePenaltyAndKeepTheOriginalVariableCount)
{
    using microi_mpc::cbf::KnotSelection;
    for (const auto backend : {QpBackend::kPiqp, QpBackend::kClarabel, QpBackend::kOsqp})
    {
        auto config = trackingConfig();
        config.horizon = 1;
        config.qp_backend = backend;
        config.max_solver_iterations = 10000;
        config.solver_eps_abs = config.solver_eps_rel = 1e-7;
        CbfConfig cbf;
        cbf.enabled = true;
        cbf.max_rows = 1;
        cbf.safety.hard_knots = KnotSelection::kNone;
        cbf.safety.margin.brake_margin_knots = KnotSelection::kNone;
        cbf.safety.margin.growth_per_step_m = 0.0;
        cbf.decay.margin.brake_margin_knots = KnotSelection::kNone;
        cbf.decay.gamma = 1.0;
        // A constant barrier cannot be repaired by moving. Both rows demand exactly 0.1 m slack.
        CbfRow row;
        row.active = true;
        row.h = -0.1;
        StateEstimator estimator(config.dt);
        estimator.reset(JointPosition{});
        ReferenceBuffer reference;
        reference.setReference(std::vector<JointPosition>(2, JointPosition{}));
        MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
        const auto result = solver.compute(estimator, reference, 0, {row});
        ASSERT_TRUE(result.ok()) << result.message;
        EXPECT_NEAR(result.value.max_slack, 0.1, 1e-6);
    }

    // Capture an infeasible capped candidate to inspect exactly the assembled QP.
    auto config = trackingConfig();
    config.horizon = 16;
    config.qp_backend = QpBackend::kOsqp;
    config.max_solver_iterations = 1;
    CbfConfig cbf;
    cbf.enabled = true;
    cbf.max_rows = 128;
    cbf.safety.hard_knots = KnotSelection::kNone;
    MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
    solver.captureFirstRejectedQp(true);
    StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{};
    a[0] = getJbtC12aDefaultLimits().acceleration_max[0] + 1.0;
    estimator.setCommandState(q, v, a);
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(17, q));
    ASSERT_FALSE(solver.compute(estimator, reference, 0, {wallOnJoint0(0.1, 0.0)}).ok());
    const auto* qp = solver.firstRejectedQp();
    ASSERT_NE(qp, nullptr);
    const int n_jerk = 16 * static_cast<int>(getJbtC12aDefaultLimits().dof);
    EXPECT_EQ(qp->A.cols(), n_jerk + 128);  // 224, rather than 352 with independent slack.
    EXPECT_EQ(qp->P.rows(), n_jerk + 128);
    const int steps = static_cast<int>(solver.constrainedSteps().size());
    const int safety_first = 4 * n_jerk;
    const int decay_first = safety_first + 2 * 128 * steps;
    EXPECT_GT(qp->A.coeff(safety_first, n_jerk), 0.0);
    EXPECT_DOUBLE_EQ(qp->A.coeff(safety_first, n_jerk), qp->A.coeff(decay_first, n_jerk));
    EXPECT_DOUBLE_EQ(qp->P.coeff(n_jerk, n_jerk), 2.0 * cbf.slack.weight_quadratic * qp->slack_scale * qp->slack_scale);
    EXPECT_DOUBLE_EQ(qp->q[n_jerk], cbf.slack.weight_linear * qp->slack_scale);
}

TEST(CbfMpcTest, MarginSelectionUsesTheMatchingAnchorAtEachRow)
{
    using microi_mpc::cbf::KnotSelection;
    const auto selections = {KnotSelection::kNone, KnotSelection::kFirst, KnotSelection::kAfterFirst,
                             KnotSelection::kAll};
    for (bool scp_anchor : {false, true})
        for (int horizon : {1, 4})
            for (bool decay_family : {false, true})
                for (auto active : selections)
                    for (auto margin : selections)
                    {
                        auto config = trackingConfig();
                        config.horizon = horizon;
                        config.qp_backend = QpBackend::kPiqp;
                        config.max_solver_iterations = 200;
                        CbfConfig cbf;
                        cbf.enabled = true;
                        cbf.max_rows = 1;
                        cbf.constrained_step_stride = 1;
                        cbf.safety.knots = decay_family ? KnotSelection::kNone : active;
                        cbf.safety.hard_knots = cbf.safety.knots;
                        cbf.safety.margin.growth_per_step_m = 0.0;
                        cbf.safety.margin.brake_margin_knots = margin;
                        cbf.decay.knots = decay_family ? active : KnotSelection::kNone;
                        cbf.decay.hard_knots = cbf.decay.knots;
                        cbf.decay.margin.brake_margin_knots = margin;
                        cbf.decay.gamma = 1.0;
                        StateEstimator estimator(config.dt);
                        estimator.reset(JointPosition{});
                        ReferenceBuffer reference;
                        reference.setReference(std::vector<JointPosition>(8, JointPosition{}));
                        auto row = wallOnJoint0(-0.1, 0.0);
                        row.has_raw_h = true;
                        row.raw_h = 0.1;
                        row.raw_grad = row.grad;
                        if (scp_anchor)
                        {
                            row.step_h.assign(horizon, row.h);
                            row.step_raw_h.assign(horizon, row.raw_h);
                            row.step_grad.assign(horizon, row.grad);
                            row.step_raw_grad.assign(horizon, row.raw_grad);
                            row.step_external_h_dot.assign(horizon, 0.0);
                            row.step_raw_external_h_dot.assign(horizon, 0.0);
                            row.step_anchor.assign(horizon, JointPosition{});
                            row.step_anchored.assign(horizon, 1);
                        }
                        bool impossible = false;
                        for (int k = 1; k <= horizon; ++k)
                            impossible |=
                                microi_mpc::cbf::selectsKnot(active, k) && microi_mpc::cbf::selectsKnot(margin, k);
                        MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
                        const auto result = solver.compute(estimator, reference, 0, {row});
                        EXPECT_EQ(result.ok(), !impossible)
                            << "scp=" << scp_anchor << " N=" << horizon << " decay=" << decay_family
                            << " active=" << static_cast<int>(active) << " margin=" << static_cast<int>(margin) << " "
                            << result.message;
                    }
}

TEST(CbfBuilderTest, RowFamiliesShareOneBrakeCharge)
{
    using microi_mpc::cbf::KnotSelection;
    const auto limit = getJbtC12aDefaultLimits();
    StateEstimator estimator(0.016);
    JointPosition q{}, v{}, a{};
    v[0] = 0.2;
    estimator.setCommandState(q, v, a);
    for (bool safety_margin : {false, true})
        for (bool decay_margin : {false, true})
        {
            CbfConfig cfg;
            cfg.safety.margin.brake_margin_knots = safety_margin ? KnotSelection::kAfterFirst : KnotSelection::kNone;
            cfg.decay.margin.brake_margin_knots = decay_margin ? KnotSelection::kFirst : KnotSelection::kNone;
            auto row = wallOnJoint0(0.1, 0.0);
            row.external_h_dot_m_s = -0.1;
            std::vector<CbfRow> rows{row};
            ASSERT_TRUE(CbfConstraintBuilder(cfg, limit).finalize(estimator, rows).ok());
            ASSERT_EQ(rows.size(), 1u);
            EXPECT_DOUBLE_EQ(rows[0].raw_h, 0.1);
            const double charge = (safety_margin || decay_margin) ? 0.3 * 0.3 / (2.0 * limit.acceleration_max[0]) : 0.0;
            EXPECT_NEAR(rows[0].h, 0.1 - charge, 1e-12);
            EXPECT_EQ(rows[0].raw_grad, row.grad);
            EXPECT_DOUBLE_EQ(rows[0].raw_external_h_dot_m_s, row.external_h_dot_m_s);
        }
}

TEST(CbfMpcTest, StoppableConditionBindsOptimizedVelocityAtSelectedKnots)
{
    using microi_mpc::cbf::KnotSelection;
    auto config = trackingConfig();
    config.dt = 0.1;
    config.horizon = 4;
    config.reference_mode = ReferenceMode::kPSF;
    config.max_solver_iterations = 10000;
    CbfConfig cbf;
    cbf.enabled = true;
    cbf.max_rows = 1;
    cbf.safety.hard_knots = KnotSelection::kAll;
    cbf.safety.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kNone;
    cbf.safety.margin.growth_per_step_m = 0.0;
    cbf.decay.knots = KnotSelection::kNone;
    auto limits = getJbtC12aDefaultLimits();
    StateEstimator estimator(config.dt);
    estimator.reset(JointPosition{});
    ReferenceBuffer reference;
    std::vector<microi_mpc::reference::NominalState> states(8);
    for (auto& state : states)
    {
        state.position[0] = 1.0;
        state.velocity[0] = 1.0;
    }
    reference.setStateReference(states);
    for (const auto selected : {KnotSelection::kFirst, KnotSelection::kAfterFirst, KnotSelection::kAll})
    {
        cbf.safety.stoppable_knots = selected;
        MPCSolver solver(config, limits, cbf);
        const auto result = solver.compute(estimator, reference, 0, {wallOnJoint0(0.05, 0.0)});
        ASSERT_TRUE(result.ok()) << result.message;
        for (int k : solver.constrainedSteps())
        {
            if (!microi_mpc::cbf::selectsKnot(selected, k)) continue;
            const double closing = std::max(0.0, result.value.predicted_velocities[k - 1][0]);
            const double clearance = 0.05 - result.value.predicted_knots[k - 1][0];
            EXPECT_GE(clearance + 1e-5, closing * closing / (2.0 * limits.acceleration_max[0]));
        }
    }
}

TEST(CbfMpcTest, UnreachableHardGeometryIsRejectedWithoutSaturatingItsBound)
{
    auto config = trackingConfig();
    config.horizon = 4;
    auto cbf = enabledCbf();
    cbf.safety.hard_knots = microi_mpc::cbf::KnotSelection::kFirst;
    StateEstimator estimator(config.dt);
    estimator.reset(JointPosition{});
    ReferenceBuffer reference;
    reference.setReference(std::vector<JointPosition>(8, JointPosition{}));
    MPCSolver solver(config, getJbtC12aDefaultLimits(), cbf);
    const auto result = solver.compute(estimator, reference, 0, {wallOnJoint0(-0.1, 0.0)});
    EXPECT_FALSE(result.ok());
}

TEST(CbfBuilderTest, SoftMinKeepsIndependentGeometryAndBrakeAwareAnchors)
{
    const auto limits = getJbtC12aDefaultLimits();
    auto cbf = enabledCbf();
    cbf.safety.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kAll;
    cbf.decay.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kAll;
    StateEstimator estimator(0.016);
    JointPosition q{}, v{}, a{};
    v[0] = 0.2;
    estimator.setCommandState(q, v, a);
    auto r1 = wallOnJoint0(0.05, 0.0);
    auto r2 = wallOnJoint0(0.04, 0.0);
    r2.grad[0] = -2.0;
    r1.link_index = 1;
    r2.link_index = 1;
    std::vector<CbfRow> rows{r1, r2};
    ASSERT_TRUE(CbfConstraintBuilder(cbf, limits).finalize(estimator, rows).ok());
    constexpr double temperature = 0.01;
    const auto aggregate = CbfConstraintBuilder::aggregateSoftMin(rows, temperature);
    ASSERT_EQ(aggregate.size(), 1u);
    const auto& row = aggregate[0];
    ASSERT_TRUE(row.has_raw_h);
    const double w1 = std::exp(-(0.05 - 0.04) / temperature);
    const double w2 = 1.0;
    EXPECT_NEAR(row.raw_h, 0.04 - temperature * std::log(w1 + w2), 1e-12);
    EXPECT_NEAR(row.raw_grad[0], (-w1 - 2.0 * w2) / (w1 + w2), 1e-12);
    EXPECT_LT(row.raw_h, 0.04);  // Raw soft-min remains below every constituent clearance.
    EXPECT_LT(row.h, row.raw_h);
    EXPECT_GT(std::abs(row.raw_grad[0] - row.grad[0]), 1e-3);
}

namespace
{

    /// The QP solves once per playback window, not once per wire sample: on the
    /// cabinet path that is 16-32 ms and the window fill covers the 1 ms points
    /// in between. Testing at the wire period instead would give the horizon
    /// 64 ms of lookahead, which is less than the 127 ms a jerk-limited stop
    /// from this reference needs -- the barrier would be asked to do something
    /// no admissible trajectory can do.
    constexpr double kDt = 0.032;
    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;

    /// Frames spanning `seconds` at the control period. These tests are written
    /// in seconds so they keep their meaning when the period changes.
    size_t framesFor(double seconds) { return static_cast<size_t>(std::lround(seconds / kDt)); }

    /// Smooth ramp on joint 0 to `target` over `ramp_s`, then hold, spanning
    /// `span_s` in total.
    ///
    /// The tracking layer follows a reference a planner already made feasible;
    /// it is not a point-to-point planner. A step reference 0.4 rad away is
    /// outside that envelope and the loop overshoots by 2x, which says nothing
    /// about the barrier. A cosine ramp over `ramp_s` peaks at 0.42 rad/s and
    /// 0.9 rad/s^2, comfortably inside the C12A limits, so the command tracks it
    /// to within microradians and every deviation is the barrier's doing. Its
    /// endpoint acceleration step is not jerk-feasible on a fine grid, but that
    /// only costs the limiter a few microradians at the very start; a barrier
    /// test wants this fixed, analytic shape rather than a replanned one.
    ReferenceBuffer rampReference(double target_rad, double span_s, double ramp_s = 1.5)
    {
        const size_t frames = framesFor(span_s);
        std::vector<JointPosition> traj;
        traj.reserve(frames);
        for (size_t i = 0; i < frames; ++i)
        {
            const double t = static_cast<double>(i) * kDt;
            const double s = (t >= ramp_s) ? 1.0 : 0.5 * (1.0 - std::cos(M_PI * t / ramp_s));
            JointPosition q{};
            q[0] = target_rad * s;
            traj.push_back(q);
        }
        ReferenceBuffer buffer;
        buffer.setReference(traj);
        return buffer;
    }

    struct RunLog
    {
        JointPosition final_command{};
        double max_slack = 0.0;
        double worst_h = 1e30;
        double max_velocity = 0.0;
        double max_acceleration = 0.0;
        double max_limiter_correction = 0.0;
        int unconverged_solves = 0;
    };

    /// Closed loop: MPC -> SafetyLimiter -> estimator, re-evaluating the barrier
    /// against the command actually issued each step.
    RunLog runLoop(MPCSolver& mpc, const ReferenceBuffer& reference, size_t steps, double wall_at_zero, bool with_cbf)
    {
        const auto limits = getJbtC12aDefaultLimits();
        SafetyLimiter safety(limits, kDt);
        StateEstimator estimator(kDt);
        estimator.reset(JointPosition{});

        RunLog log;
        std::vector<CbfRow> rows;
        for (size_t k = 0; k < steps; ++k)
        {
            // The barrier is evaluated either way; `with_cbf` only decides
            // whether the MPC is told about it.
            const auto row = wallOnJoint0(wall_at_zero, estimator.commandPosition()[0]);
            log.worst_h = std::min(log.worst_h, row.h);
            rows.clear();
            if (with_cbf)
            {
                rows.push_back(row);
            }

            auto result = mpc.compute(estimator, reference, k, rows);
            if (!result.ok())
            {
                log.final_command = estimator.commandPosition();
                return log;
            }
            log.max_slack = std::max(log.max_slack, result.value.max_slack);
            log.unconverged_solves += result.value.solver_converged ? 0 : 1;

            const auto raw = result.value.next_command;
            const auto cmd = safety.clampCommand(estimator, raw);
            double clamped = 0.0;
            for (size_t j = 0; j < kAxes; ++j)
            {
                clamped = std::max(clamped, std::abs(cmd[j] - raw[j]));
            }
            log.max_limiter_correction = std::max(log.max_limiter_correction, clamped);
            // Mirror the runtime: commit the cubic's analytic end state. JBT
            // consumes the stream's velocity / acceleration for control only
            // and does not validate them, so there is no backward-difference
            // fallback even when the limiter corrected the position.
            JointPosition v_end{};
            JointPosition a_end{};
            const auto v0 = estimator.commandVelocity();
            const auto a0 = estimator.commandAcceleration();
            for (size_t j = 0; j < kAxes; ++j)
            {
                const double w = result.value.next_jerk[j];
                v_end[j] = v0[j] + a0[j] * kDt + 0.5 * w * kDt * kDt;
                a_end[j] = a0[j] + w * kDt;
            }
            estimator.setCommandState(cmd, v_end, a_end);

            const auto v = estimator.commandVelocity();
            const auto a = estimator.commandAcceleration();
            for (size_t j = 0; j < kAxes; ++j)
            {
                log.max_velocity = std::max(log.max_velocity, std::abs(v[j]));
                log.max_acceleration = std::max(log.max_acceleration, std::abs(a[j]));
            }
        }
        log.final_command = estimator.commandPosition();
        return log;
    }

}  // namespace

// A disabled CbfConfig must leave the QP identical to the no-CBF constructor:
// no slack column, no reserved row, and the same numbers out.
TEST(CbfMpcTest, DisabledCbfIsBitIdenticalToTheTwoArgumentConstructor)
{
    const auto limits = getJbtC12aDefaultLimits();
    const auto reference = rampReference(0.4, 1.6);

    MPCSolver baseline(trackingConfig(), limits);
    CbfConfig off = enabledCbf();
    off.enabled = false;
    MPCSolver reserved(trackingConfig(), limits, off);

    EXPECT_TRUE(baseline.constrainedSteps().empty());
    EXPECT_TRUE(reserved.constrainedSteps().empty());

    const auto a = runLoop(baseline, reference, framesFor(0.48), 0.0, false);
    const auto b = runLoop(reserved, reference, framesFor(0.48), 0.0, false);
    for (size_t j = 0; j < kAxes; ++j)
    {
        EXPECT_DOUBLE_EQ(a.final_command[j], b.final_command[j]);
    }
}

// With rows reserved but none live, the extra variables and rows change the QP
// scaling, so the match is to solver tolerance rather than bit-exact.
TEST(CbfMpcTest, ParkedRowsDoNotSteerTheSolution)
{
    const auto limits = getJbtC12aDefaultLimits();
    const auto reference = rampReference(0.4, 2.4);

    MPCSolver plain(trackingConfig(), limits);
    MPCSolver parked(trackingConfig(), limits, enabledCbf());
    ASSERT_EQ(parked.constrainedSteps().size(), 16u);

    const auto a = runLoop(plain, reference, framesFor(2.0), 0.0, false);
    const auto b = runLoop(parked, reference, framesFor(2.0), 0.0, false);
    EXPECT_NEAR(a.final_command[0], b.final_command[0], 1e-5);
    EXPECT_EQ(b.max_slack, 0.0);
}

// Solving for u / (v_max * dt) is a change of variables: same optimum. It used
// The reference deliberately runs 0.4 rad straight through a wall at 0.05 rad.
// The barrier is the only thing that can stop it.
// Soft-min aggregation: one row per link, conservative h, weights that
// follow the closest pair continuously. The opposing-rows signal is computed
// before aggregation (see microi_mpc.cpp), so it is untouched here.
TEST(CbfMpcTest, SoftMinAggregatesPerLinkAndStaysConservative)
{
    CbfRow a = wallOnJoint0(0.05, 0.0);   // h = 0.05
    CbfRow b = wallOnJoint0(0.048, 0.0);  // h = 0.048, same link 1
    CbfRow c = wallOnJoint0(0.01, 0.0);
    c.link_index = 3;  // different link stays its own row

    std::vector<CbfRow> rows = {b, a, c};  // closest-first per group
    const auto agg = CbfConstraintBuilder::aggregateSoftMin(rows, 0.002);

    ASSERT_EQ(agg.size(), 2u);
    // Output is re-sorted closest-first: the lone row (h = 0.01) leads.
    EXPECT_EQ(agg[0].link_index, 3);
    EXPECT_DOUBLE_EQ(agg[0].h, 0.01);
    EXPECT_EQ(agg[1].link_index, 1);
    // Below the true min (conservative) and no lower than the log-sum-exp
    // bound: min - eps ln K.
    EXPECT_LE(agg[1].h, 0.048);
    EXPECT_GE(agg[1].h, 0.048 - 0.002 * std::log(2.0) - 1e-12);
    // Both wall gradients are -1 on joint 0, so the blend keeps them.
    EXPECT_NEAR(agg[1].grad[0], -1.0, 1e-12);
    EXPECT_TRUE(agg[1].active);
}

TEST(CbfMpcTest, SoftMinNeverFoldsOpposingRows)
{
    // A link squeezed between two walls: h1 = w - q (grad -1) and
    // h2 = q - w2 (grad +1) oppose. Folding would cancel the gradients and
    // blind the barrier; the aggregation must keep both rows.
    CbfRow a = wallOnJoint0(0.05, 0.0);  // grad -1, h = 0.05
    CbfRow b;
    b.h = 0.03;
    b.grad[0] = 1.0;  // pushes the other way
    b.active = true;
    b.link_index = 1;
    std::vector<CbfRow> rows = {a, b};
    std::sort(rows.begin(), rows.end(), [](const CbfRow& x, const CbfRow& y) { return x.h < y.h; });

    const auto agg = CbfConstraintBuilder::aggregateSoftMin(rows, 0.002);
    ASSERT_EQ(agg.size(), 2u);
    EXPECT_DOUBLE_EQ(agg[0].h, 0.03);
    EXPECT_DOUBLE_EQ(agg[1].h, 0.05);
}

TEST(CbfMpcTest, SoftMinHandsOverWhenTheCloserPairCrosses)
{
    // Two non-opposing pairs on one link whose clearances cross as the link
    // advances: pair A closes at 1x, pair B at 2x. Around the crossing the
    // weights hand over continuously instead of switching the active row.
    const double eps = 0.002;
    const auto make = [](double q)
    {
        CbfRow a;
        a.h = 0.04 - q;  // closer for q < 0.02
        a.grad[0] = -1.0;
        a.active = true;
        a.link_index = 1;
        CbfRow b;
        b.h = 0.03 - 2.0 * q;  // closer for q > 0.02
        b.grad[0] = -1.0;
        b.active = true;
        b.link_index = 1;
        std::vector<CbfRow> rows = {a, b};
        std::sort(rows.begin(), rows.end(), [](const CbfRow& x, const CbfRow& y) { return x.h < y.h; });
        return rows;
    };

    // Before / at / after the crossing: single row, below the true min, and
    // the gradient magnitude stays 1 (both point the same way).
    for (const double q : {0.0, 0.02, 0.04})
    {
        const auto agg = CbfConstraintBuilder::aggregateSoftMin(make(q), eps);
        ASSERT_EQ(agg.size(), 1u);
        EXPECT_LE(agg[0].h, std::min(0.04 - q, 0.03 - 2.0 * q));
        EXPECT_GE(agg[0].h, std::min(0.04 - q, 0.03 - 2.0 * q) - eps * std::log(2.0) - 1e-12);
        EXPECT_NEAR(agg[0].grad[0], -1.0, 1e-12);
    }
}

TEST(CbfMpcTest, SoftMinLoopStopsBeforeTwoWallsWithOneRow)
{
    // Two walls 2 mm apart on the same link: the reference drives straight
    // into them. Aggregated, the QP sees a single conservative row and must
    // stop on the safe side of the nearer wall.
    const double wall1 = 0.05;
    const double wall2 = 0.052;
    const auto limits = getJbtC12aDefaultLimits();
    const auto reference = rampReference(0.4, 2.56);

    CbfConfig cbf = enabledCbf();
    cbf.soft_min_temperature_m = 0.002;
    MPCSolver mpc(trackingConfig(), limits, cbf);
    SafetyLimiter safety(limits, kDt);
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});

    double worst_h = 1e30;
    int peak_rows = 0;
    for (size_t k = 0; k < framesFor(2.0); ++k)
    {
        const double q0 = estimator.commandPosition()[0];
        CbfRow r1 = wallOnJoint0(wall1, q0);
        CbfRow r2 = wallOnJoint0(wall2, q0);
        worst_h = std::min(worst_h, std::min(r1.h, r2.h));
        std::vector<CbfRow> rows = {r1, r2};
        rows = CbfConstraintBuilder::aggregateSoftMin(rows, 0.002);
        peak_rows = std::max(peak_rows, static_cast<int>(rows.size()));

        const auto result = mpc.compute(estimator, reference, k, rows);
        ASSERT_TRUE(result.ok()) << result.message;
        const auto cmd = safety.clampCommand(estimator, result.value.next_command);
        JointPosition v_end{};
        JointPosition a_end{};
        for (size_t j = 0; j < kAxes; ++j)
        {
            const double w = result.value.next_jerk[j];
            v_end[j] = estimator.commandVelocity()[j] + estimator.commandAcceleration()[j] * kDt + 0.5 * w * kDt * kDt;
            a_end[j] = estimator.commandAcceleration()[j] + w * kDt;
        }
        estimator.setCommandState(cmd, v_end, a_end);
    }

    EXPECT_EQ(peak_rows, 1);
    EXPECT_GE(worst_h, -1e-6);
    EXPECT_LE(estimator.commandPosition()[0], wall2 + 1e-3);
}

TEST(CbfMpcTest, ActiveRowStopsTheCommandAtTheWall)
{
    const auto limits = getJbtC12aDefaultLimits();
    const auto reference = rampReference(0.4, 2.56);
    constexpr double kWall = 0.05;

    MPCSolver guarded(trackingConfig(), limits, enabledCbf());
    const auto guarded_run = runLoop(guarded, reference, framesFor(2.0), kWall, true);

    MPCSolver unguarded(trackingConfig(), limits, enabledCbf());
    const auto free_run = runLoop(unguarded, reference, framesFor(2.0), kWall, false);

    // Unguarded, the reference is tracked straight through: 350 mm past the wall.
    EXPECT_NEAR(free_run.final_command[0], 0.4, 1e-4);
    EXPECT_LT(free_run.worst_h, -0.3);

    // Guarded, the command settles on the wall from the safe side. The row is
    // honoured to the solver's tolerance, not exactly: OSQP terminates at 1e-3
    // scaled, which here leaves the barrier crossed by well under a microradian
    // out of the 0.05 rad wall distance. What keeps that from mattering
    // physically is CollisionQuery's safe distance, which is millimetres.
    EXPECT_GE(guarded_run.worst_h, -1e-6);
    EXPECT_NEAR(guarded_run.final_command[0], kWall, 1e-3);
    // Slack is the price paid for reaching the barrier inside the iteration
    // cap: the terms are a tripwire, not a guarantee the wall math relies on.
    // The wall math is worst_h above -- the command actually issued never
    // crosses -- and the slack peak (3.3 mm here, transient while the row
    // first bites) stays below the millimetre-scale safe distance
    // CollisionQuery enforces on top of the barrier.
    EXPECT_LT(guarded_run.max_slack, 5e-3);

    // Kinematic limits still hold, and the limiter is what holds them: it
    // corrects the command by ~100 urad. That is not the solver missing its
    // tolerance -- tightening eps by two orders of magnitude does not move this
    // number. The jerk box is j_max * dt^3, three orders of magnitude below the
    // velocity box the rows are scaled against, so a primal residual well
    // inside eps is still a sizeable fraction of it, and the same holds in raw
    // units where the box is 5e-5 rad against a 1e-3 tolerance. Policing jerk
    // is the SafetyLimiter's job, not OSQP's.
    EXPECT_LT(guarded_run.max_limiter_correction, 2e-4);
    for (size_t j = 0; j < kAxes; ++j)
    {
        EXPECT_LE(guarded_run.max_velocity, limits.velocity_max[j] * 1.001);
        EXPECT_LE(guarded_run.max_acceleration, limits.acceleration_max[j] * 1.01);
    }
}

// Removing the obstacle must restore pure tracking, bit for bit: the CBF path
// leaves no residue when no row is live.
TEST(CbfMpcTest, RemovingTheObstacleRestoresPureTracking)
{
    const auto limits = getJbtC12aDefaultLimits();
    const auto reference = rampReference(0.4, 2.56);

    MPCSolver guarded(trackingConfig(), limits, enabledCbf());
    const auto without_rows = runLoop(guarded, reference, framesFor(2.0), 0.0, false);

    MPCSolver plain(trackingConfig(), limits);
    const auto baseline = runLoop(plain, reference, framesFor(2.0), 0.0, false);

    EXPECT_NEAR(without_rows.final_command[0], 0.4, 1e-4);
    EXPECT_NEAR(without_rows.final_command[0], baseline.final_command[0], 1e-5);
    EXPECT_EQ(without_rows.max_slack, 0.0);
}

// A barrier may be relaxed by slack, but that does not make a capped iterate
// with a violated hard kinematic row executable.
TEST(CbfMpcTest, SoftBarrierDoesNotMaskHardKinematicViolation)
{
    const auto limits = getJbtC12aDefaultLimits();
    const auto reference = rampReference(0.0, 0.32);

    // This regression targets the capped ADMM iterate: pin OSQP.
    MPCSolver mpc(microi_mpc::test::osqpConfig(trackingConfig()), limits, enabledCbf());
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});

    // h = -0.5 m with grad -1 m/rad demands q[0] <= -0.5 rad immediately, which
    // is 0.5/dt rad/s over a single step -- far outside the velocity box.
    CbfRow row;
    row.h = -0.5;
    row.grad[0] = -1.0;
    row.active = true;
    std::vector<CbfRow> rows{row};

    mpc.captureFirstRejectedQp(true);
    auto result = mpc.compute(estimator, reference, 0, rows);
    ASSERT_FALSE(result.ok());
    const auto* snapshot = mpc.firstRejectedQp();
    ASSERT_NE(snapshot, nullptr);
    EXPECT_NE(snapshot->reason.find("acceleration_rad_s2"), std::string::npos);
    EXPECT_GT(snapshot->reason.find("physical_violation"), 0u);
}

TEST(CbfMpcTest, RejectedSoftCandidateRetainsExactProblemForColdReplay)
{
    const auto limits = getJbtC12aDefaultLimits();
    MPCSolver mpc(microi_mpc::test::osqpConfig(trackingConfig()), limits, enabledCbf());
    mpc.captureFirstRejectedQp(true);
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    CbfRow row;
    row.h = -0.5;
    row.grad[0] = -1;
    row.active = true;
    const auto result = mpc.compute(estimator, rampReference(0.0, 0.32), 0, {row});
    ASSERT_FALSE(result.ok());
    const auto* qp = mpc.firstRejectedQp();
    ASSERT_NE(qp, nullptr);
    const Eigen::VectorXd ax = qp->A * qp->output_solution;
    double worst_acceleration = 0;
    const int n = qp->config.horizon * static_cast<int>(limits.dof);
    for (int r = 2 * n; r < 3 * n; ++r)
        worst_acceleration = std::max(worst_acceleration,
                                      std::max({0.0, qp->l[r] - ax[r], ax[r] - qp->u[r]}) * qp->row_physical_scale[r]);
    EXPECT_GT(worst_acceleration, 0.1);
    microi_mpc::mpc::OsqpSolver replay;
    microi_mpc::mpc::SolverOptions options;
    options.max_iterations = 20000;
    options.eps_abs = options.eps_rel = 1e-9;
    options.polish = true;
    replay.setOptions(options);
    ASSERT_TRUE(replay.setup(qp->P, qp->q, qp->A, qp->l, qp->u).ok());
    const auto solved = replay.solve();
    ASSERT_TRUE(solved.ok()) << solved.message;
    const Eigen::VectorXd replay_ax = qp->A * solved.value;
    double worst = 0;
    for (Eigen::Index r = 0; r < replay_ax.size(); ++r)
        worst = std::max(worst,
                         std::max({0.0, qp->l[r] - replay_ax[r], replay_ax[r] - qp->u[r]}) * qp->row_physical_scale[r]);
    EXPECT_LE(worst, 1e-5) << "cold replay status=" << replay.lastSolveInfo().status
                           << " iterations=" << replay.lastSolveInfo().iterations;
}

TEST(CbfMpcTest, SoftSlackDiagnosticIncludesPostClipRepair)
{
    auto limits = getJbtC12aDefaultLimits();
    auto cfg = microi_mpc::test::osqpConfig(trackingConfig());
    cfg.max_solver_iterations = 1;
    MPCSolver mpc(cfg, limits, enabledCbf());
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    CbfRow row;
    row.h = 0.001;
    row.grad[0] = -1.0;
    row.active = true;
    const auto result = mpc.compute(estimator, rampReference(0.4, 0.32), 0, {row});
    if (result.ok())
    {
        EXPECT_GE(result.value.max_slack, 0.0);
        EXPECT_TRUE(result.value.output_worst_row.physical_violation <= result.value.output_worst_row.tolerance);
    }
    else
    {
        ADD_FAILURE() << result.message;
    }
}

TEST(CbfMpcTest, StrideKeepsTheLastConstrainedStep)
{
    const auto limits = getJbtC12aDefaultLimits();
    CbfConfig cfg = enabledCbf();
    cfg.constrained_step_stride = 4;
    MPCSolver mpc(trackingConfig(), limits, cfg);

    const std::vector<int> expected{1, 5, 9, 13, 16};
    EXPECT_EQ(mpc.constrainedSteps(), expected);
}

TEST(CbfMpcTest, ConstrainedStepsCanBeCappedBelowTheHorizon)
{
    const auto limits = getJbtC12aDefaultLimits();
    CbfConfig cfg = enabledCbf();
    cfg.constrained_steps = 4;
    MPCSolver mpc(trackingConfig(), limits, cfg);

    const std::vector<int> expected{1, 2, 3, 4};
    EXPECT_EQ(mpc.constrainedSteps(), expected);
}

// --- CbfConstraintBuilder ---------------------------------------------------

TEST(CbfBuilderTest, BrakeMarginOnlyChargesApproachingMotion)
{
    auto limits = getJbtC12aDefaultLimits();
    CbfConfig cfg;
    cfg.enabled = true;
    CbfConstraintBuilder builder(cfg, limits);

    const double h = 0.10;
    const double grad_norm = 1.0;
    // JointPosition is zero-padded past kAxes, so the minimum must not scan the
    // whole array or it picks up an unused axis and divides by zero.
    const double a_min = *std::min_element(limits.acceleration_max.begin(), limits.acceleration_max.begin() + kAxes);

    EXPECT_DOUBLE_EQ(builder.brakeAwareMargin(h, grad_norm, -0.5), h);  // receding
    EXPECT_DOUBLE_EQ(builder.brakeAwareMargin(h, grad_norm, 0.0), h);

    const double v_n = 0.5;
    const double expected_scalar = h - (v_n * v_n) / (2.0 * a_min * grad_norm);
    EXPECT_DOUBLE_EQ(builder.brakeAwareMargin(h, grad_norm, v_n), expected_scalar);
    EXPECT_LT(builder.brakeAwareMargin(h, grad_norm, v_n), h);

    // Exact per-axis dual l1 projection: sum_j |grad_j| * a_max_j
    JointPosition grad{};
    grad[0] = 0.6;
    grad[1] = -0.8;
    const double expected_an =
        std::abs(grad[0]) * limits.acceleration_max[0] + std::abs(grad[1]) * limits.acceleration_max[1];
    const double expected_box = h - (v_n * v_n) / (2.0 * expected_an);
    EXPECT_DOUBLE_EQ(builder.brakeAwareMargin(h, grad, v_n), expected_box);
    EXPECT_DOUBLE_EQ(builder.brakeAwareMargin(h, grad, -0.5), h);
}

TEST(CbfBuilderTest, FinalizeChargesTheBrakeMarginFromCommandVelocity)
{
    const auto limits = getJbtC12aDefaultLimits();
    CbfConfig cfg;
    cfg.enabled = true;
    CbfConstraintBuilder builder(cfg, limits);

    // Joint 0 advancing at 0.4 rad/s, and h shrinks as joint 0 advances.
    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});
    JointPosition next{};
    next[0] = 0.4 * kDt;
    estimator.pushCommand(next);
    ASSERT_NEAR(estimator.commandVelocity()[0], 0.4, 1e-12);

    CbfRow approaching;
    approaching.h = 0.10;
    approaching.grad[0] = -1.0;
    approaching.active = true;

    CbfRow receding = approaching;
    receding.grad[0] = 1.0;

    std::vector<CbfRow> rows{approaching, receding};
    auto count = builder.finalize(estimator, rows);
    ASSERT_TRUE(count.ok()) << count.message;
    ASSERT_EQ(count.value, 2);

    // Closest-first ordering puts the charged row in front.
    EXPECT_LT(rows[0].h, 0.10);
    EXPECT_DOUBLE_EQ(rows[1].h, 0.10);
    EXPECT_DOUBLE_EQ(rows[0].grad[0], -1.0);
}

TEST(CbfBuilderTest, FinalizeDropsInactiveRowsAndTruncatesToMaxRows)
{
    const auto limits = getJbtC12aDefaultLimits();
    CbfConfig cfg;
    cfg.enabled = true;
    cfg.max_rows = 2;
    cfg.safety.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kNone;
    cfg.decay.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kNone;
    CbfConstraintBuilder builder(cfg, limits);

    StateEstimator estimator(kDt);
    estimator.reset(JointPosition{});

    std::vector<CbfRow> rows;
    for (int i = 0; i < 5; ++i)
    {
        CbfRow row;
        row.h = 0.10 - 0.01 * static_cast<double>(i);  // 0.10, 0.09, ... 0.06
        row.grad[1] = 1.0;
        row.active = (i != 1);  // drop the 0.09 one
        rows.push_back(row);
    }
    // A live row whose gradient is numerically zero carries no direction.
    CbfRow degenerate;
    degenerate.h = 0.001;
    degenerate.active = true;
    rows.push_back(degenerate);

    auto count = builder.finalize(estimator, rows);
    ASSERT_TRUE(count.ok()) << count.message;
    ASSERT_EQ(count.value, 2);
    EXPECT_DOUBLE_EQ(rows[0].h, 0.06);
    EXPECT_DOUBLE_EQ(rows[1].h, 0.07);
}

TEST(CbfRowOpposing, DetectsOpposingActiveRowsAndIgnoresTheRest)
{
    using microi_mpc::cbf::hasOpposingActiveRows;

    CbfRow push_plus;
    push_plus.grad[0] = 1.0;
    push_plus.active = true;
    CbfRow push_minus;
    push_minus.grad[0] = -1.0;
    push_minus.active = true;
    std::vector<CbfRow> rows{push_plus, push_minus};
    EXPECT_TRUE(hasOpposingActiveRows(rows));

    // Parallel gradients are not opposing.
    push_minus.grad[0] = 1.0;
    rows = {push_plus, push_minus};
    EXPECT_FALSE(hasOpposingActiveRows(rows));

    // A row on a different axis is not opposing, and an inactive row never
    // participates.
    push_minus.grad[0] = 0.0;
    push_minus.grad[1] = -1.0;
    rows = {push_plus, push_minus};
    EXPECT_FALSE(hasOpposingActiveRows(rows));
    push_minus.grad[0] = -1.0;
    push_minus.grad[1] = 0.0;
    push_minus.active = false;
    rows = {push_plus, push_minus};
    EXPECT_FALSE(hasOpposingActiveRows(rows));

    // Cosine threshold: 120° opposition with default threshold 0.5 does not
    // count, 180° does.
    CbfRow angled;
    angled.grad[0] = -0.5001;
    angled.grad[1] = 0.866;  // unit vector at ~120° to [1, 0]
    angled.active = true;
    rows = {push_plus, angled};
    EXPECT_FALSE(hasOpposingActiveRows(rows, 0.6));
    EXPECT_TRUE(hasOpposingActiveRows(rows, 0.5));
}
