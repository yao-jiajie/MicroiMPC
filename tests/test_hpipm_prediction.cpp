#include <gtest/gtest.h>
#include <thread>

#include "microi_mpc/mpc/hpipm_solver.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/safety/analytic_limits.h"
#include "test_support.h"
#include "../src/runtime/feedback_seed.h"
#include "../src/runtime/nonlinear_restoration.h"

using namespace microi_mpc;
namespace
{
    robot_model::JointLimit oneAxis()
    {
        robot_model::JointLimit l;
        l.dof = 1;
        l.position_min[0] = -10;
        l.position_max[0] = 10;
        l.velocity_max[0] = 10;
        l.acceleration_max[0] = 10;
        l.jerk_max[0] = 2;
        return l;
    }
    cbf::CbfRow wall(double bound, double anchor)
    {
        auto row = test::wallOnJoint0(bound, anchor);
        row.pair_key = "test_wall";
        return row;
    }
    cbf::CbfConfig geometryConfig()
    {
        cbf::CbfConfig b;
        b.enabled = true;
        b.prediction.enabled = true;
        b.max_rows = 1;
        b.prediction.segment_samples = 2;
        return b;
    }
}  // namespace

TEST(HpipmPrediction, ClearingWarmSeedPreservesCommandStateAndRestoresZeroJerkPrediction)
{
    mpc::MpcConfig config;
    config.qp_backend = mpc::QpBackend::kHpipm;
    config.horizon = 3;
    config.dt = .1;
    estimation::StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{}, goal{};
    q[0] = .1;v[0] = .2;a[0] = -.1;goal[0] = .5;
    estimator.setCommandState(q, v, a);
    const auto before_q = estimator.commandPosition();
    const auto before_v = estimator.commandVelocity();
    const auto before_a = estimator.commandAcceleration();
    reference::ReferenceBuffer reference;
    reference.setSetpoint(goal, config.horizon);
    mpc::MPCSolver solver(config, oneAxis(), geometryConfig());
    const auto zero = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(zero);
    auto seed = zero.value;
    for (auto& jerk : seed.predicted_jerks) jerk[0] = 1.;
    ASSERT_TRUE(solver.retainPrediction(seed));
    const auto warm = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(warm);
    EXPECT_DOUBLE_EQ(warm.value.predicted_jerks[0][0], 1.);
    solver.resetPredictionWarmStart();
    const auto cleared = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(cleared);
    EXPECT_EQ(cleared.value.predicted_jerks, zero.value.predicted_jerks);
    EXPECT_EQ(cleared.value.predicted_knots, zero.value.predicted_knots);
    EXPECT_EQ(estimator.commandPosition(), before_q);
    EXPECT_EQ(estimator.commandVelocity(), before_v);
    EXPECT_EQ(estimator.commandAcceleration(), before_a);
}

TEST(HpipmPrediction, DampedDirectionPreservesAnalyticStateAndAcceptedWarmSeed)
{
    const auto limits = oneAxis();
    const auto cbf = geometryConfig();
    mpc::MpcConfig config;
    config.qp_backend = mpc::QpBackend::kHpipm;
    config.horizon = 3;
    config.dt = .1;
    estimation::StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{}, goal{};
    q[0] = .1;
    v[0] = .2;
    a[0] = -.1;
    goal[0] = .5;
    estimator.setCommandState(q, v, a);
    reference::ReferenceBuffer reference;
    reference.setSetpoint(goal, 3);
    mpc::MPCSolver solver(config, limits, cbf);
    const auto base = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(base) << base.message;
    std::vector<mpc::GeometryKnot> geometry(6);
    for (int k = 0; k < 3; ++k)
    {
        geometry[k].anchor = base.value.predicted_knots[k];
        geometry[k].rows.push_back(wall(1, geometry[k].anchor[0]));
        const double t = (k + .5) * config.dt;
        geometry[3 + k].anchor[0] = q[0] + v[0] * t + a[0] * t * t / 2;
        geometry[3 + k].rows.push_back(wall(1, geometry[3 + k].anchor[0]));
    }
    const auto proposal = solver.computePrediction(estimator, reference, 0, geometry, .5);
    ASSERT_TRUE(proposal) << proposal.message;
    const auto damped = solver.dampPrediction(base.value, proposal.value, reference, 0, geometry, .5, .5);
    ASSERT_TRUE(damped) << damped.message;
    EXPECT_FALSE(damped.value.solver_converged);
    EXPECT_EQ(damped.value.geometry_step_length, .5);
    for (int k = 0; k < 3; ++k)
    {
        const double jerk = (base.value.predicted_jerks[k][0] + proposal.value.predicted_jerks[k][0]) / 2;
        EXPECT_NEAR(damped.value.predicted_jerks[k][0], jerk, 1e-14);
        EXPECT_NEAR(damped.value.predicted_knots[k][0], q[0] + v[0] * .1 + a[0] * .01 / 2 + jerk * .001 / 6, 1e-13);
        EXPECT_NEAR(damped.value.predicted_velocities[k][0], v[0] + a[0] * .1 + jerk * .01 / 2, 1e-13);
        EXPECT_NEAR(damped.value.predicted_accelerations[k][0], a[0] + jerk * .1, 1e-13);
        q = damped.value.predicted_knots[k];
        v = damped.value.predicted_velocities[k];
        a = damped.value.predicted_accelerations[k];
    }
    // Merely trying a shortened step must not replace the saved QP seed.
    const auto unchanged = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(unchanged);
    EXPECT_EQ(unchanged.value.predicted_jerks, proposal.value.predicted_jerks);
    ASSERT_TRUE(solver.retainPrediction(damped.value));
    const auto retained = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(retained);
    EXPECT_EQ(retained.value.predicted_jerks, damped.value.predicted_jerks);
    estimator.setCommandState(damped.value.predicted_knots[0], damped.value.predicted_velocities[0],
                              damped.value.predicted_accelerations[0]);
    const auto shifted = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(shifted);
    EXPECT_EQ(shifted.value.predicted_jerks[0], damped.value.predicted_jerks[1]);
}

TEST(HpipmPrediction, DampedDirectionRejectsInteriorAffineAndPhysicalViolations)
{
    const auto limits = oneAxis();
    auto cbf = geometryConfig();
    mpc::MpcConfig config;
    config.qp_backend = mpc::QpBackend::kHpipm;
    config.horizon = 1;
    config.dt = .1;
    estimation::StateEstimator estimator(config.dt);
    estimator.reset({});
    reference::ReferenceBuffer reference;
    JointPosition goal{};
    goal[0] = .1;
    reference.setSetpoint(goal, 1);
    mpc::MPCSolver solver(config, limits, cbf);
    auto base = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(base);
    std::vector<mpc::GeometryKnot> geometry(2);
    auto proposal = solver.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(proposal) << proposal.message;
    cbf::CbfRow impossible;
    impossible.active = true;
    impossible.h = -.001;
    geometry[1].rows.push_back(impossible);
    auto rejected = solver.dampPrediction(base.value, proposal.value, reference, 0, geometry, .1, .5);
    EXPECT_FALSE(rejected);
    EXPECT_NE(rejected.message.find("affine"), std::string::npos);
    geometry[1].rows.clear();
    auto invalid = proposal.value;
    invalid.predicted_jerks[0][0] = 1000;
    EXPECT_FALSE(solver.dampPrediction(base.value, invalid, reference, 0, geometry, .1, .5));
    for (double fraction : {0., 1., std::numeric_limits<double>::quiet_NaN()})
        EXPECT_FALSE(solver.dampPrediction(base.value, proposal.value, reference, 0, geometry, .1, fraction));
    const auto still_saved = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(still_saved);
    EXPECT_EQ(still_saved.value.predicted_jerks, proposal.value.predicted_jerks);
    cbf.prediction.backtracking_steps = 5;
    EXPECT_FALSE(mpc::HpipmSolver::validate(config, cbf));
    cbf.prediction.backtracking_steps = 0;
    for (double allowance : {-1., std::numeric_limits<double>::quiet_NaN()})
    {
        cbf.prediction.near_stationary_cost_tolerance = allowance;
        EXPECT_FALSE(mpc::HpipmSolver::validate(config, cbf));
    }
}


TEST(HpipmPrediction, ClearanceScheduleUsesPhysicalTimeAndPreservesFirstInterval)
{
    cbf::PredictionGeometryConfig p;
    EXPECT_EQ(p.environmentClearanceReductionAt(.512, .016, 32), 0);
    p.environment_clearance_reduction_m = .010;
    for (double time : {0., .004, .008, .012, .016})
        EXPECT_EQ(p.environmentClearanceReductionAt(time, .016, 32), 0);
    EXPECT_NEAR(p.environmentClearanceReductionAt(.264, .016, 32), .005, 1e-15);
    EXPECT_NEAR(p.environmentClearanceReductionAt(.512, .016, 32), .010, 1e-15);
    EXPECT_EQ(p.environmentClearanceReductionAt(1, .016, 32), .010);
    EXPECT_EQ(p.environmentClearanceReductionAt(.016, .016, 1), 0);
    p.environment_clearance_full_steps = 8;
    EXPECT_EQ(p.environmentClearanceReductionAt(.128, .016, 32), 0);
    EXPECT_NEAR(p.environmentClearanceReductionAt(.320, .016, 32), .005, 1e-15);
    EXPECT_NEAR(p.environmentClearanceReductionAt(.512, .016, 32), .010, 1e-15);
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.cbf = geometryConfig();
    c.collision.safe_distance_m = .030;
    for (double reduction : {-1., .031, std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::infinity()})
    {
        c.cbf.prediction.environment_clearance_reduction_m = reduction;
        MicroiMPC stream;
        EXPECT_FALSE(stream.configure(c));
    }
    c.cbf.prediction.environment_clearance_reduction_m = .010;
    MicroiMPC stream;
    EXPECT_TRUE(stream.configure(c));
}

TEST(HpipmPrediction, MatchesIndependentOneStepOptimumWithNonzeroInitialState)
{
    auto l = oneAxis();
    l.jerk_max[0] = 10;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1;
    c.dt = .016;
    c.reference_mode = mpc::ReferenceMode::kPSF;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    c.weight_track_jerk = .1;
    c.solver_eps_abs = 1e-9;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{};
    q[0] = .1;
    v[0] = .2;
    a[0] = -.1;
    e.setCommandState(q, v, a);
    reference::NominalState target;
    target.position[0] = .2;
    target.velocity[0] = .3;
    target.acceleration[0] = .1;
    target.jerk[0] = .2;
    reference::ReferenceBuffer ref;
    ref.setStateReference({target});
    mpc::MPCSolver solver(c, l);
    auto result = solver.compute(e, ref, 0);
    ASSERT_TRUE(result.ok()) << result.message;
    const double t = c.dt, bq = t * t * t / 6, bv = t * t / 2, ba = t;
    const double wv = 2 * t * t, wa = .5 * t * t, wj = .1 * t * t;
    const double gradient = 20 * bq * (q[0] + v[0] * t + a[0] * t * t / 2 - .2) + wv * bv * (v[0] + a[0] * t - .3) +
                            wa * ba * (a[0] - .1) - wj * .2;
    const double curvature = 20 * bq * bq + wv * bv * bv + wa * ba * ba + wj;
    EXPECT_NEAR(result.value.next_jerk[0], -gradient / curvature, 1e-7);
    EXPECT_NEAR(result.value.next_command[0], q[0] + v[0] * t + a[0] * t * t / 2 + result.value.next_jerk[0] * bq,
                1e-12);
    EXPECT_TRUE(result.value.solver_converged);
    EXPECT_EQ(result.value.solver_status, 0);
}

TEST(HpipmPrediction, MatchesCondensedPiqpForRegulateAndTimedStateTracking)
{
    auto l = robot_model::getJbtC12aDefaultLimits();
    for (bool track : {false, true})
        for (int horizon : {1, 4, 16})
        {
            mpc::MpcConfig c;
            c.horizon = horizon;
            c.dt = .032;
            c.solver_eps_abs = c.solver_eps_rel = 1e-8;
            c.reference_mode = track ? mpc::ReferenceMode::kPSF : mpc::ReferenceMode::kRegulate;
            c.weight_velocity = .3;
            c.weight_acceleration = .2;
            estimation::StateEstimator e(c.dt);
            JointPosition q{}, v{}, a{}, goal{};
            for (size_t j = 0; j < l.dof; ++j)
            {
                q[j] = .01;
                v[j] = .02;
                a[j] = -.01;
                goal[j] = .1;
            }
            e.setCommandState(q, v, a);
            reference::ReferenceBuffer ref;
            if (track)
            {
                std::vector<reference::NominalState> states(horizon);
                for (auto& s : states)
                {
                    s.position = goal;
                    s.velocity = v;
                    s.acceleration = a;
                    s.jerk[0] = .1;
                }
                ref.setStateReference(std::move(states));
            }
            else
                ref.setSetpoint(goal, horizon);
            c.qp_backend = mpc::QpBackend::kPiqp;
            mpc::MPCSolver condensed(c, l);
            auto old = condensed.compute(e, ref, 0);
            ASSERT_TRUE(old.ok()) << old.message;
            c.qp_backend = mpc::QpBackend::kHpipm;
            mpc::MPCSolver native(c, l);
            auto next = native.compute(e, ref, 0);
            ASSERT_TRUE(next.ok()) << next.message;
            for (int k = 0; k < horizon; ++k)
                EXPECT_LT(jointMaxAbsDiff(old.value.predicted_knots[k], next.value.predicted_knots[k]), 1e-6)
                    << "track=" << track << " N=" << horizon << " k=" << k;
            EXPECT_LT(jointMaxAbsDiff(old.value.next_jerk, next.value.next_jerk), 1e-3);
        }
}

TEST(HpipmPrediction, HardNodeRowsAndContactRemovalAreRespected)
{
    auto l = oneAxis();
    auto b = geometryConfig();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 3;
    c.dt = .1;
    c.weight_tracking = 1000;
    c.weight_jerk = 1e-4;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    JointPosition goal{};
    goal[0] = .1;
    ref.setSetpoint(goal, c.horizon);
    mpc::MPCSolver solver(c, l, b);
    EXPECT_EQ(solver.constrainedSteps(), (std::vector<int>{1, 2, 3}));
    std::vector<mpc::GeometryKnot> geometry(3);
    // More contacts than QP slots: the far affine rows are redundant over the
    // entire trust box, but the final restrictive row must still be installed.
    for (auto& k : geometry)
    {
        k.rows.assign(50, wall(100, 0));
        k.rows.push_back(wall(.002, 0));
    }
    auto constrained = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(constrained.ok()) << constrained.message;
    for (const auto& q : constrained.value.predicted_knots) EXPECT_LE(q[0], .002 + 1e-7);
    EXPECT_DOUBLE_EQ(constrained.value.max_slack, 0);
    for (auto& k : geometry) k.rows.clear();
    auto free = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(free.ok()) << free.message;
    EXPECT_GT(free.value.predicted_knots.back()[0], .0025);
}

TEST(HpipmPrediction, InteriorCubicProbeIsAnActualQpConstraint)
{
    auto l = oneAxis();
    l.jerk_max[0] = 10;
    auto b = geometryConfig();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1;
    c.dt = .1;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.weight_jerk = 1;
    c.solver_eps_abs = 1e-8;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{};
    v[0] = .04;
    a[0] = -.8;
    e.setCommandState(q, v, a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(q, 1);
    std::vector<mpc::GeometryKnot> geometry(1);
    geometry[0].rows = {wall(.0009, 0)};
    mpc::MPCSolver solver(c, l, b);
    const auto endpoint = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(endpoint.ok()) << endpoint.message;
    const double t = .05;
    EXPECT_GT(v[0] * t + a[0] * t * t / 2 + endpoint.value.next_jerk[0] * t * t * t / 6, .0009);
    geometry.resize(2);
    geometry[1].anchor[0] = .001;
    geometry[1].rows = {wall(.0009, .001)};
    const auto sampled = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(sampled.ok()) << sampled.message;
    EXPECT_LE(v[0] * t + a[0] * t * t / 2 + sampled.value.next_jerk[0] * t * t * t / 6, .0009 + 1e-8);
    EXPECT_LT(sampled.value.next_jerk[0], -4.79);
}

TEST(HpipmPrediction, GeometryBackoffTightensKnotAndInteriorRowsWithoutChangingReportedClearance)
{
    const auto limits=oneAxis();
    for(bool interior:{false,true})
    {
        auto cbf=geometryConfig();cbf.prediction.compact_qp=true;
        mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
        config.horizon=3;config.dt=.1;config.weight_tracking=1000;config.weight_jerk=1e-4;
        config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
        config.solver_eps_abs=config.solver_eps_rel=1e-9;config.max_solver_iterations=80;
        config.hpipm_reachable_screening=config.hpipm_constraint_generation=true;
        config.hpipm_lqr_row_hint=config.hpipm_reference_row_hint=true;
        constexpr double backoff=.0002;
        estimation::StateEstimator estimator(config.dt);estimator.reset({});
        reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.1;
        reference.setSetpoint(goal,config.horizon);
        std::vector<mpc::GeometryKnot> geometry(6);
        for(int i=0;i<3;++i) geometry[(interior?3:0)+i].rows={wall(.002,0)};
        auto shifted=geometry;
        for(auto& sample:shifted) for(auto& row:sample.rows) row.h-=backoff;
        mpc::MPCSolver shifted_solver(config,limits,cbf);
        const auto expected=shifted_solver.computePrediction(estimator,reference,0,shifted,1);
        ASSERT_TRUE(expected)<<expected.message;
        config.hpipm_geometry_backoff_m=backoff;
        mpc::MPCSolver solver(config,limits,cbf);
        const auto actual=solver.computePrediction(estimator,reference,0,geometry,1);
        ASSERT_TRUE(actual)<<actual.message;
        for(int i=0;i<3;++i)
        {
            EXPECT_NEAR(actual.value.predicted_jerks[i][0],expected.value.predicted_jerks[i][0],1e-10);
            EXPECT_NEAR(actual.value.predicted_knots[i][0],expected.value.predicted_knots[i][0],1e-12);
        }
        EXPECT_NEAR(actual.value.min_predicted_h,expected.value.min_predicted_h+backoff,1e-12);
        EXPECT_GE(actual.value.min_predicted_h,backoff-cbf.prediction.tolerance_m);
        EXPECT_DOUBLE_EQ(geometry[interior?3:0].rows[0].h,.002);
        EXPECT_EQ(estimator.commandPosition(),JointPosition{});
    }
}

TEST(HpipmPrediction, GeometryBackoffRejectsInvalidSettingsAndUnreachableInteriorInset)
{
    auto cbf=geometryConfig();
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    EXPECT_DOUBLE_EQ(config.hpipm_geometry_backoff_m,0);
    for(double backoff:{-1e-5,.00101,std::numeric_limits<double>::infinity(),
                        std::numeric_limits<double>::quiet_NaN()})
    {
        config.hpipm_geometry_backoff_m=backoff;
        EXPECT_FALSE(mpc::HpipmSolver::validate(config,cbf,{}));
    }
    config.hpipm_geometry_backoff_m=.0001;
    auto disabled=cbf;disabled.enabled=false;
    EXPECT_FALSE(mpc::HpipmSolver::validate(config,disabled,{}));
    config.horizon=1;config.dt=.1;
    estimation::StateEstimator estimator(config.dt);estimator.reset({});
    reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.1;
    reference.setSetpoint(goal,1);
    std::vector<mpc::GeometryKnot> geometry(2);
    geometry[1].rows={wall(.00003,0)};
    mpc::MPCSolver tightened(config,oneAxis(),cbf);
    const auto impossible=tightened.computePrediction(estimator,reference,0,geometry,1);
    EXPECT_FALSE(impossible);
    EXPECT_EQ(impossible.value.prediction_failure,mpc::PredictionQpFailure::kAffineInfeasible);
    config.hpipm_geometry_backoff_m=0;
    mpc::MPCSolver original(config,oneAxis(),cbf);
    const auto possible=original.computePrediction(estimator,reference,0,geometry,1);
    ASSERT_TRUE(possible)<<possible.message;
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, FutureSegmentInteriorConstrainsItsStateAndInput)
{
    auto l = oneAxis();
    l.jerk_max[0] = 10;
    auto b = geometryConfig();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 2;
    c.dt = .1;
    c.weight_tracking = c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.weight_jerk = 1;
    c.solver_eps_abs = 1e-9;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{};
    v[0] = .12;
    a[0] = -.8;
    e.setCommandState(q, v, a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(q, 2);
    std::vector<mpc::GeometryKnot> geometry(2);
    for (auto& node : geometry) node.rows = {wall(.0089, 0)};
    mpc::MPCSolver solver(c, l, b);
    auto out = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(out.ok()) << out.message;
    const auto interior = [](const mpc::MpcOutput& plan)
    {
        constexpr double t = .05;
        return plan.predicted_knots[0][0] + t * plan.predicted_velocities[0][0] +
               t * t * plan.predicted_accelerations[0][0] / 2 + t * t * t * plan.predicted_jerks[1][0] / 6;
    };
    EXPECT_GT(interior(out.value), .0089);
    geometry.resize(4);
    geometry[3].anchor[0] = .009;
    geometry[3].rows = {wall(.0089, .009)};
    out = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(out.ok()) << out.message;
    EXPECT_LE(interior(out.value), .0089 + 1e-9);
    EXPECT_LT(out.value.next_jerk[0], -.1);
}

TEST(HpipmPrediction, NativeBoxesRespectTwelveAxisModel)
{
    auto l = robot_model::getJbtC12aDefaultLimits();
    for (int j = 6; j < 12; ++j)
    {
        l.position_min[j] = l.position_min[j - 6];
        l.position_max[j] = l.position_max[j - 6];
        l.velocity_max[j] = l.velocity_max[j - 6];
        l.acceleration_max[j] = l.acceleration_max[j - 6];
        l.jerk_max[j] = l.jerk_max[j - 6];
    }
    l.dof = 12;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 4;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    JointPosition goal{};
    goal[11] = .1;
    ref.setSetpoint(goal, 4);
    mpc::MPCSolver solver(c, l);
    auto out = solver.compute(e, ref, 0);
    ASSERT_TRUE(out.ok()) << out.message;
    EXPECT_EQ(out.value.dof, 12u);
    EXPECT_GT(out.value.next_command[11], 0);
    EXPECT_LE(std::abs(out.value.next_jerk[11]), l.jerk_max[11]);
}

TEST(HpipmPrediction, DeadlineRejectsWithoutCommitting)
{
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.cbf = geometryConfig();
    c.cbf.prediction.wall_budget_s = 1e-12;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(c));
    stream.reset({});
    JointPosition goal{};
    goal[0] = .01;
    ASSERT_TRUE(stream.setGoal(goal));
    const auto before = stream.estimator().commandPosition();
    const auto out = stream.computeStep();
    EXPECT_FALSE(out.ok());
    EXPECT_NE(out.message.find("budget"), std::string::npos);
    EXPECT_EQ(stream.estimator().commandPosition(), before);
}

TEST(HpipmPrediction, RealScenePredictionIsValidatedBeforeCommit)
{
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.mpc.horizon = 2;
    c.cbf = geometryConfig();
    c.cbf.max_rows = 1000;
    c.cbf.prediction.max_iterations = 2;
    c.collision.safe_distance_m = .015;
    c.collision.max_rows = 1000;
    c.collision.max_rows_per_group = 1000;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(c));
    const auto scene = collision::SceneLoader::resolveSceneDir();
    ASSERT_TRUE(stream.loadScene(scene, test::cellOptions()));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q);
    auto goal = q;
    goal[0] += .01;
    ASSERT_TRUE(stream.setGoal(goal));
    const auto out = stream.prepareStep();
    ASSERT_TRUE(out.ok()) << out.message;
    EXPECT_FALSE(stream.resetPredictionWarmStart());
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    EXPECT_GT(out.value.geometry_queries, 3);
    EXPECT_GE(out.value.geometry_iterations, 1);
    EXPECT_GE(out.value.min_geometry_h, -c.cbf.prediction.tolerance_m);
    EXPECT_DOUBLE_EQ(out.value.max_slack, 0);
    ASSERT_TRUE(stream.commitStep(out.value));
    EXPECT_EQ(stream.estimator().commandPosition(), out.value.command_rad);
    const auto committed_v = stream.estimator().commandVelocity();
    const auto committed_a = stream.estimator().commandAcceleration();
    ASSERT_TRUE(stream.resetPredictionWarmStart());
    EXPECT_EQ(stream.estimator().commandPosition(), out.value.command_rad);
    EXPECT_EQ(stream.estimator().commandVelocity(), committed_v);
    EXPECT_EQ(stream.estimator().commandAcceleration(), committed_a);
}

TEST(HpipmPrediction, TruncatedContactCoverageRejectsWithoutCommitting)
{
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.mpc.horizon = 2;
    c.cbf = geometryConfig();
    c.collision.max_rows = c.collision.max_rows_per_group = 1;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(c));
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), test::cellOptions()));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q);
    ASSERT_TRUE(stream.setGoal(q));
    const auto out = stream.computeStep();
    ASSERT_FALSE(out.ok());
    EXPECT_NE(out.message.find("coverage truncated"), std::string::npos) << out.message;
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    EXPECT_FALSE(stream.commitStep(ControlStepResult{}));
}

TEST(HpipmPrediction, DefaultMirDemoRespectsHardRowsAcrossRepeatedCycles)
{
    MicroiMPCConfig c;
    c.control_period = c.mpc.dt = .016;
    c.reference_strategy = reference::ReferenceStrategy::kMir;
    c.mir.mode = reference::MirTrackingMode::kDirect;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.mpc.horizon = 16;
    c.mpc.weight_tracking = 20;
    c.mpc.weight_track_velocity = 2;
    c.mpc.weight_track_acceleration = .5;
    c.mpc.weight_track_jerk = .1;
    c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1e-6;
    c.mpc.max_solver_iterations = 30;
    c.cbf.enabled = c.cbf.prediction.enabled = true;
    c.cbf.max_rows = 200;
    c.collision.max_rows = c.collision.max_rows_per_group = 4096;
    c.collision.activation_distance_m = .06;
    c.collision.self_activation_distance_m = .02;
    c.collision.safe_distance_m = .042;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(c));
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir()));
    const JointPosition start{2.23518, 1.361, -.94365, .693947, -1.15733, -.56964};
    reference::TargetUpdate target;
    target.position = {1.61787, .588721, -1.46917, 2.68441, 1.54869, -1.59173};
    stream.reset(start);
    ASSERT_TRUE(stream.updateTarget(target));
    for (int k = 0; k < 80; ++k)
    {
        const auto out = stream.computeStep();
        ASSERT_TRUE(out.ok()) << "cycle=" << k << " " << out.message
                              << " q=" << testing::PrintToString(stream.estimator().commandPosition())
                              << " v=" << testing::PrintToString(stream.estimator().commandVelocity())
                              << " a=" << testing::PrintToString(stream.estimator().commandAcceleration());
        EXPECT_TRUE(out.value.solver_converged);
        EXPECT_DOUBLE_EQ(out.value.max_slack, 0);
        EXPECT_GE(out.value.min_geometry_h, -c.cbf.prediction.tolerance_m);
    }
}

TEST(HpipmPrediction, MovingSnapshotRequiresAFutureGeometryModel)
{
    const auto dir = collision::SceneLoader::resolveSceneDir();
    const auto manifest = collision::SceneLoader::inspect(dir);
    ASSERT_TRUE(manifest.ok());
    std::string device;
    for (const auto& d : manifest.value.devices)
        if (d.role == "static" && d.id != constants::kC12aMachineTableDeviceId)
        {
            device = d.id;
            break;
        }
    ASSERT_FALSE(device.empty());
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.mpc.horizon = 2;
    c.cbf = geometryConfig();
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(c));
    auto options = test::cellOptions();
    options.dynamic_device_ids = {device};
    ASSERT_TRUE(stream.loadScene(dir, options));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q);
    ASSERT_TRUE(stream.setGoal(q));
    collision::DynamicObstacleFrame frame;
    frame.sequence = 1;
    frame.size = 1;
    frame.poses[0].device_id = device;
    frame.poses[0].has_twist = true;
    frame.poses[0].tf_world_obstacle = mora::SE3::Identity();
    frame.poses[0].linear_velocity_world = mora::Vector3(.1, 0, 0);
    ASSERT_EQ(stream.submitDynamicObstacleFrame(frame), collision::DynamicFrameRejectReason::None);
    const auto out = stream.computeStep();
    ASSERT_FALSE(out.ok());
    EXPECT_NE(out.message.find("future-pose prediction"), std::string::npos) << out.message;
    EXPECT_EQ(stream.estimator().commandPosition(), q);
}

namespace
{
    class ProbeGeometryProvider : public collision::PredictionGeometryProvider
    {
       public:
        int calls = 0;
        double maximum_radius = 0;
        bool inject_obstacle = false, injected = false;
        bool query_before_mutation = false;
        bool impossible_prediction = false;
        bool self_query = false, query_unavailable = false;
        bool batch = false;
        int batch_calls = 0, malformed_batch = 0;
        int cache_hits = 0, original_retries = 0;
        bool clearance = false;
        bool feedback = false, feedback_retained = false;
        int required_calls = 0;
        Result<double> queryWorkingSet(collision::CollisionQuery& original, const JointPosition& q,
                                       const JointPosition& radius, const std::vector<std::string>& required,
                                       std::vector<cbf::CbfRow>& rows) override
        {
            if (!required.empty())
            {
                ++required_calls;
                feedback_retained = std::find(required.begin(), required.end(), "hidden_sphere") != required.end();
            }
            auto result = query(original, q, radius, rows);
            if (result && !required.empty())
            {
                cbf::CbfRow retained;
                retained.h = 1;
                retained.pair_key = required.front();
                retained.link_index = 1;
                rows.push_back(retained);
            }
            return result;
        }
        int clearance_calls = 0, invalid_clearance = 0;
        bool supportsClearanceQueries() const noexcept override { return clearance; }
        Result<double> queryClearance(collision::CollisionQuery&, const JointPosition&,
                                      std::vector<cbf::CbfRow>& rows) override
        {
            ++clearance_calls;
            rows.clear();
            if (feedback && !feedback_retained)
            {
                cbf::CbfRow witness;
                witness.h = -.001;
                witness.pair_key = "hidden_sphere";
                witness.link_index = 1;
                witness.active = true;
                rows.push_back(witness);
                return Result<double>::success(-.001);
            }
            if (invalid_clearance == 3)
                return Result<double>::failure(ErrorCode::kInvalidArgument, "clearance domain unavailable");
            return Result<double>::success(invalid_clearance == 1   ? std::numeric_limits<double>::quiet_NaN()
                                           : invalid_clearance == 2 ? -std::numeric_limits<double>::infinity()
                                           : invalid_clearance == 4 ? -1.
                                                                    : 1.);
        }
        JointPosition initial{};
        Result<double> query(collision::CollisionQuery& original, const JointPosition& q, const JointPosition& radius,
                             std::vector<cbf::CbfRow>& rows) override
        {
            ++calls;
            maximum_radius = std::max(maximum_radius, jointMaxAbsDiff(radius, {}));
            rows.clear();
            if (query_unavailable)
                return Result<double>::failure(ErrorCode::kInvalidArgument, "provider domain unavailable");
            if (self_query)
            {
                auto found = original.queryCbfRows(q, rows, false, collision::QueryScope::kSelfOnly);
                if (!found) return Result<double>::failure(found.code, found.message);
            }
            if (query_before_mutation)
            {
                auto found = original.queryCbfRows(q, rows, false);
                if (!found) return Result<double>::failure(found.code, found.message);
                rows.clear();
            }
            if (inject_obstacle && !injected && jointMaxAbsDiff(q, initial) > 1e-10)
            {
                mora::JointArray joints(6);
                for (int j = 0; j < 6; ++j) joints[j] = q[j];
                auto tf = original.scene().robot->ComputeFK(joints, 6);
                auto added = original.addDynamicSphere("provider_test_obstacle", .02, tf);
                if (!added) return Result<double>::failure(added.code, added.message);
                injected = true;
            }
            if (impossible_prediction && jointMaxAbsValue(radius) > 0)
            {
                auto row = wall(-1, 0);
                row.h = -1;
                row.grad[0] = 1;
                row.active = true;
                rows.push_back(row);
                return Result<double>::success(-1);
            }
            return Result<double>::success(1.0);
        }
        void originalGeometryCacheHits(int hits) noexcept override { cache_hits += hits; }
        void originalGeometryFallback() noexcept override { ++original_retries; }
        bool usesBatchQueries() const noexcept override { return batch; }
        Result<std::vector<double>> queryBatch(
            collision::CollisionQuery& original,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            ++batch_calls;
            auto result = PredictionGeometryProvider::queryBatch(original, requests);
            if (!result) return result;
            if (malformed_batch == 1) result.value.clear();
            if (malformed_batch == 2) result.value[0] = std::numeric_limits<double>::quiet_NaN();
            if (malformed_batch == 3)
            {
                auto row = wall(-1, 0);
                row.h = -1;
                row.active = false;
                requests.front().rows->push_back(row);
            }
            if (malformed_batch == 4)
            {
                auto row = wall(1, 0); row.external_h_dot_m_s = 1;
                requests.front().rows->push_back(row);
            }
            return result;
        }
    };
    void setupProviderTest(MicroiMPC& s)
    {
        MicroiMPCConfig c;
        c.mpc.qp_backend = mpc::QpBackend::kHpipm;
        c.mpc.horizon = 2;
        c.cbf = geometryConfig();
        c.cbf.max_rows = 200;
        c.collision.max_rows = c.collision.max_rows_per_group = 4096;
        ASSERT_TRUE(s.configure(c));
        auto options = test::cellOptions();
        options.load_flange_tools = false;
        ASSERT_TRUE(s.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{};
        std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
        s.reset(q);
        ASSERT_TRUE(s.setGoal(q));
    }
}  // namespace

namespace
{
    class ScheduledGeometryProvider : public collision::PredictionGeometryProvider
    {
       public:
        bool batch = true, self_violation = false;
        double origin = 0;
        std::vector<std::vector<double>> reductions;
        double minimum_unrelaxed_candidate = INFINITY;
        bool usesBatchQueries() const noexcept override { return batch; }
        bool supportsClearanceQueries() const noexcept override { return true; }
        bool supportsScheduledClearance() const noexcept override { return true; }
        Result<double> query(collision::CollisionQuery&, const JointPosition&, const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            return Result<double>::success(.0005);
        }
        Result<double> queryWithClearance(collision::CollisionQuery& original,
                                          const collision::PredictionGeometryRequest& r) override
        {
            r.rows->clear();
            auto env = wall(origin + .0005, r.anchor[0]);
            env.pair_key = "scheduled_environment";
            env.h += r.environment_clearance_reduction_m;
            r.rows->push_back(env);
            cbf::CbfRow self;
            self.is_self_collision = true;
            self.active = true;
            self.grad[0] = -1;
            self.pair_key = "fixed_self_clearance";
            self.h = self_violation && r.environment_clearance_reduction_m > .005 ? -.001 : .1;
            r.rows->push_back(self);
            if (r.clearance_only)
                minimum_unrelaxed_candidate = std::min(minimum_unrelaxed_candidate,
                                                       env.h - r.environment_clearance_reduction_m);
            return Result<double>::success(std::min(env.h, self.h));
        }
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& original,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            std::vector<double> values;
            for (const auto& r : requests) values.push_back(r.environment_clearance_reduction_m);
            reductions.push_back(std::move(values));
            return PredictionGeometryProvider::queryBatch(original, requests);
        }
    };
}

TEST(HpipmPrediction, FeedbackDeduplicationRetainsTimeDependentClearanceAndActualMargin)
{
    for (bool deduplicate : {false, true})
    {
        MicroiMPCConfig c;
        c.mpc.qp_backend = mpc::QpBackend::kHpipm;
        c.mpc.horizon = 4;
        c.reference_strategy = reference::ReferenceStrategy::kMir;
        c.cbf = geometryConfig();
        c.cbf.prediction.segment_samples = 4;
        c.cbf.prediction.environment_clearance_reduction_m = .010;
        c.cbf.max_rows = 200;
        c.collision.safe_distance_m = .030;
        c.collision.max_rows = c.collision.max_rows_per_group = 4096;
        c.feedback.mode = estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id = "deduplication-test";
        c.feedback.geometry_margin_m = .0001;
        c.feedback.deduplicate_geometry = deduplicate;
        MicroiMPC stream;
        ASSERT_TRUE(stream.configure(c));
        auto options = test::cellOptions();
        options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{};
        std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
        stream.reset(q);
        ASSERT_TRUE(stream.setGoal(q));
        estimation::ServoPredictionState state;
        state.valid = true;
        state.version = 1;
        state.internal_position = state.position = q;
        state.fixed_prefix = {q, q, q};
        state.fixed_prefix_velocity.resize(3);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider = std::make_shared<ScheduledGeometryProvider>();
        provider->origin = q[0];
        provider->batch = true;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        auto result = stream.prepareStep();
        ASSERT_TRUE(result) << result.message;
        ASSERT_GE(provider->reductions.size(), 2u);
        EXPECT_EQ(provider->reductions[0].size(), deduplicate ? 1u : 4u);
        if (deduplicate) EXPECT_LE(provider->reductions[1].size(), 26u);
        else EXPECT_EQ(provider->reductions[1].size(), 32u);
        EXPECT_NEAR(result.value.min_geometry_h, .0004, 1e-10);
    }
}

TEST(HpipmPrediction, FeedbackWarmSeedAdvancesOnlyAfterACommit)
{
    class SeedProbe : public ProbeGeometryProvider
    {
       public:
        std::vector<std::vector<JointPosition>> anchors;
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& query,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            if (!requests.empty() && !requests.front().clearance_only)
            {
                anchors.emplace_back();
                for (std::size_t i = 0; i < requests.size(); i += 2) anchors.back().push_back(requests[i].anchor);
            }
            return ProbeGeometryProvider::queryBatch(query, requests);
        }
    };
    for (bool extend_tail : {false, true})
    {
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.mpc.horizon = 16;
    c.reference_strategy = reference::ReferenceStrategy::kMir;
    c.cbf = geometryConfig();
    c.cbf.max_rows = 200;
    c.cbf.prediction.early_accept = c.cbf.prediction.accept_primal_feasible_qp = true;
    c.collision.max_rows = c.collision.max_rows_per_group = 4096;
    c.feedback.mode = estimation::FeedbackControlMode::kClosedLoop;
    c.feedback.model_id = "warm-seed-clock-test";
    c.feedback.geometry_margin_m = 0;
    c.feedback.qp_lqr_seed = true;
    c.feedback.extend_terminal_jerk = extend_tail;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(c));
    auto options = test::cellOptions(); options.load_flange_tools = false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q);
    auto goal = q; goal[0] += .02;
    ASSERT_TRUE(stream.setGoal(goal));
    estimation::ServoPredictionState state;
    state.valid = true; state.version = 1;
    state.internal_position = state.position = q;
    state.fixed_prefix = {q}; state.fixed_prefix_velocity.resize(1);
    ASSERT_TRUE(stream.setServoPrediction(state));
    auto provider = std::make_shared<SeedProbe>(); provider->batch = true;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    stream.capturePredictionForAudit(true);
    auto first = stream.prepareStep();
    ASSERT_TRUE(first) << first.message;
    ASSERT_NE(stream.lastPredictionForAudit(), nullptr);
    auto previous = *stream.lastPredictionForAudit();
    double changes = 0;
    for (int k = 1; k < c.mpc.horizon; ++k)
        changes = std::max(changes, jointMaxAbsDiff(previous.predicted_jerks[k - 1], previous.predicted_jerks[k]));
    ASSERT_GT(changes, 1e-3);
    const auto checkAnchors = [&](const estimation::CommandState& initial, const mpc::MpcOutput& plan, int offset)
    {
        ASSERT_FALSE(provider->anchors.empty());
        const auto& anchors = provider->anchors.back();
        ASSERT_EQ(anchors.size(), std::size_t(c.mpc.horizon * c.cbf.prediction.segment_samples));
        auto command = initial;
        std::size_t index = 0;
        for (int k = 0; k < c.mpc.horizon; ++k)
        {
            auto jerk = k + offset < c.mpc.horizon ? plan.predicted_jerks[k + offset] :
                extend_tail ? plan.predicted_jerks.back() : JointPosition{};
            if (extend_tail && k+offset == c.mpc.horizon)
                if (auto bounded = detail::boundedTerminalJerkSeed(command,jerk,stream.model().jointLimit(),c.mpc.dt))
                    jerk = *bounded;
            estimation::AnalyticCommandSegment segment{0, c.mpc.dt, command.q, command.v, command.a, jerk};
            for (int m = 1; m <= c.cbf.prediction.segment_samples; ++m)
                EXPECT_LT(jointMaxAbsDiff(anchors[index++], estimation::commandAt(segment,
                    c.mpc.dt * m / c.cbf.prediction.segment_samples).q), 1e-10);
            command = estimation::commandAt(segment, c.mpc.dt);
        }
    };
    auto second = stream.prepareStep();
    ASSERT_TRUE(second) << second.message;
    checkAnchors({q, {}, {}}, previous, 0);
    previous = *stream.lastPredictionForAudit();
    ASSERT_TRUE(stream.commitStep(second.value));
    const estimation::CommandState initial{stream.estimator().commandPosition(), stream.estimator().commandVelocity(),
                                            stream.estimator().commandAcceleration()};
    state.version = 2;
    state.internal_position = state.position = initial.q;
    state.fixed_prefix = {initial.q};
    ASSERT_TRUE(stream.setServoPrediction(state));
    auto third = stream.prepareStep();
    ASSERT_TRUE(third) << third.message;
    checkAnchors(initial, previous, 1);
    }
}

TEST(HpipmPrediction, StationarySeedRefreshPreservesCommandAndObservation)
{
    class HeldFirstSample : public ProbeGeometryProvider
    {
       public:
        double cap=0;
        std::vector<std::vector<JointPosition>> anchors;
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& query,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            auto result=ProbeGeometryProvider::queryBatch(query,requests);
            if (!result || requests.empty()) return result;
            if (!requests.front().clearance_only)
            {
                anchors.emplace_back();
                for(std::size_t i=0;i<requests.size();i+=2) anchors.back().push_back(requests[i].anchor);
            }
            cbf::CbfRow row;row.active=true;row.h=cap-requests[0].anchor[0];row.grad[0]=-1;
            row.pair_key="held_first_sample";
            requests[0].rows->push_back(row);
            result.value[0]=row.h;
            return result;
        }
    };
    for(bool enabled:{false,true})
    {
        MicroiMPCConfig c;c.mpc.qp_backend=mpc::QpBackend::kHpipm;c.mpc.horizon=16;
        c.reference_strategy=reference::ReferenceStrategy::kMir;c.cbf=geometryConfig();c.cbf.max_rows=200;
        c.cbf.prediction.early_accept=c.cbf.prediction.accept_primal_feasible_qp=true;
        c.collision.max_rows=c.collision.max_rows_per_group=4096;
        c.feedback.mode=estimation::FeedbackControlMode::kClosedLoop;c.feedback.model_id="stationary-seed-test";
        c.feedback.geometry_margin_m=0;c.feedback.qp_lqr_seed=c.feedback.qp_warm_start=true;
        c.feedback.qp_geometry_row_scale=100000;c.feedback.refresh_stationary_seed=enabled;
        MicroiMPC stream;ASSERT_TRUE(stream.configure(c));
        auto options=test::cellOptions();options.load_flange_tools=false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        JointPosition q{};std::copy_n(robot_model::kDefaultC12aPark,6,q.begin());stream.reset(q);
        auto goal=q;goal[0]+=.02;ASSERT_TRUE(stream.setGoal(goal));
        estimation::ServoPredictionState state;state.valid=true;state.version=1;
        state.internal_position=state.position=q;state.fixed_prefix={q};state.fixed_prefix_velocity.resize(1);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider=std::make_shared<HeldFirstSample>();provider->batch=true;provider->cap=q[0]+1e-10;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        auto first=stream.prepareStep();ASSERT_TRUE(first)<<first.message;
        ASSERT_LT(jointMaxAbsValue(first.value.velocity),.001);
        ASSERT_LT(jointMaxAbsValue(first.value.acceleration),.002);
        ASSERT_TRUE(stream.commitStep(first.value));
        estimation::CommandState command{stream.estimator().commandPosition(),stream.estimator().commandVelocity(),
                                         stream.estimator().commandAcceleration()};
        for(int j=0;j<6;++j)
        {
            state.internal_position[j]=estimation::servoCubic(q[j],q[j],0,0,first.value.jerk[j],c.mpc.dt,
                                                             c.feedback.time_constant_s);
            state.velocity[j]=(command.q[j]-state.internal_position[j])/c.feedback.time_constant_s;
        }
        state.position=state.internal_position;state.fixed_prefix={state.position};
        state.fixed_prefix_velocity={state.velocity};state.version=2;
        ASSERT_TRUE(stream.setServoPrediction(state));provider->anchors.clear();
        auto second=stream.prepareStep();ASSERT_TRUE(second)<<second.message;
        EXPECT_EQ(stream.estimator().commandPosition(),command.q);
        EXPECT_EQ(stream.estimator().commandVelocity(),command.v);
        EXPECT_EQ(stream.estimator().commandAcceleration(),command.a);
        EXPECT_EQ(stream.servoPrediction().internal_position,state.internal_position);
        EXPECT_EQ(stream.servoPrediction().velocity,state.velocity);
        EXPECT_EQ(stream.feedbackQpDiagnostics().stationary_seed_refreshes,enabled?1:0);
        ASSERT_FALSE(provider->anchors.empty());const auto& anchors=provider->anchors.front();
        ASSERT_EQ(anchors.size(),std::size_t(c.mpc.horizon*c.cbf.prediction.segment_samples));
        if(enabled)
            for(std::size_t i=0;i<anchors.size();++i)
            {
                const double t=c.mpc.dt*(i+1)/c.cbf.prediction.segment_samples;
                const auto expected=estimation::commandAt({0,t,command.q,command.v,command.a,{}},t);
                EXPECT_LT(jointMaxAbsDiff(anchors[i],expected.q),1e-10);
            }
    }
}

TEST(HpipmPrediction, FeedbackGeometryStorageRefreshesChangedAndRemovedRows)
{
    class ChangingRows : public ProbeGeometryProvider
    {
       public:
        int phase = 0;
        bool found_old_rows = false;
        JointPosition origin{};
        Result<double> query(collision::CollisionQuery&, const JointPosition& q, const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            found_old_rows |= !rows.empty();
            rows.clear();
            if (phase == 3) return Result<double>::success(-1);
            double minimum = 1;
            const int count = phase == 1 ? 0 : phase == 0 ? 2 : 1;
            for (int i = 0; i < count; ++i)
            {
                cbf::CbfRow row;
                row.active = true;
                row.grad[i] = phase == 2 ? 1 : -1;
                row.h = .1 + row.grad[i] * (q[i] - origin[i]);
                row.pair_key = "fresh_" + std::to_string(phase) + "_" + std::to_string(i);
                rows.push_back(row);
                minimum = std::min(minimum, row.h);
            }
            return Result<double>::success(minimum);
        }
        Result<double> queryClearance(collision::CollisionQuery& query, const JointPosition& q,
                                      std::vector<cbf::CbfRow>& rows) override
        {
            return this->query(query, q, {}, rows);
        }
    };
    std::vector<ControlStepResult> baseline;
    for (bool reuse : {false, true})
    {
        MicroiMPCConfig c;
        c.mpc.qp_backend = mpc::QpBackend::kHpipm;
        c.mpc.horizon = 16;
        c.reference_strategy = reference::ReferenceStrategy::kMir;
        c.cbf = geometryConfig(); c.cbf.max_rows = 200;
        c.cbf.prediction.accept_primal_feasible_qp = true;
        c.collision.max_rows = c.collision.max_rows_per_group = 4096;
        c.feedback.mode = estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id = "storage-test";
        c.feedback.geometry_margin_m = 0;
        c.feedback.qp_lqr_seed = true;
        c.feedback.deduplicate_geometry = true;
        c.feedback.reuse_geometry_storage = reuse;
        MicroiMPC stream; ASSERT_TRUE(stream.configure(c));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{}; std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin()); stream.reset(q);
        auto goal = q; goal[0] += .002; ASSERT_TRUE(stream.setGoal(goal));
        estimation::ServoPredictionState state; state.valid = true; state.version = 1;
        state.internal_position = state.position = q;
        state.fixed_prefix = {q}; state.fixed_prefix_velocity.resize(1);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider = std::make_shared<ChangingRows>(); provider->batch = true; provider->origin = q;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        for (int phase : {0, 1, 2, 0})
        {
            provider->phase = phase;
            const auto prepared = stream.prepareStep(); ASSERT_TRUE(prepared) << prepared.message;
            if (!reuse) baseline.push_back(prepared.value);
            else
            {
                const auto& expected = baseline.front();
                EXPECT_LT(jointMaxAbsDiff(prepared.value.jerk, expected.jerk), 1e-11);
                EXPECT_LT(jointMaxAbsDiff(prepared.value.command_rad, expected.command_rad), 1e-12);
                baseline.erase(baseline.begin());
            }
            EXPECT_EQ(stream.estimator().commandPosition(), q);
        }
        provider->phase = 3;
        EXPECT_FALSE(stream.prepareStep());
        EXPECT_EQ(stream.estimator().commandPosition(), q);
        EXPECT_FALSE(provider->found_old_rows);
    }
}

TEST(HpipmPrediction, FeedbackExecutionSamplesCatchClearanceDipsBetweenOriginalSamples)
{
    class NarrowClearance : public ProbeGeometryProvider
    {
       public:
        double origin=0;
        int dip_queries=0;
        Result<double> query(collision::CollisionQuery&,const JointPosition& q,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            const bool dip=std::abs(q[0]-origin-.0002)<.00001;
            if(dip) ++dip_queries;
            cbf::CbfRow row; row.active=true; row.h=dip ? -.001 : 1;
            row.pair_key="first_segment_narrow_clearance"; rows.push_back(row);
            return Result<double>::success(row.h);
        }
    };
    for(int execution_samples : {0,16})
    {
        MicroiMPC stream;
        auto limits=stream.model().jointLimit(); limits.jerk_max[0]=1;
        stream.model().setJointLimit(limits);
        MicroiMPCConfig c; c.mpc.qp_backend=mpc::QpBackend::kHpipm; c.mpc.horizon=4;
        c.reference_strategy=reference::ReferenceStrategy::kMir;
        c.cbf=geometryConfig(); c.cbf.prediction.segment_samples=4;
        c.cbf.prediction.max_iterations=1;
        c.cbf.prediction.accept_primal_feasible_qp=true;
        c.feedback.mode=estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id="first-execution-grid-test";
        c.feedback.geometry_margin_m=0; c.feedback.qp_lqr_seed=true;
        c.feedback.execution_segment_samples=execution_samples;
        ASSERT_TRUE(stream.configure(c));
        auto options=test::cellOptions(); options.load_flange_tools=false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        JointPosition q{},v{}; std::copy_n(robot_model::kDefaultC12aPark,6,q.begin()); v[0]=.1;
        stream.reset(q); stream.estimator().setCommandState(q,v,{});
        const auto before_velocity=stream.estimator().commandVelocity();
        auto goal=q; goal[0]+=.004; ASSERT_TRUE(stream.setGoal(goal));
        estimation::ServoPredictionState state; state.valid=true; state.version=1;
        state.internal_position=state.position=q;
        state.internal_position[0]-=c.feedback.time_constant_s*v[0]; state.position=state.internal_position;
        state.velocity=v; state.fixed_prefix={state.position}; state.fixed_prefix_velocity={v};
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider=std::make_shared<NarrowClearance>(); provider->batch=true; provider->origin=q[0];
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        const auto prepared=stream.prepareStep();
        if(execution_samples)
        { EXPECT_FALSE(prepared); EXPECT_GT(provider->dip_queries,0); }
        else
        { ASSERT_TRUE(prepared)<<prepared.message; EXPECT_EQ(provider->dip_queries,0); }
        EXPECT_EQ(stream.estimator().commandPosition(),q);
        EXPECT_EQ(stream.estimator().commandVelocity(),before_velocity);
    }
}

TEST(HpipmPrediction, FeedbackClearanceGuardAppliesToFutureCandidatesAndPreservesPrefixThreshold)
{
    class ConstantClearance : public ProbeGeometryProvider
    {
        Result<double> query(collision::CollisionQuery&,const JointPosition&,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear(); cbf::CbfRow row; row.active=true; row.h=.00005;
            row.pair_key="constant_positive_clearance"; rows.push_back(row);
            return Result<double>::success(row.h);
        }
    };
    for(double backoff : {0.,.0001})
    {
        MicroiMPCConfig c; c.mpc.qp_backend=mpc::QpBackend::kHpipm; c.mpc.horizon=2;
        c.mpc.hpipm_geometry_backoff_m=backoff;
        c.reference_strategy=reference::ReferenceStrategy::kMir; c.cbf=geometryConfig();
        c.cbf.prediction.accept_primal_feasible_qp=true;
        c.feedback.mode=estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id="inner-clearance-guard-test"; c.feedback.geometry_margin_m=0;
        c.feedback.qp_lqr_seed=true;
        MicroiMPC stream; ASSERT_TRUE(stream.configure(c));
        auto options=test::cellOptions(); options.load_flange_tools=false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        JointPosition q{}; std::copy_n(robot_model::kDefaultC12aPark,6,q.begin()); stream.reset(q);
        ASSERT_TRUE(stream.setGoal(q));
        estimation::ServoPredictionState state; state.valid=true; state.version=1;
        state.internal_position=state.position=q; state.fixed_prefix={q}; state.fixed_prefix_velocity.resize(1);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider=std::make_shared<ConstantClearance>(); provider->batch=true;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        const auto prepared=stream.prepareStep();
        if(backoff)
        {
            EXPECT_FALSE(prepared);
            EXPECT_EQ(prepared.message.find("immutable"),std::string::npos);
            EXPECT_NE(prepared.message.find("reachable row infeasible"),std::string::npos);
            EXPECT_EQ(stream.feedbackQpDiagnostics().ipm_calls,0);
        }
        else ASSERT_TRUE(prepared)<<prepared.message;
        EXPECT_EQ(stream.estimator().commandPosition(),q);
    }
}

TEST(HpipmPrediction, FeedbackRestorationProposalStillRequiresNonlinearGeometryAcceptance)
{
    class CandidateVeto : public ProbeGeometryProvider
    {
       public:
        int candidate_checks = 0;
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& query,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            auto result = ProbeGeometryProvider::queryBatch(query,requests);
            if(!result || requests.size() <= 2) return result;
            if(requests.front().clearance_only)
            {
                ++candidate_checks;
                std::fill(result.value.begin(),result.value.end(),-1);
            }
            else
            {
                // Only the frozen terminal affine row is infeasible at the
                // rest seed. Full candidate geometry deliberately vetoes it.
                const auto i = requests.size()-2;
                cbf::CbfRow row; row.active = true; row.grad[0] = 1;
                row.h = -.0001; row.pair_key = "terminal_restoration";
                requests[i].rows->push_back(row);
                result.value[i] = row.h;
            }
            return result;
        }
    };
    MicroiMPCConfig c;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm; c.mpc.horizon = 16;
    c.reference_strategy = reference::ReferenceStrategy::kMir;
    c.cbf = geometryConfig(); c.cbf.max_rows = 1;
    c.cbf.prediction.max_iterations = 2; c.cbf.prediction.backtracking_steps = 0;
    c.cbf.prediction.accept_primal_feasible_qp = true;
    c.feedback.mode = estimation::FeedbackControlMode::kClosedLoop;
    c.feedback.model_id = "restoration-veto-test";
    c.feedback.geometry_margin_m = 0;
    c.feedback.qp_primal_check_after = 2;
    c.feedback.qp_warm_start = c.feedback.qp_feasibility_proposals = true;
    c.feedback.qp_geometry_row_scale = 1000;
    MicroiMPC stream; ASSERT_TRUE(stream.configure(c));
    auto options = test::cellOptions(); options.load_flange_tools = false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
    JointPosition q{}; std::copy_n(robot_model::kDefaultC12aPark,6,q.begin()); stream.reset(q);
    ASSERT_TRUE(stream.setGoal(q));
    estimation::ServoPredictionState state; state.valid = true; state.version = 1;
    state.internal_position = state.position = q;
    state.fixed_prefix = {q}; state.fixed_prefix_velocity.resize(1);
    ASSERT_TRUE(stream.setServoPrediction(state));
    auto provider = std::make_shared<CandidateVeto>(); provider->batch = true;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
    const auto result = stream.prepareStep();
    EXPECT_FALSE(result);
    EXPECT_GT(stream.feedbackQpDiagnostics().infeasible_anchor_proposals,0);
    EXPECT_GT(provider->candidate_checks,0);
    EXPECT_EQ(stream.estimator().commandPosition(),q);
    EXPECT_EQ(stream.estimator().commandVelocity(),JointPosition{});
    EXPECT_EQ(stream.estimator().commandAcceleration(),JointPosition{});
}

TEST(HpipmPrediction, FullCandidateRowsAvoidDuplicateRelinearizationAtTheSamePose)
{
    class CurvedWall : public ProbeGeometryProvider
    {
       public:
        double origin = 0;
        int future_batches = 0;
        Result<double> query(collision::CollisionQuery&,const JointPosition& q,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            const double exponential = std::exp(q[0]-origin-.003);
            cbf::CbfRow row; row.active = true; row.h = .01*(1-exponential);
            row.grad[0] = -.01*exponential; row.pair_key = "curved_wall";
            rows.push_back(row);
            return Result<double>::success(row.h);
        }
        Result<double> queryClearance(collision::CollisionQuery& query,const JointPosition& q,
                                      std::vector<cbf::CbfRow>& rows) override
        { return this->query(query,q,{},rows); }
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& query,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            if(requests.size()>2) ++future_batches;
            return PredictionGeometryProvider::queryBatch(query,requests);
        }
    };
    JointPosition baseline{};
    for(bool full_rows : {false,true})
    {
        MicroiMPCConfig c;
        c.mpc.qp_backend = mpc::QpBackend::kHpipm; c.mpc.horizon = 16;
        c.reference_strategy = reference::ReferenceStrategy::kMir;
        c.cbf = geometryConfig(); c.cbf.max_rows = 1;
        c.cbf.prediction.max_iterations = 6; c.cbf.prediction.backtracking_steps = 0;
        c.cbf.prediction.tolerance_m = 1e-9;
        c.cbf.prediction.accept_primal_feasible_qp = true;
        c.feedback.mode = estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id = "candidate-row-reuse-test";
        c.feedback.geometry_margin_m = 0;
        c.feedback.qp_geometry_row_scale = 1000;
        c.feedback.qp_feasibility_proposals = true;
        c.feedback.candidate_geometry_rows = full_rows;
        c.feedback.reuse_geometry_storage = true;
        MicroiMPC stream; ASSERT_TRUE(stream.configure(c));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        JointPosition q{}; std::copy_n(robot_model::kDefaultC12aPark,6,q.begin()); stream.reset(q);
        auto goal = q; goal[0] += .02; ASSERT_TRUE(stream.setGoal(goal));
        estimation::ServoPredictionState state; state.valid = true; state.version = 1;
        state.internal_position = state.position = q;
        state.fixed_prefix = {q}; state.fixed_prefix_velocity.resize(1);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider = std::make_shared<CurvedWall>(); provider->batch = true; provider->origin = q[0];
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        const auto result = stream.prepareStep(); ASSERT_TRUE(result) << result.message;
        EXPECT_GE(result.value.geometry_iterations,2);
        EXPECT_GE(result.value.min_geometry_h,-c.cbf.prediction.tolerance_m);
        EXPECT_EQ(provider->future_batches,full_rows ? 1+result.value.geometry_iterations :
                                                     2*result.value.geometry_iterations);
        if(full_rows) EXPECT_LT(jointMaxAbsDiff(result.value.jerk,baseline),1e-8);
        else baseline = result.value.jerk;
        EXPECT_EQ(stream.estimator().commandPosition(),q);
    }
}

TEST(HpipmPrediction, TailReserveMeritAllowsSafeRestorationWithoutRelaxingPhysicalClearance)
{
    class LinearWall : public ProbeGeometryProvider
    {
       public:
        double origin=0;
        bool veto=false;
        Result<double> query(collision::CollisionQuery&,const JointPosition& q,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            cbf::CbfRow row;row.active=true;row.h=.00008+q[0]-origin;
            row.grad[0]=1;row.pair_key="internal_tail_reserve";rows.push_back(row);
            return Result<double>::success(row.h);
        }
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& query,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            auto result=PredictionGeometryProvider::queryBatch(query,requests);
            if(result && veto && requests.size()>2 && requests.front().clearance_only)
                std::fill(result.value.begin(),result.value.end(),-.001);
            return result;
        }
    };
    for(int mode : {0,1,2})
    {
        MicroiMPCConfig c;c.mpc.qp_backend=mpc::QpBackend::kHpipm;c.mpc.horizon=16;
        c.reference_strategy=reference::ReferenceStrategy::kMir;
        c.cbf=geometryConfig();c.cbf.max_rows=1;
        c.cbf.prediction.max_iterations=2;c.cbf.prediction.backtracking_steps=0;
        c.cbf.prediction.accept_primal_feasible_qp=true;
        c.feedback.mode=estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id="tail-reserve-merit-test";c.feedback.geometry_margin_m=0;
        c.feedback.execution_segment_samples=16;c.feedback.qp_tail_clearance_guard_m=.0001;
        c.feedback.qp_feasibility_proposals=true;c.feedback.merit_tail_clearance_reserve=mode!=0;
        c.feedback.qp_geometry_row_scale=1000;
        MicroiMPC stream;ASSERT_TRUE(stream.configure(c));
        auto options=test::cellOptions();options.load_flange_tools=false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        JointPosition q{};std::copy_n(robot_model::kDefaultC12aPark,6,q.begin());stream.reset(q);
        auto goal=q;goal[0]-=.0001;ASSERT_TRUE(stream.setGoal(goal));
        estimation::ServoPredictionState state;state.valid=true;state.version=1;
        state.internal_position=state.position=q;state.fixed_prefix={q};state.fixed_prefix_velocity.resize(1);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider=std::make_shared<LinearWall>();provider->origin=q[0];provider->veto=mode==2;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        const auto result=stream.prepareStep();
        if(mode==1)
        {
            ASSERT_TRUE(result)<<result.message;
            EXPECT_EQ(result.value.geometry_iterations,1);
            EXPECT_GE(result.value.min_geometry_h,-c.cbf.prediction.tolerance_m);
        }
        else
        {
            EXPECT_FALSE(result);
            EXPECT_NE(result.message.find("feedback candidate rejected"),std::string::npos)<<result.message;
        }
        EXPECT_EQ(stream.estimator().commandPosition(),q);
        EXPECT_EQ(stream.estimator().commandVelocity(),JointPosition{});
        EXPECT_EQ(stream.estimator().commandAcceleration(),JointPosition{});
    }
}

TEST(HpipmPrediction, FeedbackDeadlineRetainsCompletedQueryContextWithoutCommit)
{
    class DelayedPrefix : public ProbeGeometryProvider
    {
       public:
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& original,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            return PredictionGeometryProvider::queryBatch(original,requests);
        }
    };
    MicroiMPCConfig c;c.mpc.qp_backend=mpc::QpBackend::kHpipm;c.mpc.horizon=16;
    c.reference_strategy=reference::ReferenceStrategy::kMir;
    c.cbf=geometryConfig();c.cbf.prediction.wall_budget_s=.1;
    c.feedback.mode=estimation::FeedbackControlMode::kClosedLoop;c.feedback.model_id="deadline-context-test";
    MicroiMPC stream;ASSERT_TRUE(stream.configure(c));
    auto options=test::cellOptions();options.load_flange_tools=false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
    JointPosition q{};std::copy_n(robot_model::kDefaultC12aPark,6,q.begin());stream.reset(q);
    auto goal=q;goal[0]+=.01;ASSERT_TRUE(stream.setGoal(goal));
    estimation::ServoPredictionState state;state.valid=true;state.version=1;
    state.internal_position=state.position=q;state.fixed_prefix={q};state.fixed_prefix_velocity.resize(1);
    ASSERT_TRUE(stream.setServoPrediction(state));
    auto provider=std::make_shared<DelayedPrefix>();provider->batch=true;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
    const auto prepared=stream.prepareStep();EXPECT_FALSE(prepared);
    EXPECT_NE(prepared.message.find("feedback geometry deadline after query"),std::string::npos);
    EXPECT_NE(prepared.message.find("qtrace=[{i=-1,t=-1,rows=0,h="),std::string::npos);
    EXPECT_NE(prepared.message.find("affine_trial_rejections=0"),std::string::npos);
    EXPECT_EQ(stream.estimator().commandPosition(),q);
    EXPECT_EQ(stream.estimator().commandVelocity(),JointPosition{});
    EXPECT_EQ(stream.estimator().commandAcceleration(),JointPosition{});
}

TEST(HpipmPrediction, ImprovingInvalidFeedbackTrialRelinearizesWithoutCommittingIt)
{
    class CurvedWall : public ProbeGeometryProvider
    {
       public:
        double origin=0;
        int future_batches=0;
        Result<double> query(collision::CollisionQuery&,const JointPosition& q,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            const double e=std::exp(q[0]-origin-.003);
            cbf::CbfRow row; row.active=true; row.h=.01*(1-e);
            row.grad[0]=-.01*e; row.pair_key="curved_wall";
            rows={row}; return Result<double>::success(row.h);
        }
        Result<double> queryClearance(collision::CollisionQuery& original,const JointPosition& q,
                                      std::vector<cbf::CbfRow>& rows) override
        { return query(original,q,{},rows); }
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& original,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            if(requests.size()>2) ++future_batches;
            return PredictionGeometryProvider::queryBatch(original,requests);
        }
    };
    int baseline_batches=0, baseline_backtracks=0;
    for(const bool early:{false,true})
    {
        MicroiMPCConfig c;
        c.mpc.qp_backend=mpc::QpBackend::kHpipm; c.mpc.horizon=16;
        c.reference_strategy=reference::ReferenceStrategy::kMir;
        c.cbf=geometryConfig(); c.cbf.max_rows=1;
        c.cbf.prediction.max_iterations=6; c.cbf.prediction.backtracking_steps=4;
        c.cbf.prediction.tolerance_m=1e-10;
        c.cbf.prediction.accept_primal_feasible_qp=true;
        c.feedback.mode=estimation::FeedbackControlMode::kClosedLoop;
        c.feedback.model_id="first-improvement-test"; c.feedback.geometry_margin_m=0;
        c.feedback.qp_geometry_row_scale=1000;
        c.feedback.qp_feasibility_proposals=true;
        c.feedback.relinearize_first_improvement=early;
        MicroiMPC stream; ASSERT_TRUE(stream.configure(c));
        auto options=test::cellOptions(); options.load_flange_tools=false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        JointPosition q{},v{}; std::copy_n(robot_model::kDefaultC12aPark,6,q.begin());
        stream.reset(q); v[0]=.02; stream.estimator().setCommandState(q,v,{});
        auto goal=q; goal[0]+=.02; ASSERT_TRUE(stream.setGoal(goal));
        estimation::ServoPredictionState state; state.valid=true; state.version=1;
        state.position=q; state.internal_position=q;
        state.fixed_prefix={q}; state.fixed_prefix_velocity.resize(1);
        ASSERT_TRUE(stream.setServoPrediction(state));
        auto provider=std::make_shared<CurvedWall>(); provider->batch=true; provider->origin=q[0];
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        const auto result=stream.prepareStep(); ASSERT_TRUE(result)<<result.message;
        EXPECT_GE(result.value.geometry_iterations,2);
        EXPECT_GE(result.value.min_geometry_h,-c.cbf.prediction.tolerance_m);
        EXPECT_EQ(stream.estimator().commandPosition(),q);
        EXPECT_NEAR(stream.estimator().commandVelocity()[0],v[0],1e-14);
        if(early)
        {
            EXPECT_LE(provider->future_batches,baseline_batches);
            EXPECT_LT(result.value.geometry_backtracks,baseline_backtracks);
        }
        else
        {
            baseline_batches=provider->future_batches;
            baseline_backtracks=result.value.geometry_backtracks;
        }
    }
}

TEST(HpipmPrediction, AppendedFeedbackJerkSeedPreservesCommandBoxes)
{
    auto limits = oneAxis();
    limits.acceleration_max[0] = 1;
    limits.velocity_max[0] = 2;
    limits.position_min[0] = -1; limits.position_max[0] = 1;
    const double T = .1;
    for (double sign : {-1.,1.})
    {
        estimation::CommandState state;
        state.a[0] = sign*.99;
        JointPosition old{};old[0] = sign*2;
        EXPECT_FALSE(safety::checkCubicSegment(limits,state.q,state.v,state.a,old,T).valid);
        const auto bounded = detail::boundedTerminalJerkSeed(state,old,limits,T);
        ASSERT_TRUE(bounded);
        EXPECT_NEAR((*bounded)[0],sign*.0999998,1e-10);
        EXPECT_TRUE(safety::checkCubicSegment(limits,state.q,state.v,state.a,*bounded,T).valid);
        const auto end = estimation::commandAt({0,T,state.q,state.v,state.a,*bounded},T);
        EXPECT_LE(std::abs(end.a[0]),1-1e-7*limits.jerk_max[0]*T+1e-12);
    }
    estimation::CommandState velocity;
    velocity.v[0] = 1.99;velocity.a[0] = .1;
    JointPosition old{};old[0] = 2;
    auto bounded = detail::boundedTerminalJerkSeed(velocity,old,limits,T);
    ASSERT_TRUE(bounded);
    auto end = estimation::commandAt({0,T,velocity.q,velocity.v,velocity.a,*bounded},T);
    EXPECT_LE(end.v[0],2-limits.jerk_max[0]*T*T/8+1e-12);
    estimation::CommandState position;
    position.q[0] = .994;position.v[0] = .045;
    bounded = detail::boundedTerminalJerkSeed(position,old,limits,T);
    ASSERT_TRUE(bounded);
    end = estimation::commandAt({0,T,position.q,position.v,position.a,*bounded},T);
    EXPECT_LE(end.q[0],1-limits.acceleration_max[0]*T*T/8+1e-12);
    // A nonempty endpoint intersection is required. An impossible extension
    // remains an optimization problem; do not rewrite the initial state.
    velocity.v[0] = 2;velocity.a[0] = 1;
    EXPECT_FALSE(detail::boundedTerminalJerkSeed(velocity,old,limits,T));
    estimation::CommandState rest;
    EXPECT_EQ(*detail::boundedTerminalJerkSeed(rest,old,limits,T),old);
    EXPECT_FALSE(detail::boundedTerminalJerkSeed(rest,old,limits,0));
}

TEST(HpipmPrediction, ScheduledClearanceDistinguishesSamePoseAtDifferentTimes)
{
    for (bool batch : {false, true})
    {
        MicroiMPCConfig c;
        c.mpc.qp_backend = mpc::QpBackend::kHpipm;
        c.mpc.horizon = 4;
        c.cbf = geometryConfig();
        c.cbf.prediction.segment_samples = 4;
        c.cbf.prediction.early_accept = true;
        c.cbf.prediction.environment_clearance_reduction_m = .010;
        c.collision.safe_distance_m = .030;
        c.cbf.max_rows = 200;
        c.collision.max_rows = c.collision.max_rows_per_group = 4096;
        MicroiMPC stream;
        ASSERT_TRUE(stream.configure(c));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{};
        std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
        stream.reset(q);
        ASSERT_TRUE(stream.setGoal(q));
        auto unsupported = std::make_shared<ProbeGeometryProvider>();
        EXPECT_FALSE(stream.setPredictionGeometryProvider(unsupported));
        auto provider = std::make_shared<ScheduledGeometryProvider>();
        provider->origin = q[0]; provider->batch = batch;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        auto result = stream.computeStep();
        ASSERT_TRUE(result) << result.message;
        if (batch)
        {
            ASSERT_FALSE(provider->reductions.empty());
            // Four probes in the first 16 ms share one identical-pose query;
            // the twelve later times must keep twelve different thresholds.
            EXPECT_EQ(provider->reductions.front().size(), 13u);
            const auto& values = provider->reductions.front();
            EXPECT_EQ(values.front(), 0);
            EXPECT_NEAR(*std::max_element(values.begin(), values.end()), .010, 1e-15);
            EXPECT_NEAR(values[4], .010 / 12, 1e-15); // segment 1 interior, 20 ms
        }
        provider->self_violation = true;
        const auto before = stream.estimator().commandPosition();
        result = stream.computeStep();
        EXPECT_FALSE(result); // Environment relaxation cannot hide a self collision.
        EXPECT_EQ(stream.estimator().commandPosition(), before);
    }
}

TEST(HpipmPrediction, ScheduledEnvironmentRowsAllowFarPlanButKeepImmediateCommandAtFullClearance)
{
    MicroiMPCConfig c;
    c.reference_strategy = reference::ReferenceStrategy::kMir;
    c.mir.mode = reference::MirTrackingMode::kDirect;
    c.mir.speed_scale = 1;
    c.mpc.qp_backend = mpc::QpBackend::kHpipm;
    c.mpc.horizon = 8;
    c.mpc.weight_tracking = 1e6;
    c.mpc.weight_terminal_velocity = c.mpc.weight_terminal_acceleration = 0;
    c.mpc.weight_jerk = 1e-7;
    c.cbf = geometryConfig();
    c.cbf.max_rows = 200;
    c.cbf.prediction.segment_samples = 4;
    c.cbf.prediction.early_accept = true;
    c.collision.safe_distance_m = .030;
    c.collision.max_rows = c.collision.max_rows_per_group = 4096;
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    auto goal = q; goal[0] += .02;
    double far_positions[2]{};
    for (int scheduled = 0; scheduled < 2; ++scheduled)
    {
        c.cbf.prediction.environment_clearance_reduction_m = scheduled ? .010 : 0;
        MicroiMPC stream;
        ASSERT_TRUE(stream.configure(c));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        stream.reset(q);
        ASSERT_TRUE(stream.setGoal(goal));
        auto provider = std::make_shared<ScheduledGeometryProvider>(); provider->origin = q[0];
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        stream.capturePredictionForAudit(true);
        const auto result = stream.prepareStep();
        ASSERT_TRUE(result) << result.message;
        EXPECT_EQ(stream.estimator().commandPosition(), q);
        EXPECT_LE(result.value.command_rad[0], q[0] + .0005 + c.cbf.prediction.tolerance_m);
        const auto* plan = stream.lastPredictionForAudit();
        ASSERT_NE(plan, nullptr);
        far_positions[scheduled] = plan->predicted_knots.back()[0];
        for (size_t i = 0; i < plan->predicted_knots.size(); ++i)
            EXPECT_LE(plan->predicted_knots[i][0], q[0] + .0005 + c.cbf.prediction.tolerance_m +
                c.cbf.prediction.environmentClearanceReductionAt((i+1)*c.mpc.dt, c.mpc.dt, c.mpc.horizon));
        for (const auto& request : provider->reductions)
            EXPECT_GE(*std::min_element(request.begin(), request.end()), 0);
    }
    EXPECT_LE(far_positions[0], q[0] + .0005 + c.cbf.prediction.tolerance_m);
    EXPECT_GT(far_positions[1], far_positions[0] + .0001);
}

TEST(HpipmPrediction, ProviderInstallRequiresConfiguredPredictionAndScene)
{
    MicroiMPC s;
    EXPECT_FALSE(s.setPredictionGeometryProvider(std::make_shared<ProbeGeometryProvider>()));
    EXPECT_TRUE(s.setPredictionGeometryProvider(nullptr));
}

TEST(HpipmPrediction, BacktrackingAcceptsOnlyFullyCheckedNonlinearTrialsWithoutEarlyCommit)
{
    class CurvedBarrier final : public collision::PredictionGeometryProvider
    {
       public:
        double center = 0, radius = 1;
        double value(const JointPosition& q) const
        {
            const double normalized = (q[0] - center) / radius;
            return .02 * (1 - normalized * normalized);
        }
        bool supportsClearanceQueries() const noexcept override { return true; }
        Result<double> query(collision::CollisionQuery&, const JointPosition& q, const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            cbf::CbfRow row;
            row.active = true;
            row.h = value(q);
            row.grad[0] = -.04 * (q[0] - center) / (radius * radius);
            row.pair_key = "curved_barrier";
            rows = {row};
            return Result<double>::success(row.h);
        }
        Result<double> queryClearance(collision::CollisionQuery&, const JointPosition& q,
                                      std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            return Result<double>::success(value(q));
        }
    };
    MicroiMPC open;
    setupProviderTest(open);
    auto config = open.config();
    config.mpc.horizon = 1;
    config.cbf.prediction.max_iterations = 1;
    config.cbf.prediction.early_accept = true;
    config.cbf.prediction.near_stationary_cost_tolerance = 1e-7;
    config.mpc.weight_tracking = 1e6;
    config.mpc.weight_velocity = config.mpc.weight_acceleration = 0;
    config.mpc.weight_terminal_velocity = config.mpc.weight_terminal_acceleration = 0;
    config.mpc.weight_jerk = 1e-6;
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    auto goal = q;
    goal[0] += .01;
    const auto setup = [&](MicroiMPC& stream)
    {
        ASSERT_TRUE(stream.configure(config));
        auto options = test::cellOptions();
        options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        stream.reset(q);
        ASSERT_TRUE(stream.setGoal(goal));
        stream.capturePredictionForAudit(true);
    };
    setup(open);
    auto free_provider = std::make_shared<ProbeGeometryProvider>();
    free_provider->clearance = true;
    ASSERT_TRUE(open.setPredictionGeometryProvider(free_provider, collision::PredictionGeometryValidation::kProvider));
    const auto free_step = open.prepareStep();
    ASSERT_TRUE(free_step) << free_step.message;
    const double displacement = std::abs(free_step.value.command_rad[0] - q[0]);
    ASSERT_GT(displacement, 1e-10);
    for (const auto& setting : std::vector<std::pair<int, double>>{{0, .75}, {1, .75}, {2, .05}})
    {
        MicroiMPC stream;
        config.cbf.prediction.backtracking_steps = setting.first;
        setup(stream);
        auto provider = std::make_shared<CurvedBarrier>();
        provider->center = q[0];
        provider->radius = displacement * setting.second;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        const auto result = stream.prepareStep();
        const bool should_accept = setting.first == 1;
        EXPECT_EQ(result.ok(), should_accept) << result.message;
        EXPECT_EQ(stream.estimator().commandPosition(), q);
        if (result)
        {
            EXPECT_EQ(result.value.geometry_iterations, 1);
            EXPECT_EQ(result.value.geometry_backtracks, 1);
            EXPECT_EQ(result.value.geometry_step_length, .5);
            EXPECT_FALSE(result.value.solver_converged);
            ASSERT_NE(stream.lastPredictionForAudit(), nullptr);
            for (const auto& position : stream.lastPredictionForAudit()->predicted_knots)
                EXPECT_GE(provider->value(position), -config.cbf.prediction.tolerance_m);
            ASSERT_TRUE(stream.commitStep(result.value));
            EXPECT_EQ(stream.estimator().commandPosition(), result.value.command_rad);
        }
        else
            EXPECT_FALSE(stream.commitStep(ControlStepResult{}));
    }
    config.cbf.prediction.backtracking_steps = 0;
    config.cbf.prediction.reuse_feasible_seed = true;
    MicroiMPC stream;
    setup(stream);
    auto provider = std::make_shared<CurvedBarrier>();
    provider->center = q[0]; provider->radius = displacement * .75;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    const auto reused = stream.prepareStep();
    ASSERT_TRUE(reused) << reused.message;
    EXPECT_TRUE(reused.value.reused_feasible_seed);
    EXPECT_FALSE(reused.value.solver_converged);
    EXPECT_EQ(reused.value.command_rad, q);
    ASSERT_TRUE(stream.commitStep(reused.value));
    provider->center += 2 * provider->radius;
    EXPECT_FALSE(stream.prepareStep()); // A now-unsafe seed cannot bypass fresh geometry.
    EXPECT_EQ(stream.estimator().commandPosition(), q);
}

TEST(HpipmPrediction, TerminalRestKeepsFullHorizonAndShiftedTailAnalytic)
{
    auto c = mpc::MpcConfig{};
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1; c.max_solver_iterations = 50;
    auto b = geometryConfig();
    EXPECT_FALSE(b.prediction.terminal_rest);
    b.prediction.terminal_rest = true;
    auto invalid = c; invalid.horizon = 2;
    EXPECT_FALSE(mpc::HpipmSolver::validate(invalid, b));
    invalid = c; invalid.hpipm_condensed_horizon = 3;
    EXPECT_FALSE(mpc::HpipmSolver::validate(invalid, b));
    const auto limits = oneAxis();
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, v{}, a{}, goal{};
    q[0] = .01; v[0] = .1; a[0] = .2; goal[0] = .03;
    estimator.reset(q); estimator.setCommandState(q, v, a);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
    mpc::MPCSolver solver(c, limits, b);
    const auto initial = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(initial);
    EXPECT_GT(initial.value.max_box_violation, 0);
    std::vector<mpc::GeometryKnot> geometry(c.horizon * b.prediction.segment_samples);
    for (int k = 0; k < c.horizon; ++k) geometry[k].anchor = initial.value.predicted_knots[k];
    const auto solved = solver.computePrediction(estimator, reference, 0, geometry, 1);
    ASSERT_TRUE(solved) << solved.message;
    ASSERT_EQ(solved.value.predicted_knots.size(), static_cast<size_t>(c.horizon));
    EXPECT_NEAR(solved.value.predicted_velocities.back()[0], 0, 1e-7);
    EXPECT_NEAR(solved.value.predicted_accelerations.back()[0], 0, 1e-7);
    estimator.setCommandState(solved.value.predicted_knots[0], solved.value.predicted_velocities[0],
                              solved.value.predicted_accelerations[0]);
    const auto shifted = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(shifted);
    EXPECT_LE(shifted.value.max_box_violation, 1e-12);
    EXPECT_EQ(shifted.value.predicted_jerks.back()[0], 0);
    EXPECT_NEAR(shifted.value.predicted_velocities.back()[0], 0, 1e-7);
    EXPECT_NEAR(shifted.value.predicted_accelerations.back()[0], 0, 1e-7);
}

TEST(HpipmPrediction, FeasibleSeedReuseRequiresFreshGeometryAndAnalyticBounds)
{
    MicroiMPC probe;
    setupProviderTest(probe);
    auto config = probe.config();
    EXPECT_FALSE(config.cbf.prediction.reuse_feasible_seed);
    config.cbf.prediction.reuse_feasible_seed = true;
    EXPECT_FALSE(mpc::HpipmSolver::validate(config.mpc, config.cbf));
    config.cbf.prediction.max_iterations = 1;
    config.mpc.max_solver_iterations = 1;
    ASSERT_TRUE(mpc::HpipmSolver::validate(config.mpc, config.cbf));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    auto goal = q; goal[0] += .1;
    const auto setup = [&](MicroiMPC& stream) {
        ASSERT_TRUE(stream.configure(config));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        stream.reset(q); ASSERT_TRUE(stream.setGoal(goal));
    };
    MicroiMPC stream;
    setup(stream);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    const auto step = stream.prepareStep();
    ASSERT_TRUE(step) << step.message;
    EXPECT_TRUE(step.value.reused_feasible_seed);
    EXPECT_FALSE(step.value.solver_converged);
    EXPECT_EQ(step.value.command_rad, q);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    ASSERT_TRUE(stream.commitStep(step.value));
    provider->query_unavailable = true;
    EXPECT_FALSE(stream.prepareStep());
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    MicroiMPC unsafe;
    setup(unsafe);
    provider = std::make_shared<ProbeGeometryProvider>();
    ASSERT_TRUE(unsafe.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    JointPosition velocity{}, acceleration{};
    velocity[0] = unsafe.model().jointLimit().velocity_max[0];
    acceleration[0] = unsafe.model().jointLimit().acceleration_max[0];
    unsafe.estimator().setCommandState(q, velocity, acceleration);
    const auto before_velocity = unsafe.estimator().commandVelocity();
    const auto before_acceleration = unsafe.estimator().commandAcceleration();
    EXPECT_FALSE(unsafe.prepareStep());
    EXPECT_EQ(unsafe.estimator().commandPosition(), q);
    EXPECT_EQ(unsafe.estimator().commandVelocity(), before_velocity);
    EXPECT_EQ(unsafe.estimator().commandAcceleration(), before_acceleration);
}

TEST(HpipmPrediction, CappedPrimalAcceptanceKeepsPhysicalGatesAndReportsNonconvergence)
{
    auto c = mpc::MpcConfig{};
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1;
    auto b = geometryConfig();
    EXPECT_FALSE(b.prediction.accept_primal_feasible_qp);
    const auto limits = oneAxis();
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, goal{}; goal[0] = .1;
    estimator.reset(q);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
    bool accepted_capped = false;
    for (int cap = 1; cap <= 20; ++cap)
    {
        c.max_solver_iterations = cap;
        b.prediction.accept_primal_feasible_qp = true;
        mpc::MPCSolver solver(c, limits, b);
        const auto initial = solver.initialPrediction(estimator, reference, 0);
        ASSERT_TRUE(initial);
        std::vector<mpc::GeometryKnot> geometry(c.horizon * b.prediction.segment_samples);
        for (int k = 0; k < c.horizon; ++k) geometry[k].anchor = initial.value.predicted_knots[k];
        for (auto& knot : geometry) knot.rows.push_back(wall(.02, knot.anchor[0]));
        const auto result = solver.computePrediction(estimator, reference, 0, geometry, 1);
        if (!result || result.value.solver_converged) continue;
        accepted_capped = true;
        EXPECT_TRUE(result.value.solver_success);
        EXPECT_NE(result.value.solver_status, 0);
        EXPECT_LE(result.value.max_box_violation, 1e-12);
        EXPECT_TRUE(std::isfinite(result.value.objective_value));
        for (const auto& position : result.value.predicted_knots) EXPECT_LE(position[0], .02 + 1e-9);
        EXPECT_EQ(estimator.commandPosition(), q);
        b.prediction.accept_primal_feasible_qp = false;
        mpc::MPCSolver strict(c, limits, b);
        EXPECT_FALSE(strict.computePrediction(estimator, reference, 0, geometry, 1));
        break;
    }
    EXPECT_TRUE(accepted_capped);
}

TEST(HpipmPrediction, CappedRecoveryChecksProjectedTrajectoryInsteadOfInteriorSlack)
{
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1; c.max_solver_iterations = 1;
    auto b = geometryConfig();
    b.prediction.accept_primal_feasible_qp = true;
    mpc::HpipmSolver solver(c, oneAxis(), b);
    std::vector<JointPosition> seed(c.horizon);
    for (auto& input : seed) input[0] = 1.1; // Deliberately infeasible numerical warm start.
    ASSERT_TRUE(solver.setReplaySeed(seed));
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, goal{}; goal[0] = .1;
    estimator.reset(q);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
    std::vector<mpc::GeometryKnot> geometry(c.horizon*b.prediction.segment_samples);
    for (auto& knot : geometry) knot.rows.push_back(wall(1, 0));
    const auto result = solver.solve(estimator, reference, 0, geometry, 1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_FALSE(result.value.solver_converged);
    EXPECT_GT(result.value.solver_primal_residual, 1e-9);
    EXPECT_LE(result.value.max_box_violation, 1e-12);
    for (const auto& input : result.value.predicted_jerks) EXPECT_LE(std::abs(input[0]), 2);
    for (const auto& position : result.value.predicted_knots) EXPECT_LE(position[0], 1 + 1e-9);
    b.prediction.accept_primal_feasible_qp = false;
    mpc::HpipmSolver strict(c, oneAxis(), b);
    ASSERT_TRUE(strict.setReplaySeed(seed));
    EXPECT_FALSE(strict.solve(estimator, reference, 0, geometry, 1));
    b.prediction.accept_primal_feasible_qp = true;
    for (bool tight_acceleration : {false, true})
    {
        auto limits = oneAxis();
        if (tight_acceleration) limits.acceleration_max[0] = .01;
        mpc::HpipmSolver constrained(c, limits, b);
        ASSERT_TRUE(constrained.setReplaySeed(seed));
        auto rows = geometry;
        for (auto& knot : rows) knot.rows = {wall(.001, 0)};
        const auto checked = constrained.solve(estimator, reference, 0, rows, 1);
        if (!checked) continue;
        JointPosition previous_q{}, previous_v{}, previous_a{};
        for (int k = 0; k < c.horizon; ++k)
        {
            const double tau = c.dt/2;
            const double midpoint = previous_q[0] + tau*previous_v[0] + tau*tau*previous_a[0]/2 +
                tau*tau*tau*checked.value.predicted_jerks[k][0]/6;
            EXPECT_LE(midpoint, .001+1e-9);
            EXPECT_LE(checked.value.predicted_knots[k][0], .001+1e-9);
            EXPECT_LE(std::abs(checked.value.predicted_accelerations[k][0]), limits.acceleration_max[0]+1e-9);
            previous_q = checked.value.predicted_knots[k];
            previous_v = checked.value.predicted_velocities[k];
            previous_a = checked.value.predicted_accelerations[k];
        }
    }
}

TEST(HpipmPrediction, CappedRecoveryScansFullAffineRowsWithoutScreening)
{
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1;
    auto b = geometryConfig();
    b.prediction.accept_primal_feasible_qp = true;
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, goal{}; goal[0] = .1;
    estimator.reset(q);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
    for (bool compact : {false, true})
        for (double bound : {.0001, .001, .01, .02})
            for (int cap : {1, 2, 4, 8, 12, 16})
            {
                SCOPED_TRACE(::testing::Message() << compact << "/" << bound << "/" << cap);
                c.max_solver_iterations = cap;
                b.prediction.compact_qp = compact;
                mpc::HpipmSolver solver(c, oneAxis(), b);
                std::vector<JointPosition> seed(c.horizon);
                for (auto& input : seed) input[0] = 1.1;
                ASSERT_TRUE(solver.setReplaySeed(seed));
                std::vector<mpc::GeometryKnot> geometry(c.horizon*b.prediction.segment_samples);
                for (auto& knot : geometry) knot.rows = {wall(bound, 0)};
                const auto result = solver.solve(estimator, reference, 0, geometry, 1);
                if (!result || result.value.solver_converged) continue;
                // The QP's normalized threshold is stricter than the later
                // nonlinear model tolerance. Every original affine row must
                // pass even when constraint generation and compaction are off.
                const double length = b.barrier_length_scale_m > 0 ? b.barrier_length_scale_m : 1;
                EXPECT_GE(result.value.min_predicted_h, -1e-9*length-1e-14);
            }
}

TEST(HpipmPrediction, BoundedPrimalPolishPreservesAllAffineAndAnalyticBounds)
{
    mpc::MpcConfig c;
    EXPECT_EQ(c.hpipm_primal_polish_iterations, 0);
    EXPECT_FALSE(c.hpipm_column_repair_scan);
    EXPECT_FALSE(c.hpipm_capped_hessian_repair);
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.dt = .1; c.max_solver_iterations = 1;
    auto b = geometryConfig();
    c.hpipm_primal_polish_iterations = 32;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));
    b.prediction.accept_primal_feasible_qp = true;
    ASSERT_TRUE(mpc::HpipmSolver::validate(c,b));
    for (int invalid : {-1,257})
    {
        auto bad = c; bad.hpipm_primal_polish_iterations = invalid;
        EXPECT_FALSE(mpc::HpipmSolver::validate(bad,b));
    }
    bool corrected_and_accepted[2][2]{};
    for (int horizon : {1,3})
        for (bool state_limit : {false,true})
        for (bool column_scan : {false,true})
        for (bool metric : {false,true})
        {
            SCOPED_TRACE(::testing::Message() << horizon << "/" << state_limit << "/" << column_scan << "/" << metric);
            c.horizon = horizon;
            c.hpipm_column_repair_scan = column_scan;
            c.hpipm_capped_hessian_repair = metric;
            auto limits = oneAxis();
            if (state_limit) limits.acceleration_max[0] = .001;
            estimation::StateEstimator estimator(c.dt);
            JointPosition q{}, goal{}; goal[0] = .1;
            estimator.reset(q);
            reference::ReferenceBuffer reference; reference.setSetpoint(goal,1);
            std::vector<mpc::GeometryKnot> geometry(horizon*b.prediction.segment_samples);
            for (auto& knot : geometry) knot.rows = {wall(.00001,0)};
            std::vector<JointPosition> seed(horizon);
            for (auto& input : seed) input[0] = 1.1;
            mpc::HpipmSolver solver(c,limits,b);
            ASSERT_TRUE(solver.setReplaySeed(seed));
            const auto before = mpc::hpipmDiagnostics();
            const auto result = solver.solve(estimator,reference,0,geometry,1);
            const auto after = mpc::hpipmDiagnostics();
            EXPECT_LE(after.primal_polish_projections-before.primal_polish_projections, 32u);
            if (!metric) EXPECT_EQ(after.primal_polish_metric_projections,before.primal_polish_metric_projections);
            if (!result) continue;
            corrected_and_accepted[column_scan][metric] |= metric
                ? after.primal_polish_metric_projections > before.primal_polish_metric_projections
                : after.primal_polish_projections > before.primal_polish_projections;
            EXPECT_FALSE(result.value.solver_converged);
            EXPECT_GE(result.value.min_predicted_h, -1e-9*b.barrier_length_scale_m-1e-14);
            JointPosition v{},a{};
            for (int k = 0; k < horizon; ++k)
            {
                const auto& jerk = result.value.predicted_jerks[k];
                EXPECT_TRUE(safety::checkCubicSegment(limits,q,v,a,jerk,c.dt).valid);
                EXPECT_NEAR(result.value.predicted_knots[k][0], q[0]+v[0]*c.dt+a[0]*c.dt*c.dt/2+
                            jerk[0]*c.dt*c.dt*c.dt/6, 1e-14);
                q = result.value.predicted_knots[k];
                v = result.value.predicted_velocities[k];
                a = result.value.predicted_accelerations[k];
            }
            EXPECT_EQ(estimator.commandPosition(), JointPosition{});
        }
    for (const auto& scans : corrected_and_accepted)
        for (bool accepted : scans) EXPECT_TRUE(accepted);
    // Each plane is reachable on its own, but their intersection is empty.
    // Finishing a bounded projection search must not authorize its last point.
    c.horizon = 1;
    b.max_rows = 2;
    estimation::StateEstimator rejected_estimator(c.dt);
    JointPosition zero{}, goal{}; goal[0] = .1;
    rejected_estimator.reset(zero);
    reference::ReferenceBuffer rejected_reference; rejected_reference.setSetpoint(goal,1);
    auto lower_wall = wall(-.00002,0);
    lower_wall.grad[0] = 1; lower_wall.pair_key = "opposite_wall";
    std::vector<mpc::GeometryKnot> contradictory(b.prediction.segment_samples);
    for (auto& knot : contradictory) knot.rows = {wall(-.00002,0),lower_wall};
    mpc::HpipmSolver rejected(c,oneAxis(),b);
    std::vector<JointPosition> rejected_seed(1); rejected_seed[0][0] = 1.1;
    ASSERT_TRUE(rejected.setReplaySeed(rejected_seed));
    const auto before = mpc::hpipmDiagnostics();
    EXPECT_FALSE(rejected.solve(rejected_estimator,rejected_reference,0,contradictory,1));
    const auto after = mpc::hpipmDiagnostics();
    EXPECT_GT(after.primal_polish_projections-before.primal_polish_projections,0u);
    EXPECT_LE(after.primal_polish_projections-before.primal_polish_projections,32u);
    EXPECT_EQ(rejected_estimator.commandPosition(),zero);
}

TEST(HpipmPrediction, ColumnRepairPreservesMixedInteriorRowsAcrossContactRemoval)
{
    auto limits=oneAxis();limits.dof=2;
    limits.position_min[1]=-10;limits.position_max[1]=10;
    limits.velocity_max[1]=limits.acceleration_max[1]=10;limits.jerk_max[1]=2;
    auto cbf=geometryConfig();cbf.max_rows=7;cbf.prediction.segment_samples=4;
    cbf.prediction.compact_qp=cbf.prediction.accept_primal_feasible_qp=true;
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    config.horizon=3;config.dt=.1;config.weight_tracking=1000;config.weight_jerk=1e-4;
    config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
    config.solver_eps_abs=config.solver_eps_rel=1e-9;config.max_solver_iterations=80;
    config.hpipm_constraint_generation=true;config.hpipm_constraint_margin_m=0;
    config.hpipm_primal_polish_iterations=32;
    estimation::StateEstimator estimator(config.dt);JointPosition q{},v{},a{},goal{};
    q[0]=.03;q[1]=-.02;v[0]=.005;v[1]=-.003;
    estimator.setCommandState(q,v,a);goal=q;goal[0]+=.1;goal[1]-=.1;
    reference::ReferenceBuffer reference;reference.setSetpoint(goal,config.horizon);
    mpc::HpipmSolver scalar(config,limits,cbf);
    config.hpipm_column_repair_scan=true;
    mpc::HpipmSolver columns(config,limits,cbf);
    const double normals[6][2]={{1,0},{0,-1},{.5,-.25},{-1,0},{0,1},{-.5,.25}};
    for(int phase=0;phase<3;++phase)
    {
        SCOPED_TRACE(phase);
        std::vector<mpc::GeometryKnot> geometry(config.horizon*cbf.prediction.segment_samples);
        for(size_t sample=0;sample<geometry.size();++sample)
        {
            auto& knot=geometry[sample];knot.anchor=q;
            // Each probe occupies seven capacity slots but only 4..6 rows;
            // the second solve removes contacts, exposing stale-buffer bugs.
            const int count=phase==1 ? static_cast<int>(sample%2) : 4+sample%3;
            for(int i=0;i<count;++i)
            {
                cbf::CbfRow row;row.h=.002;row.active=true;
                row.grad[0]=-normals[i][0];row.grad[1]=-normals[i][1];
                row.pair_key="span_"+std::to_string(sample)+"_"+std::to_string(i);
                knot.rows.push_back(row);
            }
        }
        const auto expected=scalar.solve(estimator,reference,0,geometry,.1);
        const auto actual=columns.solve(estimator,reference,0,geometry,.1);
        ASSERT_TRUE(expected)<<expected.message;
        ASSERT_TRUE(actual)<<actual.message;
        EXPECT_EQ(actual.value.solver_status,expected.value.solver_status);
        EXPECT_EQ(actual.value.solver_iterations,expected.value.solver_iterations);
        auto state_q=q,state_v=v,state_a=a;
        for(int k=0;k<config.horizon;++k)
        {
            EXPECT_LE(jointMaxAbsDiff(actual.value.predicted_jerks[k],expected.value.predicted_jerks[k]),1e-11);
            EXPECT_TRUE(safety::checkCubicSegment(limits,state_q,state_v,state_a,
                                                 actual.value.predicted_jerks[k],config.dt).valid);
            for(int probe=1;probe<=cbf.prediction.segment_samples;++probe)
            {
                const int sample=probe==cbf.prediction.segment_samples ? k :
                    config.horizon+k*(cbf.prediction.segment_samples-1)+probe-1;
                const double t=config.dt*probe/cbf.prediction.segment_samples;
                auto sample_q=state_q;
                for(int j=0;j<2;++j)
                    sample_q[j]+=state_v[j]*t+state_a[j]*t*t/2+actual.value.predicted_jerks[k][j]*t*t*t/6;
                for(const auto& row:geometry[sample].rows)
                {
                    double h=row.h;
                    for(int j=0;j<2;++j)h+=row.grad[j]*(sample_q[j]-geometry[sample].anchor[j]);
                    EXPECT_GE(h,-cbf.prediction.tolerance_m);
                }
            }
            state_q=actual.value.predicted_knots[k];state_v=actual.value.predicted_velocities[k];
            state_a=actual.value.predicted_accelerations[k];
        }
        EXPECT_EQ(estimator.commandPosition(),q);
    }
}

TEST(HpipmPrediction, PrimalCheckpointStopsOnlyAfterFullFeasibilityAndBypassesColdSolve)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    auto limits=oneAxis();auto cbf=geometryConfig();
    cbf.prediction.accept_primal_feasible_qp=cbf.prediction.compact_qp=true;
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    config.horizon=12;config.dt=.1;config.weight_tracking=1000;config.weight_jerk=1e-4;
    config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
    config.hpipm_mu0=.1;config.hpipm_split_step=1;config.hpipm_speed_mode=true;
    config.max_solver_iterations=80;config.solver_eps_abs=1e-6;
    estimation::StateEstimator estimator(config.dt);estimator.reset({});
    reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.0001;
    reference.setSetpoint(goal,config.horizon);
    std::vector<mpc::GeometryKnot> geometry(config.horizon*cbf.prediction.segment_samples);
    for(auto& sample:geometry)sample.rows={wall(.002,0)};
    mpc::HpipmSolver strict(config,limits,cbf);
    const auto optimum=strict.solve(estimator,reference,0,geometry,1);
    ASSERT_TRUE(optimum)<<optimum.message;
    ASSERT_TRUE(optimum.value.solver_converged);
    config.hpipm_primal_check_after=1;
    mpc::HpipmSolver early(config,limits,cbf);
    const auto before=mpc::hpipmDiagnostics();
    const auto proposal=early.solve(estimator,reference,0,geometry,1);
    ASSERT_TRUE(proposal)<<proposal.message;
    EXPECT_GT(mpc::hpipmDiagnostics().primal_early_stops,before.primal_early_stops);
    EXPECT_EQ(proposal.value.solver_status,1);
    EXPECT_FALSE(proposal.value.solver_converged);
    EXPECT_LT(proposal.value.solver_iterations,optimum.value.solver_iterations);
    EXPECT_GE(proposal.value.min_predicted_h,-1e-9*cbf.barrier_length_scale_m-1e-14);
    JointPosition q{},v{},a{};
    for(int k=0;k<config.horizon;++k)
    {
        EXPECT_TRUE(safety::checkCubicSegment(limits,q,v,a,proposal.value.predicted_jerks[k],config.dt).valid);
        q=proposal.value.predicted_knots[k];v=proposal.value.predicted_velocities[k];
        a=proposal.value.predicted_accelerations[k];
    }
    const auto cold_before=mpc::hpipmDiagnostics();
    const auto cold=early.solve(estimator,reference,0,geometry,1,true);
    ASSERT_TRUE(cold)<<cold.message;
    EXPECT_TRUE(cold.value.solver_converged);
    EXPECT_EQ(mpc::hpipmDiagnostics().primal_checks,cold_before.primal_checks);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, PrimalCheckpointRequiresRecoveryAndRejectsContradictoryRows)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    auto cbf=geometryConfig();
    EXPECT_EQ(config.hpipm_primal_check_after,0);
    config.hpipm_primal_check_after=1;
    EXPECT_FALSE(mpc::HpipmSolver::validate(config,cbf));
    cbf.prediction.accept_primal_feasible_qp=true;
    ASSERT_TRUE(mpc::HpipmSolver::validate(config,cbf));
    for(int bad:{-1,config.max_solver_iterations,config.max_solver_iterations+1})
    {
        auto invalid=config;invalid.hpipm_primal_check_after=bad;
        EXPECT_FALSE(mpc::HpipmSolver::validate(invalid,cbf));
    }
    auto condensed=config;condensed.horizon=8;condensed.hpipm_condensed_horizon=4;
    EXPECT_FALSE(mpc::HpipmSolver::validate(condensed,cbf));
    config.horizon=1;config.dt=.1;config.max_solver_iterations=2;
    config.hpipm_primal_polish_iterations=32;config.hpipm_column_repair_scan=true;
    cbf.max_rows=5;cbf.prediction.segment_samples=4;
    auto opposite=wall(-.0000001,0);opposite.grad[0]=1;opposite.pair_key="opposite";
    std::vector<mpc::GeometryKnot> geometry(cbf.prediction.segment_samples);
    for(auto& sample:geometry) sample.rows={wall(-.0000001,0),opposite};
    estimation::StateEstimator estimator(config.dt);estimator.reset({});
    reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.1;
    reference.setSetpoint(goal,1);mpc::HpipmSolver solver(config,oneAxis(),cbf);
    const auto before=mpc::hpipmDiagnostics();
    EXPECT_FALSE(solver.solve(estimator,reference,0,geometry,1));
    const auto after=mpc::hpipmDiagnostics();
    EXPECT_GT(after.primal_continuations,before.primal_continuations);
    EXPECT_EQ(after.primal_early_stops,before.primal_early_stops);
    EXPECT_LE(after.ipm_iterations-before.ipm_iterations,2u);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, PrimalCheckpointContinuesTheSameQpWithoutIncreasingItsIterationCap)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    auto limits=oneAxis();limits.acceleration_max[0]=.001;
    auto cbf=geometryConfig();cbf.prediction.accept_primal_feasible_qp=true;
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    config.horizon=3;config.dt=.1;config.max_solver_iterations=40;
    config.weight_tracking=1000;config.weight_jerk=1e-4;
    config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
    estimation::StateEstimator estimator(config.dt);estimator.reset({});
    reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.1;
    reference.setSetpoint(goal,config.horizon);
    std::vector<mpc::GeometryKnot> geometry(config.horizon*cbf.prediction.segment_samples);
    for(auto& sample:geometry)sample.rows={wall(.002,0)};
    std::vector<JointPosition> seed(config.horizon);for(auto& input:seed)input[0]=1.1;
    mpc::HpipmSolver strict(config,limits,cbf);ASSERT_TRUE(strict.setReplaySeed(seed));
    const auto expected=strict.solve(estimator,reference,0,geometry,1);
    ASSERT_TRUE(expected)<<expected.message;
    config.hpipm_primal_check_after=1;mpc::HpipmSolver checkpoint(config,limits,cbf);
    ASSERT_TRUE(checkpoint.setReplaySeed(seed));
    const auto before=mpc::hpipmDiagnostics();
    const auto actual=checkpoint.solve(estimator,reference,0,geometry,1);
    const auto after=mpc::hpipmDiagnostics();
    ASSERT_TRUE(actual)<<actual.message;
    EXPECT_EQ(after.primal_continuations-before.primal_continuations,1u);
    EXPECT_LE(after.ipm_iterations-before.ipm_iterations,40u);
    EXPECT_EQ(actual.value.solver_iterations,static_cast<int>(after.ipm_iterations-before.ipm_iterations));
    JointPosition q{},v{},a{};
    for(int k=0;k<config.horizon;++k)
    {
        EXPECT_LE(jointMaxAbsDiff(actual.value.predicted_jerks[k],expected.value.predicted_jerks[k]),1e-7);
        EXPECT_TRUE(safety::checkCubicSegment(limits,q,v,a,actual.value.predicted_jerks[k],config.dt).valid);
        q=actual.value.predicted_knots[k];v=actual.value.predicted_velocities[k];a=actual.value.predicted_accelerations[k];
    }
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, PrimalCheckpointContinuesWhenFeasibleBarrierStepWorsensTracking)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    auto limits=oneAxis();auto cbf=geometryConfig();
    cbf.prediction.accept_primal_feasible_qp=true;
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    config.horizon=3;config.dt=.1;config.max_solver_iterations=40;
    config.weight_tracking=1000;config.weight_jerk=1e-4;
    config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
    config.hpipm_primal_check_after=1;config.hpipm_mu0=.1;config.hpipm_split_step=1;
    estimation::StateEstimator estimator(config.dt);estimator.reset({});
    reference::ReferenceBuffer reference;reference.setSetpoint({},config.horizon);
    std::vector<mpc::GeometryKnot> geometry(config.horizon*cbf.prediction.segment_samples);
    for(auto& sample:geometry)sample.rows={wall(.002,0)};
    mpc::HpipmSolver solver(config,limits,cbf);
    const auto before=mpc::hpipmDiagnostics();
    const auto result=solver.solve(estimator,reference,0,geometry,1);
    const auto after=mpc::hpipmDiagnostics();
    ASSERT_TRUE(result)<<result.message;
    EXPECT_EQ(after.primal_descent_rejections-before.primal_descent_rejections,1u);
    EXPECT_EQ(after.primal_continuations-before.primal_continuations,1u);
    EXPECT_EQ(after.primal_early_stops,before.primal_early_stops);
    EXPECT_TRUE(result.value.solver_converged);
    EXPECT_LT(std::abs(result.value.predicted_knots[0][0]),1e-7);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, PrimalContinuationPreservesPositiveInteriorBelowStartupFloors)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    auto limits=oneAxis();auto cbf=geometryConfig();cbf.prediction.accept_primal_feasible_qp=true;
    mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
    config.horizon=3;config.dt=.1;config.max_solver_iterations=80;
    config.weight_tracking=1000;config.weight_jerk=1e-4;
    config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
    config.solver_eps_abs=config.solver_eps_rel=1e-13;
    config.hpipm_mu0=.1;config.hpipm_split_step=1;config.hpipm_speed_mode=true;
    estimation::StateEstimator estimator(config.dt);estimator.reset({});
    reference::ReferenceBuffer reference;reference.setSetpoint({},config.horizon);
    std::vector<mpc::GeometryKnot> geometry(config.horizon*cbf.prediction.segment_samples);
    for(auto& sample:geometry)sample.rows={wall(.002,0)};
    mpc::HpipmSolver full(config,limits,cbf);
    const auto expected=full.solve(estimator,reference,0,geometry,1);
    ASSERT_TRUE(expected)<<expected.message;
    config.hpipm_primal_check_after=1;mpc::HpipmSolver continued(config,limits,cbf);
    const auto before=mpc::hpipmDiagnostics();
    const auto actual=continued.solve(estimator,reference,0,geometry,1);
    const auto after=mpc::hpipmDiagnostics();
    ASSERT_TRUE(actual)<<actual.message;
    EXPECT_GT(after.primal_preserved_small_interior,before.primal_preserved_small_interior);
    EXPECT_EQ(after.primal_continuations-before.primal_continuations,1u);
    EXPECT_EQ(actual.value.solver_iterations,expected.value.solver_iterations);
    EXPECT_EQ(actual.value.solver_converged,expected.value.solver_converged);
    for(int k=0;k<config.horizon;++k)
        EXPECT_LE(jointMaxAbsDiff(actual.value.predicted_jerks[k],expected.value.predicted_jerks[k]),1e-12);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, RepeatedCheckpointsShareOneNativeBudgetAndPreservePhysicalGates)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    auto limits=oneAxis();auto b=geometryConfig();b.prediction.accept_primal_feasible_qp=true;
    mpc::MpcConfig c;c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=1;c.dt=.2;
    c.max_solver_iterations=40;c.hpipm_primal_check_after=1;c.hpipm_primal_check_interval=1;
    c.hpipm_mu0=.1;c.hpipm_split_step=1;c.weight_tracking=1000;c.weight_jerk=1e-4;
    c.solver_eps_abs=c.solver_eps_rel=1e-13;
    c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
    estimation::StateEstimator estimator(c.dt);estimator.reset({});
    reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.001;reference.setSetpoint(goal,c.horizon);
    std::vector<mpc::GeometryKnot> geometry(c.horizon*b.prediction.segment_samples);
    for(auto& sample:geometry)sample.rows={wall(.0002,0)};
    mpc::HpipmSolver solver(c,limits,b);
    std::vector<JointPosition> seed(1);seed[0][0]=6*.0002/(limits.jerk_max[0]*std::pow(c.dt,3));
    ASSERT_TRUE(solver.setReplaySeed(seed));
    const auto before=mpc::hpipmDiagnostics();
    const auto result=solver.solve(estimator,reference,0,geometry,1);
    const auto after=mpc::hpipmDiagnostics();ASSERT_TRUE(result)<<result.message;
    SCOPED_TRACE("iterations="+std::to_string(result.value.solver_iterations)+
        " calls="+std::to_string(after.ipm_calls-before.ipm_calls));
    EXPECT_GT(after.primal_checks-before.primal_checks,1u);
    EXPECT_GT(after.primal_continuations-before.primal_continuations,1u);
    EXPECT_LE(after.ipm_iterations-before.ipm_iterations,static_cast<std::uint64_t>(c.max_solver_iterations));
    EXPECT_EQ(after.calls-before.calls,1u);EXPECT_TRUE(result.value.solver_converged);
    EXPECT_NEAR(result.value.predicted_knots[0][0],.0002,1e-8);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
    const auto cold_before=mpc::hpipmDiagnostics();
    ASSERT_TRUE(solver.solve(estimator,reference,0,geometry,1,true));
    EXPECT_EQ(mpc::hpipmDiagnostics().primal_checks,cold_before.primal_checks);
}

TEST(HpipmPrediction, RiccatiHintsAndMetricRetainFullHardWorkingSetAcceptance)
{
    for(bool track:{false,true})for(bool hint:{false,true})
    {
        JointPosition dense{};
        for(bool structured:{false,true})
        {
            auto limits=oneAxis();limits.dof=2;limits.position_min[1]=-10;limits.position_max[1]=10;
            limits.velocity_max[1]=limits.acceleration_max[1]=10;limits.jerk_max[1]=20;
            mpc::MpcConfig c;c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=1;c.dt=.1;c.max_solver_iterations=80;
            c.weight_tracking=1000;c.weight_velocity=c.weight_acceleration=c.weight_jerk=0;
            c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
            c.weight_track_velocity=c.weight_track_acceleration=c.weight_track_jerk=0;
            c.hpipm_constraint_generation=true;c.hpipm_constraint_margin_m=0;c.hpipm_lqr_row_hint=hint;
            c.hpipm_riccati_metric=structured;c.hpipm_primal_polish_iterations=1;
            c.reference_mode=track ? mpc::ReferenceMode::kPSF : mpc::ReferenceMode::kRegulate;
            c.solver_eps_abs=c.solver_eps_rel=1e-8;
            auto b=geometryConfig();b.prediction.segment_samples=1;b.prediction.compact_qp=true;
            b.prediction.accept_primal_feasible_qp=true;
            estimation::StateEstimator estimator(c.dt);estimator.reset({});
            reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=.0001;goal[1]=.0002;
            if(track){reference::NominalState state;state.position=goal;reference.setStateReference({state});}
            else reference.setSetpoint(goal,1);
            auto row=wall(.00015,0);row.grad[1]=-1;
            std::vector<mpc::GeometryKnot> geometry(1);geometry[0].rows={row};
            mpc::HpipmSolver solver(c,limits,b);const auto before=mpc::hpipmDiagnostics();
            const auto result=solver.solve(estimator,reference,0,geometry,.1);
            const auto after=mpc::hpipmDiagnostics();ASSERT_TRUE(result)<<result.message;
            EXPECT_GE(result.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
            EXPECT_EQ(estimator.commandPosition(),JointPosition{});
            if(!structured)dense=result.value.predicted_knots.front();
            else
            {
                EXPECT_LE(jointMaxAbsDiff(dense,result.value.predicted_knots.front()),1e-8);
                if(hint)EXPECT_GT(after.riccati_hint_solves,before.riccati_hint_solves);
                else EXPECT_GT(after.riccati_metric_directions,before.riccati_metric_directions);
            }
        }
    }
}

TEST(HpipmPrediction, SeedRepairChecksTheFullProblemRollsBackAndBypassesColdRestoration)
{
    if(!mpc::hpipmSupportsHotStart())GTEST_SKIP()<<"modern HPIPM required";
    auto limits=oneAxis();auto b=geometryConfig();b.max_rows=2;b.prediction.segment_samples=1;
    b.prediction.accept_primal_feasible_qp=b.prediction.compact_qp=true;
    mpc::MpcConfig c;c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=1;c.dt=.2;
    c.max_solver_iterations=80;c.hpipm_primal_check_after=1;c.hpipm_primal_check_interval=2;
    c.hpipm_seed_repair_iterations=8;c.hpipm_primal_polish_iterations=32;c.hpipm_riccati_metric=true;
    c.weight_tracking=1000;c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
    estimation::StateEstimator estimator(c.dt);estimator.reset({});
    reference::ReferenceBuffer reference;reference.setSetpoint({},1);
    std::vector<mpc::GeometryKnot> geometry(1);auto lower=wall(-.0001,0);lower.grad[0]=1;
    lower.pair_key="seed_lower";geometry[0].rows={lower};
    mpc::HpipmSolver solver(c,limits,b);const auto before=mpc::hpipmDiagnostics();
    const auto result=solver.solve(estimator,reference,0,geometry,1);
    const auto after=mpc::hpipmDiagnostics();ASSERT_TRUE(result)<<result.message;
    EXPECT_EQ(after.seed_repair_attempts-before.seed_repair_attempts,1u);
    EXPECT_EQ(after.seed_repair_successes-before.seed_repair_successes,1u);
    EXPECT_GT(after.riccati_metric_directions,before.riccati_metric_directions);
    EXPECT_LE(after.seed_repair_projections-before.seed_repair_projections,8u);
    EXPECT_GE(result.value.predicted_knots[0][0],.0001-1e-9);
    EXPECT_TRUE(safety::checkCubicSegment(limits,{},{},{},result.value.next_jerk,c.dt).valid);
    const auto cold_before=mpc::hpipmDiagnostics();
    ASSERT_TRUE(solver.solve(estimator,reference,0,geometry,1,true));
    EXPECT_EQ(mpc::hpipmDiagnostics().seed_repair_attempts,cold_before.seed_repair_attempts);
    ASSERT_TRUE(solver.setReplaySeed(std::vector<JointPosition>(1)));
    geometry[0].rows.push_back(wall(0,0));
    const auto rollback_before=mpc::hpipmDiagnostics();
    EXPECT_FALSE(solver.solve(estimator,reference,0,geometry,1));
    EXPECT_EQ(mpc::hpipmDiagnostics().seed_repair_rollbacks-rollback_before.seed_repair_rollbacks,1u);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
    EXPECT_EQ(estimator.commandVelocity(),JointPosition{});
    EXPECT_EQ(estimator.commandAcceleration(),JointPosition{});
}

TEST(HpipmPrediction, NewCheckpointAndSeedSettingsRequireTheirBoundedDependencies)
{
    auto b=geometryConfig();b.prediction.accept_primal_feasible_qp=true;
    mpc::MpcConfig c;c.qp_backend=mpc::QpBackend::kHpipm;c.max_solver_iterations=8;
    for(int interval:{-1,2,8})
    {c.hpipm_primal_check_interval=interval;EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));}
    c.hpipm_primal_check_interval=0;c.hpipm_primal_check_after=2;c.hpipm_primal_polish_iterations=32;
    for(int count:{-1,9})
    {c.hpipm_seed_repair_iterations=count;EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));}
    c.hpipm_seed_repair_iterations=8;c.hpipm_primal_check_interval=2;
    if(mpc::hpipmSupportsHotStart())EXPECT_TRUE(mpc::HpipmSolver::validate(c,b));
    c.hpipm_primal_polish_iterations=0;EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));
}

TEST(HpipmPrediction, CappedMetricRequiresBoundedRepairAndBypassesSingularAndColdObjectives)
{
    mpc::MpcConfig c;
    c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=1;c.dt=.1;
    c.hpipm_capped_hessian_repair=true;
    auto b=geometryConfig();b.prediction.accept_primal_feasible_qp=true;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));
    c.hpipm_primal_polish_iterations=32;
    ASSERT_TRUE(mpc::HpipmSolver::validate(c,b));
    c.max_solver_iterations=1;
    c.weight_tracking=c.weight_velocity=c.weight_acceleration=c.weight_jerk=0;
    c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
    c.weight_track_velocity=c.weight_track_acceleration=c.weight_track_jerk=0;
    estimation::StateEstimator estimator(c.dt);estimator.reset({});
    JointPosition goal{};goal[0]=.1;
    reference::ReferenceBuffer reference;reference.setSetpoint(goal,1);
    std::vector<mpc::GeometryKnot> geometry(b.prediction.segment_samples);
    for(auto& knot:geometry)knot.rows={wall(.00001,0)};
    std::vector<JointPosition> seed(1);seed[0][0]=1.1;
    mpc::HpipmSolver singular(c,oneAxis(),b);
    ASSERT_TRUE(singular.setReplaySeed(seed));
    auto before=mpc::hpipmDiagnostics();
    const auto result=singular.solve(estimator,reference,0,geometry,1);
    auto after=mpc::hpipmDiagnostics();
    EXPECT_EQ(after.primal_polish_metric_projections,before.primal_polish_metric_projections);
    if(result)
    {
        EXPECT_GE(result.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
        EXPECT_TRUE(safety::checkCubicSegment(oneAxis(),{},{},{},result.value.next_jerk,c.dt).valid);
    }
    // A cold restoration has its own objective even when the ordinary tracking
    // metric is available. Its proposal and all original hard rows agree.
    c.weight_tracking=1000;c.max_solver_iterations=50;
    mpc::HpipmSolver metric(c,oneAxis(),b);
    c.hpipm_capped_hessian_repair=false;
    mpc::HpipmSolver plain(c,oneAxis(),b);
    before=mpc::hpipmDiagnostics();
    const auto restored=metric.solve(estimator,reference,0,geometry,1,true);
    after=mpc::hpipmDiagnostics();
    const auto expected=plain.solve(estimator,reference,0,geometry,1,true);
    ASSERT_TRUE(restored)<<restored.message;
    ASSERT_TRUE(expected)<<expected.message;
    EXPECT_EQ(after.primal_polish_metric_projections,before.primal_polish_metric_projections);
    EXPECT_NEAR(restored.value.next_jerk[0],expected.value.next_jerk[0],1e-12);
    EXPECT_GE(restored.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmPrediction, InsetToleranceUsesExistingMarginAndPreservesPhysicalTrustAndGeometryGates)
{
    mpc::MpcConfig c;
    EXPECT_EQ(c.hpipm_inset_tolerance_fraction,0);
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1; c.dt = .1; c.max_solver_iterations = 50;
    auto b = geometryConfig();
    c.hpipm_inset_tolerance_fraction = .1;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));
    b.prediction.accept_primal_feasible_qp = true;
    EXPECT_TRUE(mpc::HpipmSolver::validate(c,b));
    for (double fraction : {-.1,1.1,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})
    {
        auto bad = c; bad.hpipm_inset_tolerance_fraction = fraction;
        EXPECT_FALSE(mpc::HpipmSolver::validate(bad,b));
    }
    auto limits = oneAxis(); limits.acceleration_max[0] = .2;
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{},goal{}; goal[0] = .1;
    estimator.reset(q);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal,1);
    std::vector<mpc::GeometryKnot> geometry(b.prediction.segment_samples);
    for (auto& knot : geometry) knot.rows = {wall(1,0)};
    c.hpipm_inset_tolerance_fraction = 0;
    mpc::HpipmSolver strict(c,limits,b);
    auto saturated = strict.solve(estimator,reference,0,geometry,1);
    ASSERT_TRUE(saturated) << saturated.message;
    saturated.value.predicted_jerks[0][0] = limits.jerk_max[0];
    // A known analytic jerk reaches the physical acceleration bound exactly.
    // The same proposal is outside the nominal inset and inside its full
    // permitted allowance, without depending on a particular IPM iterate.
    EXPECT_FALSE(strict.dampPrediction(saturated.value,saturated.value,reference,0,geometry,1,.5));
    c.hpipm_inset_tolerance_fraction = 1;
    mpc::HpipmSolver tolerant(c,limits,b);
    ASSERT_TRUE(tolerant.solve(estimator,reference,0,geometry,1));
    const auto accepted = tolerant.dampPrediction(saturated.value,saturated.value,reference,0,geometry,1,.5);
    ASSERT_TRUE(accepted) << accepted.message;
    EXPECT_FALSE(accepted.value.solver_converged);
    EXPECT_GT(accepted.value.inset_bound_violation[2],0);
    const double inset = 10*std::max(c.solver_eps_abs,c.solver_eps_rel)*limits.jerk_max[0]*c.dt;
    EXPECT_LE(accepted.value.inset_bound_violation[2],inset+1e-9);
    EXPECT_LE(accepted.value.predicted_accelerations[0][0],limits.acceleration_max[0]+1e-12);
    EXPECT_TRUE(safety::checkCubicSegment(limits,q,{},{},accepted.value.predicted_jerks[0],c.dt).valid);
    auto smaller = limits; smaller.acceleration_max[0] = .19;
    mpc::HpipmSolver physical(c,smaller,b);
    ASSERT_TRUE(physical.solve(estimator,reference,0,geometry,1));
    EXPECT_FALSE(physical.dampPrediction(saturated.value,saturated.value,reference,0,geometry,1,.5));
    for (auto& knot : geometry) knot.anchor[0] = -.02;
    EXPECT_FALSE(tolerant.dampPrediction(saturated.value,saturated.value,reference,0,geometry,.001,.5));
    for (auto& knot : geometry) { knot.anchor = {}; knot.rows = {wall(.00001,0)}; }
    EXPECT_FALSE(tolerant.dampPrediction(saturated.value,saturated.value,reference,0,geometry,1,.5));
    EXPECT_EQ(estimator.commandPosition(),q);
}

TEST(HpipmPrediction, GeometryProjectionUsesAllRowsWithoutIpmAndDoesNotReplaceTheWarmPlan)
{
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1; c.max_solver_iterations = 50;
    auto b = geometryConfig(); b.max_rows = 2;
    EXPECT_EQ(b.prediction.correction_projection_iterations,0);
    b.prediction.correction_projection_iterations = 128;
    for (int invalid : {-1,257})
    {
        auto bad = b; bad.prediction.correction_projection_iterations = invalid;
        EXPECT_FALSE(mpc::HpipmSolver::validate(c,bad));
    }
    auto bad = b; bad.prediction.max_iterations = 1;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,bad));
    for (bool compact : {false,true})
    {
        b.prediction.compact_qp = compact;
        estimation::StateEstimator estimator(c.dt); estimator.reset({});
        JointPosition goal{}; goal[0] = .1;
        reference::ReferenceBuffer reference; reference.setSetpoint(goal,1);
        mpc::MPCSolver solver(c,oneAxis(),b);
        std::vector<mpc::GeometryKnot> geometry(c.horizon*b.prediction.segment_samples);
        for (auto& knot : geometry) knot.rows = {wall(.02,0)};
        const auto original = solver.computePrediction(estimator,reference,0,geometry,.1);
        ASSERT_TRUE(original) << original.message;
        for (auto& knot : geometry) knot.rows = {wall(.019,0)};
        const auto before = mpc::hpipmDiagnostics();
        const auto projected = solver.projectPrediction(estimator,original.value,reference,0,geometry,.1);
        ASSERT_TRUE(projected) << projected.message;
        const auto after = mpc::hpipmDiagnostics();
        EXPECT_EQ(after.calls,before.calls);
        EXPECT_EQ(after.ipm_calls,before.ipm_calls);
        EXPECT_EQ(after.geometry_projection_calls,before.geometry_projection_calls+1);
        EXPECT_TRUE(projected.value.projected_geometry_correction);
        EXPECT_FALSE(projected.value.solver_converged);
        EXPECT_EQ(projected.value.solver_status,-2);
        for (const auto& point : projected.value.predicted_knots) EXPECT_LE(point[0],.019+1e-11);
        const auto unchanged = solver.initialPrediction(estimator,reference,0);
        ASSERT_TRUE(unchanged);
        EXPECT_EQ(unchanged.value.predicted_jerks,original.value.predicted_jerks);
        ASSERT_TRUE(solver.retainPrediction(projected.value));
        auto retained = solver.initialPrediction(estimator,reference,0);
        ASSERT_TRUE(retained);
        EXPECT_EQ(retained.value.predicted_jerks,projected.value.predicted_jerks);
        auto opposite = wall(-.00002,0);
        opposite.grad[0] = 1; opposite.pair_key = "opposite";
        for (auto& knot : geometry) knot.rows = {wall(-.00002,0),opposite};
        EXPECT_FALSE(solver.projectPrediction(estimator,retained.value,reference,0,geometry,.1));
        retained = solver.initialPrediction(estimator,reference,0);
        ASSERT_TRUE(retained);
        EXPECT_EQ(retained.value.predicted_jerks,projected.value.predicted_jerks);
        EXPECT_EQ(estimator.commandPosition(),JointPosition{});
    }
}

TEST(HpipmPrediction, NonlinearCorrectionProjectionKeepsTrueGeometryAndFallsBackToQp)
{
    class Curved final : public collision::PredictionGeometryProvider
    {
       public:
        double center = 0, radius = 1;
        double value(const JointPosition& q) const { const double v=(q[0]-center)/radius; return .02*(1-v*v); }
        bool supportsClearanceQueries() const noexcept override { return true; }
        Result<double> query(collision::CollisionQuery&, const JointPosition& q, const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            cbf::CbfRow row; row.active=true; row.h=value(q);
            row.grad[0]=-.04*(q[0]-center)/(radius*radius); row.pair_key="curve";
            rows={row}; return Result<double>::success(row.h);
        }
        Result<double> queryClearance(collision::CollisionQuery&, const JointPosition& q,
                                      std::vector<cbf::CbfRow>& rows) override
        { rows.clear(); return Result<double>::success(value(q)); }
    };
    MicroiMPC free; setupProviderTest(free);
    auto config=free.config(); config.mpc.horizon=1;
    config.cbf.prediction.max_iterations=3;
    config.cbf.prediction.minimum_trust_region_rad=1e-10;
    config.cbf.prediction.early_accept=true;
    config.cbf.prediction.near_stationary_cost_tolerance=1e-7;
    config.cbf.prediction.correction_projection_iterations=64;
    config.mpc.weight_tracking=1e6;
    config.mpc.weight_velocity=config.mpc.weight_acceleration=0;
    config.mpc.weight_terminal_velocity=config.mpc.weight_terminal_acceleration=0;
    config.mpc.weight_jerk=1e-6;
    JointPosition q{}; std::copy_n(robot_model::kDefaultC12aPark,6,q.begin());
    auto goal=q; goal[0]+=.01;
    const auto setup=[&](MicroiMPC& stream)
    {
        ASSERT_TRUE(stream.configure(config));
        auto options=test::cellOptions(); options.load_flange_tools=false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        stream.reset(q); ASSERT_TRUE(stream.setGoal(goal)); stream.capturePredictionForAudit(true);
    };
    setup(free);
    auto unrestricted=std::make_shared<ProbeGeometryProvider>(); unrestricted->clearance=true;
    ASSERT_TRUE(free.setPredictionGeometryProvider(unrestricted,collision::PredictionGeometryValidation::kProvider));
    const auto step=free.prepareStep(); ASSERT_TRUE(step) << step.message;
    const double displacement=std::abs(step.value.command_rad[0]-q[0]); ASSERT_GT(displacement,1e-10);
    for (double ratio : {.99,.75})
    {
        MicroiMPC stream; setup(stream);
        auto provider=std::make_shared<Curved>(); provider->center=q[0]; provider->radius=ratio*displacement;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        const auto before=mpc::hpipmDiagnostics();
        const auto result=stream.prepareStep(); ASSERT_TRUE(result) << result.message;
        const auto after=mpc::hpipmDiagnostics();
        EXPECT_GT(after.geometry_projection_calls,before.geometry_projection_calls);
        if (ratio==.99)
        {
            EXPECT_EQ(after.calls-before.calls,1u);
            EXPECT_TRUE(result.value.projected_geometry_correction);
            EXPECT_FALSE(result.value.solver_converged);
        }
        else EXPECT_GE(after.calls-before.calls,2u);
        ASSERT_NE(stream.lastPredictionForAudit(),nullptr);
        for (const auto& point : stream.lastPredictionForAudit()->predicted_knots)
            EXPECT_GE(provider->value(point),-config.cbf.prediction.tolerance_m);
        EXPECT_EQ(stream.estimator().commandPosition(),q);
        ASSERT_TRUE(stream.commitStep(result.value));
        EXPECT_EQ(stream.estimator().commandPosition(),result.value.command_rad);
    }
}

TEST(HpipmPrediction, ScpHotStartIsBoundedAndNeverCarriedAcrossPredictionEpochs)
{
    mpc::MpcConfig c;
    EXPECT_FALSE(c.hpipm_scp_hot_start);
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1; c.max_solver_iterations = 50;
    c.hpipm_scp_hot_start = true;
    auto b = geometryConfig();
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    c.hpipm_dual_warm_start = true;
    EXPECT_EQ(mpc::HpipmSolver::validate(c, b).ok(), mpc::hpipmSupportsHotStart());
    if (!mpc::hpipmSupportsHotStart()) return;
    b.prediction.accept_primal_feasible_qp = true;
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, goal{}; goal[0] = .1;
    estimator.reset(q);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
    mpc::MPCSolver solver(c, oneAxis(), b);
    ASSERT_TRUE(solver.initialPrediction(estimator, reference, 0));
    std::vector<mpc::GeometryKnot> geometry(c.horizon*b.prediction.segment_samples);
    const auto set_wall = [&](double bound) { for (auto& knot : geometry) knot.rows = {wall(bound, 0)}; };
    set_wall(.02);
    auto result = solver.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().warm_start_level, 1);
    const double small_bound = result.value.predicted_knots.back()[0] - 1e-5;
    geometry[c.horizon-1].rows = {wall(small_bound, 0)};
    result = solver.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().warm_start_level, 3);
    EXPECT_LE(result.value.predicted_knots.back()[0], small_bound+1e-9);
    // Even identical q/v/a starts a new control epoch when a new prediction
    // is requested. No multipliers are carried through that boundary.
    ASSERT_TRUE(solver.initialPrediction(estimator, reference, 0));
    result = solver.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().warm_start_level, 1);
    const double large_bound = result.value.predicted_knots.back()[0] - .005;
    geometry[c.horizon-1].rows = {wall(large_bound, 0)};
    result = solver.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().warm_start_level, 1);
    EXPECT_LE(result.value.predicted_knots.back()[0], large_bound+1e-9);
    EXPECT_EQ(estimator.commandPosition(), q);
    // A separately configured wider initialization threshold admits level 3,
    // but the returned trajectory must still satisfy the same original wall.
    c.hpipm_scp_hot_start_max_violation = 1;
    mpc::MPCSolver wider(c, oneAxis(), b);
    ASSERT_TRUE(wider.initialPrediction(estimator, reference, 0));
    set_wall(.02);
    result = wider.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    const double tighter = result.value.predicted_knots.back()[0] - .005;
    geometry[c.horizon-1].rows = {wall(tighter, 0)};
    result = wider.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    const auto diagnostics = mpc::hpipmDiagnostics();
    EXPECT_EQ(diagnostics.warm_start_level, 3);
    EXPECT_NEAR(diagnostics.warm_start_seed_violation, .005/b.barrier_length_scale_m, 1e-10);
    EXPECT_LE(result.value.predicted_knots.back()[0], tighter+1e-9);
}

TEST(HpipmPrediction, SeedTailRepairPreservesPrefixAndChecksEveryOriginalRow)
{
    auto c = mpc::MpcConfig{};
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 6; c.dt = .1; c.max_solver_iterations = 50;
    auto b = geometryConfig();
    EXPECT_EQ(b.prediction.seed_tail_steps, 0);
    auto disabled = b;
    disabled.enabled = disabled.prediction.enabled = false;
    disabled.prediction.seed_tail_steps = std::numeric_limits<int>::max();
    EXPECT_NO_THROW((mpc::MPCSolver(c, oneAxis(), disabled)));
    b.prediction.seed_tail_steps = 3;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    b.prediction.reuse_feasible_seed = true; b.prediction.max_iterations = 1;
    ASSERT_TRUE(mpc::HpipmSolver::validate(c, b));
    auto invalid = b; invalid.prediction.seed_tail_steps = 7;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, invalid));
    invalid = b; invalid.prediction.terminal_rest = true;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, invalid));
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, v{}, a{}, goal{}; v[0] = .2; goal[0] = .1;
    estimator.reset(q); estimator.setCommandState(q, v, a);
    reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
    mpc::MPCSolver solver(c, oneAxis(), b);
    const auto initial = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(initial);
    const int N = c.horizon, M = b.prediction.segment_samples;
    std::vector<mpc::GeometryKnot> geometry(N * M);
    for (int sample = 0; sample < N * M; ++sample)
    {
        const double time = sample < N ? (sample+1)*c.dt :
            ((sample-N)/(M-1) + double((sample-N)%(M-1)+1)/M)*c.dt;
        geometry[sample].anchor[0] = .2*time;
        cbf::CbfRow row; row.active = true; row.h = .115-geometry[sample].anchor[0]; row.grad[0] = -1;
        geometry[sample].rows.push_back(row);
    }
    const auto repaired = solver.restorePredictionTail(estimator, initial.value, reference, 0, geometry, .1);
    ASSERT_TRUE(repaired) << repaired.message;
    EXPECT_LE(repaired.value.predicted_knots.back()[0], .115 + b.prediction.tolerance_m);
    EXPECT_LT(repaired.value.predicted_knots.back()[0], initial.value.predicted_knots.back()[0]);
    EXPECT_LE(repaired.value.max_box_violation, 1e-12);
    EXPECT_FALSE(repaired.value.solver_converged);
    for (int k = 0; k < 3; ++k)
    {
        EXPECT_EQ(repaired.value.predicted_jerks[k], initial.value.predicted_jerks[k]);
        EXPECT_EQ(repaired.value.predicted_knots[k], initial.value.predicted_knots[k]);
    }
    const auto untouched = solver.initialPrediction(estimator, reference, 0);
    ASSERT_TRUE(untouched);
    EXPECT_EQ(untouched.value.predicted_jerks, initial.value.predicted_jerks);
    geometry[0].rows[0].h = -.001;
    EXPECT_FALSE(solver.restorePredictionTail(estimator, initial.value, reference, 0, geometry, .1));
    EXPECT_EQ(estimator.commandPosition(), q);
}

TEST(HpipmPrediction, SeedTailRepairRequiresFreshCompleteGeometryBeforePrepare)
{
    class TailWall : public collision::PredictionGeometryProvider
    {
      public:
        double bound = 0; int calls = 0; bool reject_recheck = false;
        Result<double> query(collision::CollisionQuery&, const JointPosition& q, const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            if (++calls > 13 && reject_recheck)
                return Result<double>::failure(ErrorCode::kModelError, "tail recheck unavailable");
            rows.push_back(wall(bound, q[0]));
            return Result<double>::success(rows.front().h);
        }
    };
    for (bool reject : {false, true})
    {
        MicroiMPC stream;
        setupProviderTest(stream);
        auto config = stream.config();
        config.mpc.horizon = 6;
        config.cbf.prediction.max_iterations = 1;
        config.cbf.prediction.reuse_feasible_seed = true;
        config.cbf.prediction.seed_tail_steps = 3;
        // Isolate nonlinear revalidation from the iteration-limit experiment.
        config.mpc.max_solver_iterations = 50;
        ASSERT_TRUE(stream.configure(config));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{}, v{}, a{};
        std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
        v[0] = .2;
        stream.reset(q); stream.estimator().setCommandState(q, v, a);
        ASSERT_TRUE(stream.setGoal(q));
        auto provider = std::make_shared<TailWall>();
        provider->bound = q[0] + .0187; provider->reject_recheck = reject;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        const auto prepared = stream.prepareStep();
        if (reject)
        {
            EXPECT_FALSE(prepared);
            EXPECT_NE(prepared.message.find("tail recheck unavailable"), std::string::npos);
        }
        else
        {
            ASSERT_TRUE(prepared) << prepared.message;
            EXPECT_EQ(prepared.value.seed_tail_restorations, 1);
            EXPECT_GE(provider->calls, 25);
        }
        EXPECT_EQ(stream.estimator().commandPosition(), q);
    }
}

TEST(HpipmPrediction, SpeedPresetRetainsEveryHardGeometryAndPhysicalGate)
{
    for (bool speed : {false, true})
    {
        auto c = mpc::MpcConfig{};
        EXPECT_FALSE(c.hpipm_speed_mode);
        c.hpipm_speed_mode = speed;
        c.qp_backend = mpc::QpBackend::kHpipm;
        c.horizon = 8; c.dt = .1; c.max_solver_iterations = 50;
        const auto b = geometryConfig();
        estimation::StateEstimator estimator(c.dt);
        JointPosition q{}, goal{}; goal[0] = 1;
        estimator.reset(q);
        reference::ReferenceBuffer reference; reference.setSetpoint(goal, 1);
        mpc::MPCSolver solver(c, oneAxis(), b);
        ASSERT_TRUE(solver.initialPrediction(estimator, reference, 0));
        std::vector<mpc::GeometryKnot> geometry(c.horizon*b.prediction.segment_samples);
        for (auto& knot : geometry) knot.rows.push_back(wall(.02, 0));
        const auto result = solver.computePrediction(estimator, reference, 0, geometry, .1);
        ASSERT_TRUE(result) << result.message;
        EXPECT_EQ(result.value.predicted_knots.size(), static_cast<size_t>(c.horizon));
        EXPECT_LE(result.value.predicted_knots.back()[0], .02 + 1e-8);
        EXPECT_GE(result.value.min_predicted_h, -b.prediction.tolerance_m);
        EXPECT_LE(result.value.max_box_violation, 1e-12);
        for (const auto& jerk : result.value.predicted_jerks) EXPECT_LE(std::abs(jerk[0]), 2);
        EXPECT_EQ(estimator.commandPosition(), q);
    }
}

TEST(HpipmPrediction, SeedTailRepairAlsoRestoresPredictedStateBounds)
{
    MicroiMPC stream;
    setupProviderTest(stream);
    auto c = stream.config();
    c.mpc.horizon = 6; c.mpc.max_solver_iterations = 50;
    c.cbf.prediction.max_iterations = 1;
    c.cbf.prediction.reuse_feasible_seed = true;
    c.cbf.prediction.seed_tail_steps = 3;
    ASSERT_TRUE(stream.configure(c));
    auto options = test::cellOptions(); options.load_flange_tools = false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
    JointPosition q{}, v{}, a{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    const auto& limits = stream.model().jointLimit();
    const double T = c.control_period;
    a[0] = .25 * limits.acceleration_max[0];
    v[0] = limits.velocity_max[0] - limits.jerk_max[0]*T*T/8 - 4.5*a[0]*T;
    stream.reset(q); stream.estimator().setCommandState(q, v, a);
    ASSERT_TRUE(stream.setGoal(q));
    auto provider = std::make_shared<ProbeGeometryProvider>();
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    const auto prepared = stream.prepareStep();
    ASSERT_TRUE(prepared) << prepared.message;
    EXPECT_EQ(prepared.value.seed_tail_restorations, 1);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
}

TEST(HpipmPrediction, TailPrefixCachePreservesProviderMinimumBeyondSelectedRows)
{
    class ConservativePrefix : public collision::PredictionGeometryProvider
    {
      public:
        double origin = 0; bool batch = false;
        std::vector<size_t> batches;
        bool usesBatchQueries() const noexcept override { return batch; }
        Result<double> query(collision::CollisionQuery&, const JointPosition& q, const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            rows.clear();
            cbf::CbfRow row; row.h = 1; rows.push_back(row);
            // A provider's conservative global minimum is authoritative even
            // when its selected affine rows do not represent that shortfall.
            return Result<double>::success(q[0] > origin && q[0] < origin+.0095 ? -.001 : 1);
        }
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& query,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            batches.push_back(requests.size());
            return PredictionGeometryProvider::queryBatch(query, requests);
        }
    };
    for (bool batch : {false, true})
    {
        MicroiMPC stream;
        setupProviderTest(stream);
        auto c = stream.config();
        c.mpc.horizon = 6; c.mpc.max_solver_iterations = 50;
        c.cbf.prediction.max_iterations = 1;
        c.cbf.prediction.reuse_feasible_seed = true;
        c.cbf.prediction.seed_tail_steps = 3;
        ASSERT_TRUE(stream.configure(c));
        auto options = test::cellOptions(); options.load_flange_tools = false;
        ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{}, v{}, a{};
        std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin()); v[0] = .2;
        stream.reset(q); stream.estimator().setCommandState(q, v, a);
        ASSERT_TRUE(stream.setGoal(q));
        auto provider = std::make_shared<ConservativePrefix>();
        provider->origin = q[0]; provider->batch = batch;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        const auto prepared = stream.prepareStep();
        EXPECT_FALSE(prepared);
        EXPECT_EQ(stream.estimator().commandPosition(), q);
        if (batch)
        {
            ASSERT_GE(provider->batches.size(), 3u);
            EXPECT_EQ(provider->batches[0], 12u);
            EXPECT_EQ(provider->batches[1], 6u);
            EXPECT_EQ(provider->batches[2], 6u);
        }
    }
}

TEST(HpipmPrediction, BudgetAdmissionUsesOnlyCompletelyValidatedFeasibleSeed)
{
    class DelayedGeometry : public ProbeGeometryProvider
    {
        bool delayed = false;
      public:
        bool reject_moving = false, unsupported_motion = false;
        double origin = 0;
        Result<double> query(collision::CollisionQuery& original, const JointPosition& q,
                             const JointPosition& radius, std::vector<cbf::CbfRow>& rows) override
        {
            if (!delayed) { delayed = true; std::this_thread::sleep_for(std::chrono::milliseconds(150)); }
            auto result = ProbeGeometryProvider::query(original, q, radius, rows);
            if (result && reject_moving && q[0] > origin) result.value = -.01;
            if (unsupported_motion)
            {
                auto row = wall(1, 0); row.external_h_dot_m_s = 1;
                rows.push_back(row);
            }
            return result;
        }
    };
    MicroiMPC stream;
    setupProviderTest(stream);
    auto c = stream.config();
    c.cbf.prediction.max_iterations = 1;
    c.cbf.prediction.reuse_feasible_seed = true;
    c.cbf.prediction.wall_budget_s = .5;
    ASSERT_TRUE(stream.configure(c));
    auto options = test::cellOptions(); options.load_flange_tools = false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q); auto goal = q; goal[0] += .1; ASSERT_TRUE(stream.setGoal(goal));
    auto provider = std::make_shared<DelayedGeometry>();
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    const auto calls = mpc::hpipmDiagnostics().calls;
    const auto prepared = stream.prepareStep();
    ASSERT_TRUE(prepared) << prepared.message;
    EXPECT_TRUE(prepared.value.reused_feasible_seed);
    EXPECT_FALSE(prepared.value.solver_converged);
    EXPECT_EQ(mpc::hpipmDiagnostics().calls, calls);
    EXPECT_EQ(prepared.value.command_rad, q);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    ASSERT_TRUE(stream.commitStep(prepared.value));
    provider = std::make_shared<DelayedGeometry>();
    provider->reject_moving = true; provider->origin = q[0];
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    JointPosition v{}, a{}; v[0] = .2;
    stream.estimator().setCommandState(q, v, a);
    const auto before_velocity = stream.estimator().commandVelocity();
    const auto before_calls = mpc::hpipmDiagnostics().calls;
    EXPECT_FALSE(stream.prepareStep());
    EXPECT_GT(mpc::hpipmDiagnostics().calls, before_calls);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    EXPECT_EQ(stream.estimator().commandVelocity(), before_velocity);
    provider = std::make_shared<DelayedGeometry>(); provider->unsupported_motion = true;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    stream.estimator().setCommandState(q, {}, {});
    const auto invalid_model = stream.prepareStep();
    EXPECT_FALSE(invalid_model);
    EXPECT_NE(invalid_model.message.find("static"), std::string::npos);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
}

TEST(HpipmPrediction, ProviderRowsAreNotReusedOutsideTheirPositionBox)
{
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider));
    auto out = s.prepareStep();
    ASSERT_TRUE(out) << out.message;
    EXPECT_GT(provider->calls, 1);
    EXPECT_GE(provider->maximum_radius, s.config().cbf.prediction.trust_region_rad);
    EXPECT_FALSE(s.setPredictionGeometryProvider(nullptr));
    ASSERT_TRUE(s.commitStep(out.value));
    const int before = provider->calls;
    ASSERT_TRUE(s.configure(s.config()));  // lifecycle reset removes the provider
    ASSERT_TRUE(s.prepareStep());
    EXPECT_EQ(provider->calls, before);
}

TEST(HpipmPrediction, ProviderCannotBypassOriginalCandidateGeometry)
{
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->initial = s.estimator().commandPosition();
    provider->inject_obstacle = true;
    auto goal = provider->initial;
    goal[0] += .02;
    ASSERT_TRUE(s.setGoal(goal));
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider));
    const auto out = s.prepareStep();
    EXPECT_TRUE(provider->injected);
    EXPECT_FALSE(out.ok());
    EXPECT_EQ(s.estimator().commandPosition(), provider->initial);
    EXPECT_FALSE(s.commitStep(ControlStepResult{}));
}

TEST(HpipmPrediction, OriginalGeometryCacheIsOwnedByQueryAndInvalidatedByMutation)
{
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->query_before_mutation = true;
    provider->initial = s.estimator().commandPosition();
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider));
    auto valid = s.prepareStep();
    ASSERT_TRUE(valid) << valid.message;
    EXPECT_GT(provider->cache_hits, 0);
    ASSERT_TRUE(s.commitStep(valid.value));
    provider->initial = s.estimator().commandPosition();
    provider->inject_obstacle = true;
    auto goal = provider->initial;
    goal[0] += .02;
    ASSERT_TRUE(s.setGoal(goal));
    const auto rejected = s.prepareStep();
    EXPECT_TRUE(provider->injected);
    EXPECT_FALSE(rejected.ok());
    EXPECT_EQ(s.estimator().commandPosition(), provider->initial);
    EXPECT_FALSE(s.commitStep(ControlStepResult{}));
}

TEST(HpipmPrediction, UnacceptedProviderPlanRetriesOriginalGeometryOnlyOnce)
{
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->impossible_prediction = true;
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider));
    const auto before = s.estimator().commandPosition();
    auto out = s.prepareStep();
    ASSERT_TRUE(out) << out.message;
    EXPECT_EQ(provider->original_retries, 1);
    EXPECT_EQ(s.estimator().commandPosition(), before);
    ASSERT_TRUE(s.commitStep(out.value));
    EXPECT_LE(jointMaxAbsDiff(out.value.command_rad, before), 1e-10);
    auto next = s.prepareStep();
    ASSERT_TRUE(next) << next.message;
    EXPECT_EQ(provider->original_retries, 2);  // provider restored after each retry
}

TEST(HpipmPrediction, ProviderValidationHasNoFullSceneQueriesAndRetainsSelfCollision)
{
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->self_query = true;
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    const auto before = s.collisionQueryCounts();
    auto out = s.prepareStep();
    ASSERT_TRUE(out) << out.message;
    const auto after = s.collisionQueryCounts();
    EXPECT_EQ(after.full_scene, before.full_scene);
    EXPECT_GT(after.self_only, before.self_only);
    EXPECT_EQ(provider->original_retries, 0);
    ASSERT_TRUE(s.commitStep(out.value));
    ASSERT_TRUE(s.configure(s.config()));
    ASSERT_TRUE(s.prepareStep());
    EXPECT_GT(s.collisionQueryCounts().full_scene, after.full_scene);
}

TEST(HpipmPrediction, ProviderValidationRejectsFailedPlanOrDomainWithoutOriginalRetry)
{
    for (bool unavailable : {false, true})
    {
        MicroiMPC s;
        setupProviderTest(s);
        auto provider = std::make_shared<ProbeGeometryProvider>();
        provider->impossible_prediction = !unavailable;
        provider->query_unavailable = unavailable;
        ASSERT_TRUE(s.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        const auto before = s.estimator().commandPosition();
        const auto count = s.collisionQueryCounts().full_scene;
        auto out = s.prepareStep();
        EXPECT_FALSE(out);
        EXPECT_EQ(s.estimator().commandPosition(), before);
        EXPECT_EQ(provider->original_retries, 0);
        EXPECT_EQ(s.collisionQueryCounts().full_scene, count);
        EXPECT_FALSE(s.commitStep(ControlStepResult{}));
    }
}

TEST(HpipmPrediction, BatchProviderUsesSameValidationAndPreservesCommandOnMalformedResults)
{
    for (int malformed : {0, 1, 2, 3, 4})
    {
        MicroiMPC s;
        setupProviderTest(s);
        auto provider = std::make_shared<ProbeGeometryProvider>();
        provider->batch = true;
        provider->malformed_batch = malformed;
        provider->self_query = true;
        ASSERT_TRUE(s.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        const auto q = s.estimator().commandPosition();
        const auto counts = s.collisionQueryCounts();
        auto result = s.prepareStep();
        EXPECT_GT(provider->batch_calls, 0);
        EXPECT_EQ(result.ok(), malformed == 0) << result.message;
        EXPECT_EQ(s.estimator().commandPosition(), q);
        EXPECT_EQ(s.collisionQueryCounts().full_scene, counts.full_scene);
        if (malformed) EXPECT_FALSE(s.commitStep(ControlStepResult{}));
    }
}

TEST(HpipmPrediction, BatchProviderRejectsSnapshotMutationDuringQuery)
{
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->batch = true;
    provider->inject_obstacle = true;
    provider->initial = s.estimator().commandPosition();
    auto goal = provider->initial;
    goal[0] += .05;
    ASSERT_TRUE(s.setGoal(goal));
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    auto result = s.prepareStep();
    EXPECT_FALSE(result);
    EXPECT_TRUE(provider->injected);
    EXPECT_NE(result.message.find("snapshot changed"), std::string::npos) << result.message;
    EXPECT_EQ(s.estimator().commandPosition(), provider->initial);
}

TEST(HpipmPrediction, ClearanceOnlyValidationIsOptInAndRejectsInvalidResults)
{
    for (bool batch : {false, true})
        for (int invalid : {0, 1, 2, 3, 4})
        {
            MicroiMPC s;
            setupProviderTest(s);
            auto provider = std::make_shared<ProbeGeometryProvider>();
            provider->batch = batch;
            provider->clearance = true;
            provider->invalid_clearance = invalid;
            ASSERT_TRUE(s.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
            const auto before = s.estimator().commandPosition();
            auto out = s.prepareStep();
            EXPECT_GT(provider->clearance_calls, 0);
            EXPECT_EQ(out.ok(), invalid == 0) << out.message;
            EXPECT_EQ(s.estimator().commandPosition(), before);
            if (invalid == 0)
                EXPECT_TRUE(s.commitStep(out.value));
            else
                EXPECT_FALSE(s.commitStep(ControlStepResult{}));
        }
    MicroiMPC s;
    setupProviderTest(s);
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->clearance = true;
    ASSERT_TRUE(s.setPredictionGeometryProvider(provider));
    ASSERT_TRUE(s.prepareStep());
    EXPECT_EQ(provider->clearance_calls, 0);  // original-model acceptance retains full rows/stamps
}

TEST(HpipmPrediction, EarlyAcceptStillRequiresCompleteCandidateValidation)
{
    for (int invalid : {0, 1, 2, 3, 4})
    {
        MicroiMPC s;
        setupProviderTest(s);
        auto c = s.config();
        c.cbf.prediction.early_accept = true;
        ASSERT_TRUE(s.configure(c));
        auto options = test::cellOptions();
        options.load_flange_tools = false;
        ASSERT_TRUE(s.loadScene(collision::SceneLoader::resolveSceneDir(), options));
        JointPosition q{};
        std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
        s.reset(q);
        auto goal = q;
        goal[0] += .01;
        ASSERT_TRUE(s.setGoal(goal));
        auto provider = std::make_shared<ProbeGeometryProvider>();
        provider->batch = true;
        provider->clearance = true;
        provider->invalid_clearance = invalid;
        ASSERT_TRUE(s.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        auto out = s.prepareStep();
        EXPECT_GT(provider->clearance_calls, 0);
        EXPECT_EQ(out.ok(), invalid == 0) << out.message;
        EXPECT_EQ(s.estimator().commandPosition(), q);
        if (out)
        {
            EXPECT_EQ(out.value.geometry_iterations, 1);
            EXPECT_TRUE(s.commitStep(out.value));
        }
    }
}

TEST(HpipmPrediction, CompactQpTracksEmptyAndPopulatedShapesWithoutDroppingRows)
{
    auto l = oneAxis();
    auto b = geometryConfig();
    b.max_rows = 8;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 3;
    c.dt = .1;
    c.weight_tracking = 1000;
    c.weight_jerk = 1e-4;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.solver_eps_abs = 1e-9;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    JointPosition goal{};
    goal[0] = .1;
    ref.setSetpoint(goal, 3);
    mpc::MPCSolver padded(c, l, b);
    b.prediction.compact_qp = true;
    mpc::MPCSolver compact(c, l, b);
    std::vector<mpc::GeometryKnot> geometry(6);
    const auto updates = mpc::hpipmDiagnostics().dimension_updates;
    for (bool occupied : {false, true, false, true, false})
    {
        for (auto& k : geometry)
        {
            k.rows.assign(30, wall(100, 0));
            if (occupied) k.rows.push_back(wall(.002, 0));
        }
        auto old = padded.computePrediction(e, ref, 0, geometry, 1);
        ASSERT_TRUE(old) << old.message;
        EXPECT_EQ(mpc::hpipmDiagnostics().row_slots, 48);
        auto next = compact.computePrediction(e, ref, 0, geometry, 1);
        ASSERT_TRUE(next) << next.message;
        EXPECT_EQ(mpc::hpipmDiagnostics().row_slots, next.value.active_cbf_rows);
        EXPECT_EQ(next.value.active_cbf_rows, old.value.active_cbf_rows);
        for (int k = 0; k < 3; ++k)
        {
            EXPECT_LT(jointMaxAbsDiff(next.value.predicted_knots[k], old.value.predicted_knots[k]), 1e-6);
            if (occupied) EXPECT_LE(next.value.predicted_knots[k][0], .002 + 1e-7);
        }
        if (!occupied) EXPECT_EQ(mpc::hpipmDiagnostics().row_slots, 0);
    }
    EXPECT_GE(mpc::hpipmDiagnostics().dimension_updates - updates, 5u);
}

TEST(HpipmPrediction, CompactQpRetainsInteriorProbeAndRejectsCapacityOverflow)
{
    auto l = oneAxis();
    l.jerk_max[0] = 10;
    auto b = geometryConfig();
    b.prediction.compact_qp = true;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1;
    c.dt = .1;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.weight_jerk = 1;
    c.solver_eps_abs = 1e-8;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{};
    v[0] = .04;
    a[0] = -.8;
    e.setCommandState(q, v, a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(q, 1);
    std::vector<mpc::GeometryKnot> geometry(2);
    geometry[0].rows = {wall(.0009, 0)};
    geometry[1].anchor[0] = .001;
    geometry[1].rows = {wall(.0009, .001)};
    mpc::MPCSolver solver(c, l, b);
    auto out = solver.computePrediction(e, ref, 0, geometry, 1);
    ASSERT_TRUE(out) << out.message;
    EXPECT_LE(v[0] * .05 + a[0] * .05 * .05 / 2 + out.value.next_jerk[0] * .05 * .05 * .05 / 6, .0009 + 1e-8);
    EXPECT_EQ(mpc::hpipmDiagnostics().row_slots, out.value.active_cbf_rows);
    geometry[0].rows.push_back(wall(.0009, 0));
    out = solver.computePrediction(e, ref, 0, geometry, 1);
    EXPECT_FALSE(out);
    EXPECT_NE(out.message.find("capacity exceeded"), std::string::npos) << out.message;
}

TEST(HpipmPrediction, ClassifiesAffineConflictAndColdRestoresWithAllHardRows)
{
    auto limits = oneAxis();
    limits.jerk_max[0] = 10;
    mpc::MpcConfig config;
    config.qp_backend = mpc::QpBackend::kHpipm;
    config.horizon = 1;
    config.dt = 1;
    auto cbf = geometryConfig();
    cbf.prediction.segment_samples = 1;
    estimation::StateEstimator estimator(1);
    JointPosition initial{};
    initial[0] = 1;
    estimator.reset(initial);
    reference::ReferenceBuffer reference;
    JointPosition target{};
    target[0] = 1;
    reference.setSetpoint(target, 1);
    mpc::HpipmSolver solver(config, limits, cbf);
    std::vector<mpc::GeometryKnot> geometry(1);
    geometry[0].anchor[0] = 1.2;
    cbf::CbfRow row;
    row.h = -.05;
    row.grad[0] = 1;
    row.active = true;
    geometry[0].rows.push_back(row);
    auto failed = solver.solve(estimator, reference, 0, geometry, .01);
    ASSERT_FALSE(failed);
    EXPECT_EQ(failed.value.prediction_failure, mpc::PredictionQpFailure::kAffineInfeasible);
    auto smaller = solver.solve(estimator, reference, 0, geometry, .005);
    ASSERT_FALSE(smaller);
    EXPECT_EQ(smaller.value.prediction_failure, mpc::PredictionQpFailure::kAffineInfeasible);
    auto restored = solver.solve(estimator, reference, 0, geometry, .3, true);
    ASSERT_TRUE(restored) << restored.message;
    EXPECT_GE(restored.value.next_command[0], 1.25 - 1e-8);
    EXPECT_EQ(restored.value.max_slack, 0);
    EXPECT_TRUE(restored.value.solver_converged);
}

TEST(HpipmPrediction, IterationCapIsNotReportedAsProvedInfeasibility)
{
    auto limits = oneAxis();
    mpc::MpcConfig config;
    config.qp_backend = mpc::QpBackend::kHpipm;
    config.horizon = 16;
    config.dt = .016;
    config.max_solver_iterations = 1;
    estimation::StateEstimator estimator(config.dt);
    estimator.reset({});
    reference::ReferenceBuffer reference;
    JointPosition target{};
    target[0] = 1;
    reference.setSetpoint(target, 16);
    mpc::HpipmSolver solver(config, limits, {});
    auto result = solver.solve(estimator, reference, 0, {}, .1);
    ASSERT_FALSE(result);
    EXPECT_EQ(result.value.prediction_failure, mpc::PredictionQpFailure::kIterationLimit);
    EXPECT_EQ(result.code, ErrorCode::kSolverFailed);
    auto invalid = solver.solve(estimator, reference, 0, {}, .1, true);
    EXPECT_FALSE(invalid);
    EXPECT_EQ(invalid.code, ErrorCode::kInvalidArgument);
}

TEST(HpipmPrediction, RejectedCandidateIdentityReturnsToItsLogicalSamples)
{
    MicroiMPC stream;
    setupProviderTest(stream);
    auto config = stream.config();
    config.cbf.prediction.early_accept = true;
    ASSERT_TRUE(stream.configure(config));
    auto options = test::cellOptions();
    options.load_flange_tools = false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q);
    auto goal = q;
    goal[0] += .01;
    ASSERT_TRUE(stream.setGoal(goal));
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->batch = true;
    provider->clearance = true;
    provider->feedback = true;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    stream.capturePredictionForAudit(true);
    auto result = stream.prepareStep();
    ASSERT_TRUE(result) << result.message << " retained=" << provider->feedback_retained
                        << " required_calls=" << provider->required_calls;
    EXPECT_GT(provider->required_calls, 0);
    EXPECT_TRUE(provider->feedback_retained);
    EXPECT_EQ(result.value.working_set_updates, 1);
    EXPECT_EQ(result.value.geometry_iterations, 2);
    ASSERT_NE(stream.lastPredictionForAudit(), nullptr);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    ASSERT_TRUE(stream.commitStep(result.value));
    EXPECT_NE(stream.lastPredictionForAudit(), nullptr);
    stream.reset(q);
    EXPECT_EQ(stream.lastPredictionForAudit(), nullptr);
}

TEST(HpipmPrediction, FreshFullCandidateRowsAvoidRepeatingGeometryButValueWitnessesRefresh)
{
    class CurvedProvider final : public collision::PredictionGeometryProvider
    {
     public:
        double center=0;
        bool value_queries=false;
        int batches=0;
        double clearance(const JointPosition& q) const
        { const double x=q[0]-center; return .002-200*x*x; }
        Result<double> query(collision::CollisionQuery&,const JointPosition& q,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows) override
        {
            cbf::CbfRow row;
            row.pair_key="curved_contact";row.link_index=1;
            row.h=clearance(q);row.grad[0]=-400*(q[0]-center);
            row.active=row.grad[0]!=0;
            rows={row};
            return Result<double>::success(row.h);
        }
        Result<double> queryWorkingSet(collision::CollisionQuery& original,const JointPosition& q,
            const JointPosition& radius,const std::vector<std::string>&,std::vector<cbf::CbfRow>& rows) override
        { return query(original,q,radius,rows); }
        bool supportsClearanceQueries() const noexcept override { return value_queries; }
        Result<double> queryClearance(collision::CollisionQuery& original,const JointPosition& q,
                                      std::vector<cbf::CbfRow>& rows) override
        {
            auto result=query(original,q,{},rows);
            // A value witness is deliberately insufficient to form the next
            // QP even though its distance and identity are current.
            rows.front().grad={};
            return result;
        }
        bool usesBatchQueries() const noexcept override { return true; }
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& original,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        { ++batches;return PredictionGeometryProvider::queryBatch(original,requests); }
    };
    std::vector<JointPosition> expected_knots;
    int expected_batches=0;
    for(bool values:{true,false})
    {
        MicroiMPC stream;setupProviderTest(stream);
        auto config=stream.config();config.control_period=config.mpc.dt=.1;
        config.mpc.max_solver_iterations=80;
        config.mpc.weight_velocity=config.mpc.weight_acceleration=config.mpc.weight_jerk=0;
        config.mpc.weight_terminal_velocity=config.mpc.weight_terminal_acceleration=0;
        config.cbf.prediction.early_accept=true;config.cbf.prediction.max_iterations=8;
        ASSERT_TRUE(stream.configure(config));
        JointPosition initial{};std::copy_n(robot_model::kDefaultC12aPark,6,initial.begin());
        stream.reset(initial);auto target=initial;target[0]+=.01;
        ASSERT_TRUE(stream.setGoal(target));
        auto provider=std::make_shared<CurvedProvider>();
        provider->center=initial[0];provider->value_queries=values;
        ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
        stream.capturePredictionForAudit(true);
        const auto result=stream.prepareStep();
        ASSERT_TRUE(result)<<result.message;
        ASSERT_NE(stream.lastPredictionForAudit(),nullptr);
        const auto& plan=*stream.lastPredictionForAudit();
        EXPECT_GT(result.value.working_set_updates,0);
        EXPECT_GT(result.value.geometry_iterations,1);
        JointPosition q=initial,v{},a{};
        for(int k=0;k<config.mpc.horizon;++k)
        {
            EXPECT_TRUE(safety::checkCubicSegment(stream.model().jointLimit(),q,v,a,
                                                 plan.predicted_jerks[k],config.mpc.dt).valid);
            for(int i=1;i<=config.cbf.prediction.segment_samples;++i)
            {
                const double t=config.mpc.dt*i/config.cbf.prediction.segment_samples;
                auto sample=q;
                sample[0]+=v[0]*t+a[0]*t*t/2+plan.predicted_jerks[k][0]*t*t*t/6;
                EXPECT_GE(provider->clearance(sample),-config.cbf.prediction.tolerance_m-1e-12);
            }
            q=plan.predicted_knots[k];v=plan.predicted_velocities[k];a=plan.predicted_accelerations[k];
        }
        if(values){expected_knots=plan.predicted_knots;expected_batches=provider->batches;}
        else
        {
            EXPECT_LT(provider->batches,expected_batches);
            ASSERT_EQ(plan.predicted_knots.size(),expected_knots.size());
            for(size_t k=0;k<expected_knots.size();++k)
                EXPECT_LE(jointMaxAbsDiff(plan.predicted_knots[k],expected_knots[k]),1e-12);
        }
        EXPECT_EQ(stream.estimator().commandPosition(),initial);
    }
}

TEST(HpipmPrediction, HardRestorationIsBoundedAndNeverCommitsAnImpossiblePlan)
{
    MicroiMPC stream;
    setupProviderTest(stream);
    auto config = stream.config();
    config.cbf.prediction.feasibility_recovery = true;
    ASSERT_TRUE(stream.configure(config));
    auto options = test::cellOptions();
    options.load_flange_tools = false;
    ASSERT_TRUE(stream.loadScene(collision::SceneLoader::resolveSceneDir(), options));
    JointPosition q{};
    std::copy_n(robot_model::kDefaultC12aPark, 6, q.begin());
    stream.reset(q);
    ASSERT_TRUE(stream.setGoal(q));
    auto provider = std::make_shared<ProbeGeometryProvider>();
    provider->impossible_prediction = true;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
    const auto before = mpc::hpipmDiagnostics();
    auto result = stream.prepareStep();
    const auto after = mpc::hpipmDiagnostics();
    EXPECT_FALSE(result);
    EXPECT_EQ(after.calls - before.calls, 2u);
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    EXPECT_EQ(stream.lastPredictionForAudit(), nullptr);
}

TEST(HpipmPrediction, RiccatiUsesActualReferenceAndRejectsUnsafeOverride)
{
    auto l = oneAxis();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 4;
    c.reference_mode = mpc::ReferenceMode::kPSF;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    reference::NominalState target;
    target.position[0] = .1;
    ref.setStateReference(std::vector<reference::NominalState>(4, target));
    mpc::MPCSolver automatic(c, l);
    auto out = automatic.compute(e, ref, 0);
    ASSERT_TRUE(out) << out.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 1);
    c.hpipm_riccati_algorithm = 0;
    mpc::MPCSolver classical(c, l);
    auto baseline = classical.compute(e, ref, 0);
    ASSERT_TRUE(baseline) << baseline.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 0);
    EXPECT_NEAR(out.value.objective_value, baseline.value.objective_value, 1e-9);
    EXPECT_NEAR(out.value.next_jerk[0], baseline.value.next_jerk[0], 1e-7);
    JointPosition goal{};
    goal[0] = .1;
    ref.setSetpoint(goal, 4);
    ASSERT_TRUE(automatic.compute(e, ref, 0));
    EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 0);
    c.hpipm_riccati_algorithm = 1;
    mpc::MPCSolver square_root(c, l);
    out = square_root.compute(e, ref, 0);
    EXPECT_FALSE(out);
    EXPECT_NE(out.message.find("positive definite"), std::string::npos);
}

TEST(HpipmPrediction, PartialCondensingPreservesKnotAndInteriorHardRowsAcrossCompactShapes)
{
    for (bool track : {false, true})
        for (bool compact : {false, true})
            for (int condensed : {1, 2, 3, 4, 6})
            {
                auto l = oneAxis();
                l.jerk_max[0] = 10;
                auto b = geometryConfig();
                b.max_rows = 3;
                b.prediction.compact_qp = compact;
                b.prediction.segment_samples = 4;
                mpc::MpcConfig c;
                c.qp_backend = mpc::QpBackend::kHpipm;
                c.horizon = 6;
                c.dt = .1;
                c.reference_mode = track ? mpc::ReferenceMode::kPSF : mpc::ReferenceMode::kRegulate;
                c.weight_tracking = 100;
                c.weight_velocity = .1;
                c.weight_acceleration = .1;
                c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
                c.solver_eps_abs = c.solver_eps_rel = 1e-9;
                estimation::StateEstimator e(c.dt);
                JointPosition q{}, v{}, a{}, goal{};
                q[0] = 1;
                v[0] = .01;
                a[0] = -.02;
                goal[0] = 1.1;
                e.setCommandState(q, v, a);
                reference::ReferenceBuffer ref;
                if (track)
                {
                    reference::NominalState state;
                    state.position = goal;
                    ref.setStateReference(std::vector<reference::NominalState>(6, state));
                }
                else
                    ref.setSetpoint(goal, 6);
                mpc::MPCSolver full(c, l, b);
                c.hpipm_condensed_horizon = condensed;
                mpc::MPCSolver reduced(c, l, b);
                std::vector<mpc::GeometryKnot> geometry(24);
                for (bool populated : {false, true, false, true})
                {
                    for (auto& knot : geometry)
                    {
                        knot.anchor = q;
                        knot.rows.clear();
                        if (populated) knot.rows = {wall(1.015, 1), wall(1.02, 1)};
                    }
                    // Interior samples carry a distinct, tighter hard plane.
                    if (populated) geometry[6 + 5 * 3 + 1].rows = {wall(1.012, 1)};
                    const auto old = full.computePrediction(e, ref, 0, geometry, .5);
                    const auto next = reduced.computePrediction(e, ref, 0, geometry, .5);
                    ASSERT_TRUE(old) << old.message;
                    ASSERT_TRUE(next) << next.message << " track=" << track << " compact=" << compact
                                      << " Nc=" << condensed;
                    EXPECT_EQ(mpc::hpipmDiagnostics().condensed_horizon, condensed);
                    EXPECT_EQ(old.value.active_cbf_rows, next.value.active_cbf_rows);
                    EXPECT_NEAR(old.value.objective_value, next.value.objective_value, 1e-6);
                    for (int k = 0; k < 6; ++k)
                    {
                        EXPECT_NEAR(old.value.predicted_knots[k][0], next.value.predicted_knots[k][0], 1e-7);
                        EXPECT_NEAR(old.value.predicted_jerks[k][0], next.value.predicted_jerks[k][0], 1e-5);
                    }
                }
            }
}

TEST(HpipmPrediction, IdentityDualWarmStartSurvivesReorderCompactionShiftAndCondensing)
{
    for (int condensed : {0, 2})
    {
        auto l = oneAxis();
        l.jerk_max[0] = 10;
        auto b = geometryConfig();
        b.max_rows = 3;
        b.prediction.compact_qp = true;
        mpc::MpcConfig c;
        c.qp_backend = mpc::QpBackend::kHpipm;
        c.horizon = 4;
        c.dt = .1;
        c.weight_tracking = 100;
        c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
        c.hpipm_condensed_horizon = condensed;
        c.solver_eps_abs = c.solver_eps_rel = 1e-8;
        mpc::MPCSolver primal(c, l, b);
        c.hpipm_dual_warm_start = true;
        mpc::MPCSolver dual(c, l, b);
        estimation::StateEstimator e(c.dt);
        JointPosition q{};
        e.reset(q);
        reference::ReferenceBuffer ref;
        JointPosition goal{};
        goal[0] = .02;
        ref.setSetpoint(goal, 4);
        std::vector<mpc::GeometryKnot> geometry(8);
        auto tight = wall(.008, 0);
        tight.pair_key = "tight";
        auto loose = wall(.012, 0);
        loose.pair_key = "loose";
        for (auto& knot : geometry) knot.rows = {tight, loose};
        const auto before = mpc::hpipmDiagnostics().dual_matches;
        for (int pass = 0; pass < 5; ++pass)
        {
            if (pass == 1)
                for (auto& knot : geometry) std::reverse(knot.rows.begin(), knot.rows.end());
            if (pass == 2)
                for (auto& knot : geometry) knot.rows.erase(knot.rows.begin());
            if (pass == 3)
            {
                q[0] = .0001;
                e.setCommandState(q, {}, {});
                for (auto& knot : geometry)
                {
                    knot.anchor = q;
                    for (auto& row : knot.rows) row.h -= .0001;
                }
            }
            if (pass == 4)
                for (auto& knot : geometry)
                    for (auto& row : knot.rows)
                    {
                        row.grad[0] *= -1;
                        row.h = .008;
                    }
            ASSERT_TRUE(primal.initialPrediction(e, ref, 0));
            ASSERT_TRUE(dual.initialPrediction(e, ref, 0));
            const auto old = primal.computePrediction(e, ref, 0, geometry, .1);
            const auto next = dual.computePrediction(e, ref, 0, geometry, .1);
            ASSERT_TRUE(old) << old.message;
            ASSERT_TRUE(next) << next.message << " pass=" << pass << " Nc=" << condensed;
            EXPECT_NEAR(old.value.objective_value, next.value.objective_value, 1e-6);
            EXPECT_NEAR(old.value.next_jerk[0], next.value.next_jerk[0], 1e-5);
        }
        EXPECT_GT(mpc::hpipmDiagnostics().dual_matches, before);
        // A failed problem invalidates multipliers before the next solve.
        geometry[0].rows[0].h = -100;
        EXPECT_FALSE(dual.computePrediction(e, ref, 0, geometry, .1));
        geometry[0].rows[0].h = .008;
        ASSERT_TRUE(dual.computePrediction(e, ref, 0, geometry, .1));
        EXPECT_EQ(mpc::hpipmDiagnostics().warm_start_level, 1);
    }
}

TEST(HpipmPrediction, NativeAlgorithmConfigurationIsValidated)
{
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    for (int invalid : {-2, 2})
    {
        c.hpipm_riccati_algorithm = invalid;
        EXPECT_FALSE(mpc::HpipmSolver::validate(c, {}));
    }
    c.hpipm_riccati_algorithm = -1;
    for (int invalid : {-1, c.horizon + 1})
    {
        c.hpipm_condensed_horizon = invalid;
        EXPECT_FALSE(mpc::HpipmSolver::validate(c, {}));
    }
    c.hpipm_condensed_horizon = 0;
    for (double invalid : {-0.01, 1., std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()})
    {
        c.hpipm_acceleration_cost_shift = invalid;
        EXPECT_FALSE(mpc::HpipmSolver::validate(c, {}));
    }
}

TEST(HpipmAcceleration, CostRedistributionPreservesTrackingAndRegulationWithZeroJerkPenalty)
{
    for (bool track : {false, true})
        for (int horizon : {1, 5, 32})
            for (double jerk_limit : {2., 200.})
                for (bool scaled : {false, true})
                {
                    SCOPED_TRACE(::testing::Message() << track << " N=" << horizon << " j=" << jerk_limit
                                                     << " scaled=" << scaled);
                    auto limits = oneAxis();
                    limits.jerk_max[0] = jerk_limit;
                    mpc::MpcConfig c;
                    c.qp_backend = mpc::QpBackend::kHpipm;
                    c.reference_mode = track ? mpc::ReferenceMode::kPSF : mpc::ReferenceMode::kRegulate;
                    c.horizon = horizon;
                    c.dt = .05;
                    c.weight_jerk = c.weight_track_jerk = 0;
                    c.weight_velocity = c.weight_track_velocity = 2;
                    c.weight_acceleration = c.weight_track_acceleration = .5;
                    c.solver_eps_abs = c.solver_eps_rel = 1e-10;
                    c.max_solver_iterations = 100;
                    c.hpipm_state_scaling = scaled;
                    estimation::StateEstimator e(c.dt);
                    JointPosition q{}, v{}, a{}, goal{};
                    q[0] = .15;
                    v[0] = .03;
                    a[0] = -.02;
                    goal[0] = .21;
                    e.setCommandState(q, v, a);
                    reference::ReferenceBuffer ref;
                    if (track)
                    {
                        std::vector<reference::NominalState> samples(horizon);
                        for (int k = 0; k < horizon; ++k)
                        {
                            const double t = (k + 1) * c.dt;
                            samples[k].position[0] = q[0] + v[0]*t + a[0]*t*t/2 + .3*t*t*t/6;
                            samples[k].velocity[0] = v[0] + a[0]*t + .3*t*t/2;
                            samples[k].acceleration[0] = a[0] + .3*t;
                        }
                        ref.setStateReference(samples);
                    }
                    else ref.setSetpoint(goal, horizon);
                    mpc::HpipmSolver original(c, limits, {});
                    const auto baseline = original.solve(e, ref, 0, {}, .1);
                    ASSERT_TRUE(baseline) << baseline.message;
                    EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 0);
                    for (double fraction : {.2, .5, .8})
                    {
                        c.hpipm_acceleration_cost_shift = fraction;
                        mpc::HpipmSolver redistributed(c, limits, {});
                        const auto out = redistributed.solve(e, ref, 0, {}, .1);
                        ASSERT_TRUE(out) << out.message;
                        EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 1);
                        EXPECT_NEAR(out.value.objective_value, baseline.value.objective_value, 1e-8);
                        for (int k = 0; k < horizon; ++k)
                        {
                            EXPECT_NEAR(out.value.predicted_jerks[k][0], baseline.value.predicted_jerks[k][0], 1e-4);
                            EXPECT_NEAR(out.value.predicted_knots[k][0], baseline.value.predicted_knots[k][0], 1e-7);
                            EXPECT_NEAR(out.value.predicted_velocities[k][0], baseline.value.predicted_velocities[k][0], 1e-6);
                            EXPECT_NEAR(out.value.predicted_accelerations[k][0], baseline.value.predicted_accelerations[k][0], 1e-5);
                        }
                    }
                }
}

TEST(HpipmAcceleration, CostRedistributionRetainsInteriorRowsAndColdRestoration)
{
    auto limits = oneAxis();
    limits.jerk_max[0] = 20;
    auto b = geometryConfig();
    b.prediction.segment_samples = 4;
    b.prediction.compact_qp = true;
    b.max_rows = 2;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.reference_mode = mpc::ReferenceMode::kPSF;
    c.horizon = 16;
    c.dt = .05;
    c.weight_tracking = 1000;
    c.weight_track_jerk = 0;
    c.solver_eps_abs = c.solver_eps_rel = 1e-9;
    c.max_solver_iterations = 100;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{};
    q[0] = .01;
    v[0] = .02;
    a[0] = -.01;
    e.setCommandState(q, v, a);
    reference::NominalState target;
    target.position[0] = .08;
    target.velocity[0] = .01;
    target.acceleration[0] = .02;
    reference::ReferenceBuffer ref;
    ref.setStateReference(std::vector<reference::NominalState>(c.horizon, target));
    std::vector<mpc::GeometryKnot> geometry(c.horizon * 4);
    for (auto& g : geometry)
    {
        g.anchor = q;
        g.rows = {wall(.03, q[0]), wall(.06, q[0])};
    }
    mpc::HpipmSolver original(c, limits, b);
    const auto baseline = original.solve(e, ref, 0, geometry, .2);
    ASSERT_TRUE(baseline) << baseline.message;
    for (int condensed : {0, 4})
        for (bool scaled : {false, true})
        {
            c.hpipm_acceleration_cost_shift = .5;
            c.hpipm_condensed_horizon = condensed;
            c.hpipm_state_scaling = scaled;
            mpc::HpipmSolver solver(c, limits, b);
            const auto out = solver.solve(e, ref, 0, geometry, .2);
            ASSERT_TRUE(out) << out.message;
            EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 1);
            EXPECT_NEAR(out.value.objective_value, baseline.value.objective_value, 1e-6);
            for (int k = 0; k < c.horizon; ++k)
            {
                EXPECT_NEAR(out.value.predicted_knots[k][0], baseline.value.predicted_knots[k][0], 1e-6);
                EXPECT_LE(out.value.predicted_knots[k][0], .03 + 1e-8);
                for (int probe = 1; probe < 4; ++probe)
                {
                    const double tau = c.dt * probe / 4;
                    const double position = (k ? out.value.predicted_knots[k-1][0] : q[0]) +
                        (k ? out.value.predicted_velocities[k-1][0] : v[0]) * tau +
                        (k ? out.value.predicted_accelerations[k-1][0] : a[0]) * tau*tau/2 +
                        out.value.predicted_jerks[k][0] * tau*tau*tau/6;
                    EXPECT_LE(position, .03 + 1e-8);
                }
            }
            // Cold restoration keeps its own projection objective and must
            // not inherit the preceding solve's state/input cross terms.
            c.hpipm_acceleration_cost_shift = 0;
            mpc::HpipmSolver restore_baseline(c, limits, b);
            const auto plain = restore_baseline.solve(e, ref, 0, geometry, .2, true);
            const auto restored = solver.solve(e, ref, 0, geometry, .2, true);
            ASSERT_TRUE(plain) << plain.message;
            ASSERT_TRUE(restored) << restored.message;
            for (int k = 0; k < c.horizon; ++k)
                EXPECT_NEAR(restored.value.predicted_jerks[k][0], plain.value.predicted_jerks[k][0], 1e-7);
        }
}

TEST(HpipmAcceleration, CostRedistributionDoesNotInventPositiveUnweightedStateCosts)
{
    auto limits = oneAxis();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.reference_mode = mpc::ReferenceMode::kPSF;
    c.horizon = 4;
    c.weight_track_velocity = 0;
    c.weight_track_acceleration = .5;
    c.weight_track_jerk = 0;
    c.hpipm_acceleration_cost_shift = .5;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    reference::NominalState target;
    target.position[0] = .01;
    ref.setStateReference(std::vector<reference::NominalState>(c.horizon, target));
    mpc::HpipmSolver automatic(c, limits, {});
    ASSERT_TRUE(automatic.solve(e, ref, 0, {}, .1));
    EXPECT_EQ(mpc::hpipmDiagnostics().riccati_algorithm, 0);
    c.hpipm_riccati_algorithm = 1;
    mpc::HpipmSolver forced(c, limits, {});
    const auto rejected = forced.solve(e, ref, 0, {}, .1);
    EXPECT_FALSE(rejected);
    EXPECT_NE(rejected.message.find("positive definite"), std::string::npos);
}

TEST(HpipmPrediction, UnevenPartialBlocksMatchFullSixAxisCoupledPlanes)
{
    const auto limits = robot_model::getJbtC12aDefaultLimits();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.reference_mode = mpc::ReferenceMode::kPSF;
    c.horizon = 9;
    c.dt = .032;
    c.solver_eps_abs = c.solver_eps_rel = 1e-8;
    auto b = geometryConfig();
    b.max_rows = 2;
    b.prediction.segment_samples = 3;
    b.prediction.compact_qp = true;
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{}, v{}, a{};
    v[0] = .01;
    a[1] = -.01;
    estimator.setCommandState(q, v, a);
    reference::NominalState state;
    for (size_t j = 0; j < limits.dof; ++j) state.position[j] = .05;
    reference::ReferenceBuffer reference;
    reference.setStateReference(std::vector<reference::NominalState>(9, state));
    std::vector<mpc::GeometryKnot> geometry(27);
    for (size_t k = 0; k < geometry.size(); ++k)
    {
        cbf::CbfRow plane;
        plane.active = true;
        plane.pair_key = "coupled_plane";
        plane.h = k >= 9 ? .012 : .015;
        for (size_t j = 0; j < limits.dof; ++j) plane.grad[j] = -double(j + 1) / 6;
        geometry[k].rows.push_back(plane);
    }
    mpc::MPCSolver full(c, limits, b);
    const auto old = full.computePrediction(estimator, reference, 0, geometry, .1);
    ASSERT_TRUE(old) << old.message;
    for (int reduced_horizon : {1, 2, 4, 7})
    {
        c.hpipm_condensed_horizon = reduced_horizon;
        c.hpipm_dual_warm_start = true;
        mpc::MPCSolver reduced(c, limits, b);
        for (int repeat = 0; repeat < 2; ++repeat)
        {
            const auto result = reduced.computePrediction(estimator, reference, 0, geometry, .1);
            ASSERT_TRUE(result) << result.message << " Nc=" << reduced_horizon;
            EXPECT_EQ(result.value.active_cbf_rows, old.value.active_cbf_rows);
            EXPECT_NEAR(result.value.objective_value, old.value.objective_value, 1e-6);
            for (int k = 0; k < 9; ++k)
            {
                EXPECT_LT(jointMaxAbsDiff(result.value.predicted_knots[k], old.value.predicted_knots[k]), 1e-7);
                EXPECT_LT(jointMaxAbsDiff(result.value.predicted_jerks[k], old.value.predicted_jerks[k]), 1e-4);
            }
        }
    }
}

TEST(HpipmAcceleration, CapturesBoundedPhysicalProblemsAndReplaysTheExactSeed)
{
    auto l = oneAxis();
    auto b = geometryConfig();
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 4;
    c.dt = .1;
    c.weight_jerk = .01;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{}, goal{};
    q[0] = .01;
    v[0] = .02;
    a[0] = -.01;
    goal[0] = .1;
    e.setCommandState(q, v, a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(goal, c.horizon);
    std::vector<mpc::GeometryKnot> geometry(c.horizon);
    for (auto& g : geometry)
    {
        g.anchor = q;
        g.rows = {wall(.03, q[0])};
    }
    mpc::HpipmSolver original(c, l, b);
    ASSERT_TRUE(original.initialPrediction(e, ref, 0));
    mpc::captureHpipmReplay(1);
    const auto first = original.solve(e, ref, 0, geometry, .1);
    ASSERT_TRUE(first) << first.message;
    ASSERT_TRUE(original.solve(e, ref, 0, geometry, .1));
    const auto records = mpc::takeHpipmReplay();
    ASSERT_EQ(records.size(), 1);
    const auto& p = records.front();
    EXPECT_EQ(p.position, q);
    EXPECT_EQ(p.velocity, v);
    EXPECT_EQ(p.acceleration, e.commandAcceleration());
    EXPECT_EQ(p.geometry.size(), geometry.size());
    EXPECT_EQ(p.geometry.front().rows.front().pair_key, "test_wall");
    mpc::HpipmSolver replay(p.config, p.limits, p.cbf);
    ASSERT_TRUE(replay.setReplaySeed(p.normalized_seed));
    const auto result = replay.solve(e, ref, 0, p.geometry, p.trust_region_rad);
    ASSERT_TRUE(result) << result.message;
    EXPECT_DOUBLE_EQ(first.value.objective_value, result.value.objective_value);
    EXPECT_EQ(first.value.predicted_jerks, result.value.predicted_jerks);
    mpc::HpipmSolver exact(p.config, p.limits, p.cbf);
    const auto direct = exact.replay(p);
    ASSERT_TRUE(direct) << direct.message;
    EXPECT_EQ(first.value.predicted_jerks, direct.value.predicted_jerks);
    EXPECT_TRUE(mpc::takeHpipmReplay().empty());
    EXPECT_FALSE(replay.setReplaySeed({}));
}

TEST(HpipmAcceleration, ScalingAndReachabilityPreserveActiveHardConstraints)
{
    auto l = oneAxis();
    l.jerk_max[0] = 20;
    l.acceleration_max[0] = 15;
    l.velocity_max[0] = 3;
    auto b = geometryConfig();
    b.prediction.compact_qp = true;
    b.prediction.segment_samples = 4;
    b.max_rows = 2;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 8;
    c.dt = .05;
    c.weight_tracking = 1000;
    c.weight_jerk = .0001;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.solver_eps_abs = c.solver_eps_rel = 1e-8;
    c.max_solver_iterations = 80;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{}, goal{};
    q[0] = .01;
    v[0] = .02;
    goal[0] = .08;
    e.setCommandState(q, v, a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(goal, c.horizon);
    std::vector<mpc::GeometryKnot> geometry(c.horizon * 4);
    for (auto& g : geometry)
    {
        g.anchor = q;
        g.rows = {wall(.03, q[0]), wall(.06, q[0])};
    }
    mpc::HpipmSolver baseline(c, l, b);
    const auto original = baseline.solve(e, ref, 0, geometry, .2);
    ASSERT_TRUE(original) << original.message;
    for (bool scaled : {false, true})
        for (bool reachable : {false, true})
            for (int condensed : {0, 4})
            {
                c.hpipm_state_scaling = scaled;
                c.hpipm_reachable_screening = reachable;
                c.hpipm_condensed_horizon = condensed;
                mpc::HpipmSolver solver(c, l, b);
                const auto before = mpc::hpipmDiagnostics();
                const auto result = solver.solve(e, ref, 0, geometry, .2);
                ASSERT_TRUE(result) << result.message;
                EXPECT_NEAR(result.value.objective_value, original.value.objective_value, 1e-5);
                for (int k = 0; k < c.horizon; ++k)
                {
                    EXPECT_NEAR(result.value.predicted_knots[k][0], original.value.predicted_knots[k][0], 1e-6);
                    EXPECT_LE(result.value.predicted_knots[k][0], .03 + 1e-8);
                }
                if (reachable) EXPECT_GT(mpc::hpipmDiagnostics().reachable_rows_removed, before.reachable_rows_removed);
            }
}

TEST(HpipmConstraintGeneration, RecoversOmittedKnotAndInteriorRowsWithoutRelaxation)
{
    auto l = oneAxis();
    l.jerk_max[0] = 20;
    l.acceleration_max[0] = 15;
    auto b = geometryConfig();
    b.prediction.compact_qp = true;
    b.prediction.segment_samples = 4;
    b.max_rows = 2;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 8;
    c.dt = .05;
    c.weight_tracking = 1000;
    c.weight_jerk = .0001;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.solver_eps_abs = c.solver_eps_rel = 1e-8;
    c.max_solver_iterations = 80;
    estimation::StateEstimator e(c.dt);
    JointPosition q{}, v{}, a{}, goal{};
    q[0] = .01;
    v[0] = .02;
    goal[0] = .08;
    e.setCommandState(q, v, a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(goal, c.horizon);
    std::vector<mpc::GeometryKnot> geometry(c.horizon * 4);
    for (auto& g : geometry)
    {
        g.anchor = q;
        g.rows = {wall(.03, q[0]), wall(.06, q[0])};
    }
    // A stricter interior constraint cannot be inferred from endpoint rows.
    geometry[c.horizon + 3 * 3 + 1].rows.front() = wall(.018, q[0]);
    mpc::HpipmSolver baseline(c, l, b);
    const auto expected = baseline.solve(e, ref, 0, geometry, .2);
    ASSERT_TRUE(expected) << expected.message;
    c.hpipm_constraint_generation = true;
    c.hpipm_constraint_margin_m = 0;
    for (int refinements : {0, 1})
        for (int condensed : {0, 4})
        {
            c.hpipm_constraint_max_refinements = refinements;
            c.hpipm_condensed_horizon = condensed;
            mpc::HpipmSolver solver(c, l, b);
            const auto before = mpc::hpipmDiagnostics();
            const auto result = solver.solve(e, ref, 0, geometry, .2);
            ASSERT_TRUE(result) << result.message;
            const auto after = mpc::hpipmDiagnostics();
            EXPECT_GT(after.ipm_calls - before.ipm_calls, 1);
            if (refinements == 0)
                EXPECT_GT(after.constraint_full_fallbacks, before.constraint_full_fallbacks);
            else
                EXPECT_GT(after.constraint_refinements, before.constraint_refinements);
            EXPECT_NEAR(result.value.objective_value, expected.value.objective_value, 1e-5);
            for (int k = 0; k < c.horizon; ++k)
                EXPECT_NEAR(result.value.predicted_knots[k][0], expected.value.predicted_knots[k][0], 1e-6);
            EXPECT_GE(result.value.min_predicted_h, -b.prediction.tolerance_m);
        }
}

TEST(HpipmConstraintGeneration, FullRowRepairAvoidsRepeatedIpmButDoesNotClaimOptimality)
{
    auto c = mpc::MpcConfig{};
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1; c.dt = .1; c.max_solver_iterations = 80;
    c.weight_tracking = 1000;
    c.weight_velocity = c.weight_acceleration = c.weight_jerk = 0;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.hpipm_constraint_generation = true;
    c.hpipm_constraint_margin_m = 0;
    auto b = geometryConfig();
    b.prediction.segment_samples = 1;
    b.prediction.compact_qp = true;
    estimation::StateEstimator estimator(c.dt);
    estimator.reset({});
    JointPosition goal{};goal[0]=.1;
    reference::ReferenceBuffer reference;reference.setSetpoint(goal,1);
    std::vector<mpc::GeometryKnot> geometry(1);
    geometry[0].rows={wall(.0001,0)};
    const auto limits=oneAxis();
    mpc::HpipmSolver exact(c,limits,b);
    auto before=mpc::hpipmDiagnostics();
    const auto optimal=exact.solve(estimator,reference,0,geometry,.1);
    ASSERT_TRUE(optimal)<<optimal.message;
    EXPECT_GT(mpc::hpipmDiagnostics().ipm_calls-before.ipm_calls,1u);
    EXPECT_TRUE(optimal.value.solver_converged);

    b.prediction.accept_primal_feasible_qp=true;
    c.hpipm_primal_polish_iterations=32;
    mpc::HpipmSolver repaired(c,limits,b);
    before=mpc::hpipmDiagnostics();
    const auto proposal=repaired.solve(estimator,reference,0,geometry,.1);
    const auto after=mpc::hpipmDiagnostics();
    ASSERT_TRUE(proposal)<<proposal.message;
    EXPECT_EQ(after.ipm_calls-before.ipm_calls,1u);
    EXPECT_GT(after.primal_polish_projections-before.primal_polish_projections,0u);
    EXPECT_EQ(after.constraint_refinements-before.constraint_refinements,0u);
    EXPECT_EQ(proposal.value.solver_status,0); // the smaller native QP converged
    EXPECT_FALSE(proposal.value.solver_converged);
    EXPECT_GT(proposal.value.active_cbf_rows,0);
    EXPECT_GE(proposal.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
    EXPECT_LE(proposal.value.predicted_knots[0][0],.0001+1e-11);
    EXPECT_TRUE(safety::checkCubicSegment(limits,JointPosition{},JointPosition{},JointPosition{},
                                        proposal.value.predicted_jerks[0],c.dt).valid);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});

    // Mutually inconsistent original rows cannot be authorized by a bounded
    // repair, even though the initial working set has a feasible solution.
    auto lower=wall(-.0002,0);lower.grad[0]=1;lower.pair_key="lower_wall";
    geometry[0].rows.push_back(lower);
    b.max_rows=2;
    c.hpipm_primal_polish_iterations=1;
    mpc::HpipmSolver impossible(c,limits,b);
    before=mpc::hpipmDiagnostics();
    EXPECT_FALSE(impossible.solve(estimator,reference,0,geometry,.1));
    EXPECT_GT(mpc::hpipmDiagnostics().constraint_full_fallbacks,before.constraint_full_fallbacks);
    EXPECT_GE(mpc::hpipmDiagnostics().ipm_calls-before.ipm_calls,2u);
    EXPECT_EQ(estimator.commandPosition(),JointPosition{});
}

TEST(HpipmConstraintGeneration, FailedWorkingSetRepairRestoresPrimalAndResolvesStateBounds)
{
    auto limits=oneAxis();limits.acceleration_max[0]=.01;
    auto c=mpc::MpcConfig{};
    c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=2;c.dt=.1;c.max_solver_iterations=80;
    c.solver_eps_abs=c.solver_eps_rel=1e-8;
    c.weight_tracking=1000;c.weight_velocity=c.weight_acceleration=c.weight_jerk=0;
    c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
    c.hpipm_constraint_generation=true;c.hpipm_constraint_margin_m=0;
    c.hpipm_primal_polish_iterations=1;
    auto b=geometryConfig();b.prediction.segment_samples=1;b.prediction.compact_qp=true;
    b.prediction.accept_primal_feasible_qp=true;
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{},v{},a{},goal{};v[0]=.001;a[0]=-.01;goal[0]=.1;
    estimator.setCommandState(q,v,a);
    reference::ReferenceBuffer reference;reference.setSetpoint(goal,2);
    std::vector<mpc::GeometryKnot> geometry(2);geometry.back().rows={wall(.000001,0)};
    for(int condensed:{0,1})
    {
        SCOPED_TRACE(condensed);
        c.hpipm_condensed_horizon=condensed;
        auto full_config=c;full_config.hpipm_constraint_generation=false;
        full_config.hpipm_primal_polish_iterations=0;
        auto full_cbf=b;full_cbf.prediction.accept_primal_feasible_qp=false;
        mpc::HpipmSolver full(full_config,limits,full_cbf);
        const auto expected=full.solve(estimator,reference,0,geometry,.1);
        ASSERT_TRUE(expected)<<expected.message;
        mpc::HpipmSolver solver(c,limits,b);
        const auto before=mpc::hpipmDiagnostics();
        const auto result=solver.solve(estimator,reference,0,geometry,.1);
        const auto after=mpc::hpipmDiagnostics();
        ASSERT_TRUE(result)<<result.message<<" ipm="<<(after.ipm_calls-before.ipm_calls)
                           <<" full="<<(after.constraint_full_fallbacks-before.constraint_full_fallbacks);
        EXPECT_GT(after.primal_polish_projections,before.primal_polish_projections);
        EXPECT_GT(after.constraint_full_fallbacks,before.constraint_full_fallbacks);
        EXPECT_GE(after.ipm_calls-before.ipm_calls,2u);
        EXPECT_TRUE(result.value.solver_converged);
        EXPECT_NEAR(result.value.objective_value,expected.value.objective_value,1e-6);
        EXPECT_LE(result.value.predicted_knots.back()[0],.000001+1e-11);
        auto position=q,velocity=v,acceleration=a;
        for(int k=0;k<2;++k)
        {
            EXPECT_TRUE(safety::checkCubicSegment(limits,position,velocity,acceleration,
                                                 result.value.predicted_jerks[k],c.dt).valid);
            position=result.value.predicted_knots[k];velocity=result.value.predicted_velocities[k];
            acceleration=result.value.predicted_accelerations[k];
        }
        EXPECT_EQ(estimator.commandPosition(),q);
        EXPECT_EQ(estimator.commandAcceleration(),a);
    }
}

TEST(HpipmConstraintGeneration, WorkingSetRepairUsesObjectiveMetricAcrossDifferentJerkScales)
{
    auto limits=oneAxis();limits.dof=2;
    limits.position_min[1]=-10;limits.position_max[1]=10;limits.velocity_max[1]=10;
    limits.acceleration_max[1]=10;limits.jerk_max[1]=20;
    auto c=mpc::MpcConfig{};
    c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=1;c.dt=.1;c.max_solver_iterations=80;
    c.weight_tracking=1000;c.weight_velocity=c.weight_acceleration=c.weight_jerk=0;
    c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
    c.solver_eps_abs=c.solver_eps_rel=1e-8;
    auto b=geometryConfig();b.prediction.segment_samples=1;b.prediction.compact_qp=true;b.max_rows=7;
    estimation::StateEstimator estimator(c.dt);estimator.reset({});
    JointPosition goal{};goal[0]=.0001;goal[1]=.0002;
    reference::ReferenceBuffer reference;reference.setSetpoint(goal,1);
    auto coupled=wall(.00015,0);coupled.grad[1]=-1;
    std::vector<mpc::GeometryKnot> geometry(1);geometry[0].rows={coupled};
    mpc::HpipmSolver full(c,limits,b);
    const auto optimal=full.solve(estimator,reference,0,geometry,.1);
    ASSERT_TRUE(optimal)<<optimal.message;
    c.hpipm_constraint_generation=true;c.hpipm_constraint_margin_m=0;
    c.hpipm_primal_polish_iterations=1;b.prediction.accept_primal_feasible_qp=true;
    mpc::HpipmSolver repaired(c,limits,b);
    const auto before=mpc::hpipmDiagnostics();
    const auto result=repaired.solve(estimator,reference,0,geometry,.1);
    ASSERT_TRUE(result)<<result.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().ipm_calls-before.ipm_calls,1u);
    EXPECT_GT(mpc::hpipmDiagnostics().primal_polish_projections,before.primal_polish_projections);
    EXPECT_FALSE(result.value.solver_converged);
    // Equal physical position weights split this correction equally, despite
    // a tenfold difference in the normalized jerk-to-position coefficients.
    EXPECT_NEAR(result.value.predicted_knots[0][0],.000025,5e-8);
    EXPECT_NEAR(result.value.predicted_knots[0][1],.000125,5e-8);
    for(int j=0;j<2;++j)
        EXPECT_NEAR(result.value.predicted_knots[0][j],optimal.value.predicted_knots[0][j],5e-8);
    EXPECT_GE(result.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
    c.hpipm_column_repair_scan=true;
    c.hpipm_primal_polish_iterations=2;
    mpc::HpipmSolver contiguous(c,limits,b);
    const auto vector_before=mpc::hpipmDiagnostics();
    const auto vector_result=contiguous.solve(estimator,reference,0,geometry,.1);
    ASSERT_TRUE(vector_result)<<vector_result.message;
    EXPECT_GT(mpc::hpipmDiagnostics().primal_polish_projections,vector_before.primal_polish_projections);
    EXPECT_GE(vector_result.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
    for(int j=0;j<2;++j)
    {
        EXPECT_NEAR(vector_result.value.predicted_knots[0][j],result.value.predicted_knots[0][j],1e-13);
        EXPECT_NEAR(vector_result.value.predicted_jerks[0][j],result.value.predicted_jerks[0][j],1e-11);
    }
}

TEST(HpipmConstraintGeneration, IterationLimitedWorkingSetRepairCanRetryTheFullTargetQp)
{
    auto limits=oneAxis();limits.acceleration_max[0]=.01;
    auto c=mpc::MpcConfig{};
    c.qp_backend=mpc::QpBackend::kHpipm;c.horizon=2;c.dt=.1;
    c.weight_tracking=1000;c.weight_velocity=c.weight_acceleration=c.weight_jerk=0;
    c.weight_terminal_velocity=c.weight_terminal_acceleration=0;
    c.solver_eps_abs=c.solver_eps_rel=1e-8;
    c.hpipm_constraint_generation=true;c.hpipm_constraint_margin_m=0;
    c.hpipm_primal_polish_iterations=1;
    auto b=geometryConfig();b.prediction.segment_samples=1;b.prediction.compact_qp=true;
    b.prediction.accept_primal_feasible_qp=true;
    estimation::StateEstimator estimator(c.dt);
    JointPosition q{},v{},a{},goal{};v[0]=.001;a[0]=-.01;goal[0]=.1;
    estimator.setCommandState(q,v,a);
    reference::ReferenceBuffer reference;reference.setSetpoint(goal,2);
    std::vector<mpc::GeometryKnot> geometry(2);geometry.back().rows={wall(.000001,0)};
    bool retried=false;
    for(int cap:{1,2,3})
    {
        c.max_solver_iterations=cap;
        mpc::HpipmSolver solver(c,limits,b);
        const auto before=mpc::hpipmDiagnostics();
        const auto result=solver.solve(estimator,reference,0,geometry,.1);
        const auto after=mpc::hpipmDiagnostics();
        if(after.constraint_full_fallbacks>before.constraint_full_fallbacks)
        {
            retried=true;
            EXPECT_GE(after.ipm_calls-before.ipm_calls,2u);
        }
        if(result)
        {
            EXPECT_GE(result.value.min_predicted_h,-1e-9*b.barrier_length_scale_m-1e-14);
            EXPECT_LE(result.value.predicted_knots.back()[0],.000001+1e-11);
        }
        EXPECT_EQ(estimator.commandPosition(),q);
        EXPECT_EQ(estimator.commandAcceleration(),a);
    }
    EXPECT_TRUE(retried);
}

TEST(HpipmConstraintGeneration, OptimalityUsesCurrentFeasibleSeedAndRestorationStaysFull)
{
    const auto l = oneAxis();
    auto b = geometryConfig();
    b.prediction.compact_qp = true;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 4;
    c.dt = .1;
    c.hpipm_optimality_screening = true;
    c.max_solver_iterations = 80;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    ref.setSetpoint({}, c.horizon);
    std::vector<mpc::GeometryKnot> geometry(c.horizon * 2);
    for (auto& g : geometry) g.rows = {wall(.01, 0)};
    mpc::HpipmSolver solver(c, l, b);
    const auto before = mpc::hpipmDiagnostics();
    const auto result = solver.solve(e, ref, 0, geometry, .1);
    ASSERT_TRUE(result) << result.message;
    const auto after = mpc::hpipmDiagnostics();
    EXPECT_GT(after.optimality_feasible_seeds, before.optimality_feasible_seeds);
    EXPECT_GT(after.optimality_rows_removed, before.optimality_rows_removed);
    EXPECT_EQ(after.row_slots, 0);
    for (const auto& q : result.value.predicted_knots) EXPECT_NEAR(q[0], 0, 1e-10);
    const auto restored = solver.solve(e, ref, 0, geometry, .1, true);
    ASSERT_TRUE(restored) << restored.message;
    const auto last = mpc::hpipmDiagnostics();
    EXPECT_EQ(last.optimality_feasible_seeds, after.optimality_feasible_seeds);
    EXPECT_EQ(last.ipm_calls - after.ipm_calls, 1);
    EXPECT_GT(last.row_slots, 0);

    std::vector<JointPosition> bad_seed(c.horizon);
    for (auto& u : bad_seed) u[0] = 1;
    ASSERT_TRUE(solver.setReplaySeed(bad_seed));
    const auto infeasible_start = solver.solve(e, ref, 0, geometry, .1);
    ASSERT_TRUE(infeasible_start) << infeasible_start.message;
    EXPECT_EQ(mpc::hpipmDiagnostics().optimality_feasible_seeds, last.optimality_feasible_seeds);
    EXPECT_GE(infeasible_start.value.min_predicted_h, -b.prediction.tolerance_m);
}

TEST(HpipmConstraintGeneration, RejectsInvalidOptionsAndDoesNotRetryFixedAffineInfeasibility)
{
    auto b = geometryConfig();
    mpc::MpcConfig c;
    c.hpipm_constraint_generation = true;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    b.prediction.compact_qp = true;
    c.hpipm_constraint_margin_m = -1;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    c.hpipm_constraint_margin_m = .005;
    c.hpipm_constraint_max_refinements = 5;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    c.hpipm_constraint_max_refinements = 1;
    c.horizon = 1;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    ref.setSetpoint({}, 1);
    std::vector<mpc::GeometryKnot> geometry(1);
    geometry[0].rows = {wall(-1, 0)};
    mpc::HpipmSolver solver(c, oneAxis(), b);
    const auto before = mpc::hpipmDiagnostics();
    const auto result = solver.solve(e, ref, 0, geometry, .1);
    EXPECT_FALSE(result);
    EXPECT_EQ(result.value.prediction_failure, mpc::PredictionQpFailure::kAffineInfeasible);
    EXPECT_EQ(mpc::hpipmDiagnostics().ipm_calls, before.ipm_calls);
}

TEST(HpipmConstraintGeneration, ContradictoryRowsCannotPassAnInitiallyFeasibleSubset)
{
    auto b = geometryConfig();
    b.max_rows = 2;
    b.prediction.segment_samples = 1;
    b.prediction.compact_qp = true;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1;
    c.dt = 1;
    c.hpipm_constraint_generation = true;
    c.hpipm_constraint_margin_m = 0;
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    ref.setSetpoint({}, 1);
    std::vector<mpc::GeometryKnot> geometry(1);
    auto lower = wall(.04, 0);
    lower.h = -.04;
    lower.grad[0] = 1;
    lower.pair_key = "lower_wall";
    geometry[0].rows = {lower, wall(.02, 0)};
    mpc::HpipmSolver solver(c, oneAxis(), b);
    const auto before = mpc::hpipmDiagnostics();
    const auto result = solver.solve(e, ref, 0, geometry, .2);
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kSolverFailed);
    EXPECT_GE(mpc::hpipmDiagnostics().ipm_calls - before.ipm_calls, 2);
    EXPECT_GT(mpc::hpipmDiagnostics().constraint_refinements, before.constraint_refinements);
}

TEST(HpipmAcceleration, HotStartRequiresSupportedDependencyAndTracksChangingContacts)
{
    mpc::MpcConfig c;
    c.hpipm_hot_start = true;
    auto b = geometryConfig();
    EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    c.hpipm_dual_warm_start = true;
    EXPECT_EQ(mpc::HpipmSolver::validate(c, b).ok(), mpc::hpipmSupportsHotStart());
    if (!mpc::hpipmSupportsHotStart()) return;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 4;
    c.dt = .1;
    c.max_solver_iterations = 80;
    c.weight_jerk = .001;
    auto l = oneAxis();
    estimation::StateEstimator e(c.dt);
    e.reset({});
    reference::ReferenceBuffer ref;
    JointPosition goal{};
    goal[0] = .1;
    ref.setSetpoint(goal, c.horizon);
    mpc::HpipmSolver solver(c, l, b);
    for (int change = 0; change < 5; ++change)
    {
        std::vector<mpc::GeometryKnot> geometry(c.horizon);
        for (auto& g : geometry)
            if (change != 2)
            {
                auto row = wall(change == 3 ? .001 : .01, 0);
                if (change == 3) row.pair_key = "new_contact";
                g.rows.push_back(row);
            }
        auto result = solver.solve(e, ref, 0, geometry, .2);
        ASSERT_TRUE(result) << result.message;
        if (change != 2) EXPECT_LE(result.value.predicted_knots.back()[0], change == 3 ? .001 + 1e-8 : .01 + 1e-8);
        if (change == 1) EXPECT_EQ(mpc::hpipmDiagnostics().warm_start_level, 3);
    }
}

TEST(HpipmAcceleration, ReplayPreservesTimedReferenceExhaustionFallback)
{
    auto limits = oneAxis();
    mpc::MpcConfig config;
    config.qp_backend = mpc::QpBackend::kHpipm;
    config.reference_mode = mpc::ReferenceMode::kPSF;
    config.horizon = 4;
    config.dt = .1;
    estimation::StateEstimator estimator(config.dt);
    JointPosition q{}, v{}, a{};
    q[0] = .25;
    v[0] = .01;
    a[0] = -.02;
    estimator.setCommandState(q, v, a);
    reference::NominalState sample;
    sample.position[0] = .5;
    reference::ReferenceBuffer reference;
    reference.setStateReference({sample});
    mpc::HpipmSolver original(config, limits, {});
    mpc::captureHpipmReplay(1);
    const auto result = original.solve(estimator, reference, 1, {}, 0);
    ASSERT_TRUE(result) << result.message;
    const auto records = mpc::takeHpipmReplay();
    ASSERT_EQ(records.size(), 1);
    mpc::HpipmSolver replay(config, limits, {});
    const auto repeated = replay.replay(records.front());
    ASSERT_TRUE(repeated) << repeated.message;
    EXPECT_EQ(result.value.predicted_jerks, repeated.value.predicted_jerks);
    EXPECT_DOUBLE_EQ(result.value.objective_value, repeated.value.objective_value);
}

TEST(HpipmConstraintGeneration, ReferenceHintSelectsThreatenedInteriorRowsBeforeFirstSolve)
{
    auto b = geometryConfig();
    b.max_rows = 2;
    b.prediction.segment_samples = 4;
    b.prediction.compact_qp = true;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 8;
    c.dt = .1;
    c.weight_tracking = 20;
    c.weight_jerk = .0001;
    c.weight_terminal_velocity = c.weight_terminal_acceleration = 0;
    c.solver_eps_abs = c.solver_eps_rel = 1e-8;
    c.max_solver_iterations = 80;
    estimation::StateEstimator e(c.dt);
    JointPosition q{},v{},a{},goal{};
    q[0] = .01;
    v[0] = .02;
    goal[0] = .08;
    e.setCommandState(q,v,a);
    reference::ReferenceBuffer ref;
    ref.setSetpoint(goal,c.horizon);
    std::vector<mpc::GeometryKnot> geometry(c.horizon*4);
    for (auto& g:geometry) { g.anchor = q; g.rows = {wall(.03,q[0]),wall(.06,q[0])}; }
    geometry[c.horizon+3*3+1].rows.front() = wall(.018,q[0]);
    mpc::HpipmSolver full(c,oneAxis(),b);
    const auto expected = full.solve(e,ref,0,geometry,.2);
    ASSERT_TRUE(expected) << expected.message;
    c.hpipm_constraint_generation = c.hpipm_reference_row_hint = true;
    c.hpipm_constraint_margin_m = 0;
    mpc::HpipmSolver hinted(c,oneAxis(),b);
    const auto before = mpc::hpipmDiagnostics();
    const auto actual = hinted.solve(e,ref,0,geometry,.2);
    ASSERT_TRUE(actual) << actual.message;
    const auto after = mpc::hpipmDiagnostics();
    EXPECT_EQ(after.ipm_calls-before.ipm_calls,1);
    EXPECT_EQ(after.constraint_refinements,before.constraint_refinements);
    EXPECT_NEAR(actual.value.objective_value,expected.value.objective_value,1e-5);
    for (int k=0;k<c.horizon;++k)
        EXPECT_NEAR(actual.value.predicted_knots[k][0],expected.value.predicted_knots[k][0],1e-6);
    EXPECT_GE(actual.value.min_predicted_h,-b.prediction.tolerance_m);
}

TEST(HpipmConstraintGeneration, ReferenceHintIsNotAnAcceptanceCertificate)
{
    auto b = geometryConfig();
    b.prediction.compact_qp = true;
    mpc::HpipmReplayProblem p;
    p.config.qp_backend = mpc::QpBackend::kHpipm;
    p.config.horizon = 4;
    p.config.dt = .1;
    p.config.weight_tracking = 1;
    p.config.weight_jerk = 1000;
    p.config.weight_terminal_velocity = p.config.weight_terminal_acceleration = 0;
    p.config.max_solver_iterations = 80;
    p.config.hpipm_constraint_generation = p.config.hpipm_reference_row_hint = true;
    p.config.hpipm_constraint_margin_m = 0;
    p.limits = oneAxis();
    p.cbf = b;
    p.velocity[0] = .5;
    p.trust_region_rad = .5;
    p.reference.resize(4);
    for (auto& r:p.reference) r.position[0] = .05;
    p.normalized_seed.resize(4);
    for (auto& u:p.normalized_seed) u[0] = -1;
    p.geometry.resize(8);
    for (auto& g:p.geometry) g.rows = {wall(.185,0)};
    // Both the braking seed (q_N=.178667) and reference (.05) are clear,
    // but the unconstrained jerk-regularized optimum approaches q_N=.2.
    mpc::HpipmSolver solver(p.config,p.limits,p.cbf);
    const auto before = mpc::hpipmDiagnostics();
    const auto actual = solver.replay(p);
    ASSERT_TRUE(actual) << actual.message;
    const auto after = mpc::hpipmDiagnostics();
    EXPECT_GT(after.constraint_refinements,before.constraint_refinements);
    EXPECT_GE(actual.value.min_predicted_h,-b.prediction.tolerance_m);
    EXPECT_LE(actual.value.predicted_knots.back()[0],.185+b.prediction.tolerance_m);
    p.config.hpipm_constraint_generation = false;
    EXPECT_FALSE(mpc::HpipmSolver::validate(p.config,b));
}

TEST(HpipmConstraintGeneration, QuadraticHintUsesDynamicsAtKnotsAndInteriorSamples)
{
    for (bool timed : {false,true})
    {
        auto b = geometryConfig();
        b.prediction.compact_qp = true;
        b.prediction.segment_samples = 4;
        mpc::HpipmReplayProblem p;
        p.config.qp_backend = mpc::QpBackend::kHpipm;
        p.config.reference_mode = timed ? mpc::ReferenceMode::kPSF : mpc::ReferenceMode::kRegulate;
        p.config.horizon = 4;
        p.config.dt = .1;
        p.config.weight_tracking = 1;
        p.config.weight_jerk = p.config.weight_track_jerk = 1000;
        p.config.weight_terminal_velocity = p.config.weight_terminal_acceleration = 0;
        p.config.solver_eps_abs = p.config.solver_eps_rel = 1e-8;
        p.config.max_solver_iterations = 80;
        p.limits = oneAxis();
        p.cbf = b;
        p.velocity[0] = .5;
        p.trust_region_rad = .5;
        p.timed_reference = timed;
        p.reference.resize(4);
        for (int k=0;k<4;++k)
        {
            p.reference[k].position[0] = .05;
            p.reference[k].time_s = (k+1)*p.config.dt;
        }
        p.normalized_seed.resize(4);
        for (auto& u:p.normalized_seed) u[0] = -1;
        p.geometry.resize(16);
        for (auto& g:p.geometry) g.rows = {wall(.185,0)};
        // An interior-only wall: reference and braking seed are clear at .375s,
        // but the jerk-penalized minimizer approaches .1875 rad.
        p.geometry[4+3*3+2].rows = {wall(.174,0)};
        mpc::HpipmSolver full(p.config,p.limits,b);
        const auto expected = full.replay(p);
        ASSERT_TRUE(expected) << expected.message;
        p.config.hpipm_constraint_generation = p.config.hpipm_lqr_row_hint = true;
        p.config.hpipm_constraint_margin_m = 0;
        mpc::HpipmSolver hinted(p.config,p.limits,b);
        const auto before = mpc::hpipmDiagnostics();
        const auto result = hinted.replay(p);
        ASSERT_TRUE(result) << result.message;
        const auto after = mpc::hpipmDiagnostics();
        EXPECT_EQ(after.ipm_calls-before.ipm_calls,1);
        EXPECT_EQ(after.constraint_refinements,before.constraint_refinements);
        EXPECT_GE(result.value.min_predicted_h,-b.prediction.tolerance_m);
        EXPECT_NEAR(result.value.objective_value,expected.value.objective_value,1e-5);
        for (int k=0;k<4;++k)
            EXPECT_NEAR(result.value.predicted_knots[k][0],expected.value.predicted_knots[k][0],1e-6);
        p.config.hpipm_constraint_generation = false;
        EXPECT_FALSE(mpc::HpipmSolver::validate(p.config,b));
    }
}

TEST(HpipmPrediction, InitializationOptionsPreserveIndependentHardWallOptimum)
{
    auto l = oneAxis();
    auto b = geometryConfig();
    b.prediction.segment_samples = 1;
    b.prediction.compact_qp = true;
    mpc::MpcConfig c;
    c.qp_backend = mpc::QpBackend::kHpipm;
    c.horizon = 1;
    c.dt = .1;
    c.weight_tracking = 100;
    c.weight_jerk = 1e-5;
    c.solver_eps_abs = 1e-9;
    c.max_solver_iterations = 80;
    estimation::StateEstimator estimator(c.dt);
    JointPosition zero{}, goal{};
    goal[0] = 1;
    estimator.setCommandState(zero, zero, zero);
    reference::ReferenceBuffer reference;
    reference.setReference({goal});
    mpc::GeometryKnot knot;
    knot.anchor = zero;
    knot.rows.push_back(wall(1e-4, 0));
    for (double mu0 : {0., .01, .1, 1.})
        for (int split : {-1, 0, 1})
        {
            c.hpipm_mu0 = mu0;
            c.hpipm_split_step = split;
            mpc::HpipmSolver solver(c, l, b);
            const auto result = solver.solve(estimator, reference, 0, {knot}, 1);
            ASSERT_TRUE(result.ok()) << result.message << " mu0=" << mu0 << " split=" << split;
            // Unconstrained cost decreases up to this wall. With q=j*T^3/6,
            // the independent constrained minimizer is j=0.6, q=0.1 mm.
            EXPECT_NEAR(result.value.next_jerk[0], .6, 1e-4);
            EXPECT_LE(result.value.next_command[0], 1e-4 + b.prediction.tolerance_m);
            EXPECT_NEAR(result.value.next_command[0], result.value.next_jerk[0] * .001 / 6, 1e-12);
            EXPECT_TRUE(result.value.solver_converged);
        }
}

TEST(HpipmPrediction, RejectsNonfiniteOrInvalidInitializationOptions)
{
    mpc::MpcConfig c;
    const cbf::CbfConfig b;
    EXPECT_EQ(c.hpipm_mu0, 0);
    EXPECT_EQ(c.hpipm_split_step, -1);
    for (double value : {-1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    {
        c.hpipm_mu0 = value;
        EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    }
    c.hpipm_mu0 = 0;
    for (int value : {-2, 2})
    {
        c.hpipm_split_step = value;
        EXPECT_FALSE(mpc::HpipmSolver::validate(c, b));
    }
}

TEST(HpipmPrediction, NonlinearRestorationIsExplicitAndValidatesItsProjectionBudget)
{
    mpc::MpcConfig c; c.qp_backend=mpc::QpBackend::kHpipm; c.horizon=3;
    auto b=geometryConfig();
    EXPECT_EQ(b.prediction.nonlinear_restoration_steps,0);
    EXPECT_EQ(b.prediction.restoration_cost_increase_fraction,0);
    b.prediction.nonlinear_restoration_steps=4;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,b));
    b.prediction.correction_projection_iterations=64;
    b.prediction.restoration_cost_increase_fraction=.05;
    EXPECT_TRUE(mpc::HpipmSolver::validate(c,b));
    for(int steps : {-1,9})
    {auto changed=b;changed.prediction.nonlinear_restoration_steps=steps;EXPECT_FALSE(mpc::HpipmSolver::validate(c,changed));}
    for(double fraction : {-1.,.1001,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})
    {auto changed=b;changed.prediction.restoration_cost_increase_fraction=fraction;EXPECT_FALSE(mpc::HpipmSolver::validate(c,changed));}
    auto changed=b;changed.prediction.reuse_feasible_seed=true;changed.prediction.max_iterations=1;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,changed));
    changed=b;changed.prediction.nonlinear_restoration_steps=0;
    EXPECT_FALSE(mpc::HpipmSolver::validate(c,changed));
}

TEST(HpipmPrediction, RestorationMeritNeverExchangesHardClearanceOrBoxFailureForCost)
{
    using runtime_detail::restorationMeritAcceptable;
    // A 2.59% cost increase is admissible only after the raw geometric
    // violation falls substantially, while keeping the original 10 um gate.
    EXPECT_TRUE(restorationMeritAcceptable(4.59320971738,4.71222409248,-3.9856028e-6,-6.6845e-9,4.057e-10,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(4.59320971738,4.71222409248,-3.9856028e-6,-6.6845e-9,4.057e-10,1e-5,0));
    EXPECT_FALSE(restorationMeritAcceptable(1,1.051,-4e-6,0,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(1,1.01,-4e-6,-3e-6,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(1,1.01,0,0,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(1,1.01,-1e-10,0,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(1,1.01,-1e-3,-1.01e-5,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(1,1.01,-1e-3,0,1.01e-9,1e-5,.05));
    const double nan=std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(restorationMeritAcceptable(nan,1,-1e-3,0,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(INFINITY,INFINITY,-1e-3,0,0,1e-5,.05));
    EXPECT_FALSE(restorationMeritAcceptable(1,1,-1e-3,nan,0,1e-5,.05));
}

TEST(HpipmPrediction, ExhaustedScpRestoresCurvedGeometryWithoutSharingRecoveryBetweenInstances)
{
    class Curved final : public collision::PredictionGeometryProvider
    {
    public:
        double center=0, radius=1;
        double value(const JointPosition& q) const {const double d=(q[0]-center)/radius;return .02*(1-d*d);}
        bool supportsClearanceQueries()const noexcept override{return true;}
        Result<double> query(collision::CollisionQuery&,const JointPosition& q,const JointPosition&,
                             std::vector<cbf::CbfRow>& rows)override
        {
            cbf::CbfRow row;row.active=true;row.pair_key="restoration_curve";row.h=value(q);
            row.grad[0]=-.04*(q[0]-center)/(radius*radius);rows={row};
            return Result<double>::success(row.h);
        }
        Result<double> queryClearance(collision::CollisionQuery&,const JointPosition& q,
                                     std::vector<cbf::CbfRow>& rows)override
        {rows.clear();return Result<double>::success(value(q));}
    };
    MicroiMPC free;setupProviderTest(free);
    auto config=free.config();config.mpc.horizon=1;
    config.cbf.prediction.max_iterations=2;
    config.cbf.prediction.minimum_trust_region_rad=1e-10;
    config.cbf.prediction.early_accept=true;
    config.cbf.prediction.correction_projection_iterations=64;
    config.mpc.weight_tracking=1e6;
    config.mpc.weight_velocity=config.mpc.weight_acceleration=0;
    config.mpc.weight_terminal_velocity=config.mpc.weight_terminal_acceleration=0;
    config.mpc.weight_jerk=1e-6;
    JointPosition q{};std::copy_n(robot_model::kDefaultC12aPark,6,q.begin());
    auto goal=q;goal[0]+=.01;
    auto setup=[&](MicroiMPC& c,const MicroiMPCConfig& settings)
    {
        ASSERT_TRUE(c.configure(settings));
        auto options=test::cellOptions();options.load_flange_tools=false;
        ASSERT_TRUE(c.loadScene(collision::SceneLoader::resolveSceneDir(),options));
        c.reset(q);ASSERT_TRUE(c.setGoal(goal));c.capturePredictionForAudit(true);
    };
    setup(free,config);
    auto unrestricted=std::make_shared<ProbeGeometryProvider>();unrestricted->clearance=true;
    ASSERT_TRUE(free.setPredictionGeometryProvider(unrestricted,collision::PredictionGeometryValidation::kProvider));
    auto unfiltered=free.prepareStep();ASSERT_TRUE(unfiltered)<<unfiltered.message;
    const double displacement=std::abs(unfiltered.value.command_rad[0]-q[0]);ASSERT_GT(displacement,1e-10);
    config.cbf.prediction.nonlinear_restoration_steps=4;
    config.cbf.prediction.restoration_cost_increase_fraction=.05;
    MicroiMPC stream;setup(stream,config);
    auto provider=std::make_shared<Curved>();provider->center=q[0];provider->radius=.5*displacement;
    ASSERT_TRUE(stream.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
    auto result=stream.prepareStep();ASSERT_TRUE(result)<<result.message;
    EXPECT_GT(result.value.nonlinear_restorations,0);
    EXPECT_TRUE(result.value.nonlinear_recovery_active);
    EXPECT_TRUE(result.value.projected_geometry_correction);
    ASSERT_NE(stream.lastPredictionForAudit(),nullptr);
    for(const auto& point:stream.lastPredictionForAudit()->predicted_knots)
        EXPECT_GE(provider->value(point),-config.cbf.prediction.tolerance_m);
    EXPECT_EQ(stream.estimator().commandPosition(),q); // prepare cannot commit.
    MicroiMPC other;setup(other,config);
    ASSERT_TRUE(other.setPredictionGeometryProvider(unrestricted,collision::PredictionGeometryValidation::kProvider));
    auto independent=other.prepareStep();ASSERT_TRUE(independent)<<independent.message;
    EXPECT_FALSE(independent.value.nonlinear_recovery_active);
    EXPECT_EQ(independent.value.nonlinear_restorations,0);
    ASSERT_TRUE(stream.setGoal(q));
    auto retargeted=stream.prepareStep();ASSERT_TRUE(retargeted)<<retargeted.message;
    EXPECT_FALSE(retargeted.value.nonlinear_recovery_active);
}
