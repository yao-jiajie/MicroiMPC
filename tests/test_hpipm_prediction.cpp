#include <gtest/gtest.h>

#include "microi_mpc/mpc/hpipm_solver.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "test_support.h"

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
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    EXPECT_GT(out.value.geometry_queries, 3);
    EXPECT_GE(out.value.geometry_iterations, 1);
    EXPECT_GE(out.value.min_geometry_h, -c.cbf.prediction.tolerance_m);
    EXPECT_DOUBLE_EQ(out.value.max_slack, 0);
    ASSERT_TRUE(stream.commitStep(out.value));
    EXPECT_EQ(stream.estimator().commandPosition(), out.value.command_rad);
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

TEST(HpipmPrediction, ProviderInstallRequiresConfiguredPredictionAndScene)
{
    MicroiMPC s;
    EXPECT_FALSE(s.setPredictionGeometryProvider(std::make_shared<ProbeGeometryProvider>()));
    EXPECT_TRUE(s.setPredictionGeometryProvider(nullptr));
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
    for (int malformed : {0, 1, 2, 3})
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
