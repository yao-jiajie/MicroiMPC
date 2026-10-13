#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "scene_dir.h"

using microi_mpc::ErrorCode;
using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{

    /// One playback window: the QP steps per window, not per wire sample.
    constexpr double kDt = 0.032;

    /// What the demos use, and the shortest horizon at which Regulate is worth
    /// testing: with 8 steps and default weights the mode does not converge at
    /// all on a 20 mrad goal (measured: 405 mrad of overshoot, and the limiter
    /// having to drop the jerk box). That fragility belongs in a doc, not in a
    /// test's expectations.
    MicroiMPCConfig regulateConfig()
    {
        MicroiMPCConfig cfg;
        cfg.control_period = kDt;
        cfg.mpc.dt = kDt;
        cfg.mpc.horizon = 16;
        cfg.mpc.weight_tracking = 50.0;
        return cfg;
    }

    /// Frames spanning `seconds` at the control period, so these tests stay
    /// written in seconds and keep their meaning when the period changes.
    size_t framesFor(double seconds) { return static_cast<size_t>(std::lround(seconds / kDt)); }

}  // namespace

TEST(MicroiMPCRuntime, StartsWithoutAGoal)
{
    MicroiMPC stream;
    EXPECT_FALSE(stream.hasGoal());
}

TEST(MicroiMPCRuntime, RejectedCandidateDoesNotCommitCommandState)
{
    MicroiMPC stream;
    auto cfg = regulateConfig();
    cfg.mpc.max_solver_iterations = 1;
    ASSERT_TRUE(stream.configure(cfg));
    stream.reset({});
    JointPosition q{}, v{}, a{}, goal{};
    a[0] = getJbtC12aDefaultLimits().acceleration_max[0] + 1;
    stream.estimator().setCommandState(q, v, a);
    goal[0] = 0.1;
    ASSERT_TRUE(stream.setGoal(goal));
    stream.captureFirstRejectedQp(true);
    EXPECT_FALSE(stream.computeStep().ok());
    EXPECT_EQ(stream.estimator().commandPosition(), q);
    EXPECT_EQ(stream.estimator().commandVelocity(), v);
    EXPECT_EQ(stream.estimator().commandAcceleration(), a);
}

TEST(MicroiMPCRuntime, NullspaceCostRequiresCbfAndAValidBudget)
{
    MicroiMPC stream;
    MicroiMPCConfig cfg = regulateConfig();
    cfg.nullspace_cost.enabled = true;
    cfg.nullspace_cost.gain = 50.0;
    cfg.nullspace_cost.tangent_step_rad = 1.0e-3;

    const auto without_cbf = stream.configure(cfg);
    EXPECT_FALSE(without_cbf.ok());
    EXPECT_NE(without_cbf.message.find("nullspace_cost requires CbfConfig::enabled"), std::string::npos);

    cfg.cbf.enabled = true;
    cfg.nullspace_cost.tangent_step_rad = 0.0;
    const auto invalid_budget = stream.configure(cfg);
    EXPECT_FALSE(invalid_budget.ok());
    EXPECT_NE(invalid_budget.message.find("tangent_step_rad"), std::string::npos);
}

// Regulate has no reference to walk along, so the whole window must stay aimed
// at the rest-reachable setpoint.
TEST(MicroiMPCRuntime, RegulateReachesAGoalInsideTheHorizon)
{
    MicroiMPC stream;
    MicroiMPCConfig cfg = regulateConfig();
    ASSERT_TRUE(stream.configure(cfg));
    stream.reset({});

    JointPosition goal{};
    goal[0] = 0.02;
    ASSERT_TRUE(stream.setGoal(goal));
    EXPECT_EQ(stream.reference().size(), static_cast<size_t>(cfg.mpc.horizon));

    JointPosition last{};
    for (size_t i = 0; i < framesFor(0.8); ++i)
    {
        const auto step = stream.computeStep();
        ASSERT_TRUE(step.ok()) << step.message;
        last = step.value.command_rad;
    }
    // The default weight_jerk (1.0) damps the approach; the loop still
    // lands inside 2 mrad in the same span.
    EXPECT_LT(std::abs(last[0] - goal[0]), 2e-3);
}

// Retargeting and reset() re-clip the rest setpoint from the current (q, v).
// Unlike planning a timed approach, that is O(1) and cannot fail.
TEST(MicroiMPCRuntime, RegulateRetargetsWithoutPlanning)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});

    JointPosition first{};
    first[0] = 0.01;
    ASSERT_TRUE(stream.setGoal(first));
    for (size_t i = 0; i < framesFor(0.4); ++i)
    {
        ASSERT_TRUE(stream.computeStep().ok());
    }

    JointPosition second{};
    second[0] = -0.01;
    ASSERT_TRUE(stream.setGoal(second));
    const JointPosition q_reset = stream.estimator().commandPosition();
    stream.reset(q_reset);

    JointPosition ref{};
    ASSERT_TRUE(stream.reference().get(0, ref));
    EXPECT_LT(ref[0], q_reset[0]);
    EXPECT_GE(ref[0], second[0] - 1e-9);

    JointPosition last{};
    for (size_t i = 0; i < framesFor(0.8); ++i)
    {
        const auto step = stream.computeStep();
        ASSERT_TRUE(step.ok()) << step.message;
        last = step.value.command_rad;
    }
    EXPECT_LT(last[0], first[0]);
}

TEST(MicroiMPCRuntime, RegulateClipsAFarGoalToTheRestReachableSet)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});

    JointPosition goal{};
    goal[0] = 2.0;
    ASSERT_TRUE(stream.setGoal(goal));

    JointPosition ref{};
    ASSERT_TRUE(stream.reference().get(0, ref));
    const auto reach = microi_mpc::reference::restReachableInterval(
        0.0, stream.model().jointLimit().velocity_max[0], stream.model().jointLimit().acceleration_max[0],
        stream.model().jointLimit().jerk_max[0], kDt * 16.0);
    EXPECT_GT(ref[0], 0.0);
    EXPECT_NEAR(ref[0], reach.hi, 1e-12);
    EXPECT_LT(ref[0], goal[0]);
    EXPECT_EQ(stream.goal()[0], goal[0]);
}

TEST(MicroiMPCRuntime, RawGoalTrackingLeavesAFarGoalUnclipped)
{
    MicroiMPC stream;
    MicroiMPCConfig cfg = regulateConfig();
    cfg.sgr.enabled = false;
    ASSERT_TRUE(stream.configure(cfg));
    stream.reset({});

    JointPosition goal{};
    goal[0] = 2.0;
    ASSERT_TRUE(stream.setGoal(goal));

    JointPosition ref{};
    ASSERT_TRUE(stream.reference().get(0, ref));
    EXPECT_NEAR(ref[0], goal[0], 1e-12);
    EXPECT_EQ(stream.goal()[0], goal[0]);
}

TEST(MicroiMPCRuntime, RegulateDoesNotFlyThroughAShortGoal)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});

    JointPosition goal{};
    goal[0] = 0.1;
    ASSERT_TRUE(stream.setGoal(goal));

    double peak = 0.0;
    JointPosition last{};
    for (size_t i = 0; i < framesFor(1.5); ++i)
    {
        const auto step = stream.computeStep();
        ASSERT_TRUE(step.ok()) << step.message;
        peak = std::max(peak, step.value.command_rad[0]);
        last = step.value.command_rad;
    }
    EXPECT_LT(peak - goal[0], 0.015);
    EXPECT_LT(std::abs(last[0] - goal[0]), 5e-3);
}

// Replay of the park→load lock: j1 is already at the goal with leftover +v,
// so the rest interval lies entirely on the wrong side. The old clamp put
// q* ahead of v every tick and the command cruised to qmax. Holding q* = q
// lets the terminal cost brake; the coast is v²/2a, not a receding lead.
TEST(MicroiMPCRuntime, RegulateBrakesWhenRestSetIsOnTheWrongSide)
{
    auto limit = microi_mpc::robot_model::getJbtC12aDefaultLimits();
    const double speed = 0.2;
    const double dt = 0.008;
    for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
    {
        limit.velocity_max[j] *= speed;
        limit.acceleration_max[j] *= speed;
        limit.jerk_max[j] *= speed;
    }

    MicroiMPC stream;
    stream.model().setJointLimit(limit);
    MicroiMPCConfig cfg;
    cfg.control_period = dt;
    cfg.mpc.dt = dt;
    cfg.mpc.horizon = 16;
    cfg.mpc.weight_tracking = 50.0;
    cfg.mpc.weight_jerk = 0.0;
    cfg.mpc.polish = false;
    cfg.mpc.max_solver_iterations = 20000;
    ASSERT_TRUE(stream.configure(cfg));

    JointPosition q{};
    JointPosition goal{};
    q[1] = 0.9304;
    goal[1] = 0.929613;
    const double v1 = 0.1342;
    JointPosition q0 = q;
    JointPosition q1 = q;
    q0[1] = q[1] - 2.0 * v1 * dt;
    q1[1] = q[1] - v1 * dt;
    stream.reset(q0);
    stream.estimator().pushCommand(q1);
    stream.estimator().pushCommand(q);
    ASSERT_NEAR(stream.estimator().commandVelocity()[1], v1, 1e-9);
    ASSERT_TRUE(stream.setGoal(goal));

    JointPosition ref{};
    ASSERT_TRUE(stream.reference().get(0, ref));
    EXPECT_NEAR(ref[1], q[1], 1e-12);

    double peak = q[1];
    JointPosition last = q;
    for (size_t i = 0; i < 400; ++i)
    {
        const auto step = stream.computeStep();
        ASSERT_TRUE(step.ok()) << step.message;
        peak = std::max(peak, step.value.command_rad[1]);
        last = step.value.command_rad;
    }
    // A time-optimal stop from this state covers 14 mrad (v^2/2a + vA/2J with
    // the 0.2 scaling); the QP's soft terminal cost spends 43. What this pins
    // is that it brakes at all -- before the setpoint became jerk-aware the
    // same state coasted 266 mrad and never came back.
    EXPECT_LT(peak - q[1], 0.05);
    EXPECT_LT(std::abs(last[1] - goal[1]), 5e-3);
    EXPECT_LT(std::abs(stream.estimator().commandVelocity()[1]), 0.02);
}

// Pose mailbox on the runtime path: submit -> next computeStep drains
// and applies -> the barrier sees the moved device; a far pose clears it; bad
// frames are rejected and counted.
TEST(MicroiMPCRuntime, SubmitDynamicObstacleFrameAppliesOnTheNextStep)
{
    const std::string scene_dir = testSceneDir();
    if (scene_dir.empty())
    {
        GTEST_SKIP() << "edit config/scene.local.json";
    }
    const auto manifest = microi_mpc::collision::SceneLoader::inspect(scene_dir);
    ASSERT_TRUE(manifest.ok());
    std::string candidate;
    for (const auto &d : manifest.value.devices)
    {
        if (d.role == "static" && d.id != microi_mpc::constants::kC12aMachineTableDeviceId)
        {
            candidate = d.id;
            break;
        }
    }
    if (candidate.empty())
    {
        GTEST_SKIP() << "no movable static device in this cell";
    }

    MicroiMPCConfig cfg = regulateConfig();
    cfg.cbf.enabled = true;
    // This fixture starts already inside the moved device. The pre-knot-selection
    // default was a soft barrier with the braking distance on every row.
    cfg.cbf.safety.hard_knots = microi_mpc::cbf::KnotSelection::kNone;
    cfg.cbf.safety.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kAll;
    cfg.cbf.decay.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kAll;
    MicroiMPC stream;
    stream.model().setJointLimit(getJbtC12aDefaultLimits());
    ASSERT_TRUE(stream.configure(cfg));

    microi_mpc::collision::SceneLoaderOptions opt;
    opt.dynamic_device_ids = {candidate};
    ASSERT_TRUE(stream.loadScene(scene_dir, opt).ok());

    // Folded pose (matches the collision-level dynamic test): the wrist sits
    // inside the cell where the parked device must overlap the arm.
    JointPosition start{0.0, -0.4, 0.8, 0.0, 0.6, 0.0, 0.0, 0.0, 0.0};
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(JointPosition{0.01, 0, 0, 0, 0, 0, 0, 0, 0}).ok());

    // Rejections before anything is applied.
    microi_mpc::collision::DynamicObstacleFrame bad;
    bad.sequence = 1;
    bad.size = 1;
    bad.poses[0].device_id = "no_such_device";
    EXPECT_EQ(stream.submitDynamicObstacleFrame(bad),
              microi_mpc::collision::DynamicFrameRejectReason::UnknownOrMissingDevice);

    const auto h_before = stream.barrierClearanceAt(start);
    ASSERT_TRUE(h_before.ok());

    // Park the device on the arm's wrist: the group moves every piece with
    // it, so the wrist region must collide.
    microi_mpc::collision::DynamicObstacleFrame frame;
    frame.sequence = 2;
    frame.size = 1;
    frame.poses[0].device_id = candidate;
    const size_t dof = stream.scene()->robot->GetDOF();
    const JointPosition model_q = stream.model().commandToModel(start);
    mora::JointArray jq(static_cast<Eigen::Index>(dof));
    for (size_t i = 0; i < dof; ++i)
    {
        jq[static_cast<Eigen::Index>(i)] = model_q[i];
    }
    const auto wrist = stream.scene()->robot->ComputeFK(jq, static_cast<int>(dof));
    auto onto_wrist = mora::SE3::Identity();
    onto_wrist(0, 3) = wrist(0, 3);
    onto_wrist(1, 3) = wrist(1, 3);
    onto_wrist(2, 3) = wrist(2, 3);
    frame.poses[0].tf_world_obstacle = onto_wrist;
    frame.poses[0].has_twist = true;
    EXPECT_EQ(stream.submitDynamicObstacleFrame(frame), microi_mpc::collision::DynamicFrameRejectReason::None);

    auto step = stream.computeStep();
    ASSERT_TRUE(step.ok()) << step.message;

    const auto h_after = stream.barrierClearanceAt(start);
    ASSERT_TRUE(h_after.ok());
    EXPECT_LT(h_after.value.h, h_before.value.h);

    const auto diag = stream.dynamicObstacleDiagnostics();
    EXPECT_EQ(diag.submitted, 2u);
    EXPECT_EQ(diag.accepted, 1u);
    EXPECT_EQ(diag.applied, 1u);
    EXPECT_EQ(diag.last_applied_sequence, 2u);
    EXPECT_GT(diag.rejected(), 0u);
}

TEST(MicroiMPCRuntime, RegulateRejectsAGoalOutsideThePositionBox)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});

    JointPosition reachable{};
    reachable[0] = 0.001;
    ASSERT_TRUE(stream.setGoal(reachable));

    JointPosition unreachable{};
    unreachable[1] = 1e3;  // far outside the C12A position box
    const auto rejected = stream.setGoal(unreachable);
    EXPECT_FALSE(rejected.ok());
    EXPECT_EQ(rejected.code, ErrorCode::kInvalidArgument);
    // The message names the offending axis and the box it left.
    EXPECT_NE(rejected.message.find("joint 2"), std::string::npos) << rejected.message;
    EXPECT_NE(rejected.message.find("1000 rad"), std::string::npos) << rejected.message;
    EXPECT_NE(rejected.message.find("outside ["), std::string::npos) << rejected.message;

    // A rejected retarget must leave the previous setpoint tracking.
    EXPECT_EQ(stream.goal()[0], reachable[0]);
    JointPosition ref{};
    ASSERT_TRUE(stream.reference().get(0, ref));
    EXPECT_DOUBLE_EQ(ref[0], reachable[0]);
    EXPECT_TRUE(stream.computeStep().ok());
}

TEST(MicroiMPCRuntime, RegulateWithoutAGoalIsRejected)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});

    const auto step = stream.computeStep();
    EXPECT_FALSE(step.ok());
    EXPECT_EQ(step.code, ErrorCode::kSessionNotReady);
}

TEST(MicroiMPCRuntime, CbfEnabledWithoutASceneIsRejected)
{
    MicroiMPC stream;
    MicroiMPCConfig cfg = regulateConfig();
    cfg.cbf.enabled = true;
    cfg.cbf.max_rows = 4;
    ASSERT_TRUE(stream.configure(cfg));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.02;
    ASSERT_TRUE(stream.setGoal(goal));

    const auto step = stream.computeStep();
    EXPECT_FALSE(step.ok());
    EXPECT_EQ(step.code, ErrorCode::kSessionNotReady);
}

TEST(MicroiMPCRuntime, DisabledCbfLeavesTheBarrierFieldsEmpty)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.02;
    ASSERT_TRUE(stream.setGoal(goal));

    const auto step = stream.computeStep();
    ASSERT_TRUE(step.ok()) << step.message;
    EXPECT_EQ(step.value.active_cbf_rows, 0);
    EXPECT_DOUBLE_EQ(step.value.max_slack, 0.0);
    EXPECT_TRUE(std::isinf(step.value.min_barrier_h));
}

TEST(MicroiMPCRuntime, LoadSceneWithoutADirectoryFailsCleanly)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    const auto loaded = stream.loadScene("/definitely/not/a/scene");
    EXPECT_FALSE(loaded.ok());
    EXPECT_FALSE(stream.hasScene());
}

// Random states and goals: one computeStep() must never emit a NaN, leave the
// position box, or step past the velocity box. Failures are allowed, but only
// with solver / limit codes, never with a crash or a silent violation.
TEST(MicroiMPCRuntime, FuzzStepStaysInsideTheBoxes)
{
    const auto limit = getJbtC12aDefaultLimits();
    std::mt19937 rng(11u);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);

    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));

    for (int trial = 0; trial < 150; ++trial)
    {
        JointPosition q0{};
        JointPosition v0{};
        JointPosition a0{};
        JointPosition goal{};
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            const double mid = 0.5 * (limit.position_min[j] + limit.position_max[j]);
            const double half = 0.5 * (limit.position_max[j] - limit.position_min[j]);
            q0[j] = mid + 0.5 * half * unit(rng);
            goal[j] = mid + half * unit(rng);
            v0[j] = 1.5 * limit.velocity_max[j] * unit(rng);
            a0[j] = 1.5 * limit.acceleration_max[j] * unit(rng);
        }

        stream.reset(q0);
        stream.estimator().setCommandState(q0, v0, a0);
        ASSERT_TRUE(stream.setGoal(goal));

        const auto step = stream.computeStep();
        if (!step.ok())
        {
            EXPECT_TRUE(step.code == ErrorCode::kSolverFailed || step.code == ErrorCode::kLimitViolation)
                << "unexpected failure " << errorCodeToString(step.code) << ": " << step.message;
            continue;
        }

        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            const double q = step.value.command_rad[j];
            EXPECT_TRUE(std::isfinite(q)) << "NaN command on trial " << trial;
            EXPECT_GE(q, limit.position_min[j] - 1e-9) << "position box violated on trial " << trial;
            EXPECT_LE(q, limit.position_max[j] + 1e-9) << "position box violated on trial " << trial;
            // The committed state is the QP endpoint's analytic state, so the
            // velocity / acceleration boxes are checked directly (the old
            // average-displacement bound came from the position clamp).
            EXPECT_LE(std::abs(step.value.velocity[j]), limit.velocity_max[j] * (1.0 + 1e-3) + 1e-9)
                << "velocity box violated on trial " << trial;
            EXPECT_LE(std::abs(step.value.acceleration[j]), limit.acceleration_max[j] * (1.0 + 1e-3) + 1e-9)
                << "acceleration box violated on trial " << trial;
        }
    }
}
