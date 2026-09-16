#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/stoppable_backup.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "scene_dir.h"

using microi_mpc::ControlMode;
using microi_mpc::ExecutionState;
using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::ReferencePolicy;
using microi_mpc::reference::MirPlanOptions;
using microi_mpc::reference::mirPlanStates;
using microi_mpc::reference::NominalState;
using microi_mpc::reference::NominalWindow;
using microi_mpc::reference::ReferenceRejectReason;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{

    constexpr double kDt = 0.016;

    MicroiMPCConfig trackConfig()
    {
        MicroiMPCConfig config;
        config.control_period = kDt;
        config.mpc.dt = kDt;
        config.mpc.horizon = 16;
        config.mpc.weight_tracking = 100.0;
        config.mpc.reference_mode = microi_mpc::mpc::ReferenceMode::kTrack;
        config.mpc.max_solver_iterations = 4000;
        config.mpc.solver_eps_abs = 1e-8;
        config.mpc.solver_eps_rel = 1e-8;
        config.track.enabled = true;
        config.track.verify_backup = true;
        config.track.backup_dt = kDt;
        return config;
    }

    NominalWindow mirWindow(const JointPosition& start, const JointPosition& goal, std::uint64_t sequence,
                            double speed_scale = 1.0, double source_time_s = 0.0)
    {
        MirPlanOptions options;
        options.dt = kDt;
        options.speed_scale = speed_scale;
        options.hold_seconds = 0.5;
        const auto frames = mirPlanStates({start, goal}, getJbtC12aDefaultLimits(), options);
        EXPECT_TRUE(frames.ok()) << frames.message;

        NominalWindow window;
        window.dt = kDt;
        window.sequence = sequence;
        window.source_time_s = source_time_s > 0.0 ? source_time_s : microi_mpc::reference::steadyNowSeconds();
        window.samples.reserve(frames.value.size());
        for (const auto& frame : frames.value)
        {
            NominalState state;
            state.position = frame.position;
            state.velocity = frame.velocity;
            state.acceleration = frame.acceleration;
            state.jerk = frame.jerk;
            state.time_s = frame.time_s;
            window.samples.push_back(state);
        }
        return window;
    }

    NominalWindow mirWindowFromState(MicroiMPC& mpc, const JointPosition& goal, std::uint64_t sequence)
    {
        MirPlanOptions options;
        options.dt = kDt;
        options.speed_scale = 1.0;
        options.hold_seconds = 0.5;
        options.start_velocity = mpc.estimator().commandVelocity();
        options.start_acceleration = mpc.estimator().commandAcceleration();
        const auto frames =
            mirPlanStates({mpc.estimator().commandPosition(), goal}, getJbtC12aDefaultLimits(), options);
        EXPECT_TRUE(frames.ok()) << frames.message;

        NominalWindow window;
        window.dt = kDt;
        window.sequence = sequence;
        window.source_time_s = microi_mpc::reference::steadyNowSeconds();
        window.samples.reserve(frames.value.size());
        for (const auto& frame : frames.value)
        {
            NominalState state;
            state.position = frame.position;
            state.velocity = frame.velocity;
            state.acceleration = frame.acceleration;
            state.jerk = frame.jerk;
            state.time_s = frame.time_s;
            window.samples.push_back(state);
        }
        return window;
    }

    /// The deprecated compat accessor is part of the migration contract under
    /// test; keep its warning out of the test build.
    ControlMode legacyControlMode(const MicroiMPC& mpc)
    {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
        return mpc.controlMode();
#pragma GCC diagnostic pop
    }

    struct RunSummary
    {
        bool saw_track = false;
        bool saw_fallback = false;
        bool saw_deviating = false;
        bool all_backups_valid = true;
        std::size_t steps = 0;
    };

    RunSummary run(MicroiMPC& mpc, std::size_t max_steps)
    {
        RunSummary summary;
        for (std::size_t step = 0; step < max_steps; ++step)
        {
            auto result = mpc.computeStep();
            EXPECT_TRUE(result.ok()) << result.message;
            if (!result.ok())
            {
                break;
            }
            summary.saw_track = summary.saw_track || result.value.reference_policy == ReferencePolicy::kTrack;
            summary.saw_fallback = summary.saw_fallback ||
                                   result.value.execution_state == ExecutionState::kFallbackBraking ||
                                   (result.value.reference_policy == ReferencePolicy::kTrack &&
                                    result.value.execution_state == ExecutionState::kHeld);
            summary.saw_deviating = summary.saw_deviating || result.value.execution_state == ExecutionState::kDeviating;
            summary.all_backups_valid = summary.all_backups_valid && result.value.backup_valid;
            ++summary.steps;
        }
        return summary;
    }

}  // namespace

TEST(MicroiMpcTrack, FollowsReferenceAndConvergesOnItsEndpoint)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);

    EXPECT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);
    const auto summary = run(mpc, 120);

    EXPECT_TRUE(summary.saw_track);
    // Running out of reference is a normal ending: land on its endpoint and
    // converge there, no fallback brake to wherever the command happens to be.
    EXPECT_FALSE(summary.saw_fallback);
    EXPECT_TRUE(summary.all_backups_valid);
    EXPECT_NEAR(mpc.estimator().commandPosition()[0], goal[0], 0.01);
    EXPECT_LT(std::abs(mpc.estimator().commandVelocity()[0]), 0.02);
    // Landing keeps the Track policy and a following/deviating execution
    // state; the compat view still reads kTrack.
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kTrack);
    EXPECT_TRUE(mpc.executionState() == ExecutionState::kFollowing ||
                mpc.executionState() == ExecutionState::kDeviating);
    EXPECT_EQ(legacyControlMode(mpc), ControlMode::kTrack);
    EXPECT_GT(mpc.trackReferenceDiagnostics().applied, 0u);
    const auto status = mpc.runtimeStatus();
    EXPECT_EQ(status.reference_policy, ReferencePolicy::kTrack);
    EXPECT_TRUE(status.backup_valid);
    EXPECT_GT(status.reference_sequence, 0u);
}

TEST(MicroiMpcTrack, LandsOnTheEndpointWhenTheReferenceEndsMidMotion)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);

    // Cut the window before its rest tail, so the last reference sample is
    // still moving and the endpoint is not the MIR goal.
    auto window = mirWindow(start, goal, 1u);
    ASSERT_GT(window.size(), 12u);
    window.samples.resize(window.size() / 4);
    const JointPosition endpoint = window.samples.back().position;
    ASSERT_GT(std::abs(window.samples.back().velocity[0]), 0.05);  // truly mid-motion
    EXPECT_EQ(mpc.submitTrackReference(std::move(window)), ReferenceRejectReason::None);

    const auto summary = run(mpc, 160);
    EXPECT_TRUE(summary.saw_track);
    EXPECT_FALSE(summary.saw_fallback);
    // Converged on the truncated endpoint, not on the original goal.
    EXPECT_NEAR(mpc.estimator().commandPosition()[0], endpoint[0], 0.02);
    EXPECT_LT(std::abs(mpc.estimator().commandVelocity()[0]), 0.02);
}

TEST(MicroiMpcTrack, RejectsBadWindowAndKeepsTracking)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.2;
    mpc.reset(start);

    const auto limit = getJbtC12aDefaultLimits();
    auto bad = mirWindow(start, goal, 1u);
    bad.samples[0].position[0] = limit.position_max[0] + 0.5;
    EXPECT_EQ(mpc.submitTrackReference(std::move(bad)), ReferenceRejectReason::PositionOutsideBox);

    EXPECT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);
    const auto summary = run(mpc, 100);
    EXPECT_TRUE(summary.saw_track);
    EXPECT_EQ(mpc.trackReferenceDiagnostics().rejected(), 1u);
}

TEST(MicroiMpcTrack, StaleReferenceEntersFallback)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);

    auto stale = mirWindow(start, goal, 1u);
    stale.source_time_s = microi_mpc::reference::steadyNowSeconds() - 10.0;
    EXPECT_EQ(mpc.submitTrackReference(std::move(stale)), ReferenceRejectReason::None);

    auto result = mpc.computeStep();
    ASSERT_TRUE(result.ok()) << result.message;
    // Fallback is an execution state, not a third reference policy: the Track
    // context is still reported.
    EXPECT_EQ(result.value.reference_policy, ReferencePolicy::kTrack);
    EXPECT_EQ(result.value.execution_state, ExecutionState::kFallbackBraking);
    EXPECT_EQ(result.value.mode, ControlMode::kFallback);
    EXPECT_GT(result.value.reference_age_s, 1.0);
    EXPECT_EQ(mpc.runtimeStatus().execution_state, ExecutionState::kFallbackBraking);
}

TEST(MicroiMpcTrack, ZeroStaleKeepsAPrecomputedWindowValid)
{
    auto config = trackConfig();
    config.track.stale_after_s = 0.0;  // precomputed window: age is not a fault
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(config).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);

    auto window = mirWindow(start, goal, 1u);
    window.source_time_s = microi_mpc::reference::steadyNowSeconds() - 10.0;
    ASSERT_EQ(mpc.submitTrackReference(std::move(window)), ReferenceRejectReason::None);

    auto result = mpc.computeStep();
    ASSERT_TRUE(result.ok()) << result.message;
    EXPECT_EQ(result.value.reference_policy, ReferencePolicy::kTrack);
    EXPECT_EQ(result.value.execution_state, ExecutionState::kFollowing);
    EXPECT_EQ(result.value.mode, ControlMode::kTrack);
    EXPECT_GT(result.value.reference_age_s, 1.0);
}

TEST(MicroiMpcTrack, FailedBackupRejectsTheTrackWindow)
{
    auto config = trackConfig();
    config.track.backup_max_duration_s = 1e-6;  // no moving stop can fit
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(config).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);
    ASSERT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);

    auto result = mpc.computeStep();
    ASSERT_TRUE(result.ok()) << result.message;
    // The rejected Track window is not sent; the policy stays Track and the
    // execution state runs the fallback reference (held once it is walked).
    EXPECT_EQ(result.value.reference_policy, ReferencePolicy::kTrack);
    EXPECT_EQ(result.value.execution_state, ExecutionState::kFallbackBraking);
    EXPECT_EQ(result.value.mode, ControlMode::kFallback);
    EXPECT_FALSE(result.value.backup_valid);
}

TEST(MicroiMpcTrack, FallbackOnlyRejoinsFromTheCommandState)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    mpc.reset(start);

    // A stale window drops the runtime into Fallback straight away.
    auto stale = mirWindow(start, JointPosition{0.3, 0, 0, 0, 0, 0, 0, 0, 0}, 1u);
    stale.source_time_s = microi_mpc::reference::steadyNowSeconds() - 10.0;
    ASSERT_EQ(mpc.submitTrackReference(std::move(stale)), ReferenceRejectReason::None);
    auto first = mpc.computeStep();
    ASSERT_TRUE(first.ok());
    ASSERT_EQ(first.value.mode, ControlMode::kFallback);
    EXPECT_EQ(first.value.reference_policy, ReferencePolicy::kTrack);
    EXPECT_EQ(first.value.execution_state, ExecutionState::kFallbackBraking);

    // A window starting far from the command is not a rejoin; it is dropped.
    JointPosition far{};
    far[0] = 1.0;
    EXPECT_EQ(mpc.submitTrackReference(mirWindow(far, far, 2u)), ReferenceRejectReason::None);
    auto rejected = mpc.computeStep();
    ASSERT_TRUE(rejected.ok());
    EXPECT_EQ(rejected.value.execution_state, ExecutionState::kFallbackBraking);
    EXPECT_EQ(rejected.value.mode, ControlMode::kFallback);
    EXPECT_EQ(mpc.trackRejoinRejections(), 1u);

    // A window starting at the command state rejoins.
    const auto here = mpc.estimator().commandPosition();
    EXPECT_EQ(mpc.submitTrackReference(mirWindow(here, here, 3u)), ReferenceRejectReason::None);
    auto rejoined = mpc.computeStep();
    ASSERT_TRUE(rejoined.ok());
    EXPECT_EQ(rejoined.value.reference_policy, ReferencePolicy::kTrack);
    EXPECT_EQ(rejoined.value.execution_state, ExecutionState::kFollowing);
    EXPECT_EQ(rejoined.value.mode, ControlMode::kTrack);
    EXPECT_EQ(rejoined.value.reference_sequence, 3u);
}

// Phase-C contract: reference_policy is authoritative, the legacy switches
// still resolve to Track instead of erroring, and no combination can make the
// Track input and the QP interpretation disagree.
TEST(MicroiMpcTrack, ReferencePolicyAndLegacySwitchesResolveTrack)
{
    // reference_policy alone (both legacy switches at their defaults).
    {
        MicroiMPC mpc;
        auto config = trackConfig();
        config.track.enabled = false;
        config.mpc.reference_mode = microi_mpc::mpc::ReferenceMode::kRegulate;
        config.reference_policy = ReferencePolicy::kTrack;
        ASSERT_TRUE(mpc.configure(config).ok());
        mpc.reset(JointPosition{});
        EXPECT_EQ(mpc.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
                  ReferenceRejectReason::None);
    }

    // track.enabled alone (reference_mode left at Regulate).
    {
        MicroiMPC mpc;
        auto config = trackConfig();
        config.mpc.reference_mode = microi_mpc::mpc::ReferenceMode::kRegulate;
        ASSERT_TRUE(mpc.configure(config).ok());
        mpc.reset(JointPosition{});
        EXPECT_EQ(mpc.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
                  ReferenceRejectReason::None);
    }

    // mpc.reference_mode alone (track.enabled left false).
    {
        MicroiMPC mpc;
        auto config = trackConfig();
        config.track.enabled = false;
        ASSERT_TRUE(mpc.configure(config).ok());
        mpc.reset(JointPosition{});
        EXPECT_EQ(mpc.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
                  ReferenceRejectReason::None);
    }

    MicroiMPC regulated;
    MicroiMPCConfig plain;
    plain.control_period = kDt;
    plain.mpc.dt = kDt;
    ASSERT_TRUE(regulated.configure(plain).ok());
    EXPECT_EQ(regulated.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
              ReferenceRejectReason::TrackDisabled);
}

// The two dimensions are independent: Regulate reports Following while it
// drives and Held once the command sits on the setpoint, and a named goal
// takes over from a Track policy without a fallback.
TEST(MicroiMpcTrack, RegulatePolicyReportsFollowingAndHeld)
{
    MicroiMPC mpc;
    MicroiMPCConfig plain;
    plain.control_period = kDt;
    plain.mpc.dt = kDt;
    ASSERT_TRUE(mpc.configure(plain).ok());
    JointPosition start{};
    mpc.reset(start);
    ASSERT_TRUE(mpc.setGoal(start).ok());

    auto held = mpc.computeStep();
    ASSERT_TRUE(held.ok()) << held.message;
    EXPECT_EQ(held.value.reference_policy, ReferencePolicy::kRegulate);
    EXPECT_EQ(held.value.execution_state, ExecutionState::kHeld);
    EXPECT_EQ(held.value.mode, ControlMode::kRegulate);

    JointPosition goal{};
    goal[0] = 0.4;
    ASSERT_TRUE(mpc.setGoal(goal).ok());
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kRegulate);
    EXPECT_EQ(mpc.executionState(), ExecutionState::kFollowing);
    auto moving = mpc.computeStep();
    ASSERT_TRUE(moving.ok()) << moving.message;
    EXPECT_EQ(moving.value.reference_policy, ReferencePolicy::kRegulate);
    EXPECT_EQ(moving.value.execution_state, ExecutionState::kFollowing);
}

TEST(MicroiMpcTrack, NamedGoalTakesOverFromTrack)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);
    ASSERT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);
    auto first = mpc.computeStep();
    ASSERT_TRUE(first.ok()) << first.message;
    ASSERT_EQ(first.value.reference_policy, ReferencePolicy::kTrack);

    JointPosition rest{};
    rest[0] = 0.1;
    ASSERT_TRUE(mpc.setGoal(rest).ok());
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kRegulate);
    EXPECT_TRUE(mpc.hasGoal());
    auto after = mpc.computeStep();
    ASSERT_TRUE(after.ok()) << after.message;
    EXPECT_EQ(after.value.reference_policy, ReferencePolicy::kRegulate);
    EXPECT_EQ(after.value.mode, ControlMode::kRegulate);
}

// The brake profile playing out ends in Held while the policy stays Track;
// a fresh window can still re-join.
TEST(MicroiMpcTrack, FallbackBrakeRunsOutToHeldThenRejoins)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    mpc.reset(start);

    auto stale = mirWindow(start, JointPosition{0.3, 0, 0, 0, 0, 0, 0, 0, 0}, 1u);
    stale.source_time_s = microi_mpc::reference::steadyNowSeconds() - 10.0;
    ASSERT_EQ(mpc.submitTrackReference(std::move(stale)), ReferenceRejectReason::None);

    bool saw_braking = false;
    bool saw_held = false;
    for (int step = 0; step < 400 && !saw_held; ++step)
    {
        auto result = mpc.computeStep();
        ASSERT_TRUE(result.ok()) << result.message;
        saw_braking = saw_braking || result.value.execution_state == ExecutionState::kFallbackBraking;
        saw_held = result.value.execution_state == ExecutionState::kHeld;
    }
    EXPECT_TRUE(saw_braking);
    ASSERT_TRUE(saw_held);
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kTrack);
    EXPECT_EQ(legacyControlMode(mpc), ControlMode::kFallback);
    EXPECT_EQ(mpc.runtimeStatus().execution_state, ExecutionState::kHeld);

    const auto here = mpc.estimator().commandPosition();
    EXPECT_EQ(mpc.submitTrackReference(mirWindow(here, here, 2u)), ReferenceRejectReason::None);
    auto rejoined = mpc.computeStep();
    ASSERT_TRUE(rejoined.ok()) << rejoined.message;
    EXPECT_EQ(rejoined.value.reference_policy, ReferencePolicy::kTrack);
    EXPECT_EQ(rejoined.value.execution_state, ExecutionState::kFollowing);
    EXPECT_EQ(rejoined.value.mode, ControlMode::kTrack);
}

// 0.3.0 acceptance: a dynamic obstacle that blocks the nominal drops Track to
// Fallback; once it moves away a fresh window from the command state rejoins
// and converges. The pose mailbox is the only thing that changes the scene.
TEST(MicroiMpcTrack, DynamicObstacleBlocksThenClearsAndTrackRejoins)
{
    const std::string scene_dir = testSceneDir();
    if (scene_dir.empty())
    {
        GTEST_SKIP() << "edit config/scene.local.json";
    }

    auto config = trackConfig();
    config.cbf.enabled = true;
    config.cbf.max_rows = 12;
    config.collision.safe_distance_m = 0.005;
    config.track.stale_after_s = 0.0;  // a precomputed window is valid until walked out

    MicroiMPC mpc;
    mpc.model().setJointLimit(getJbtC12aDefaultLimits());
    ASSERT_TRUE(mpc.configure(config).ok());
    ASSERT_TRUE(mpc.loadScene(scene_dir).ok());

    const JointPosition start{};
    JointPosition goal = start;
    goal[0] = 0.25;
    mpc.reset(start);

    // A synthetic gate parked on the wrist path at joint 1 = 0.12 rad.
    const size_t dof = mpc.scene()->robot->GetDOF();
    const auto wrist_at = [&](const JointPosition& q)
    {
        const JointPosition model_q = mpc.model().commandToModel(q);
        mora::JointArray joints(static_cast<Eigen::Index>(dof));
        for (size_t i = 0; i < dof; ++i)
        {
            joints[static_cast<Eigen::Index>(i)] = model_q[i];
        }
        return mpc.scene()->robot->ComputeFK(joints, static_cast<int>(dof));
    };
    JointPosition midway = start;
    midway[0] = 0.12;
    const auto wrist_midway = wrist_at(midway);
    mora::SE3 gate = mora::SE3::Identity();
    gate(0, 3) = wrist_midway(0, 3);
    gate(1, 3) = wrist_midway(1, 3);
    gate(2, 3) = wrist_midway(2, 3);
    ASSERT_TRUE(mpc.addDynamicBox("gate", Eigen::Vector3d(0.2, 0.2, 0.2), gate).ok());

    microi_mpc::collision::DynamicObstacleFrame frame;
    frame.sequence = 1;
    frame.source_time = std::chrono::steady_clock::now();
    frame.size = 1;
    frame.poses[0].device_id = "gate";
    frame.poses[0].tf_world_obstacle = gate;
    ASSERT_EQ(mpc.submitDynamicObstacleFrame(frame), microi_mpc::collision::DynamicFrameRejectReason::None);
    ASSERT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);

    bool saw_fallback = false;
    bool saw_deviating = false;
    for (size_t step = 0; step < 400; ++step)
    {
        auto result = mpc.computeStep();
        ASSERT_TRUE(result.ok()) << result.message;
        saw_deviating = saw_deviating || result.value.execution_state == ExecutionState::kDeviating;
        saw_fallback = saw_fallback || result.value.execution_state == ExecutionState::kFallbackBraking;
        if (saw_fallback)
        {
            break;
        }
    }
    EXPECT_TRUE(saw_fallback) << "a gate on the path should block the nominal";
    // Before the budget tripped, the barrier pushed the command off the
    // nominal inside the budget: that is the Deviating execution state.
    EXPECT_TRUE(saw_deviating);
    EXPECT_EQ(mpc.dynamicObstacleDiagnostics().applied, 1u);
    // The barrier pushed the command off the gate before the budget tripped.
    EXPECT_GT(std::abs(mpc.estimator().commandPosition()[0]), 0.005);

    // Let the fallback brake come to rest before rejoining.
    for (size_t step = 0; step < 120; ++step)
    {
        ASSERT_TRUE(mpc.computeStep().ok());
        if (microi_mpc::jointMaxAbsValue(mpc.estimator().commandVelocity()) < 0.02)
        {
            break;
        }
    }

    // Move the gate far away; the next step drains and applies the new pose.
    mora::SE3 far_away = gate;
    far_away(0, 3) += 10.0;
    frame.sequence = 2;
    frame.source_time = std::chrono::steady_clock::now();
    frame.poses[0].tf_world_obstacle = far_away;
    ASSERT_EQ(mpc.submitDynamicObstacleFrame(frame), microi_mpc::collision::DynamicFrameRejectReason::None);

    // Rejoin: a fresh window from the actual command state.
    ASSERT_EQ(mpc.submitTrackReference(mirWindowFromState(mpc, goal, 2u)), ReferenceRejectReason::None);

    bool saw_track = false;
    for (size_t step = 0; step < 300; ++step)
    {
        auto result = mpc.computeStep();
        ASSERT_TRUE(result.ok()) << result.message;
        saw_track = saw_track || result.value.reference_policy == ReferencePolicy::kTrack;
        if (microi_mpc::jointMaxAbsDiff(mpc.estimator().commandPosition(), goal) < 0.01 &&
            microi_mpc::jointMaxAbsValue(mpc.estimator().commandVelocity()) < 0.02)
        {
            break;
        }
    }
    EXPECT_TRUE(saw_track) << "the cleared path should rejoin Track";
    EXPECT_EQ(mpc.trackRejoinRejections(), 0u);
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kTrack);
    EXPECT_EQ(legacyControlMode(mpc), ControlMode::kTrack);
    EXPECT_NEAR(mpc.estimator().commandPosition()[0], goal[0], 0.01);
    EXPECT_LT(std::abs(mpc.estimator().commandVelocity()[0]), 0.02);
    EXPECT_EQ(mpc.dynamicObstacleDiagnostics().applied, 2u);
}
