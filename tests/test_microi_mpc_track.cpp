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
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "scene_dir.h"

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

TEST(TargetTracking, ExternalWindowRejectsDifferentControlPeriodWithoutReplacingPendingWindow)
{
    MicroiMPCConfig config;
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kExternalWindow;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    NominalWindow window;
    window.dt = config.control_period;
    window.sequence = 1;
    window.samples.resize(config.mpc.horizon + 1);
    for (size_t i = 0; i < window.size(); ++i) window.samples[i].time_s = i * window.dt;
    ASSERT_EQ(stream.submitTrackReference(window), ReferenceRejectReason::None);
    window.sequence = 2;
    window.dt *= 0.5;
    for (size_t i = 0; i < window.size(); ++i) window.samples[i].time_s = i * window.dt;
    EXPECT_EQ(stream.submitTrackReference(window), ReferenceRejectReason::TimeInconsistent);
    EXPECT_EQ(stream.trackReferenceDiagnostics().accepted, 1u);
    EXPECT_EQ(stream.trackReferenceDiagnostics().rejected(), 1u);
    auto step = stream.computeStep();
    ASSERT_TRUE(step) << step.message;
    EXPECT_EQ(step.value.reference_sequence, 1u);
}

TEST(TargetTracking, MirRefreshesFromCommittedCommandWithoutExternalWindows)
{
    MicroiMPCConfig config;
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kMir;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.1;
    ASSERT_TRUE(stream.updateTarget(goal));
    for (int i = 0; i < 100; ++i)
    {
        const auto before = stream.estimator().commandPosition();
        auto step = stream.prepareStep(false);
        ASSERT_TRUE(step) << step.message;
        EXPECT_EQ(stream.estimator().commandPosition(), before);
        EXPECT_EQ(step.value.seed_command_sequence, step.value.command_sequence);
        EXPECT_EQ(step.value.target_sequence, 1u);
        ASSERT_TRUE(stream.commitStep(step.value));
        EXPECT_FALSE(stream.commitStep(step.value));
    }
    EXPECT_NEAR(stream.estimator().commandPosition()[0], goal[0], 0.01);
    goal[0] = -0.1;
    ASSERT_TRUE(stream.updateTarget(goal));
    auto retargeted = stream.computeStep();
    ASSERT_TRUE(retargeted) << retargeted.message;
    EXPECT_EQ(retargeted.value.target_sequence, 2u);
}

TEST(TargetTracking, MirUsesLatestTargetEveryCycleAndDoesNotCommitPreparedState)
{
    MicroiMPCConfig config;
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kMir;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    for (int i = 0; i < 12; ++i)
    {
        JointPosition goal{};
        goal[0] = i % 2 == 0 ? 0.2 : -0.2;
        ASSERT_TRUE(stream.updateTarget(goal));
        const auto before = stream.estimator().commandPosition();
        auto first = stream.prepareStep(false);
        ASSERT_TRUE(first) << first.message;
        EXPECT_EQ(first.value.target_sequence, static_cast<unsigned>(i + 1));
        EXPECT_EQ(first.value.seed_command_sequence, first.value.command_sequence);
        auto retry = stream.prepareStep(false);
        ASSERT_TRUE(retry) << retry.message;
        EXPECT_EQ(retry.value.command_sequence, first.value.command_sequence);
        EXPECT_EQ(retry.value.seed_command_sequence, retry.value.command_sequence);
        EXPECT_GT(retry.value.reference_sequence, first.value.reference_sequence);
        EXPECT_EQ(stream.estimator().commandPosition(), before);
        ASSERT_TRUE(stream.commitStep(retry.value));
    }
}

TEST(TargetTracking, MirReferenceCoversHorizonIncludingShortRestTrajectory)
{
    using namespace microi_mpc::reference;
    for (const size_t horizon : {4u, 16u, 40u})
    {
        TargetReferenceGenerator generator(getJbtC12aDefaultLimits(), 0.016, MirTrackingConfig{}, horizon);
        CommandSnapshot command;
        command.sequence = 7;
        TargetUpdate target;
        target.sequence = 3;
        for (double position : {0.0, 0.001, 0.5})
        {
            target.position[0] = position;
            auto ref = generator.reference(command, target);
            ASSERT_TRUE(ref) << ref.message;
            ASSERT_EQ(ref.value.window->size(), horizon + 1);
            EXPECT_EQ(ref.value.seed_command_sequence, command.sequence);
            EXPECT_EQ(ref.value.window->samples.front().position, command.position);
            for (size_t k = 0; k <= horizon; ++k) EXPECT_DOUBLE_EQ(ref.value.window->samples[k].time_s, k * 0.016);
        }
    }
}

TEST(TargetTracking, MirPreservesMovingSeedAndMatchesFirstFutureKnot)
{
    using namespace microi_mpc::reference;
    const auto limits = getJbtC12aDefaultLimits();
    MirTrackingConfig mir;
    mir.speed_scale = 0.5;
    TargetReferenceGenerator generator(limits, 0.016, mir, 16);
    CommandSnapshot command;
    command.velocity[0] = limits.velocity_max[0] * 0.6;
    TargetUpdate target;
    target.position[0] = 0.5;
    auto ref = generator.reference(command, target);
    // MIR rejects an out-of-scaled-box seed rather than silently repairing it.
    EXPECT_FALSE(ref);
    command.velocity[0] = limits.velocity_max[0] * 0.4;
    generator.resetSource();
    ref = generator.reference(command, target);
    ASSERT_TRUE(ref) << ref.message;
    EXPECT_DOUBLE_EQ(ref.value.window->samples.front().velocity[0], command.velocity[0]);

    MicroiMPCConfig config;
    config.reference_strategy = ReferenceStrategy::kMir;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    ASSERT_TRUE(stream.updateTarget(target));
    auto step = stream.prepareStep(false);
    ASSERT_TRUE(step) << step.message;
    TargetReferenceGenerator direct(limits, config.control_period, config.mir, config.mpc.horizon);
    auto expected = direct.reference(CommandSnapshot{}, target);
    ASSERT_TRUE(expected) << expected.message;
    EXPECT_EQ(step.value.nominal_position, expected.value.window->samples[1].position);
}

TEST(TargetTracking, MirModesUseSecondsPreviewAndPreserveCommandAnchor)
{
    using namespace microi_mpc::reference;
    for (const auto mode : {MirTrackingMode::kDirect, MirTrackingMode::kPredictiveFast,
                            MirTrackingMode::kPredictiveOptimized, MirTrackingMode::kPredictive})
    {
        MirTrackingConfig mir;
        mir.mode = mode;
        mir.look_ahead_time = 0.05;
        mir.adaptive_horizon = false;
        TargetReferenceGenerator generator(getJbtC12aDefaultLimits(), 0.016, mir, 8);
        CommandSnapshot command;
        TargetUpdate target;
        target.position[0] = 0.1;
        target.velocity[0] = 0.2;
        auto ref = generator.reference(command, target);
        ASSERT_TRUE(ref) << ref.message;
        EXPECT_EQ(ref.value.window->samples.front().position, command.position);
        ASSERT_TRUE(ref.value.mir_diagnostics.valid);
        const auto& diagnostics = ref.value.mir_diagnostics;
        EXPECT_GE(diagnostics.prediction_time_s, 0.0);
        EXPECT_LE(diagnostics.prediction_time_s, mir.look_ahead_time);
        if (mode == MirTrackingMode::kDirect) EXPECT_DOUBLE_EQ(diagnostics.prediction_time_s, 0.0);
        if (mode == MirTrackingMode::kPredictiveFast)
            EXPECT_DOUBLE_EQ(diagnostics.prediction_time_s, mir.look_ahead_time);
        generator.resetSource();
        EXPECT_TRUE(generator.reference(command, target));
    }
}

TEST(TargetTracking, RegulateLatestTargetAndInvalidUpdatePreserveCommand)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure({}));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.1;
    ASSERT_TRUE(stream.updateTarget(goal));
    goal[0] = -0.1;
    ASSERT_TRUE(stream.updateTarget(goal));
    auto first = stream.prepareStep();
    ASSERT_TRUE(first) << first.message;
    EXPECT_EQ(first.value.target_sequence, 2u);
    EXPECT_DOUBLE_EQ(stream.estimator().commandPosition()[0], 0.0);
    auto modified = first.value;
    modified.command_rad[0] += 0.01;
    EXPECT_FALSE(stream.commitStep(modified));
    ASSERT_TRUE(stream.commitStep(first.value));
    goal[0] = 1000.0;
    EXPECT_FALSE(stream.updateTarget(goal));
    auto next = stream.computeStep();
    ASSERT_TRUE(next) << next.message;
    EXPECT_EQ(next.value.target_sequence, 2u);
    EXPECT_LT(next.value.command_rad[0], 0.0);
}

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
        config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kExternalWindow;
        config.mpc.max_solver_iterations = 4000;
        config.mpc.solver_eps_abs = 1e-8;
        config.mpc.solver_eps_rel = 1e-8;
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

    struct RunSummary
    {
        bool saw_psf = false;
        bool saw_active_cbf = false;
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
            summary.saw_psf = summary.saw_psf || result.value.reference_policy == ReferencePolicy::kPSF;
            summary.saw_active_cbf = summary.saw_active_cbf || result.value.active_cbf;
            ++summary.steps;
        }
        return summary;
    }

}  // namespace

TEST(MicroiMpcTrack, ExternalWindowAlignsSolverAndDiagnosticsAndAdvancesOnlyOnCommit)
{
    MicroiMPC stream;
    const auto config = trackConfig();
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.3;
    const auto window = mirWindow({}, goal, 1);
    ASSERT_EQ(stream.submitTrackReference(window), ReferenceRejectReason::None);
    microi_mpc::mpc::MPCSolver expected_solver(stream.config().mpc, stream.model().jointLimit());
    for (size_t index = 1; index <= 3; ++index)
    {
        const auto before = stream.estimator().commandPosition();
        auto step = stream.prepareStep();
        ASSERT_TRUE(step) << step.message;
        auto expected = expected_solver.compute(stream.estimator(), stream.reference(), index);
        ASSERT_TRUE(expected) << expected.message;
        EXPECT_EQ(step.value.nominal_position, window.samples[index].position);
        for (size_t axis = 0; axis < stream.model().jointLimit().dof; ++axis)
            EXPECT_NEAR(step.value.jerk[axis], expected.value.next_jerk[axis], 1e-8);
        auto retry = stream.prepareStep();
        ASSERT_TRUE(retry) << retry.message;
        EXPECT_EQ(retry.value.nominal_position, step.value.nominal_position);
        EXPECT_EQ(stream.estimator().commandPosition(), before);
        EXPECT_NEAR(retry.value.nominal_error_rad,
                    microi_mpc::jointMaxAbsDiff(retry.value.command_rad, retry.value.nominal_position), 1e-12);
        ASSERT_TRUE(stream.commitStep(retry.value));
    }
    const auto replacement = mirWindowFromState(stream, goal, 2);
    ASSERT_EQ(stream.submitTrackReference(replacement), ReferenceRejectReason::None);
    auto step = stream.prepareStep();
    ASSERT_TRUE(step) << step.message;
    EXPECT_EQ(step.value.nominal_position, replacement.samples[1].position);
}

TEST(TargetTracking, ReconfigureClearsMirSeedDiagnostics)
{
    MicroiMPC stream;
    MicroiMPCConfig config;
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kMir;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.1;
    ASSERT_TRUE(stream.updateTarget(goal));
    auto mir = stream.computeStep();
    ASSERT_TRUE(mir) << mir.message;
    ASSERT_GT(mir.value.seed_command_sequence, 0u);
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kRegulate;
    ASSERT_TRUE(stream.configure(config));
    auto regulate = stream.computeStep();
    ASSERT_TRUE(regulate) << regulate.message;
    EXPECT_EQ(regulate.value.seed_command_sequence, 0u);
}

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

    EXPECT_TRUE(summary.saw_psf);
    EXPECT_NEAR(mpc.estimator().commandPosition()[0], goal[0], 0.01);
    EXPECT_LT(std::abs(mpc.estimator().commandVelocity()[0]), 0.02);
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kPSF);
    EXPECT_GT(mpc.trackReferenceDiagnostics().applied, 0u);
    const auto status = mpc.runtimeStatus();
    EXPECT_EQ(status.reference_policy, ReferencePolicy::kPSF);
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
    EXPECT_TRUE(summary.saw_psf);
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
    EXPECT_TRUE(summary.saw_psf);
    EXPECT_EQ(mpc.trackReferenceDiagnostics().rejected(), 1u);
}

TEST(MicroiMpcTrack, StaleReferenceHoldsPosition)
{
    auto config = trackConfig();
    config.track.stale_after_s = 0.6;  // opt in: a live producer must refresh
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(config).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);

    auto stale = mirWindow(start, goal, 1u);
    stale.source_time_s = microi_mpc::reference::steadyNowSeconds() - 10.0;
    EXPECT_EQ(mpc.submitTrackReference(std::move(stale)), ReferenceRejectReason::None);

    auto result = mpc.computeStep();
    ASSERT_TRUE(result.ok()) << result.message;
    // Stale reference: the runtime holds the current position; the PSF policy
    // context stays reported and the age stays visible as a diagnostic.
    EXPECT_EQ(result.value.reference_policy, ReferencePolicy::kPSF);
    EXPECT_GT(result.value.reference_age_s, 1.0);
    EXPECT_LT(std::abs(mpc.estimator().commandVelocity()[0]), 0.02);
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
    EXPECT_EQ(result.value.reference_policy, ReferencePolicy::kPSF);
    EXPECT_GT(result.value.reference_age_s, 1.0);
    EXPECT_GT(mpc.estimator().commandPosition()[0], 0.0);
}

TEST(MicroiMpcTrack, FreshWindowReplacesTheWalkFromTheCommandState)
{
    MicroiMPC mpc;
    ASSERT_TRUE(mpc.configure(trackConfig()).ok());
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    mpc.reset(start);
    ASSERT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);
    ASSERT_TRUE(mpc.computeStep().ok());

    // A second window planned from the actual command state is accepted and
    // becomes the applied reference; nothing gates the re-join anymore.
    const auto here = mpc.estimator().commandPosition();
    JointPosition rest{};
    rest[0] = here[0] + 0.05;
    EXPECT_EQ(mpc.submitTrackReference(mirWindow(here, rest, 2u)), ReferenceRejectReason::None);
    auto step = mpc.computeStep();
    ASSERT_TRUE(step.ok());
    EXPECT_EQ(step.value.reference_policy, ReferencePolicy::kPSF);
    EXPECT_EQ(step.value.reference_sequence, 2u);
}

TEST(MicroiMpcTrack, StrategySelectsReferenceInputAndSupportsReconfigure)
{
    using microi_mpc::reference::ReferenceStrategy;
    // ExternalWindow enables the mailbox even when the lower-level mode says Regulate.
    {
        MicroiMPC mpc;
        auto config = trackConfig();
        config.mpc.reference_mode = microi_mpc::mpc::ReferenceMode::kRegulate;
        ASSERT_TRUE(mpc.configure(config).ok());
        mpc.reset(JointPosition{});
        EXPECT_EQ(mpc.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
                  ReferenceRejectReason::None);
    }

    // Reusing the normalized config must allow switching back to Regulate.
    {
        MicroiMPC mpc;
        auto config = trackConfig();
        ASSERT_TRUE(mpc.configure(config).ok());
        config = mpc.config();
        ASSERT_EQ(config.mpc.reference_mode, microi_mpc::mpc::ReferenceMode::kPSF);
        config.reference_strategy = ReferenceStrategy::kRegulate;
        ASSERT_TRUE(mpc.configure(config).ok());
        EXPECT_EQ(mpc.config().mpc.reference_mode, microi_mpc::mpc::ReferenceMode::kRegulate);
        mpc.reset(JointPosition{});
        EXPECT_EQ(mpc.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
                  ReferenceRejectReason::TrackDisabled);
    }

    // The lower-level mode cannot enable the runtime mailbox.
    {
        MicroiMPC mpc;
        auto config = trackConfig();
        config.reference_strategy = ReferenceStrategy::kRegulate;
        config.mpc.reference_mode = microi_mpc::mpc::ReferenceMode::kPSF;
        ASSERT_TRUE(mpc.configure(config).ok());
        mpc.reset(JointPosition{});
        EXPECT_EQ(mpc.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
                  ReferenceRejectReason::TrackDisabled);
    }

    MicroiMPC regulated;
    MicroiMPCConfig plain;
    plain.control_period = kDt;
    plain.mpc.dt = kDt;
    ASSERT_TRUE(regulated.configure(plain).ok());
    EXPECT_EQ(regulated.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
              ReferenceRejectReason::TrackDisabled);
}

TEST(MicroiMpcTrack, RegulatePolicyStaysRegulateThroughCompute)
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

    JointPosition goal{};
    goal[0] = 0.4;
    ASSERT_TRUE(mpc.setGoal(goal).ok());
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kRegulate);
    auto moving = mpc.computeStep();
    ASSERT_TRUE(moving.ok()) << moving.message;
    EXPECT_EQ(moving.value.reference_policy, ReferencePolicy::kRegulate);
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
    ASSERT_EQ(first.value.reference_policy, ReferencePolicy::kPSF);

    JointPosition rest{};
    rest[0] = 0.1;
    ASSERT_TRUE(mpc.setGoal(rest).ok());
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kRegulate);
    EXPECT_TRUE(mpc.hasGoal());
    auto after = mpc.computeStep();
    ASSERT_TRUE(after.ok()) << after.message;
    EXPECT_EQ(after.value.reference_policy, ReferencePolicy::kRegulate);
}

// PSF acceptance: a dynamic obstacle that blocks the nominal keeps the runtime
// tracking (the CBF holds the command and `active_cbf` reports it; deviation is
// diagnostic and never a fallback trigger). Once it moves away a fresh window
// from the command state rejoins and converges. The pose mailbox is the only
// thing that changes the scene.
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
    // The gate starts through the tool. The pre-knot-selection default was a
    // soft barrier with the braking distance on every row.
    config.cbf.safety.hard_knots = microi_mpc::cbf::KnotSelection::kNone;
    config.cbf.safety.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kAll;
    config.cbf.decay.margin.brake_margin_knots = microi_mpc::cbf::KnotSelection::kAll;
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
    frame.poses[0].has_twist = true;
    ASSERT_EQ(mpc.submitDynamicObstacleFrame(frame), microi_mpc::collision::DynamicFrameRejectReason::None);
    ASSERT_EQ(mpc.submitTrackReference(mirWindow(start, goal, 1u)), ReferenceRejectReason::None);

    // The gate blocks the nominal. Under PSF semantics the CBF holds the
    // command while the runtime keeps tracking; the active barrier row is the
    // diagnostic the caller keys on. Once the window is walked out the runtime
    // lands on its endpoint and keeps tracking it.
    bool saw_active_cbf = false;
    for (size_t step = 0; step < 400; ++step)
    {
        auto result = mpc.computeStep();
        ASSERT_TRUE(result.ok()) << result.message;
        saw_active_cbf = saw_active_cbf || result.value.active_cbf;
    }
    EXPECT_TRUE(saw_active_cbf);
    EXPECT_EQ(mpc.dynamicObstacleDiagnostics().applied, 1u);
    // The barrier pushed the command off the gate before it could pass.
    EXPECT_GT(std::abs(mpc.estimator().commandPosition()[0]), 0.005);

    // The command is already held at the barrier; give the hold a few windows
    // to settle before moving the gate.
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
    frame.poses[0].has_twist = true;
    ASSERT_EQ(mpc.submitDynamicObstacleFrame(frame), microi_mpc::collision::DynamicFrameRejectReason::None);

    // Rejoin: a fresh window from the actual command state.
    ASSERT_EQ(mpc.submitTrackReference(mirWindowFromState(mpc, goal, 2u)), ReferenceRejectReason::None);

    bool saw_psf = false;
    for (size_t step = 0; step < 300; ++step)
    {
        auto result = mpc.computeStep();
        ASSERT_TRUE(result.ok()) << result.message;
        saw_psf = saw_psf || result.value.reference_policy == ReferencePolicy::kPSF;
        if (microi_mpc::jointMaxAbsDiff(mpc.estimator().commandPosition(), goal) < 0.01 &&
            microi_mpc::jointMaxAbsValue(mpc.estimator().commandVelocity()) < 0.02)
        {
            break;
        }
    }
    EXPECT_TRUE(saw_psf) << "the cleared path should rejoin PSF tracking";
    EXPECT_EQ(mpc.referencePolicy(), ReferencePolicy::kPSF);
    EXPECT_NEAR(mpc.estimator().commandPosition()[0], goal[0], 0.01);
    EXPECT_LT(std::abs(mpc.estimator().commandVelocity()[0]), 0.02);
    EXPECT_EQ(mpc.dynamicObstacleDiagnostics().applied, 2u);
}
