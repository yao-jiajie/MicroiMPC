#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/stoppable_backup.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::ControlMode;
using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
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

    struct RunSummary
    {
        bool saw_track = false;
        bool saw_fallback = false;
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
            summary.saw_track = summary.saw_track || result.value.mode == ControlMode::kTrack;
            summary.saw_fallback = summary.saw_fallback || result.value.mode == ControlMode::kFallback;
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
    EXPECT_EQ(mpc.controlMode(), ControlMode::kTrack);
    EXPECT_GT(mpc.trackReferenceDiagnostics().applied, 0u);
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
    EXPECT_EQ(result.value.mode, ControlMode::kFallback);
    EXPECT_GT(result.value.reference_age_s, 1.0);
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

    // A window starting far from the command is not a rejoin; it is dropped.
    JointPosition far{};
    far[0] = 1.0;
    EXPECT_EQ(mpc.submitTrackReference(mirWindow(far, far, 2u)), ReferenceRejectReason::None);
    auto rejected = mpc.computeStep();
    ASSERT_TRUE(rejected.ok());
    EXPECT_EQ(rejected.value.mode, ControlMode::kFallback);
    EXPECT_EQ(mpc.trackRejoinRejections(), 1u);

    // A window starting at the command state rejoins.
    const auto here = mpc.estimator().commandPosition();
    EXPECT_EQ(mpc.submitTrackReference(mirWindow(here, here, 3u)), ReferenceRejectReason::None);
    auto rejoined = mpc.computeStep();
    ASSERT_TRUE(rejoined.ok());
    EXPECT_EQ(rejoined.value.mode, ControlMode::kTrack);
    EXPECT_EQ(rejoined.value.reference_sequence, 3u);
}

TEST(MicroiMpcTrack, TrackMustBeConfiguredConsistently)
{
    MicroiMPC mpc;
    auto config = trackConfig();
    config.mpc.reference_mode = microi_mpc::mpc::ReferenceMode::kRegulate;
    EXPECT_FALSE(mpc.configure(config).ok());

    MicroiMPC regulated;
    MicroiMPCConfig plain;
    plain.control_period = kDt;
    plain.mpc.dt = kDt;
    ASSERT_TRUE(regulated.configure(plain).ok());
    EXPECT_EQ(regulated.submitTrackReference(mirWindow(JointPosition{}, JointPosition{}, 1u)),
              ReferenceRejectReason::TrackDisabled);
}
