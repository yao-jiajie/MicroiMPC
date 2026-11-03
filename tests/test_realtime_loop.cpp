#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <vector>

#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/runtime/realtime_loop.h"
#include "microi_mpc/transport/recording_transport.h"

using microi_mpc::ErrorCode;
using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::RealtimeLoop;
using microi_mpc::RealtimeLoopConfig;
using microi_mpc::SegmentDiagnostics;
using microi_mpc::transport::RecordingTransport;

namespace
{
    constexpr int kBatchPoints = microi_mpc::constants::kAgilebotPointsPerSegment;
    constexpr double kBatchSample = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    constexpr double kBatchSegment = kBatchSample * static_cast<double>(kBatchPoints);

    MicroiMPCConfig regulateConfig()
    {
        MicroiMPCConfig cfg;
        cfg.control_period = microi_mpc::constants::kDefaultControlPeriodSeconds;
        cfg.mpc.horizon = 16;
        cfg.mpc.dt = cfg.control_period;
        cfg.mpc.weight_tracking = 50.0;
        cfg.mpc.polish = false;
        cfg.cbf.enabled = false;
        return cfg;
    }

    MicroiMPCConfig batchConfig()
    {
        MicroiMPCConfig cfg = regulateConfig();
        cfg.control_period = kBatchSegment;
        cfg.mpc.dt = cfg.control_period;
        return cfg;
    }

    RealtimeLoopConfig dryLoop(double max_s, bool check_settle)
    {
        RealtimeLoopConfig loop;
        loop.sleep = false;
        loop.use_feedback = false;
        loop.max_duration_s = max_s;
        loop.check_settle = check_settle;
        return loop;
    }

    RealtimeLoopConfig dryBatchLoop(double max_s, bool check_settle)
    {
        RealtimeLoopConfig loop = dryLoop(max_s, check_settle);
        loop.points_per_segment = kBatchPoints;
        loop.sample_period_s = kBatchSample;
        loop.period_s = kBatchSegment;
        return loop;
    }

    /// Regulate from `start` towards `goal` over the batch path.
    struct BatchRun
    {
        MicroiMPC stream;
        RecordingTransport bus;
    };

    void primeBatch(BatchRun* run, const JointPosition& start, const JointPosition& goal)
    {
        ASSERT_TRUE(run->stream.configure(batchConfig()));
        run->stream.reset(start);
        ASSERT_TRUE(run->stream.setGoal(goal));
    }

    class OrderedTransport final : public RecordingTransport
    {
       public:
        std::vector<std::string> events;

        microi_mpc::Result<void> sendSegment(const std::vector<microi_mpc::transport::RealtimeCommand>& points) override
        {
            events.push_back("send" + std::to_string(points.front().seq));
            return RecordingTransport::sendSegment(points);
        }

        microi_mpc::Result<void> waitAck(std::uint32_t seq) override
        {
            events.push_back("ack" + std::to_string(seq));
            return RecordingTransport::waitAck(seq);
        }
    };

    /// Feedback whose trajectory time is always far beyond any sent sample:
    /// the cabinet claims the whole axis has already played.
    class PlayedOutTransport final : public RecordingTransport
    {
       public:
        [[nodiscard]] microi_mpc::Result<bool> pollFeedback(microi_mpc::transport::JointFeedback& out) override
        {
            out.time_stamp = microi_mpc::transport::secondsToTrajTime(10.0);
            return microi_mpc::Result<bool>::success(true);
        }
    };
}  // namespace

TEST(RealtimeLoop, ExternalWindowDoesNotSettleOnPreviousPointGoal)
{
    auto config = batchConfig();
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kExternalWindow;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    ASSERT_TRUE(stream.setGoal({}));
    microi_mpc::reference::NominalWindow window;
    window.dt = config.control_period;
    window.sequence = 1;
    window.samples.resize(config.mpc.horizon + 4);
    for (size_t i = 0; i < window.size(); ++i)
        window.samples[i].time_s = i * window.dt;
    ASSERT_EQ(stream.submitTrackReference(window), microi_mpc::reference::ReferenceRejectReason::None);
    RecordingTransport bus;
    RealtimeLoop loop;
    auto result = loop.run(stream, bus, dryBatchLoop(2 * kBatchSegment, true));
    ASSERT_TRUE(result) << result.message;
    EXPECT_FALSE(result.value.settled);
    EXPECT_EQ(result.value.steps, 2u);
}

TEST(RealtimeLoop, MirTargetUsesPreparedCubicAndCommitsOnlyAfterSend)
{
    auto config = batchConfig();
    config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kMir;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(config));
    stream.reset({});
    JointPosition goal{};
    goal[0] = 0.1;
    ASSERT_TRUE(stream.updateTarget(goal));
    class InspectTransport final : public RecordingTransport
    {
       public:
        MicroiMPC* stream = nullptr;
        JointPosition previous{};
        bool saw_motion = false;
        microi_mpc::Result<void> sendSegment(const std::vector<microi_mpc::transport::RealtimeCommand>& points) override
        {
            EXPECT_LT(microi_mpc::jointMaxAbsDiff(stream->estimator().commandPosition(), previous), 1e-12);
            previous = points.back().position;
            saw_motion = saw_motion || std::abs(previous[0]) > 1e-8;
            return RecordingTransport::sendSegment(points);
        }
    } bus;
    bus.stream = &stream;
    RealtimeLoop loop;
    auto result = loop.run(stream, bus, dryBatchLoop(0.16, false));
    ASSERT_TRUE(result) << result.message;
    EXPECT_TRUE(bus.saw_motion);
    EXPECT_NEAR(stream.estimator().commandPosition()[0], bus.previous[0], 1e-12);
}

TEST(RealtimeLoop, HandshakeIsTheCurrentCommandNotAJump)
{
    // The default weight_jerk damps the landing enough that the segment
    // before settle reads as stalled; this test pins the handshake and
    // seq mechanics, so it uses the unregularized config.
    MicroiMPCConfig cfg = regulateConfig();
    cfg.mpc.weight_jerk = 0.0;
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(cfg));
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    goal[0] = 0.07;
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(goal));

    RecordingTransport bus;
    RealtimeLoopConfig loop = dryLoop(0.2, true);
    int stalled = 0;
    loop.on_segment = [&stalled](const microi_mpc::SegmentDiagnostics& d)
    {
        if (d.stalled)
        {
            ++stalled;
        }
    };
    auto result = RealtimeLoop().run(stream, bus, loop);
    ASSERT_TRUE(result) << result.message;
    ASSERT_FALSE(bus.sent.empty());
    EXPECT_EQ(bus.sent.front().seq, 0u);
    EXPECT_NEAR(bus.sent.front().position[0], start[0], 1e-12);
    // A moving run on the one-point path must not read as stalled just
    // because each segment carries a single sample.
    EXPECT_EQ(stalled, 0);
    EXPECT_EQ(result.value.stalled_segments, 0);
    const double dt = regulateConfig().control_period;
    for (const auto& cmd : bus.sent)
    {
        EXPECT_NEAR(cmd.time_from_start_s, static_cast<double>(cmd.seq) * dt, 1e-15);
        EXPECT_LT(std::abs(cmd.position[0] - start[0]), 0.03);
    }
    EXPECT_GE(bus.stops, 1);
}

TEST(RealtimeLoop, ConsecutiveUnconvergedEscalatesWhenEnabled)
{
    // One ADMM iteration makes the test QP hit the cap every window, the
    // deterministic stand-in for a cell whose barrier rows go stale (with
    // the default tolerances and weight_jerk the QP now converges).
    MicroiMPCConfig cfg = regulateConfig();
    cfg.mpc.max_solver_iterations = 1;
    cfg.mpc.qp_backend = microi_mpc::mpc::QpBackend::kOsqp;  // capped-ADMM path
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(cfg));
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    goal[0] = 0.07;
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(goal));

    RecordingTransport bus;
    RealtimeLoopConfig loop = dryLoop(0.2, true);
    loop.max_consecutive_unconverged = 2;
    auto result = RealtimeLoop().run(stream, bus, loop);
    // The failure Result drops the accumulated diagnostics, so only the
    // message and the stop can be asserted here; the counter itself is
    // covered by the success path in the dry-run tests.
    EXPECT_FALSE(result);
    EXPECT_NE(result.message.find("did not converge"), std::string::npos) << result.message;
    EXPECT_GE(bus.stops, 1);
}

TEST(RealtimeLoop, AckTimeoutSendsStopAndDoesNotRetransmit)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.02;
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(goal));

    RecordingTransport bus;
    bus.fail_ack_at = 1;
    auto result = RealtimeLoop().run(stream, bus, dryLoop(1.0, true));
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kTimeout);
    EXPECT_GE(bus.stops, 1);
    int seq1 = 0;
    for (const auto& cmd : bus.sent)
    {
        if (cmd.seq == 1)
        {
            ++seq1;
        }
    }
    EXPECT_EQ(seq1, 1);
}

TEST(RealtimeLoop, KeepsSentSamplesAfterAckTimeout)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.02;
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(goal));

    RecordingTransport bus;
    bus.fail_ack_at = 1;
    RealtimeLoop loop;
    auto result = loop.run(stream, bus, dryLoop(1.0, true));
    EXPECT_FALSE(result);
    ASSERT_GE(loop.sent().size(), 2u);
    EXPECT_EQ(loop.sent().front().seq, 0u);
    bool saw_seq1 = false;
    for (const auto& cmd : loop.sent())
    {
        if (cmd.seq == 1)
        {
            saw_seq1 = true;
        }
    }
    EXPECT_TRUE(saw_seq1);
}

TEST(RealtimeLoop, SendFailureSendsStopAndRecordsNothing)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    JointPosition start{};
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(start));

    RecordingTransport bus;
    bus.fail_send = true;
    auto result = RealtimeLoop().run(stream, bus, dryLoop(1.0, false));
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kCommunicationError);
    EXPECT_TRUE(bus.sent.empty());
    EXPECT_GE(bus.stops, 1);
}

TEST(RealtimeLoop, UnconfiguredStreamIsRejected)
{
    MicroiMPC stream;
    RecordingTransport bus;
    auto result = RealtimeLoop().run(stream, bus, {});
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kSessionNotReady);
    EXPECT_TRUE(bus.sent.empty());
}

TEST(RealtimeLoop, GbtBatchRejectsFourMillisecondSamples)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    stream.reset({});
    ASSERT_TRUE(stream.setGoal({}));

    RecordingTransport bus;
    auto config = dryBatchLoop(kBatchSegment, false);
    config.sample_period_s = 0.004;
    auto result = RealtimeLoop().run(stream, bus, config);
    ASSERT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kInvalidArgument);
    EXPECT_NE(result.message.find("exactly 1 ms"), std::string::npos);
    EXPECT_TRUE(bus.sent.empty());
}

TEST(RealtimeLoop, RecordingTransportIsThePublicDryRunBus)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(regulateConfig()));
    JointPosition start{};
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(start));

    RecordingTransport bus;
    const auto max_s = 8 * microi_mpc::constants::kDefaultControlPeriodSeconds;
    auto result = RealtimeLoop().run(stream, bus, dryLoop(max_s, false));
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(result.value.steps, 8);
    EXPECT_EQ(bus.sent.size(), 9u);
    EXPECT_EQ(bus.stops, 1);
}

TEST(RealtimeLoop, SixteenPointSegmentIsOneSeqAndOneMsSamples)
{
    const int n = kBatchPoints;
    const double sample = kBatchSample;

    BatchRun run;
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    goal[0] = 0.12;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto result = RealtimeLoop().run(run.stream, run.bus, dryBatchLoop(kBatchSegment, false));
    ASSERT_TRUE(result) << result.message;
    ASSERT_EQ(run.bus.sent.size(), static_cast<size_t>(2 * n));
    EXPECT_EQ(result.value.steps, 1);
    // Handshake plus one QP window, each a single TrajectorySegment.
    EXPECT_EQ(run.bus.segment_sizes, std::vector<int>({n, n}));
    for (int i = 0; i < n; ++i)
    {
        EXPECT_EQ(run.bus.sent[static_cast<size_t>(i)].seq, 0u);
        EXPECT_NEAR(run.bus.sent[static_cast<size_t>(i)].position[0], start[0], 1e-12);
        EXPECT_NEAR(run.bus.sent[static_cast<size_t>(i)].time_from_start_s, static_cast<double>(i) * sample, 1e-15);
        EXPECT_EQ(run.bus.sent[static_cast<size_t>(n + i)].seq, 1u);
        EXPECT_NEAR(run.bus.sent[static_cast<size_t>(n + i)].time_from_start_s, static_cast<double>(n + i) * sample,
                    1e-15);
    }
    bool moved = false;
    for (int i = n; i < 2 * n; ++i)
    {
        if (std::abs(run.bus.sent[static_cast<size_t>(i)].position[0] - start[0]) > 1e-6)
        {
            moved = true;
        }
    }
    EXPECT_TRUE(moved);
    EXPECT_LT(std::abs(run.bus.sent.back().position[0] - start[0]), 0.08);
    EXPECT_EQ(run.bus.stops, 1);
}

TEST(RealtimeLoop, StartupHoldSegmentsArePipelinedBeforeAckAndMotion)
{
    MicroiMPC stream;
    ASSERT_TRUE(stream.configure(batchConfig()));
    JointPosition start{};
    JointPosition goal = start;
    goal[0] = 0.2;
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(goal));

    OrderedTransport bus;
    auto loop = dryBatchLoop(2.0 * kBatchSegment, false);
    loop.startup_hold_segments = 3;
    bool opened = false;
    loop.before_send = [&]()
    {
        EXPECT_TRUE(bus.sent.empty());
        opened = true;
    };
    auto result = RealtimeLoop().run(stream, bus, loop);
    ASSERT_TRUE(result) << result.message;
    EXPECT_TRUE(opened);
    ASSERT_GE(bus.events.size(), 7u);
    EXPECT_EQ(bus.events[0], "send0");
    EXPECT_EQ(bus.events[1], "send1");
    EXPECT_EQ(bus.events[2], "send2");
    EXPECT_EQ(bus.events[3], "ack0");
    EXPECT_EQ(bus.events[4], "ack1");
    EXPECT_EQ(bus.events[5], "ack2");
    EXPECT_EQ(bus.events[6], "send3");
    for (size_t i = 0; i < 3u * static_cast<size_t>(kBatchPoints); ++i)
    {
        EXPECT_EQ(bus.sent[i].position, start);
    }
}

TEST(RealtimeLoop, BatchModeRefusesToRunWithoutTheHandshake)
{
    BatchRun run;
    JointPosition start{};
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, start));

    auto loop = dryBatchLoop(kBatchSegment, false);
    loop.handshake_hold = false;
    auto result = RealtimeLoop().run(run.stream, run.bus, loop);
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kInvalidArgument);
    EXPECT_TRUE(run.bus.sent.empty());
}

TEST(RealtimeLoop, BatchWireStateIsMirsOwnNotAPositionDifference)
{
    BatchRun run;
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.6;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto result = RealtimeLoop().run(run.stream, run.bus, dryBatchLoop(4.0 * kBatchSegment, false));
    ASSERT_TRUE(result) << result.message;
    ASSERT_GE(run.bus.sent.size(), static_cast<size_t>(3 * kBatchPoints));

    // Backward differencing a jerk-limited profile lags the true derivative,
    // so the wire fields must not simply reproduce it.
    bool differs = false;
    for (size_t i = static_cast<size_t>(kBatchPoints) + 1; i < run.bus.sent.size(); ++i)
    {
        const double fd = (run.bus.sent[i].position[0] - run.bus.sent[i - 1].position[0]) / kBatchSample;
        if (std::abs(run.bus.sent[i].velocity[0] - fd) > 1e-6)
        {
            differs = true;
        }
        EXPECT_TRUE(std::isfinite(run.bus.sent[i].velocity[0]));
        EXPECT_TRUE(std::isfinite(run.bus.sent[i].acceleration[0]));
    }
    EXPECT_TRUE(differs);

    // Mid-move the arm is genuinely turning, so a zeroed derivative would be
    // a silent lie on the wire.
    bool moving = false;
    for (const auto& cmd : run.bus.sent)
    {
        if (std::abs(cmd.velocity[0]) > 1e-4)
        {
            moving = true;
        }
    }
    EXPECT_TRUE(moving);
}

TEST(RealtimeLoop, EstimatorCarriesTheLastSentStateNotTheCarrot)
{
    BatchRun run;
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.6;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto result = RealtimeLoop().run(run.stream, run.bus, dryBatchLoop(3.0 * kBatchSegment, false));
    ASSERT_TRUE(result) << result.message;
    const auto& last = run.bus.sent.back();
    for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
    {
        EXPECT_NEAR(run.stream.estimator().commandPosition()[j], last.position[j], 1e-12) << "axis " << j;
        EXPECT_NEAR(run.stream.estimator().commandVelocity()[j], last.velocity[j], 1e-9) << "axis " << j;
        EXPECT_NEAR(run.stream.estimator().commandAcceleration()[j], last.acceleration[j], 1e-6) << "axis " << j;
    }
    // Still short of the goal: the window is a leading prefix, not a jump to
    // wherever the QP is currently aiming.
    EXPECT_LT(last.position[0], goal[0]);
    EXPECT_GT(last.position[0], 0.0);
}

TEST(RealtimeLoop, BatchSamplesStayContinuousAcrossTheSplice)
{
    BatchRun run;
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.6;
    goal[1] = -0.3;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto loop = dryBatchLoop(5.0 * kBatchSegment, false);
    double worst_ratio = 0.0;
    double worst_slack = 0.0;
    loop.on_segment = [&worst_ratio, &worst_slack](const SegmentDiagnostics& d)
    {
        worst_ratio = std::max(worst_ratio, d.max_limit_ratio);
        worst_slack = std::max(worst_slack, d.max_slack);
    };
    auto result = RealtimeLoop().run(run.stream, run.bus, loop);
    ASSERT_TRUE(result) << result.message;
    ASSERT_GT(run.bus.sent.size(), static_cast<size_t>(2 * kBatchPoints));

    // The gate checks the analytic states that are sent and committed, so its
    // verdict has to come back clean and be visible per segment.
    EXPECT_LE(result.value.max_limit_ratio, 1.0 + 1e-9);
    EXPECT_NEAR(worst_ratio, result.value.max_limit_ratio, 1e-12);
    EXPECT_NEAR(worst_slack, result.value.max_slack, 1e-12);

    const auto limit = run.stream.model().jointLimit();
    for (size_t i = 1; i < run.bus.sent.size(); ++i)
    {
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            const double dv = std::abs(run.bus.sent[i].velocity[j] - run.bus.sent[i - 1].velocity[j]);
            const double da = std::abs(run.bus.sent[i].acceleration[j] - run.bus.sent[i - 1].acceleration[j]);
            EXPECT_LE(dv, limit.acceleration_max[j] * kBatchSample * 1.5 + 1e-9) << "sample " << i << " axis " << j;
            EXPECT_LE(da, limit.jerk_max[j] * kBatchSample * 1.5 + 1e-9) << "sample " << i << " axis " << j;
        }
    }
}

TEST(RealtimeLoop, NearGoalIsStretchedOverTheWindowNotPaddedWithRepeats)
{
    BatchRun run;
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    // Well inside what one window can cover, so a naive fill would arrive in a
    // couple of samples and repeat the goal for the rest of the segment.
    goal[0] = start[0] + 1e-4;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto result = RealtimeLoop().run(run.stream, run.bus, dryBatchLoop(kBatchSegment, false));
    ASSERT_TRUE(result) << result.message;
    ASSERT_EQ(run.bus.sent.size(), static_cast<size_t>(2 * kBatchPoints));

    // Repeated samples are what the cabinet reads as a stalled trajectory, and
    // an early stop inside the window wastes play time the next guide target needs.
    int settled_samples = 0;
    for (int i = kBatchPoints; i < 2 * kBatchPoints; ++i)
    {
        const auto& cmd = run.bus.sent[static_cast<size_t>(i)];
        if (std::abs(cmd.position[0] - goal[0]) < 1e-9)
        {
            ++settled_samples;
        }
        if (i > kBatchPoints)
        {
            EXPECT_NE(cmd.position[0], run.bus.sent[static_cast<size_t>(i - 1)].position[0])
                << "sample " << i << " repeats its predecessor";
        }
    }
    EXPECT_LE(settled_samples, 1) << "the hop reached the goal early and then idled";
}

TEST(RealtimeLoop, FarGoalWindowIsALeadingPrefixThatIsStillMoving)
{
    BatchRun run;
    JointPosition start{};
    JointPosition goal{};
    // Far past anything one 64 ms window can cover.
    goal[0] = 1.2;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto result = RealtimeLoop().run(run.stream, run.bus, dryBatchLoop(kBatchSegment, false));
    ASSERT_TRUE(result) << result.message;
    ASSERT_EQ(run.bus.sent.size(), static_cast<size_t>(2 * kBatchPoints));

    const auto& first_new = run.bus.sent[static_cast<size_t>(kBatchPoints)];
    const auto& handshake_end = run.bus.sent[static_cast<size_t>(kBatchPoints) - 1];
    // Frame 0 of the MIR plan is the state already on the wire, so the segment
    // starts at t + 1 ms rather than resending the previous end point.
    EXPECT_NE(first_new.position[0], handshake_end.position[0]);

    for (int i = kBatchPoints + 1; i < 2 * kBatchPoints; ++i)
    {
        EXPECT_GT(run.bus.sent[static_cast<size_t>(i)].position[0],
                  run.bus.sent[static_cast<size_t>(i - 1)].position[0])
            << "sample " << i;
    }
    // A prefix, not an endpoint: the arm is still accelerating out of the
    // window, so forcing rest here would be an invented stop.
    const auto& last = run.bus.sent.back();
    EXPECT_GT(last.velocity[0], 1e-4);
    EXPECT_LT(last.position[0], goal[0]);
}

TEST(RealtimeLoop, FailedSendRollsTheCommandStateBack)
{
    BatchRun run;
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    goal[0] = 0.4;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    // seq 0 is the handshake; the first computed window is seq 1.
    run.bus.fail_ack_at = 1;
    auto result = RealtimeLoop().run(run.stream, run.bus, dryBatchLoop(4.0 * kBatchSegment, false));
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kTimeout);
    EXPECT_GE(run.bus.stops, 1);

    // computeStep() pushed its guide target before the failure. Leaving that behind
    // would mean the next window plans from a point the arm never got.
    for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
    {
        EXPECT_NEAR(run.stream.estimator().commandPosition()[j], start[j], 1e-12) << "axis " << j;
        EXPECT_NEAR(run.stream.estimator().commandVelocity()[j], 0.0, 1e-12) << "axis " << j;
        EXPECT_NEAR(run.stream.estimator().commandAcceleration()[j], 0.0, 1e-12) << "axis " << j;
    }
}

TEST(RealtimeLoop, WorkBudgetOverrunStopsInsteadOfStarvingTheQueue)
{
    BatchRun run;
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.6;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto loop = dryBatchLoop(4.0 * kBatchSegment, false);
    loop.segment_wall_budget_s = 1e-9;
    loop.max_consecutive_overruns = 0;
    auto result = RealtimeLoop().run(run.stream, run.bus, loop);
    EXPECT_FALSE(result);
    EXPECT_EQ(result.code, ErrorCode::kSessionNotReady);
    EXPECT_NE(result.message.find("budget"), std::string::npos) << result.message;
    EXPECT_GE(run.bus.stops, 1);
}

TEST(RealtimeLoop, PredictionDeadlineRejectsBeforeSendingMotion)
{
    BatchRun run;
    auto cfg = batchConfig();
    cfg.mpc.qp_backend = microi_mpc::mpc::QpBackend::kHpipm;
    cfg.cbf.enabled = cfg.cbf.prediction.enabled = true;
    ASSERT_TRUE(run.stream.configure(cfg));
    JointPosition start{}, goal{};
    start[0] = .05;
    goal[0] = .2;
    run.stream.reset(start);
    ASSERT_TRUE(run.stream.setGoal(goal));
    auto loop = dryBatchLoop(4 * kBatchSegment, false);
    loop.segment_wall_budget_s = 1e-12;
    const auto result = RealtimeLoop().run(run.stream, run.bus, loop);
    ASSERT_FALSE(result.ok());
    EXPECT_NE(result.message.find("budget"), std::string::npos) << result.message;
    EXPECT_EQ(run.stream.estimator().commandPosition(), start);
    EXPECT_GE(run.bus.stops, 1);
    // Only the startup hold may be sent; no computed motion packet is accepted.
    for (const auto& command : run.bus.sent)
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
            EXPECT_DOUBLE_EQ(command.position[j], start[j]);
}

TEST(RealtimeLoop, LastFragmentIsNotAcknowledgedAndIsDrained)
{
    BatchRun run;
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    goal[0] = 0.07;
    ASSERT_NO_FATAL_FAILURE(primeBatch(&run, start, goal));

    auto loop = dryBatchLoop(4.0, true);
    loop.sleep = true;
    const auto t0 = std::chrono::steady_clock::now();
    auto result = RealtimeLoop().run(run.stream, run.bus, loop);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_TRUE(result) << result.message;
    ASSERT_TRUE(result.value.settled);

    const auto last_seq = run.bus.sent.back().seq;
    EXPECT_TRUE(run.bus.sent.back().last_fragment);
    for (const auto& seq : run.bus.acks)
    {
        EXPECT_NE(seq, last_seq) << "the last fragment carries no ACK";
    }
    // Only the final segment is a last fragment.
    for (size_t i = 0; i + kBatchPoints < run.bus.sent.size(); ++i)
    {
        EXPECT_FALSE(run.bus.sent[i].last_fragment) << "sample " << i;
    }
    // No feedback here, so the drain sleeps the timed estimate: three play
    // windows (the previously ACKed segment may be unplayed when the last
    // fragment leaves) plus margin.
    EXPECT_GE(wall, 0.045) << "the last fragment needs the unplayed segment plus itself before teardown";
    // Settling is not a fault, so no 二类停止 goes out.
    EXPECT_EQ(run.bus.stops, 0);
}

TEST(RealtimeLoop, FeedbackProvenPlayoutEndsTheDrainEarly)
{
    MicroiMPC stream;
    auto cfg = batchConfig();
    cfg.mpc.qp_backend = microi_mpc::mpc::QpBackend::kOsqp;  // timing test, not the solver
    ASSERT_TRUE(stream.configure(cfg));
    JointPosition start{};
    start[0] = 0.05;
    JointPosition goal = start;
    goal[0] = 0.07;
    stream.reset(start);
    ASSERT_TRUE(stream.setGoal(goal));

    PlayedOutTransport bus;
    auto loop = dryBatchLoop(4.0, true);
    loop.sleep = true;
    loop.use_feedback = true;
    const auto t0 = std::chrono::steady_clock::now();
    auto result = RealtimeLoop().run(stream, bus, loop);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_TRUE(result) << result.message;
    ASSERT_TRUE(result.value.settled);
    // The feedback trajectory time is beyond the last sent sample, so the
    // drain must not sleep the 60 ms timed estimate.
    EXPECT_LT(wall, 0.03);
}
