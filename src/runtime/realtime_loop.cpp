#include "microi_mpc/runtime/realtime_loop.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include "microi_mpc/estimation/delay_estimate.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/robot_model/joint_limit.h"

namespace microi_mpc
{
    namespace
    {
        using Clock = std::chrono::steady_clock;
        using Frames = std::vector<reference::MirFrame>;

        /// A window whose commanded velocity and acceleration are both ~zero
        /// while the goal is far counts as stalled: a tracking run always has
        /// a nonzero acceleration during its jerk ramp, so this only fires
        /// when the QP is genuinely frozen (e.g. opposing barriers cancel).
        constexpr double kStallVelocityEps = 1e-4;      // rad/s
        constexpr double kStallAccelerationEps = 1e-3;  // rad/s^2

        double elapsedMs(Clock::time_point since)
        {
            return std::chrono::duration<double>(Clock::now() - since).count() * 1000.0;
        }

        bool cancelled(const RealtimeLoopConfig& config, const std::atomic<bool>& stop)
        {
            return stop.load() || (config.cancel != nullptr && config.cancel->load());
        }

        bool nearGoal(const JointPosition& q, const JointPosition& goal, double settle_rad)
        {
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                if (std::abs(q[j] - goal[j]) > settle_rad)
                {
                    return false;
                }
            }
            return true;
        }

        bool nearRest(const JointPosition& v, double settle_rad_s)
        {
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                if (std::abs(v[j]) > settle_rad_s)
                {
                    return false;
                }
            }
            return true;
        }

        double maxAbsDiff(const JointPosition& a, const JointPosition& b)
        {
            double m = 0.0;
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                m = std::max(m, std::abs(a[j] - b[j]));
            }
            return m;
        }

        double maxAbsValue(const JointPosition& x)
        {
            double m = 0.0;
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                m = std::max(m, std::abs(x[j]));
            }
            return m;
        }

        /// The one state the next window may start from: what the last sample
        /// actually sent carries.
        struct CommandState
        {
            JointPosition q{};
            JointPosition v{};
            JointPosition a{};
        };

        CommandState snapshotCommand(MicroiMPC& stream)
        {
            return CommandState{stream.estimator().commandPosition(), stream.estimator().commandVelocity(),
                                stream.estimator().commandAcceleration()};
        }

        void restoreCommand(MicroiMPC& stream, const CommandState& state)
        {
            stream.estimator().setCommandState(state.q, state.v, state.a);
        }

        std::string at(size_t sample, size_t axis)
        {
            return " (sample " + std::to_string(sample + 1) + ", axis " + std::to_string(axis) + ")";
        }

        std::vector<transport::RealtimeCommand> holdSegment(const JointPosition& q, int n, std::uint32_t seq,
                                                            double sample_dt, bool last_fragment)
        {
            std::vector<transport::RealtimeCommand> points(static_cast<size_t>(n));
            for (int i = 0; i < n; ++i)
            {
                auto& cmd = points[static_cast<size_t>(i)];
                cmd.position_rad = q;
                cmd.seq = seq;
                cmd.last_fragment = last_fragment;
                cmd.time_from_start_s =
                    (static_cast<double>(seq) * static_cast<double>(n) + static_cast<double>(i)) * sample_dt;
            }
            return points;
        }

        /// time_from_start is the global sample index on the wire axis, which
        /// is why batch mode insists on the seq 0 handshake: it owns samples
        /// 0..n-1 and every later segment continues from there.
        void stampSegment(std::vector<transport::RealtimeCommand>* points, std::uint32_t seq, int n, double sample_dt,
                          bool last_fragment)
        {
            for (int i = 0; i < static_cast<int>(points->size()); ++i)
            {
                auto& cmd = (*points)[static_cast<size_t>(i)];
                cmd.seq = seq;
                cmd.last_fragment = last_fragment;
                cmd.time_from_start_s =
                    (static_cast<double>(seq) * static_cast<double>(n) + static_cast<double>(i)) * sample_dt;
                cmd.trajectory_time_stamp = transport::secondsToTrajTime(0.0);
            }
        }

        /// n samples covering t = sample_dt .. n * sample_dt from `start`,
        /// evaluating the cubic the QP already solved for.
        ///
        /// `jerk` is the QP's own decision variable for this window, not a
        /// number re-derived from its position output: the boxes were written
        /// on this cubic's analytic extrema, so every 1 ms sample of it is
        /// inside them by construction, and the splice jerk between windows is
        /// a convex combination of two in-box values.
        Frames fillSegment(const CommandState& start, const JointPosition& jerk, int n, double sample_dt)
        {
            const auto count = static_cast<size_t>(n);
            Frames out(count);
            for (size_t i = 0; i < count; ++i)
            {
                const double t = static_cast<double>(i + 1) * sample_dt;
                auto& f = out[i];
                f.time_s = t;
                for (size_t j = 0; j < constants::kNumArmAxes; ++j)
                {
                    const double u = jerk[j];
                    f.position_rad[j] = start.q[j] + start.v[j] * t + 0.5 * start.a[j] * t * t + u * t * t * t / 6.0;
                    f.velocity_rad_s[j] = start.v[j] + start.a[j] * t + 0.5 * u * t * t;
                    f.acceleration_rad_s2[j] = start.a[j] + u * t;
                    f.jerk_rad_s3[j] = u;
                }
            }
            return out;
        }

        /// Re-derive velocity / acceleration / jerk from the command positions
        /// on the wire grid and hold them to the boxes.
        ///
        /// `chain` is the running finite-difference state, not MIR's
        /// instantaneous one: backward differences lag the true derivative by
        /// one sample, so carrying MIR's values across the splice would
        /// invent a jerk step that is not on the wire. Returns the worst
        /// |value| / limit ratio and advances `chain`.
        Result<double> gateFiniteDifferences(const JointPosition& q0, CommandState* chain, const Frames& frames,
                                             const robot_model::JointLimit& limit, double dt, double margin)
        {
            using Out = Result<double>;
            JointPosition prev_q = q0;
            JointPosition prev_v = chain->v;
            JointPosition prev_a = chain->a;
            double worst = 0.0;

            for (size_t i = 0; i < frames.size(); ++i)
            {
                const int bad = robot_model::firstOutsideAxis(limit, frames[i].position_rad);
                if (bad >= 0)
                {
                    return Out::failure(ErrorCode::kLimitViolation,
                                        std::isfinite(frames[i].position_rad[bad])
                                            ? "command position outside its box" + at(i, static_cast<size_t>(bad))
                                            : "non-finite command position" + at(i, static_cast<size_t>(bad)));
                }
                JointPosition v{};
                JointPosition a{};
                for (size_t j = 0; j < constants::kNumArmAxes; ++j)
                {
                    const double q = frames[i].position_rad[j];
                    v[j] = (q - prev_q[j]) / dt;
                    a[j] = (v[j] - prev_v[j]) / dt;
                    const double jerk = (a[j] - prev_a[j]) / dt;
                    const double rv = std::abs(v[j]) / limit.velocity_max[j];
                    const double ra = std::abs(a[j]) / limit.acceleration_max[j];
                    const double rj = std::abs(jerk) / limit.jerk_max[j];
                    worst = std::max({worst, rv, ra, rj});
                }
                prev_q = frames[i].position_rad;
                prev_v = v;
                prev_a = a;
            }

            if (worst > margin)
            {
                return Out::failure(ErrorCode::kLimitViolation,
                                    "wire finite differences exceed the box by ratio " + std::to_string(worst));
            }
            chain->q = prev_q;
            chain->v = prev_v;
            chain->a = prev_a;
            return Out::success(worst);
        }

        /// Per-sample clearance for the points actually going on the wire.
        /// Penetration between two clear QP knots is the sampler's problem, not
        /// the QP's; unless `stop_on_penetration` it only lands in worst-h.
        struct GateClearance
        {
            double min_h = std::numeric_limits<double>::infinity();
            double min_signed_distance_m = std::numeric_limits<double>::infinity();
            std::string closest_pair;
        };
        Result<GateClearance> gateBarrier(MicroiMPC& stream, const Frames& frames, int stride, bool stop_on_penetration)
        {
            using Out = Result<GateClearance>;
            GateClearance out;
            const int step = std::max(1, stride);
            for (size_t i = 0; i < frames.size(); ++i)
            {
                const bool last = (i + 1 == frames.size());
                if (!last && (i + 1) % static_cast<size_t>(step) != 0)
                {
                    continue;
                }
                auto clearance = stream.barrierClearanceAt(frames[i].position_rad);
                if (!clearance)
                {
                    return Out::failure(clearance.code, std::move(clearance.message));
                }
                if (std::isnan(clearance.value.h) || std::isnan(clearance.value.signed_distance_m))
                {
                    return Out::failure(ErrorCode::kLimitViolation, "clearance query returned NaN" + at(i, 0));
                }
                if (clearance.value.h < out.min_h)
                {
                    out.min_h = clearance.value.h;
                    out.closest_pair = clearance.value.closest_pair;
                }
                out.min_signed_distance_m = std::min(out.min_signed_distance_m, clearance.value.signed_distance_m);
                if (stop_on_penetration && clearance.value.signed_distance_m < 0.0)
                {
                    return Out::failure(ErrorCode::kLimitViolation,
                                        "sample penetrates the scene, signed distance = " +
                                            std::to_string(clearance.value.signed_distance_m) +
                                            ", h = " + std::to_string(clearance.value.h) + at(i, 0));
                }
            }
            return Out::success(out);
        }

        /// Cross-correlate the sent 1 ms samples against the servo history to
        /// measure the command → servo delay; both use the wire time base.
        std::optional<estimation::DelayEstimate> measureServoDelay(
            const std::vector<transport::RealtimeCommand>& sent,
            const std::deque<estimation::StateEstimator::ServoObservation>& servo_history)
        {
            std::vector<estimation::TimedPosition> command;
            command.reserve(sent.size());
            for (const auto& s : sent)
            {
                command.push_back({s.time_from_start_s, s.position_rad});
            }
            std::vector<estimation::TimedPosition> servo;
            servo.reserve(servo_history.size());
            for (const auto& s : servo_history)
            {
                servo.push_back({static_cast<double>(s.time_stamp_ms) * 0.001, s.position_rad});
            }
            return estimation::estimateDelaySamples(command, servo);
        }

        Result<void> sendSegmentAndAck(transport::RealtimeTransport& transport,
                                       const std::vector<transport::RealtimeCommand>& points, bool wait_ack,
                                       std::vector<transport::RealtimeCommand>* sent)
        {
            if (points.empty())
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument, "empty TrajectorySegment");
            }
            if (auto st = transport.sendSegment(points); !st)
            {
                return st;
            }
            if (sent != nullptr)
            {
                sent->insert(sent->end(), points.begin(), points.end());
            }
            if (!wait_ack)
            {
                return Result<void>::success();
            }
            return transport.waitAck(points.front().seq);
        }

        Result<void> faultStop(transport::RealtimeTransport& transport, const char* why)
        {
            auto st = transport.sendStop();
            if (!st)
            {
                return Result<void>::failure(st.code, std::string(why) + "; stop also failed: " + st.message);
            }
            return Result<void>::failure(ErrorCode::kSessionNotReady, why);
        }
    }  // namespace

    Result<RealtimeLoopResult> RealtimeLoop::run(MicroiMPC& stream, transport::RealtimeTransport& transport,
                                                 const RealtimeLoopConfig& config)
    {
        if (!stream.isConfigured())
        {
            return Result<RealtimeLoopResult>::failure(ErrorCode::kSessionNotReady,
                                                       "configure() before RealtimeLoop::run()");
        }
        if (config.period_s <= 0.0)
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument, "period_s must be > 0 (got " + std::to_string(config.period_s) + ")");
        }
        if (config.points_per_segment < 1 || config.points_per_segment > 50)
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument,
                "points_per_segment must be in [1, 50] (got " + std::to_string(config.points_per_segment) + ")");
        }
        if (config.points_per_segment > 1 && !(config.sample_period_s > 0.0))
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument,
                "sample_period_s must be > 0 (got " + std::to_string(config.sample_period_s) + ")");
        }
        if (config.points_per_segment > 1 &&
            std::abs(config.sample_period_s - constants::kAgilebotSamplePeriodSeconds) > 1e-12)
        {
            return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,
                                                       "GBT batch trajectories require exactly 1 ms samples (got " +
                                                           std::to_string(config.sample_period_s * 1e3) + " ms)");
        }
        if (config.points_per_segment > 1 && !config.handshake_hold)
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument,
                "batch mode needs handshake_hold: seq 0 owns the first samples of the wire time axis");
        }
        if (!(config.limit_margin >= 1.0))
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument,
                "limit_margin must be >= 1 (got " + std::to_string(config.limit_margin) + ")");
        }
        if (config.startup_hold_segments < 1)
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument,
                "startup_hold_segments must be >= 1 (got " + std::to_string(config.startup_hold_segments) + ")");
        }

        const int n = config.points_per_segment;
        const bool batch = n > 1;
        const double sample_dt = batch ? config.sample_period_s : config.period_s;
        const double segment_dt = sample_dt * static_cast<double>(n);
        const double work_budget_s = (config.segment_wall_budget_s > 0.0) ? config.segment_wall_budget_s : segment_dt;
        const bool gate = batch && config.verify_micro_trajectory;
        const bool gate_cbf = gate && stream.cbfEnabled() && config.cbf_check_stride > 0;

        stop_.store(false);
        sent_.clear();

        RealtimeLoopResult out;
        out.final_command_rad = stream.estimator().commandPosition();
        std::uint32_t seq = 0;
        // Backward-difference chain the gate walks; see gateFiniteDifferences.
        CommandState chain = snapshotCommand(stream);
        // One-shot MIR landing trajectory (poly-fill endgame); played out
        // window by window instead of re-aiming, cursor tracks progress.
        Frames landing;
        size_t landing_cursor = 0;

        if (config.before_send)
        {
            config.before_send();
        }

        if (config.handshake_hold)
        {
            std::vector<std::vector<transport::RealtimeCommand>> startup;
            startup.reserve(static_cast<size_t>(config.startup_hold_segments));
            for (int i = 0; i < config.startup_hold_segments; ++i)
            {
                startup.push_back(holdSegment(out.final_command_rad, n, seq++, sample_dt, false));
            }
            startup.front().front().trajectory_time_stamp = transport::secondsToTrajTime(0.0);

            // Put the whole startup cushion in the socket before waiting. A
            // slow first ACK must not prevent seq 1 from reaching the cabinet.
            for (const auto& hold : startup)
            {
                if (auto st = transport.sendSegment(hold); !st)
                {
                    static_cast<void>(transport.sendStop());
                    return Result<RealtimeLoopResult>::failure(st.code, "startup hold send: " + st.message);
                }
                sent_.insert(sent_.end(), hold.begin(), hold.end());
            }
            for (const auto& hold : startup)
            {
                if (auto st = transport.waitAck(hold.front().seq); !st)
                {
                    static_cast<void>(transport.sendStop());
                    return Result<RealtimeLoopResult>::failure(st.code, "startup hold ACK: " + st.message);
                }
            }
        }

        const auto t0 = Clock::now();
        double elapsed = 0.0;
        int consecutive_overruns = 0;
        int consecutive_unconverged = 0;
        while (true)
        {
            if (cancelled(config, stop_))
            {
                static_cast<void>(transport.sendStop());
                out.cancelled = true;
                out.message = "cancelled";
                return Result<RealtimeLoopResult>::success(out);
            }

            if (elapsed >= config.max_duration_s)
            {
                static_cast<void>(transport.sendStop());
                out.message = "max_duration";
                return Result<RealtimeLoopResult>::success(out);
            }

            const auto cycle_start = Clock::now();
            SegmentDiagnostics diag;
            double ack_ms = 0.0;

            if (config.use_feedback)
            {
                transport::JointFeedback fb;
                auto polled = transport.pollFeedback(fb);
                if (!polled)
                {
                    auto st = faultStop(transport, polled.message.c_str());
                    return Result<RealtimeLoopResult>::failure(st.code, st.message);
                }
                if (polled.value)
                {
                    const auto ms = static_cast<std::uint32_t>(transport::trajTimeToSeconds(fb.time_stamp) * 1000.0);
                    stream.pushServoObservation(fb.position_rad, ms);
                }
            }

            const CommandState before = snapshotCommand(stream);

            const auto solve_start = Clock::now();
            auto step = stream.computeStep();
            diag.solve_ms = elapsedMs(solve_start);
            if (!step)
            {
                restoreCommand(stream, before);
                auto st = faultStop(transport, step.message.c_str());
                return Result<RealtimeLoopResult>::failure(st.code, "computeStep: " + step.message);
            }
            diag.max_slack = step.value.max_slack;
            out.max_slack = std::max(out.max_slack, step.value.max_slack);
            diag.solver_converged = step.value.solver_converged;
            diag.opposing_rows = step.value.opposing_rows;
            if (diag.opposing_rows)
            {
                out.saw_opposing = true;
            }
            if (step.value.solver_converged)
            {
                consecutive_unconverged = 0;
            }
            else
            {
                ++out.unconverged_steps;
                ++consecutive_unconverged;
                if (config.max_consecutive_unconverged > 0 &&
                    consecutive_unconverged > config.max_consecutive_unconverged)
                {
                    restoreCommand(stream, before);
                    const std::string why =
                        "QP did not converge for " + std::to_string(consecutive_unconverged) + " consecutive windows";
                    auto st = faultStop(transport, why.c_str());
                    return Result<RealtimeLoopResult>::failure(st.code, st.message);
                }
            }

            std::vector<transport::RealtimeCommand> points;
            Frames frames;
            CommandState gate_chain = chain;

            if (batch)
            {
                const auto plan_start = Clock::now();
                // Near the goal the per-window cubic hunts: its one
                // coefficient bang-bangs between the jerk clamps around the
                // setpoint. Hand the endgame to MIR instead, planned ONCE and
                // played out without re-aiming.
                //
                // The axis with the most travel left is the one that sets the
                // duration -- MIR synchronizes the others to it -- so it is
                // also the one whose handover moment matters. Testing every
                // axis instead would wait for whichever locks last, and by
                // then the QP has been braking the long axis against a
                // horizon-limited terminal cost, which is slower than the stop
                // MIR plans.
                if (landing.empty() && stream.hasGoal() && stream.config().sgr.enabled)
                {
                    const auto& limit_ref = stream.model().jointLimit();
                    // configure() normalizes control_period and mpc.dt to one
                    // value, so either field is the effective window period.
                    const double horizon_s =
                        stream.config().control_period * static_cast<double>(std::max(1, stream.config().mpc.horizon));
                    size_t lead = 0;
                    double worst = -1.0;
                    for (size_t j = 0; j < constants::kNumArmAxes; ++j)
                    {
                        const double d = std::abs(stream.goal()[j] - before.q[j]);
                        if (d > worst)
                        {
                            worst = d;
                            lead = j;
                        }
                    }
                    const auto reach = reference::restReachableInterval(before.v[lead], limit_ref.velocity_max[lead],
                                                                        limit_ref.acceleration_max[lead],
                                                                        limit_ref.jerk_max[lead], horizon_s);
                    const double d_lead = stream.goal()[lead] - before.q[lead];
                    const bool reachable = reach.can_stop && d_lead >= reach.lo && d_lead <= reach.hi;
                    if (reachable)
                    {
                        reference::MirPlanOptions opt;
                        opt.dt = sample_dt;
                        opt.speed_scale = 1.0;
                        opt.start_velocity = before.v;
                        opt.start_acceleration = before.a;
                        auto land = reference::mirPlanStates({before.q, stream.goal()}, limit_ref, opt);
                        if (land && land.value.size() > 1)
                        {
                            landing.assign(land.value.begin() + 1, land.value.end());
                            landing_cursor = 0;
                        }
                        // On a plan failure the cubic fill keeps tracking the
                        // guide target and the trigger fires again next window.
                    }
                }

                if (!landing.empty() && landing_cursor < landing.size())
                {
                    frames.reserve(static_cast<size_t>(n));
                    for (int i = 0; i < n; ++i)
                    {
                        const size_t idx = std::min(landing_cursor + static_cast<size_t>(i), landing.size() - 1);
                        frames.push_back(landing[idx]);
                        frames.back().time_s = static_cast<double>(i + 1) * sample_dt;
                        // Past the profile end the goal is held at rest.
                        if (idx + 1 == landing.size())
                        {
                            frames.back().velocity_rad_s = JointPosition{};
                            frames.back().acceleration_rad_s2 = JointPosition{};
                        }
                    }
                    landing_cursor += static_cast<size_t>(n);
                }
                else
                {
                    frames = fillSegment(before, step.value.jerk_rad_s3, n, sample_dt);
                }
                diag.plan_ms = elapsedMs(plan_start);

                const auto gate_start = Clock::now();
                if (gate)
                {
                    auto ratio = gateFiniteDifferences(before.q, &gate_chain, frames, stream.model().jointLimit(),
                                                       sample_dt, config.limit_margin);
                    if (!ratio)
                    {
                        restoreCommand(stream, before);
                        auto st = faultStop(transport, ratio.message.c_str());
                        return Result<RealtimeLoopResult>::failure(st.code, "micro-trajectory gate: " + ratio.message);
                    }
                    diag.max_limit_ratio = ratio.value;
                    out.max_limit_ratio = std::max(out.max_limit_ratio, ratio.value);
                }
                if (gate_cbf)
                {
                    auto barrier =
                        gateBarrier(stream, frames, config.cbf_check_stride, config.stop_on_sample_penetration);
                    if (!barrier)
                    {
                        restoreCommand(stream, before);
                        auto st = faultStop(transport, barrier.message.c_str());
                        return Result<RealtimeLoopResult>::failure(st.code, "clearance gate: " + barrier.message);
                    }
                    diag.min_barrier_h = barrier.value.min_h;
                    diag.min_clearance_m = barrier.value.min_signed_distance_m;
                    diag.closest_pair = barrier.value.closest_pair;
                    out.min_barrier_h = std::min(out.min_barrier_h, barrier.value.min_h);
                    out.min_clearance_m = std::min(out.min_clearance_m, barrier.value.min_signed_distance_m);
                    if (!barrier.value.closest_pair.empty())
                    {
                        out.closest_pair = barrier.value.closest_pair;
                    }
                }
                diag.gate_ms = elapsedMs(gate_start);

                points.resize(frames.size());
                for (size_t i = 0; i < frames.size(); ++i)
                {
                    points[i].position_rad = frames[i].position_rad;
                    points[i].velocity_rad_s = frames[i].velocity_rad_s;
                    points[i].acceleration_rad_s2 = frames[i].acceleration_rad_s2;
                }
            }
            else
            {
                transport::RealtimeCommand cmd;
                cmd.position_rad = step.value.command_rad;
                cmd.velocity_rad_s = stream.estimator().commandVelocity();
                cmd.acceleration_rad_s2 = stream.estimator().commandAcceleration();
                points.push_back(cmd);
            }

            const bool settled = config.check_settle && stream.hasGoal() &&
                                 nearGoal(points.back().position_rad, stream.goal(), config.settle_rad) &&
                                 nearRest(points.back().velocity_rad_s, 2.0 * config.settle_rad / segment_dt);
            const bool last_fragment = batch && settled;
            // Stall marker: far from the goal but the window commands neither
            // motion nor acceleration. A jerk-limited ramp always starts with
            // a nonzero acceleration, so this only fires when the QP is
            // genuinely frozen (opposing barriers, flat cost) -- the signal
            // the replanning layer keys on.
            diag.stalled = !settled && stream.hasGoal() &&
                           !nearGoal(points.back().position_rad, stream.goal(), config.settle_rad) &&
                           maxAbsValue(points.back().velocity_rad_s) < kStallVelocityEps &&
                           maxAbsValue(points.back().acceleration_rad_s2) < kStallAccelerationEps;
            if (diag.stalled)
            {
                ++out.stalled_segments;
            }
            stampSegment(&points, seq, n, sample_dt, last_fragment);

            const auto ack_start = Clock::now();
            if (auto st = sendSegmentAndAck(transport, points, !last_fragment, &sent_); !st)
            {
                restoreCommand(stream, before);
                static_cast<void>(transport.sendStop());
                return Result<RealtimeLoopResult>::failure(st.code, "send/ACK: " + st.message);
            }
            ack_ms = elapsedMs(ack_start);

            ++seq;
            ++out.steps;
            out.final_command_rad = points.back().position_rad;

            // The segment is on the wire, so its last sample is now the only
            // state the next window may start from.
            if (batch)
            {
                stream.estimator().setCommandState(frames.back().position_rad, frames.back().velocity_rad_s,
                                                   frames.back().acceleration_rad_s2);
                chain = gate_chain;
            }

            const double cycle_ms = elapsedMs(cycle_start);
            diag.seq = points.front().seq;
            diag.points = static_cast<int>(points.size());
            diag.last_fragment = last_fragment;
            diag.first_time_s = points.front().time_from_start_s;
            diag.last_time_s = points.back().time_from_start_s;
            diag.first_rad = points.front().position_rad;
            diag.last_rad = points.back().position_rad;
            diag.ack_ms = ack_ms;
            diag.work_ms = std::max(0.0, cycle_ms - ack_ms);
            out.max_ack_ms = std::max(out.max_ack_ms, diag.ack_ms);
            out.max_work_ms = std::max(out.max_work_ms, diag.work_ms);
            if (config.on_segment)
            {
                config.on_segment(diag);
            }

            if (settled)
            {
                if (!batch)
                {
                    static_cast<void>(transport.sendStop());
                }
                else if (config.drain_after_last && config.sleep)
                {
                    // ACK means "enqueued", not "played" (protocol §2): when
                    // the last fragment goes out, the previously ACKed
                    // segment may still be unplayed, so one play window can
                    // end with the last samples still in the queue and TCP
                    // dropping mid-play. With feedback, the trajectory time
                    // proves play-out and the wait ends early; without it,
                    // only the timed estimate drain_after_last_s is
                    // possible.
                    const double last_sample_time = points.back().time_from_start_s;
                    if (config.use_feedback)
                    {
                        const auto drain_start = Clock::now();
                        while (true)
                        {
                            transport::JointFeedback fb;
                            auto polled = transport.pollFeedback(fb);
                            if (polled && polled.value &&
                                transport::trajTimeToSeconds(fb.time_stamp) >= last_sample_time - 0.5 * sample_dt)
                            {
                                break;  // the cabinet has played out the sent axis
                            }
                            const double waited = std::chrono::duration<double>(Clock::now() - drain_start).count();
                            if (waited >= config.drain_after_last_s)
                            {
                                break;  // feedback missing or the clock stalled: stop at the ceiling
                            }
                            std::this_thread::sleep_for(std::chrono::milliseconds(2));
                        }
                    }
                    else
                    {
                        std::this_thread::sleep_for(std::chrono::duration<double>(config.drain_after_last_s));
                    }
                }
                out.settled = true;
                out.message = "settled";
                if (config.use_feedback)
                {
                    if (auto delay = measureServoDelay(sent_, stream.estimator().servoHistory()))
                    {
                        out.servo_delay_s = delay->delay_s;
                    }
                }
                return Result<RealtimeLoopResult>::success(out);
            }

            if (batch)
            {
                // The ACK paces the loop; what has to fit in a play window is
                // the work around it, or the cabinet queue starves.
                if (diag.work_ms > work_budget_s * 1000.0)
                {
                    ++out.overruns;
                    ++consecutive_overruns;
                    if (consecutive_overruns > config.max_consecutive_overruns)
                    {
                        auto st = faultStop(transport, "segment work budget exceeded; queue would starve");
                        return Result<RealtimeLoopResult>::failure(st.code, st.message);
                    }
                }
                else
                {
                    consecutive_overruns = 0;
                }
                elapsed += segment_dt;
            }
            else if (config.sleep)
            {
                const auto deadline = cycle_start + std::chrono::duration<double>(config.period_s);
                if (Clock::now() < deadline)
                {
                    consecutive_overruns = 0;
                    std::this_thread::sleep_until(deadline);
                }
                else
                {
                    ++out.overruns;
                    ++consecutive_overruns;
                    if (consecutive_overruns > config.max_consecutive_overruns)
                    {
                        auto st = faultStop(transport, "consecutive period overruns");
                        return Result<RealtimeLoopResult>::failure(st.code, st.message);
                    }
                }
                elapsed = std::chrono::duration<double>(Clock::now() - t0).count();
            }
            else
            {
                elapsed += config.period_s;
            }
        }

        if (config.use_feedback)
        {
            if (auto delay = measureServoDelay(sent_, stream.estimator().servoHistory()))
            {
                out.servo_delay_s = delay->delay_s;
            }
        }
    }

}  // namespace microi_mpc
