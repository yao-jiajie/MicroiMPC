#include "microi_mpc/runtime/realtime_loop.h"
#include "feedback_receiver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "microi_mpc/estimation/delay_estimate.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/safety/analytic_limits.h"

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
            return jointMaxAbsDiff(q, goal) <= settle_rad;
        }

        bool nearRest(const JointPosition& v, double settle_rad_s) { return jointMaxAbsValue(v) <= settle_rad_s; }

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
                cmd.position = q;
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
        Frames fillSegment(const CommandState& start, const JointPosition& jerk, int n, double sample_dt,
                           std::size_t dof)
        {
            const auto count = static_cast<size_t>(n);
            Frames out(count);
            for (size_t i = 0; i < count; ++i)
            {
                const double t = static_cast<double>(i + 1) * sample_dt;
                auto& f = out[i];
                f.time_s = t;
                for (size_t j = 0; j < dof; ++j)
                {
                    const double u = jerk[j];
                    f.position[j] = start.q[j] + start.v[j] * t + 0.5 * start.a[j] * t * t + u * t * t * t / 6.0;
                    f.velocity[j] = start.v[j] + start.a[j] * t + 0.5 * u * t * t;
                    f.acceleration[j] = start.a[j] + u * t;
                    f.jerk[j] = u;
                }
            }
            return out;
        }

        /// Validate the analytic state carried by every wire frame. Cubic
        /// fills use the QP jerk directly; reconstructing derivatives from
        /// position samples would
        /// discard the state that is actually sent and committed.
        Result<double> gateAnalyticStates(const Frames& frames, const robot_model::JointLimit& limit)
        {
            using Out = Result<double>;
            double worst = 0.0;

            for (size_t i = 0; i < frames.size(); ++i)
            {
                const auto checked = safety::checkAnalyticState(limit, frames[i].position, frames[i].velocity,
                                                                frames[i].acceleration, frames[i].jerk);
                if (!checked.valid)
                {
                    return Out::failure(ErrorCode::kLimitViolation, checked.message() + at(i, checked.axis));
                }
                worst = std::max(worst, checked.max_derivative_ratio);
            }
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
                auto clearance = stream.barrierClearanceAt(frames[i].position);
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
            const std::deque<estimation::StateEstimator::ServoObservation>& servo_history, std::size_t dof)
        {
            std::vector<estimation::TimedPosition> command;
            command.reserve(sent.size());
            for (const auto& s : sent)
            {
                command.push_back({s.time_from_start_s, s.position});
            }
            std::vector<estimation::TimedPosition> servo;
            servo.reserve(servo_history.size());
            for (const auto& s : servo_history)
            {
                servo.push_back({static_cast<double>(s.time_stamp_ms) * 0.001, s.position});
            }
            return estimation::estimateDelaySamples(command, servo, dof);
        }

        Result<void> sendSegmentAndAck(transport::RealtimeTransport& transport,
                                       const std::vector<transport::RealtimeCommand>& points, bool wait_ack,
                                       std::vector<transport::RealtimeCommand>* sent, double* send_ms,
                                       double* ack_ms)
        {
            if (points.empty())
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument, "empty TrajectorySegment");
            }
            const auto send_start = Clock::now();
            auto written = transport.sendSegment(points);
            *send_ms = elapsedMs(send_start);
            if (!written)
            {
                return written;
            }
            if (sent != nullptr)
            {
                sent->insert(sent->end(), points.begin(), points.end());
            }
            if (!wait_ack)
            {
                return Result<void>::success();
            }
            const auto ack_start = Clock::now();
            auto acknowledged = transport.waitAck(points.front().seq);
            *ack_ms = elapsedMs(ack_start);
            return acknowledged;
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
        failed_attempt_.reset();
        if (!stream.isConfigured())
        {
            return Result<RealtimeLoopResult>::failure(ErrorCode::kSessionNotReady,
                                                       "configure() before RealtimeLoop::run()");
        }
        if (!std::isfinite(config.period_s) || config.period_s <= 0.0)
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
        if (config.startup_hold_segments < 1)
        {
            return Result<RealtimeLoopResult>::failure(
                ErrorCode::kInvalidArgument,
                "startup_hold_segments must be >= 1 (got " + std::to_string(config.startup_hold_segments) + ")");
        }
        if (!std::isfinite(config.max_duration_s) || config.max_duration_s <= 0 ||
            !std::isfinite(config.segment_wall_budget_s) || config.segment_wall_budget_s < 0 ||
            !std::isfinite(config.queued_work_cap_s) || config.queued_work_cap_s < 0 ||
            !std::isfinite(config.settle_rad) || config.settle_rad <= 0 ||
            !std::isfinite(config.settle_velocity_rad_s) || config.settle_velocity_rad_s < 0 ||
            std::isnan(config.settle_acceleration_rad_s2) || config.settle_acceleration_rad_s2 <= 0 ||
            config.settle_cycles < 1)
            return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,
                                                       "invalid duration, budget or settling thresholds");

        const int n = config.points_per_segment;
        const bool batch = n > 1;
        const double sample_dt = batch ? config.sample_period_s : config.period_s;
        const double segment_dt = sample_dt * static_cast<double>(n);
        if (std::abs(segment_dt - stream.config().control_period) > 1e-12)
            return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,
                                                       "send segment period must match the MPC control period");
        const double work_budget_s = (config.segment_wall_budget_s > 0.0) ? config.segment_wall_budget_s : segment_dt;
        const bool queued_budget = config.queued_work_cap_s > 0;
        const bool caller_budget = static_cast<bool>(config.admit_work_budget);
        if (caller_budget && (!batch || !config.handshake_hold || config.startup_hold_segments < 2 ||
                queued_budget || !stream.config().cbf.prediction.enabled))
            return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,
                "caller work admission requires predictive batches, two startup holds and no feedback queue cap");
        if (queued_budget && (!batch || !config.handshake_hold || !config.use_feedback ||
                config.startup_hold_segments < 2 ||
                stream.config().feedback.mode != estimation::FeedbackControlMode::kClosedLoop ||
                !stream.config().cbf.prediction.enabled ||
                config.queued_work_cap_s < work_budget_s || config.queued_work_cap_s > 2 * segment_dt))
            return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,
                "queued work cap requires closed-loop prediction, ACKed startup holds and a cap in [nominal, two windows]");
        const bool gate = batch && config.verify_micro_trajectory;
        const bool gate_cbf = gate && stream.cbfEnabled() && config.cbf_check_stride > 0;

        stop_.store(false);
        sent_.clear();
        diagnostics_.clear();

        RealtimeLoopResult out;
        out.final_command_rad = stream.estimator().commandPosition();
        std::uint32_t seq = 0;
        if (config.handshake_hold)
        {
            const auto initial = snapshotCommand(stream);
            const auto valid = safety::checkAnalyticState(stream.model().jointLimit(), initial.q, initial.v, initial.a, {});
            if (!valid.valid || jointMaxAbsValue(initial.v) > 1e-12 || jointMaxAbsValue(initial.a) > 1e-12)
                return Result<RealtimeLoopResult>::failure(ErrorCode::kSessionNotReady,
                    "startup hold requires a finite in-limit command at rest");
        }
        if (auto ready = stream.warmupReference(); !ready)
            return Result<RealtimeLoopResult>::failure(ready.code, ready.message);

        if (config.before_send)
        {
            try { config.before_send(); }
            catch (const std::exception& e)
            {
                return Result<RealtimeLoopResult>::failure(ErrorCode::kSessionNotReady,
                                                           std::string("before_send: ") + e.what());
            }
        }

        std::unique_ptr<detail::FeedbackSession> feedback;
        if(stream.config().feedback.mode!=estimation::FeedbackControlMode::kDisabled)
        {
            if(!config.use_feedback||!batch||!config.handshake_hold)
                return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,"feedback control requires feedback, batch packets and startup holds");
            if(config.feedback_receiver_cpu < -1 || config.feedback_receiver_cpu >= 1024)
                return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,"invalid feedback receiver CPU");
            if(config.feedback_receiver_realtime_priority!=0 && config.feedback_receiver_realtime_priority!=1 &&
               config.feedback_receiver_realtime_priority!=7)
                return Result<RealtimeLoopResult>::failure(ErrorCode::kInvalidArgument,"feedback receiver priority must be 0 or 1 or 7");
            feedback=std::make_unique<detail::FeedbackSession>(stream,transport,config.feedback_receiver_cpu,
                                                             config.feedback_receiver_realtime_priority,
                                                             config.feedback_receiver_setup);
            if(auto ready=feedback->startupResult(); !ready)
                return Result<RealtimeLoopResult>::failure(ready.code,ready.message);
            feedback->markOrigin();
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
                if(feedback)
                {
                    const double begin=hold.front().seq==0?0:hold.front().time_from_start_s-sample_dt;
                    auto recorded=feedback->append({begin,
                        hold.back().time_from_start_s-begin,out.final_command_rad,{},{},{}});
                    if(!recorded)return Result<RealtimeLoopResult>::failure(recorded.code,recorded.message);
                }
            }
        }
        if(feedback)
        {
            auto ready=feedback->prepare(true);
            if(!ready){static_cast<void>(transport.sendStop());return Result<RealtimeLoopResult>::failure(ready.code,ready.message);}
        }

        const auto t0 = Clock::now();
        double elapsed = 0.0;
        int consecutive_overruns = 0;
        int consecutive_unconverged = 0;
        int settled_cycles = 0;
        JointPosition settling_goal = stream.goal();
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
            diag.seq = seq;
            diag.nominal_work_budget_ms = 1000 * work_budget_s;
            double cycle_work_budget_s = work_budget_s;
            diag.effective_work_budget_ms = 1000 * cycle_work_budget_s;
            double ack_ms = 0.0;
            struct AttemptTrace
            {
                std::optional<SegmentDiagnostics>& failed;
                SegmentDiagnostics& diag;
                double& ack_ms;
                Clock::time_point begin;
                bool published = false;
                ~AttemptTrace()
                {
                    if (published) return;
                    diag.cycle_ms = elapsedMs(begin);
                    diag.ack_ms = ack_ms;
                    diag.work_ms = std::max(0.0, diag.cycle_ms - ack_ms);
                    failed.emplace(std::move(diag));
                }
            } attempt{failed_attempt_, diag, ack_ms, cycle_start};

            if (caller_budget)
            {
                Result<double> admitted;
                try { admitted = config.admit_work_budget(); }
                catch (const std::exception& e)
                { auto st=faultStop(transport,e.what());return Result<RealtimeLoopResult>::failure(st.code,"work admission: "+st.message); }
                if (!admitted || !std::isfinite(admitted.value) || admitted.value <= 0 || admitted.value > 2*segment_dt)
                {
                    auto st=faultStop(transport,admitted?"invalid admitted work duration":admitted.message.c_str());
                    return Result<RealtimeLoopResult>::failure(st.code,"work admission: "+st.message);
                }
                cycle_work_budget_s=std::min(2*segment_dt,elapsedMs(cycle_start)*.001+admitted.value);
                diag.effective_work_budget_ms=1000*cycle_work_budget_s;
            }

            if(feedback)
            {
                auto observed=feedback->prepare(false);
                if(!observed){auto st=faultStop(transport,observed.message.c_str());return Result<RealtimeLoopResult>::failure(st.code,st.message);}
                const auto& state=stream.servoPrediction();
                diag.feedback_version=state.version;diag.feedback_age_ms=1000*state.age_s;
                diag.feedback_prefix_ms=1000*(state.tail_time_s-state.measurement_time_s);
                diag.feedback_bias=state.bias;diag.feedback_position=state.position;
                if (queued_budget)
                {
                    const auto budget_time = Clock::now();
                    const double headroom = feedback->confirmedQueueHeadroom(budget_time);
                    diag.confirmed_queue_headroom_ms = 1000 * headroom;
                    cycle_work_budget_s = detail::queuedWorkBudget(work_budget_s, config.queued_work_cap_s,
                        std::chrono::duration<double>(budget_time - cycle_start).count(), headroom);
                    diag.effective_work_budget_ms = 1000 * cycle_work_budget_s;
                }
            }
            else if (config.use_feedback)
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
                    stream.pushServoObservation(fb.position, ms);
                }
            }

            const CommandState before = snapshotCommand(stream);

            const auto solve_start = Clock::now();
            // Includes synchronous MIR generation in the segment work budget.
            const bool predictive_geometry = stream.config().cbf.prediction.enabled;
            const double remaining_budget_s = cycle_work_budget_s - elapsedMs(cycle_start) / 1000.0;
            if (predictive_geometry && remaining_budget_s <= 0.0)
            {
                auto st = faultStop(transport, "prediction work budget exhausted before prepare");
                return Result<RealtimeLoopResult>::failure(st.code, st.message);
            }
            auto step = predictive_geometry ? stream.prepareStepWithBudget(remaining_budget_s) : stream.prepareStep();
            diag.solve_ms = elapsedMs(solve_start);
            if (!step)
            {
                auto st = faultStop(transport, step.message.c_str());
                return Result<RealtimeLoopResult>::failure(st.code, "computeStep: " + step.message);
            }
            diag.max_slack = step.value.max_slack;
            out.max_slack = std::max(out.max_slack, step.value.max_slack);
            diag.solver_converged = step.value.solver_converged;
            diag.reference_policy = step.value.reference_policy;
            diag.active_cbf = step.value.active_cbf;
            diag.nonlinear_restorations = step.value.nonlinear_restorations;
            diag.nonlinear_recovery_active = step.value.nonlinear_recovery_active;
            diag.recovery_accepted_without_descent = step.value.recovery_accepted_without_descent;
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
                    const std::string why =
                        "QP did not converge for " + std::to_string(consecutive_unconverged) + " consecutive windows";
                    auto st = faultStop(transport, why.c_str());
                    return Result<RealtimeLoopResult>::failure(st.code, st.message);
                }
            }

            std::vector<transport::RealtimeCommand> points;
            Frames frames;

            if (batch)
            {
                const auto plan_start = Clock::now();
                // Fill exactly the filtered cubic, without a sender-side
                // reference/landing override.
                frames = fillSegment(before, step.value.jerk, n, sample_dt, stream.model().jointLimit().dof);
                diag.plan_ms = elapsedMs(plan_start);

                const auto gate_start = Clock::now();
                if (gate)
                {
                    auto ratio = gateAnalyticStates(frames, stream.model().jointLimit());
                    if (!ratio)
                    {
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
                    points[i].position = frames[i].position;
                    points[i].velocity = frames[i].velocity;
                    points[i].acceleration = frames[i].acceleration;
                }
            }
            else
            {
                transport::RealtimeCommand cmd;
                cmd.position = step.value.command_rad;
                cmd.velocity = step.value.velocity;
                cmd.acceleration = step.value.acceleration;
                points.push_back(cmd);
            }

            // An external window owns its own endpoint; a previous setGoal
            // must not terminate or mark stalls in that trajectory.
            const bool point_goal = stream.hasGoal() &&
                                    !(stream.config().reference_strategy ==
                                          reference::ReferenceStrategy::kExternalWindow &&
                                      step.value.reference_policy == ReferencePolicy::kPSF);
            if (jointMaxAbsDiff(settling_goal, stream.goal()) > 0)
            {
                settling_goal = stream.goal();
                settled_cycles = 0;
            }
            const double settle_velocity = config.settle_velocity_rad_s > 0 ? config.settle_velocity_rad_s
                                                                 : 2.0 * config.settle_rad / segment_dt;
            auto command_goal=stream.goal();
            if(stream.config().feedback.mode==estimation::FeedbackControlMode::kClosedLoop)
                for(std::size_t j=0;j<stream.model().jointLimit().dof;++j)command_goal[j]-=stream.servoPrediction().bias[j];
            const bool at_rest_goal = config.check_settle && point_goal &&
                                 nearGoal(points.back().position, command_goal, config.settle_rad) &&
                                 nearRest(points.back().velocity, settle_velocity) &&
                                 nearRest(points.back().acceleration, config.settle_acceleration_rad_s2) &&
                                 (!feedback||stream.config().feedback.mode==estimation::FeedbackControlMode::kObserve||
                                  (feedback->fresh()&&feedback->actualAtGoal(stream.goal(),config.settle_rad,settle_velocity)));
            settled_cycles = at_rest_goal ? settled_cycles + 1 : 0;
            const bool settled = at_rest_goal && settled_cycles >= config.settle_cycles;
            bool final_goal = true;
            if (settled && config.is_final_goal)
            {
                try { final_goal = config.is_final_goal(); }
                catch (const std::exception& e)
                {
                    auto st = faultStop(transport, e.what());
                    return Result<RealtimeLoopResult>::failure(st.code, "goal query: " + st.message);
                }
            }
            const bool finished = settled && final_goal;
            const bool last_fragment = batch && finished;
            diag.goal_settled = settled;
            // Stall marker: far from the goal but the window commands neither
            // motion nor acceleration. A jerk-limited ramp always starts with
            // a nonzero acceleration, so this only fires when the QP is
            // genuinely frozen (opposing barriers, flat cost) -- the signal
            // the replanning layer keys on.
            diag.stalled = !settled && point_goal &&
                           !nearGoal(points.back().position, stream.goal(), config.settle_rad) &&
                           jointMaxAbsValue(points.back().velocity) < kStallVelocityEps &&
                           jointMaxAbsValue(points.back().acceleration) < kStallAccelerationEps;
            if (diag.stalled)
            {
                ++out.stalled_segments;
            }
            stampSegment(&points, seq, n, sample_dt, last_fragment);

            if (predictive_geometry && elapsedMs(cycle_start) > cycle_work_budget_s * 1000.0)
            {
                auto st = faultStop(transport, "prediction work budget exhausted before send");
                return Result<RealtimeLoopResult>::failure(st.code, st.message);
            }
            if(feedback)
            {
                auto valid=feedback->validatePrepared();
                if(!valid){auto st=faultStop(transport,valid.message.c_str());return Result<RealtimeLoopResult>::failure(st.code,st.message);}
                if(predictive_geometry&&elapsedMs(cycle_start)>cycle_work_budget_s*1000.0)
                {auto st=faultStop(transport,"feedback validation exhausted work budget before send");
                    return Result<RealtimeLoopResult>::failure(st.code,st.message);}
                if (queued_budget)
                {
                    diag.queue_headroom_before_send_ms = 1000 * feedback->confirmedQueueHeadroom();
                    if (diag.queue_headroom_before_send_ms <= 1000 * detail::kQueuedSendReserveSeconds)
                    {
                        auto st = faultStop(transport, "confirmed playback headroom exhausted before send");
                        return Result<RealtimeLoopResult>::failure(st.code, st.message);
                    }
                }
            }
            if (auto st = sendSegmentAndAck(transport, points, !last_fragment, &sent_, &diag.send_ms, &ack_ms); !st)
            {
                static_cast<void>(transport.sendStop());
                return Result<RealtimeLoopResult>::failure(st.code, "send/ACK: " + st.message);
            }

            ++seq;
            ++out.steps;
            out.final_command_rad = points.back().position;

            // The segment is on the wire, so its last sample is now the only
            // state the next window may start from.
            if (auto committed = stream.commitStep(step.value); !committed)
            {
                static_cast<void>(transport.sendStop());
                return Result<RealtimeLoopResult>::failure(committed.code, committed.message);
            }
            if(feedback)
            {
                auto recorded=feedback->append({points.front().time_from_start_s-sample_dt,points.size()*sample_dt,
                    before.q,before.v,before.a,step.value.jerk});
                if(!recorded){static_cast<void>(transport.sendStop());return Result<RealtimeLoopResult>::failure(recorded.code,recorded.message);}
            }

            const double cycle_ms = elapsedMs(cycle_start);
            diag.seq = points.front().seq;
            diag.points = static_cast<int>(points.size());
            diag.last_fragment = last_fragment;
            diag.first_time_s = points.front().time_from_start_s;
            diag.last_time_s = points.back().time_from_start_s;
            diag.first_rad = points.front().position;
            diag.last_rad = points.back().position;
            diag.ack_ms = ack_ms;
            diag.work_ms = std::max(0.0, cycle_ms - ack_ms);
            out.max_ack_ms = std::max(out.max_ack_ms, diag.ack_ms);
            if (config.on_segment)
            {
                const auto callback_start = Clock::now();
                try { config.on_segment(diag); }
                catch (const std::exception& e)
                {
                    auto st = faultStop(transport, e.what());
                    return Result<RealtimeLoopResult>::failure(st.code, "on_segment: " + st.message);
                }
                diag.callback_ms = elapsedMs(callback_start);
            }
            diag.cycle_ms = elapsedMs(cycle_start);
            diag.work_ms = std::max(0.0, diag.cycle_ms - ack_ms);
            diagnostics_.push_back(diag);
            attempt.published = true;
            out.max_work_ms = std::max(out.max_work_ms, diag.work_ms);
            out.max_cycle_ms = std::max(out.max_cycle_ms, diag.cycle_ms);
            out.max_callback_ms = std::max(out.max_callback_ms, diag.callback_ms);
            if (settled && !finished) settled_cycles = 0;

            if ((queued_budget && diag.work_ms > config.queued_work_cap_s * 1000) ||
                (caller_budget && diag.work_ms > 2*segment_dt*1000))
            {
                auto st = faultStop(transport, "queued work cap exceeded including send/commit/callback");
                return Result<RealtimeLoopResult>::failure(st.code, st.message);
            }

            if (batch && diag.work_ms > work_budget_s * 1000.0)
            {
                ++out.overruns;
                ++consecutive_overruns;
                if (consecutive_overruns > config.max_consecutive_overruns)
                {
                    auto st = faultStop(transport, (queued_budget || caller_budget) ? "consecutive nominal work overruns exceeded" :
                        "segment work budget exceeded; queue would starve");
                    return Result<RealtimeLoopResult>::failure(st.code, st.message);
                }
            }
            else if (batch) consecutive_overruns = 0;

            if (finished)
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
                            if(feedback)
                            {
                                auto refreshed=feedback->prepare(false);
                                if(!refreshed||feedback->latestTime()>=last_sample_time-.5*sample_dt||
                                   std::chrono::duration<double>(Clock::now()-drain_start).count()>=config.drain_after_last_s)break;
                                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                                continue;
                            }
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
                    if (auto delay = measureServoDelay(sent_, stream.estimator().servoHistory(),
                                                       stream.model().jointLimit().dof))
                    {
                        out.servo_delay_s = delay->delay_s;
                    }
                }
                return Result<RealtimeLoopResult>::success(out);
            }

            if (batch)
            {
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
    }

}  // namespace microi_mpc
