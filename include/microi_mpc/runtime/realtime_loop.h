/*
 * microi_mpc - send loop (reference policy x execution state)
 *
 * Default: one point per TrajectorySegment at period_s (tests / dry-run).
 * Cabinet path sets points_per_segment=16 at a 1 ms sample_period_s: the QP
 * runs at 16 ms (constants::kAgilebotSegmentPeriodSeconds), and its first
 * constant-jerk window is evaluated at 1 ms. One TCP packet carries the 16
 * samples under a single seq, and the loop is ACK-driven rather than timed.
 * time_from_start is the global sample index times sample_period_s, not wall
 * elapsed.
 *
 * The QP output is a guide target the loop re-aims at once per segment, not a point
 * the arm is promised to reach. What the next window starts from is the state
 * of the last sample actually sent, so that state -- and only that state -- is
 * written back into the estimator. Every failure path restores the previous
 * one and sends a 二类停止; the loop never idles or retransmits a seq.
 *
 * Before a segment goes out its analytic q / v / a / j states must pass the
 * joint boxes. Collision is the
 * QP CBF at the knots; the 1 ms samples are not queried unless
 * cbf_check_stride > 0.
 *
 * First streamed point is the estimator's current command, never a raw servo
 * sample.
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "microi_mpc/error.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/transport/agilebot_client.h"
#include "microi_mpc/types.h"

namespace microi_mpc
{

    /// Per-segment trace, handed to RealtimeLoopConfig::on_segment.
    ///
    /// Everything a cabinet post-mortem needs: what went on the wire, how
    /// close the micro trajectory ran to the boxes, and where the play
    /// window's budget went.
    struct SegmentDiagnostics
    {
        std::uint32_t seq = 0;
        int points = 0;
        bool last_fragment = false;
        /// time_from_start of the first and last sample in the segment [s].
        double first_time_s = 0.0;
        double last_time_s = 0.0;

        double plan_ms = 0.0;   ///< Analytic fill of the accepted QP cubic.
        double solve_ms = 0.0;  ///< computeStep().
        double gate_ms = 0.0;   ///< Analytic state + CBF checks.
        double send_ms = 0.0;   ///< Encode and write the TCP segment.
        double ack_ms = 0.0;    ///< blocked on the segment ACK.
        double callback_ms = 0.0; ///< Caller diagnostics/target advancement.
        double cycle_ms = 0.0;  ///< Full cycle including send, ACK and callback.
        bool goal_settled = false;
        std::uint64_t feedback_version = 0;
        double feedback_age_ms = 0, feedback_prefix_ms = 0;
        JointPosition feedback_bias{}, feedback_position{};
        /// Everything but the ACK wait. This is what has to fit in one play
        /// window or the cabinet queue starves.
        double work_ms = 0.0;
        double nominal_work_budget_ms = 0.0;
        double effective_work_budget_ms = 0.0;
        double confirmed_queue_headroom_ms = 0.0;
        double queue_headroom_before_send_ms = 0.0;

        /// Worst |value| / limit over analytic wire velocity, acceleration
        /// and jerk.
        double max_limit_ratio = 0.0;
        /// Smallest raw barrier over the sampled points [m]; infinity when
        /// the CBF is off or the gate is disabled.
        double min_barrier_h = std::numeric_limits<double>::infinity();
        /// Smallest true signed distance (no d_safe deduction) over the
        /// sampled points [m]; infinity when the CBF is off or the gate is
        /// disabled.
        double min_clearance_m = std::numeric_limits<double>::infinity();
        /// "moving|other" identity of the closest pair this window; empty when
        /// no clearance was queried.
        std::string closest_pair;
        /// Largest QP barrier slack in this window [m].
        double max_slack = 0.0;
        /// Two active barrier rows push against each other this window.
        bool opposing_rows = false;
        /// The window moved the command less than 1e-4 rad while the goal was
        /// still outside settle_rad: a candidate for "stuck against a wall".
        bool stalled = false;
        /// QP status was OSQP_SOLVED this window (false also for the
        /// deliberate iteration cap, see mpc::MpcOutput).
        bool solver_converged = false;
        /// Reference strategy after this window.
        ReferencePolicy reference_policy = ReferencePolicy::kRegulate;
        bool active_cbf = false;
        int nonlinear_restorations = 0;
        bool nonlinear_recovery_active = false;
        bool recovery_accepted_without_descent = false;

        JointPosition first_rad{};
        JointPosition last_rad{};
    };

    struct RealtimeLoopConfig
    {
        double period_s = constants::kDefaultControlPeriodSeconds;
        /// Samples packed in one TrajectorySegment. 1 keeps the one-point
        /// path, which only makes sense off the wire (tests / dry-run): at the
        /// cabinet's 1 ms sample it would mean one TCP packet per millisecond.
        /// Official file player uses 16 (16 ms of play at 1 ms), and the
        /// cabinet path uses the same 16x16 configuration (docs/tuning.md). The proto
        /// caps the list at 50.
        int points_per_segment = 1;
        /// Wire sample inside a multi-point segment [s]. Ignored when
        /// points_per_segment == 1 (period_s is the sample).
        double sample_period_s = constants::kAgilebotSamplePeriodSeconds;
        double settle_rad = constants::kGoalSettleRad;
        /// 0 retains the legacy 2*settle_rad/segment_period velocity bound.
        double settle_velocity_rad_s = 0.0;
        double settle_acceleration_rad_s2 = std::numeric_limits<double>::infinity();
        int settle_cycles = 1;
        /// 0 disables the settle check (hold / open-loop smoke).
        bool check_settle = true;
        double max_duration_s = 20.0;
        int max_consecutive_overruns = 25;
        /// Send the current command before the first computeStep. Required in
        /// batch mode: the cabinet needs queued samples before it will play.
        bool handshake_hold = true;
        /// Number of initial hold segments sent back-to-back before their ACKs
        /// are collected. This gives the cabinet enough queued play time for
        /// the first live computeStep without changing the command state.
        int startup_hold_segments = 1;
        bool use_feedback = true;
        /// Experimental receiver defaults to normal scheduling. -1 inherits affinity;
        /// an explicit CPU keeps reception separate from a pinned RT caller.
        int feedback_receiver_cpu = -1;
        /// Independent feedback experiment: 0 keeps SCHED_OTHER; 1 requests
        /// SCHED_RR/1; 7 is the explicit mock shared-CPU experiment. Each
        /// receiver verifies the requested kernel policy at startup.
        int feedback_receiver_realtime_priority = 0;
        /// Optional startup-only authorization, called on the receiver thread
        /// before policy verification and before the trajectory clock starts.
        std::function<Result<void>()> feedback_receiver_setup;
        /// Tests turn this off so the loop is not wall-clock bound.
        /// Multi-point segments are ACK-driven and ignore this for pacing;
        /// it still gates the drain after the last fragment.
        bool sleep = true;

        /// Re-check every batch frame's analytic q / v / a / j state before
        /// sending. Sample clearance is separate (`cbf_check_stride`).
        bool verify_micro_trajectory = true;
        /// Per-sample scene probe on the 1 ms fill. 0 (default) skips it:
        /// collision lives in the QP CBF rows at the knots. A positive N
        /// checks every N-th sample plus the last (offline diagnostics);
        /// MORA allocates per query; the former 32-probe gate took 14-35 ms
        /// and exhausted its playback window.
        int cbf_check_stride = 0;
        /// Fault-stop when an intermediate wire sample penetrates the scene.
        /// Off by default: the CBF rows constrain the QP knots, and a dip
        /// between two clear knots is reported through min_barrier_h instead
        /// of killing the session. NaN from the query still stops.
        bool stop_on_sample_penetration = false;
        /// Consecutive windows whose QP did not converge (OSQP_SOLVED) before
        /// the loop treats it as a safety event and stops. 0 (default) only
        /// counts them in RealtimeLoopResult::unconverged_steps: the iteration
        /// cap is a design choice whose iterate is still usable (see
        /// mpc::MpcOutput), so a run of misses may be benign. A positive N
        /// fault-stops after N+1 consecutive misses, for cells where the
        /// barrier rows make non-convergence the first sign of trouble.
        int max_consecutive_unconverged = 0;
        /// Wall budget for the non-ACK work in one segment [s]. 0 means one
        /// play window (points_per_segment * sample_period_s), which is the
        /// rate the cabinet drains the queue at.
        double segment_wall_budget_s = 0.0;
        /// Optional bounded overruns backed by ACKed playback headroom. Zero
        /// keeps the fixed budget. Requires closed-loop timestamped feedback,
        /// at least two startup holds and a verified host/trajectory clock
        /// relationship (caller responsibility). Cap is at most two windows.
        /// Each admission deducts 5 ms clock skew and 3 ms send reserve; low
        /// headroom can reduce the budget below the nominal window. The
        /// nominal budget still counts consecutive overruns. This is not a
        /// hard network/scheduling or recursive-feasibility guarantee.
        double queued_work_cap_s = 0.0;
        /// Optional caller-owned queue admission for command-only experiments.
        /// Called after startup ACKs, once per batch cycle. Returns remaining
        /// non-ACK work seconds at callback return, including MIR/QP/fill.
        /// Caller must account for acknowledged playback and check headroom
        /// again before writing. The loop clips each absolute cycle deadline
        /// to two playback windows and retains the nominal overrun counter.
        /// Empty keeps existing timing. Cannot combine with queued_work_cap_s.
        std::function<Result<double>()> admit_work_budget;
        /// After the last fragment (which carries no ACK), wait until the
        /// cabinet has played the sent axis out before returning, so the
        /// caller does not drop TCP while the last samples still play. ACK
        /// means "enqueued", not "played": when the last fragment leaves,
        /// the previously ACKed segment may still be unplayed, so a single
        /// play window can end with the last 1 ms points cut off (and the
        /// cabinet faulting on a mid-play TCP drop). Needs sleep.
        bool drain_after_last = true;
        /// Drain duration [s]. With feedback (use_feedback) the drain ends
        /// early once the feedback trajectory time has passed the last sent
        /// sample — play-out is then proven, not estimated. Without feedback
        /// this is slept as-is, so it must cover the possibly-unplayed
        /// previous segment plus the last segment plus margin: 3 play
        /// windows + 12 ms at the default configuration. It also bounds the
        /// feedback drain when the stream is missing or the clock stalls.
        double drain_after_last_s = 0.06;

        std::atomic<bool>* cancel = nullptr;
        /// Called after configuration / warmup and immediately before the
        /// first TCP write. The cabinet example opens trajectory control here
        /// so scene loading and cold solver work happen before the session.
        std::function<void()> before_send;
        /// Pure caller-side query when a goal has settled. False keeps the
        /// stream open; on_segment may then publish the next joint target,
        /// after the accepted segment has been committed. Empty means final.
        std::function<bool()> is_final_goal;
        /// Called after each segment is accepted. Never on the wire sample's
        /// path; on the batch path it runs once per play window.
        std::function<void(const SegmentDiagnostics&)> on_segment;
    };

    struct RealtimeLoopResult
    {
        int steps = 0;
        int overruns = 0;
        bool settled = false;
        bool cancelled = false;
        JointPosition final_command_rad{};
        std::string message;

        /// Worst analytic velocity / acceleration / jerk box ratio over the whole run.
        double max_limit_ratio = 0.0;
        /// Worst non-ACK work time in one segment [ms].
        double max_work_ms = 0.0;
        /// Worst ACK wait [ms].
        double max_ack_ms = 0.0;
        double max_cycle_ms = 0.0;
        double max_callback_ms = 0.0;
        /// Smallest raw barrier seen on a sent sample [m]; infinity when the
        /// CBF is off or the gate is disabled.
        double min_barrier_h = std::numeric_limits<double>::infinity();
        /// Smallest true signed distance seen on a sent sample [m]; infinity
        /// when no clearance was queried.
        double min_clearance_m = std::numeric_limits<double>::infinity();
        /// "moving|other" identity of the closest pair over the whole run.
        std::string closest_pair;
        /// Largest QP barrier slack over the run [m].
        double max_slack = 0.0;
        /// Windows whose QP did not converge (OSQP_SOLVED).
        int unconverged_steps = 0;
        /// Windows that moved the command < 1e-4 rad while far from the goal.
        int stalled_segments = 0;
        /// At least one window saw opposing active barrier rows.
        bool saw_opposing = false;
        /// Command → servo delay estimated by cross-correlating the sent
        /// samples against the servo feedback history [s]; NaN when there was
        /// not enough data. Diagnostic only; CBF has no delay-margin parameter.
        double servo_delay_s = std::numeric_limits<double>::quiet_NaN();
    };

    /// Drive an already-configured MicroiMPC over a RealtimeTransport.
    ///
    /// Caller must `reset()` from the current **command** (at rest, servo is
    /// an acceptable stand-in) and `setGoal` before run().
    class RealtimeLoop
    {
       public:
        /// Cooperative cancel for a run() in flight (Python wrapper / SIGINT).
        void requestStop() noexcept { stop_.store(true); }
        void clearStop() noexcept { stop_.store(false); }

        [[nodiscard]] Result<RealtimeLoopResult> run(MicroiMPC& stream, transport::RealtimeTransport& transport,
                                                     const RealtimeLoopConfig& config = {});

        /// 1 ms samples accepted by sendSegment() in the last run(), including
        /// startup holds. Kept after a failed ACK so a dump can still see what
        /// already left the host. Cleared at the start of the next run().
        [[nodiscard]] const std::vector<transport::RealtimeCommand>& sent() const noexcept { return sent_; }
        /// Completed cycles, including callback time. on_segment observes the
        /// measurements before its own execution; read this after run().
        [[nodiscard]] const std::vector<SegmentDiagnostics>& diagnostics() const noexcept { return diagnostics_; }
        /// An attempt that exited before completed diagnostics were published.
        /// Wall/work times include failure/stop handling; phase times retain
        /// their normal scope. No failure is inserted into completed cycles.
        [[nodiscard]] const std::optional<SegmentDiagnostics>& failedAttempt() const noexcept { return failed_attempt_; }

       private:
        std::atomic<bool> stop_{false};
        std::vector<transport::RealtimeCommand> sent_;
        std::vector<SegmentDiagnostics> diagnostics_;
        std::optional<SegmentDiagnostics> failed_attempt_;
    };

}  // namespace microi_mpc
