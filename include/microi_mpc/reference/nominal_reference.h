/*
 * microi_mpc - Moving reference contract (0.3.0 Track)
 *
 * A standing goal is the Regulate input; a moving reference is a timed state
 * sequence. Track consumes the latter: the producer (MIR or a validated
 * external trajectory) offers one NominalWindow through a latest-only
 * mailbox and the fast layer either accepts the newest window or keeps the
 * previous one. Nothing here touches the collision environment.
 *
 * The window carries q / v / a / j and a sequence, a source time and an age
 * basis. The validator rejects malformed, out-of-box or inconsistent windows
 * before they can reach the QP, and the mailbox drops stale submissions
 * instead of queueing them (same consume semantics as the dynamic-obstacle
 * pose mailbox, docs/roadmap.md §9).
 */

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// One knot of a moving reference: the state the nominal wants the command
    /// to be in at `time_s`.
    struct NominalState
    {
        JointPosition position{};      // [rad]
        JointPosition velocity{};      // [rad/s]
        JointPosition acceleration{};  // [rad/s^2]
        JointPosition jerk{};          // [rad/s^3]
        double time_s = 0.0;           // nominal time of this knot [s]
    };

    /// One window of moving reference. Sample k is the state at
    /// `samples[0].time_s + k * dt`; the window is long enough for at least
    /// one QP horizon so the fast layer can walk it without a new submission.
    /// At runtime installation sample 0 is the reference anchor, not a future
    /// knot. Knot 1 tracks sample 1. A full horizon needs N+1 samples; external
    /// consumption advances by one only after a successful command commit.
    /// The time origin may be nonzero; it is relative, not a wall-clock schedule.
    struct NominalWindow
    {
        std::vector<NominalState> samples;
        double dt = 0.0;  // [s]
        std::uint64_t sequence = 0;
        /// Producer's monotonic clock at production time [s]. The mailbox
        /// compares it between submissions; the runtime subtracts it from its
        /// own clock for age / stale handling.
        double source_time_s = 0.0;

        [[nodiscard]] bool empty() const noexcept { return samples.empty(); }
        [[nodiscard]] std::size_t size() const noexcept { return samples.size(); }
    };

    /// Monotonic clock in seconds, shared by the producer and the mailbox so
    /// age has one meaning.
    [[nodiscard]] inline double steadyNowSeconds() noexcept
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    struct MirFrame;

    /// Copy a MIR frame into the tracking-layer sample type.
    [[nodiscard]] NominalState toNominalState(const MirFrame& frame);

    /// Why a sampled state sequence failed the shared precondition checks.
    enum class SequenceFailure : std::uint8_t
    {
        kNone = 0,
        /// A state entry is NaN or infinity.
        kNonFinite,
        /// Sample times do not follow the dt grid.
        kTimeGrid,
        /// A position sits outside the joint box.
        kPositionOutside,
    };

    struct SequenceCheck
    {
        SequenceFailure failure = SequenceFailure::kNone;
        /// Offending sample index; 0 when `failure == kNone`.
        std::size_t sample = 0;
        /// Offending joint index (only for kPositionOutside); 0 otherwise.
        std::size_t joint = 0;

        [[nodiscard]] bool ok() const noexcept { return failure == SequenceFailure::kNone; }
    };

    /// Checks shared by every accepted sampled sequence: finite states,
    /// strictly forward times on the `dt` grid (interior samples exactly on
    /// the grid, the last sample forward by at most one step, which is how
    /// MIR's continuous sampling keeps the exact segment end), and positions
    /// inside the joint box. `dt` must already be validated positive and
    /// finite. Velocity / acceleration / jerk policy stays with the caller.
    [[nodiscard]] SequenceCheck checkSampledSequence(const std::vector<NominalState>& samples, double dt,
                                                     const robot_model::JointLimit& limit) noexcept;

    /// Why a Track reference was rejected. Kept as an enum, like the
    /// dynamic-frame reasons, so counters can separate bad data from stale
    /// timing.
    enum class ReferenceRejectReason : std::uint8_t
    {
        None = 0,
        /// No samples.
        Empty,
        /// dt is not positive and finite.
        NonPositiveDt,
        /// A state entry is NaN or infinity.
        NonFiniteState,
        /// Sequence is not strictly greater than the last accepted one.
        SequenceRegression,
        /// source_time_s is not strictly greater than the last accepted one.
        SourceTimeRegression,
        /// Sample times do not follow the uniform dt grid.
        TimeInconsistent,
        /// A position sits outside the joint box.
        PositionOutsideBox,
        /// A velocity exceeds the box.
        VelocityOutsideBox,
        /// An acceleration exceeds the box.
        AccelerationOutsideBox,
        /// A jerk exceeds the box.
        JerkOutsideBox,
        /// q / v / a do not follow from each other within the jerk-implied
        /// finite-difference bound (the window is not a state sequence).
        DerivativeInconsistent,
        /// The runtime has no moving-reference mailbox (policy is Regulate or
        /// configure() has not run).
        TrackDisabled,
        Count
    };

    [[nodiscard]] const char* referenceRejectReasonToString(ReferenceRejectReason reason) noexcept;

    struct ReferenceValidation
    {
        ReferenceRejectReason reason = ReferenceRejectReason::None;
        std::string message;

        [[nodiscard]] bool ok() const noexcept { return reason == ReferenceRejectReason::None; }
    };

    /// Cross-window checks: sequence and source time must move forward. The
    /// runtime only advances this on an accepted window, so a rejected
    /// submission leaves the previous reference valid.
    struct ReferenceValidatorState
    {
        bool has_last = false;
        std::uint64_t last_sequence = 0;
        double last_source_time_s = 0.0;
    };

    /// Validates a NominalWindow before it is installed:
    ///  - structural: non-empty, dt > 0, uniform sample times;
    ///  - state: finite, within the position / velocity / acceleration / jerk
    ///    boxes;
    ///  - consistency: each step follows from the stated derivatives within
    ///    the bound implied by the jerk box, so an arbitrary position list
    ///    with decorative derivative columns is rejected rather than fed to
    ///    the QP as a state reference;
    ///  - version: sequence and source time strictly increase.
    class ReferenceValidator
    {
       public:
        struct Config
        {
            /// Multiplier on the jerk-implied finite-difference bound. The
            /// sampled reference is exact only when jerk is constant across a
            /// step; a real profile switches jerk inside one, which contributes
            /// up to j_max * dt^3 / 6 of position error, j_max * dt^2 / 2 of
            /// velocity error and j_max * dt of acceleration error. The scale
            /// keeps those legitimate discretizations while catching gross
            /// "derivative column does not belong to the position column".
            double consistency_scale = 1.5;
            /// Absolute floor of the consistency tolerance.
            double consistency_floor = 1e-12;
        };

        ReferenceValidator() = default;
        explicit ReferenceValidator(Config config) : config_(config) {}

        /// Validate `window` against `limit`; on success the state is advanced
        /// so the next window must carry a newer sequence and source time.
        /// On failure the state is unchanged.
        [[nodiscard]] ReferenceValidation validate(const NominalWindow& window, const robot_model::JointLimit& limit,
                                                   ReferenceValidatorState& state) const;

        /// Validate the window itself, without advancing or checking the
        /// cross-window sequence/time state.
        [[nodiscard]] ReferenceValidation validateWindow(const NominalWindow& window,
                                                         const robot_model::JointLimit& limit) const;

       private:
        Config config_{};
    };

    /// Counters for the whole mailbox lifetime. Readable from either thread.
    struct NominalReferenceDiagnostics
    {
        std::uint64_t submitted = 0;
        std::uint64_t accepted = 0;
        std::uint64_t dropped = 0;  // overwritten by a newer window before drain
        std::uint64_t applied = 0;  // drained by the fast thread
        std::array<std::uint64_t, static_cast<std::size_t>(ReferenceRejectReason::Count)> rejected_by_reason{};
        std::uint64_t last_accepted_sequence = 0;
        double last_source_time_s = 0.0;

        [[nodiscard]] std::uint64_t rejected() const noexcept
        {
            std::uint64_t total = 0;
            for (const auto value : rejected_by_reason)
            {
                total += value;
            }
            return total;
        }
    };

    /// SPSC latest-only reference mailbox, same shape as the dynamic-obstacle
    /// pose mailbox: the slow thread submits a complete validated window, the
    /// fast thread drains the newest one at the top of a window, and older
    /// pending windows are dropped and counted. Windows are held by
    /// shared_ptr so drain never deep-copies the sample vector.
    class NominalReferenceMailbox
    {
       public:
        explicit NominalReferenceMailbox(robot_model::JointLimit limit = {},
                                         ReferenceValidator validator = ReferenceValidator{},
                                         double expected_dt = 0.0);

        /// Slow thread: validate and store the newest window. On rejection the
        /// mailbox state is unchanged. A zero / non-finite `source_time_s` is
        /// stamped with the mailbox clock.
        ReferenceRejectReason submit(NominalWindow window);

        /// Fast thread: hand out the newest unconsumed window. Returns false
        /// when nothing new is pending.
        bool drain(std::shared_ptr<const NominalWindow>* out);

        /// Snapshot of the counters, copied under the mailbox mutex.
        [[nodiscard]] NominalReferenceDiagnostics diagnostics() const;

       private:
        robot_model::JointLimit limit_;
        ReferenceValidator validator_;
        // Zero leaves the mailbox independent of a runtime control period.
        double expected_dt_ = 0.0;
        mutable std::mutex mutex_;
        std::shared_ptr<const NominalWindow> pending_;
        bool has_last_ = false;
        std::uint64_t last_accepted_sequence_ = 0;
        double last_accepted_source_time_s_ = 0.0;
        NominalReferenceDiagnostics diag_;
    };

}  // namespace microi_mpc::reference
