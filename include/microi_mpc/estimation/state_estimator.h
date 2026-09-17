/*
 * microi_mpc - State estimation for command and servo positions
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>

#include "microi_mpc/constants.h"
#include "microi_mpc/types.h"

namespace microi_mpc::estimation
{

    /// Maintains command history and servo observations (radians).
    ///
    /// Limits apply to the command sequence; therefore the MPC state is built
    /// from the commands we have sent, not from servo feedback.
    class StateEstimator
    {
       public:
        explicit StateEstimator(double control_period_seconds = constants::kDefaultControlPeriodSeconds);

        /// Reset with an initial command position [rad].
        void reset(const JointPosition& initial_command_rad);

        /// Push the command actually sent to the robot [rad].
        void pushCommand(const JointPosition& command_rad);

        /// Overwrite the command history so the derivative getters return
        /// exactly (q, v, a).
        ///
        /// The batch send path plays a 1 ms micro trajectory the estimator
        /// never sees sample by sample, and the state that matters for the
        /// next window is the one the last sent sample actually carries.
        /// Rebuilding it with reset() + pushCommand() would drop the
        /// acceleration and turn v into a control-period average, so the
        /// full state is written back here instead. Servo history is kept.
        void setCommandState(const JointPosition& position, const JointPosition& velocity,
                             const JointPosition& acceleration);

        /// Push observed servo position [rad].
        void pushServoObservation(const JointPosition& servo_rad, uint32_t time_stamp_ms);

        /// Bounded servo history (newest last) for delay calibration. The
        /// controller time base and the command time base are the same wire
        /// axis, so the two histories can be cross-correlated directly.
        struct ServoObservation
        {
            std::uint32_t time_stamp_ms = 0;
            JointPosition position{};  // [rad]
        };
        [[nodiscard]] const std::deque<ServoObservation>& servoHistory() const noexcept { return servo_history_; }

        /// Latest command position [rad].
        [[nodiscard]] JointPosition commandPosition() const;

        /// Latest servo position [rad] (if any).
        [[nodiscard]] JointPosition servoPosition() const;

        /// Latest command velocity [rad/s]. Backward difference of the position
        /// history, i.e. the fallback for callers that only push positions;
        /// the runtime writes the analytic cubic state with setCommandState().
        [[nodiscard]] JointPosition commandVelocity() const;

        /// Latest command acceleration [rad/s^2]; see commandVelocity().
        [[nodiscard]] JointPosition commandAcceleration() const;

        /// Whether we have enough history for derivatives.
        [[nodiscard]] bool hasHistory() const noexcept;

        /// Control period used for finite differences.
        [[nodiscard]] double controlPeriod() const noexcept { return dt_; }

       private:
        double dt_;
        std::deque<JointPosition> command_history_;
        JointPosition servo_position_{};
        /// Bounded servo log for delay calibration; ~4 s at 1 ms feedback.
        std::deque<ServoObservation> servo_history_;
        static constexpr size_t kMaxServoHistory = 4096;
    };

}  // namespace microi_mpc::estimation
