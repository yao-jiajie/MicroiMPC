/*
 * microi_mpc - Safety limiter for command positions
 */

#pragma once

#include <cstddef>

#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::safety
{

    /// Projects a desired command position onto joint limits / continuity.
    ///
    /// Velocity, acceleration, and jerk are checked on the command sequence
    /// using the fixed control period. Standalone utility for callers and
    /// tests: the runtime commits the QP's analytic endpoint instead, whose
    /// bounds already carry the chord and solver margins, because a
    /// position-only projection would break q / v / a consistency.
    class SafetyLimiter
    {
       public:
        explicit SafetyLimiter(robot_model::JointLimit limit,
                               double control_period_seconds = constants::kDefaultControlPeriodSeconds);

        /// Clamp a candidate command into position/velocity/acceleration/jerk limits.
        [[nodiscard]] JointPosition clampCommand(const estimation::StateEstimator &estimator,
                                                 const JointPosition &desired_rad) const;

        /// Check whether a command is finite and within absolute sanity bound.
        [[nodiscard]] bool isSanityValid(const JointPosition &command_rad) const;

        /// Update limits.
        void setLimit(const robot_model::JointLimit &limit) noexcept { limit_ = limit; }

        [[nodiscard]] const robot_model::JointLimit &limit() const noexcept { return limit_; }

       private:
        robot_model::JointLimit limit_;
        double dt_;
    };

}  // namespace microi_mpc::safety
