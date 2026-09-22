#pragma once

#include <string>

#include "microi_mpc/robot_model/joint_limit.h"

namespace microi_mpc::safety
{
    /// Floating-point comparison allowance, independent of solver tolerances.
    /// Each quantity is compared in its own SI unit; this is not a solver budget.
    inline constexpr double kLimitAbsoluteTolerance = 1e-9;
    inline constexpr double kLimitRelativeTolerance = 1e-9;

    struct LimitCheck
    {
        bool valid = true;
        size_t axis = 0;
        const char* quantity = "";
        double time_s = 0.0;
        double value = 0.0;
        double lower = 0.0;
        double upper = 0.0;
        double max_derivative_ratio = 0.0;
        [[nodiscard]] std::string message() const;
    };

    [[nodiscard]] LimitCheck checkAnalyticState(const robot_model::JointLimit& limit,
                                               const JointPosition& q, const JointPosition& v,
                                               const JointPosition& a, const JointPosition& jerk) noexcept;

    /// Checks endpoints and all interior extrema of a constant-jerk segment.
    /// Never modifies the state. This is a kinematic check, not a collision test.
    [[nodiscard]] LimitCheck checkCubicSegment(const robot_model::JointLimit& limit,
                                             const JointPosition& q, const JointPosition& v,
                                             const JointPosition& a, const JointPosition& jerk,
                                             double duration_s) noexcept;
}
