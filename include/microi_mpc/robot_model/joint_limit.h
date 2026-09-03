/*
 * microi_mpc - Joint limits in command joint coordinates (radians)
 */

#pragma once

#include <string>

#include "microi_mpc/types.h"

namespace microi_mpc::robot_model
{

    /// Per-axis joint limits in SI units (rad, rad/s, rad/s^2, rad/s^3).
    struct JointLimit
    {
        JointPosition position_min{};
        JointPosition position_max{};
        JointPosition velocity_max{};
        JointPosition acceleration_max{};
        JointPosition jerk_max{};
    };

    /// Index of the first arm axis (0-based) whose value is non-finite or
    /// outside [position_min, position_max] [rad], or -1 if every axis is
    /// inside. Shared by the runtime, the offline planner, and the wire gates
    /// so they all judge the same box the same way.
    [[nodiscard]] int firstOutsideAxis(const JointLimit& limit, const JointPosition& q) noexcept;

    /// "what: joint N value V rad outside [lo, hi]" for the first offending
    /// axis, or `what` unchanged when every axis is inside. Shared by the
    /// runtime and the offline planner so the message format cannot drift.
    [[nodiscard]] std::string positionBoxMessage(const char* what, const JointLimit& limit, const JointPosition& q);

}  // namespace microi_mpc::robot_model
