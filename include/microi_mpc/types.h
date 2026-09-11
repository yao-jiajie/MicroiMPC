/*
 * microi_mpc - Common types and unit helpers
 *
 * Library SI convention:
 *   - joint angles / rates: radians, rad/s, rad/s^2, rad/s^3
 *   - Cartesian length: meters (when used)
 */

#pragma once

#include <array>
#include <cstddef>

#include "microi_mpc/constants.h"

namespace microi_mpc
{

    /// Fixed-size joint vector in radians (library SI unit).
    using JointPosition = std::array<double, constants::kMaxAxes>;

    /// Convert degrees to radians.
    [[nodiscard]] constexpr double deg2rad(double degrees) noexcept { return degrees * constants::kPi / 180.0; }

    /// Convert radians to degrees.
    [[nodiscard]] constexpr double rad2deg(double radians) noexcept { return radians * 180.0 / constants::kPi; }

    /// Element-wise degrees → radians.
    [[nodiscard]] JointPosition degToRad(const JointPosition &deg) noexcept;

    /// Element-wise radians → degrees.
    [[nodiscard]] JointPosition radToDeg(const JointPosition &rad) noexcept;

    /// Largest per-axis |a - b|; 0 when the vectors are equal.
    [[nodiscard]] double jointMaxAbsDiff(const JointPosition &a, const JointPosition &b) noexcept;

    /// Largest per-axis |x|.
    [[nodiscard]] double jointMaxAbsValue(const JointPosition &x) noexcept;

}  // namespace microi_mpc
