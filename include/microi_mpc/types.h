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
    [[nodiscard]] constexpr double deg2rad(double degrees) noexcept { return degrees * 3.14159265358979323846 / 180.0; }

    /// Convert radians to degrees.
    [[nodiscard]] constexpr double rad2deg(double radians) noexcept { return radians * 180.0 / 3.14159265358979323846; }

    /// Element-wise degrees → radians.
    [[nodiscard]] JointPosition degToRad(const JointPosition &deg) noexcept;

    /// Element-wise radians → degrees.
    [[nodiscard]] JointPosition radToDeg(const JointPosition &rad) noexcept;

}  // namespace microi_mpc
