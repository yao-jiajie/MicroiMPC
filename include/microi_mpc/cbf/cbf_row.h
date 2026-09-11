/*
 * microi_mpc - CBF row data (geometry → QP constraint)
 */

#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "microi_mpc/constants.h"

namespace microi_mpc::cbf
{

    /// One barrier-function row in joint space: h(q) and ∇_q h.
    ///
    /// Units: h in meters; grad in m/rad. Ready for PositionMpc CBF constraints
    /// (A2); CollisionQuery fills these in A0.
    struct CbfRow
    {
        double h = 0.0;
        std::array<double, constants::kNumArmAxes> grad{};
        int link_index = -1;
        bool is_self_collision = false;
        /// Prediction step this row was linearized on (0 = current). Filled by
        /// the MPC layer; geometry leaves it at 0.
        int linearization_step = 0;
        bool active = false;
    };

    /// Squared Euclidean norm of the joint-space gradient [m^2/rad^2].
    [[nodiscard]] double gradientNormSq(const CbfRow& row) noexcept;

    /// True when two rows push against each other: their unit gradients oppose
    /// by more than `cos_threshold` (dot product < -cos_threshold). Rows with a
    /// degenerate gradient are never opposing. This is the one place the
    /// threshold and normalization live; both the stall signal and the soft-min
    /// aggregation use it.
    [[nodiscard]] bool rowsOppose(const CbfRow& a, const CbfRow& b, double cos_threshold = 0.5) noexcept;

    /// True when two active rows push against each other: their unit
    /// gradients oppose by more than `cos_threshold` (dot product <
    /// -cos_threshold). Opposing barriers cancel in the QP, so this is the
    /// stall signal the upper layer (replanning) keys on -- it must not be
    /// folded into one row (see docs/collision_avoidance_cbf.md §5).
    [[nodiscard]] bool hasOpposingActiveRows(const std::vector<CbfRow>& rows, double cos_threshold = 0.5) noexcept;

}  // namespace microi_mpc::cbf
