/*
 * microi_mpc - CBF row data (geometry → QP constraint)
 */

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"

namespace microi_mpc::cbf
{

    /// One barrier-function row in joint space: h(q) and ∇_q h.
    ///
    /// Units: h in meters; grad in m/rad. Ready for MPCSolver CBF constraints
    /// (A2); CollisionQuery fills these in A0.
    struct CbfRow
    {
        double h = 0.0;
        /// Raw geometric clearance before the brake-aware predictive margin.
        /// Direct test callers may leave this unset.
        double raw_h = 0.0;
        bool has_raw_h = false;
        /// Usually equal to grad/external_h_dot. Soft-min has separate weights
        /// for raw clearance and brake-aware clearance, so retain both.
        std::array<double, constants::kMaxAxes> raw_grad{};
        double raw_external_h_dot_m_s = 0.0;
        double external_h_dot_m_s = 0.0;
        /// Stable geometry pair identifier, when supplied by CollisionQuery.
        std::string pair_key;
        std::array<double, constants::kMaxAxes> grad{};
        int link_index = -1;
        bool is_self_collision = false;
        /// Prediction step this row was linearized on (0 = current). Filled by
        /// the MPC layer; geometry leaves it at 0.
        int linearization_step = 0;
        bool active = false;

        /// Optional SCP anchors, indexed by the constrained-step ordinal (the
        /// i-th entry of MPCSolver::constrainedSteps(), i.e. knot k_i).
        /// When non-empty, step i with step_anchored[i] != 0 is constrained by
        /// its own h(q_k_i) + grad(q_k_i)'(q - q_k_i) >= eps instead of the
        /// single q0-anchored (h, grad) above, with `step_anchor[i]` the
        /// predicted q_k_i that linearization was taken at. Steps with
        /// step_anchored[i] == 0 keep the q0 anchor (stride skips and pairs
        /// with no match). Empty vectors mean the 0.3.0 behavior.
        std::vector<double> step_h;
        std::vector<double> step_raw_h;
        std::vector<std::array<double, constants::kMaxAxes>> step_raw_grad;
        std::vector<double> step_raw_external_h_dot;
        std::vector<double> step_external_h_dot;
        std::vector<std::array<double, constants::kMaxAxes>> step_grad;
        std::vector<std::array<double, constants::kMaxAxes>> step_anchor;
        std::vector<unsigned char> step_anchored;

        [[nodiscard]] bool hasStepAnchors() const noexcept { return !step_h.empty(); }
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
