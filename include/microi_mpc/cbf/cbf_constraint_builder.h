/*
 * microi_mpc - Geometry CBF rows -> rows the QP can enforce
 *
 * Pure arithmetic on values the geometry layer already produced, so this is
 * RT-safe: no allocation beyond the caller's vector, no MORA calls.
 */

#pragma once

#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/error.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/robot_model/joint_limit.h"

namespace microi_mpc::cbf
{

    /// Turns raw (h, grad h) pairs into the rows MPCSolver enforces:
    ///
    ///   1. computes one brake-aware anchor per contact from command velocity,
    ///      retaining the raw anchor for independently configured row families;
    ///   2. drops rows the joints cannot steer (active == false from geometry)
    ///      and rows with a degenerate gradient;
    ///   3. sorts by remaining margin and keeps the closest max_rows.
    ///
    /// Safety and Decay select raw or brake-aware anchors at their own knots.
    /// The braking distance is not computed separately by either row family.
    class CbfConstraintBuilder
    {
       public:
        CbfConstraintBuilder() = default;
        CbfConstraintBuilder(CbfConfig config, robot_model::JointLimit limit);

        [[nodiscard]] const CbfConfig &config() const noexcept { return config_; }

        /// Rewrite and reorder `rows` in place; returns how many survive at the
        /// front of the vector. Entries past the return value are left as-is and
        /// must be ignored.
        [[nodiscard]] Result<int> finalize(const estimation::StateEstimator &estimator,
                                           std::vector<CbfRow> &rows) const;

        /// Brake-aware margin for one row, exposed for tests and diagnostics.
        /// v_n is the closing speed along -grad h [m/s]; only positive values
        /// (actually approaching) are charged.
        /// Deceleration capability is projected from per-axis limits using the
        /// exact dual l1 norm: a_n = sum_j |grad_j| * a_max_j.
        [[nodiscard]] double brakeAwareMargin(double h, const JointPosition &grad, double v_n) const;
        /// Backward-compatible scalar norm overload (uses worst-case scalar limit).
        [[nodiscard]] double brakeAwareMargin(double h, double grad_norm, double v_n) const;

        /// One soft-min row per link (see CbfConfig::soft_min_temperature_m).
        /// Call after finalize() and after the opposing-rows check; the
        /// input rows are brake-margined, active and closest-first.
        [[nodiscard]] static std::vector<CbfRow> aggregateSoftMin(const std::vector<CbfRow> &rows,
                                                                  double temperature_m);

       private:
        CbfConfig config_{};
        robot_model::JointLimit limit_{};
        /// Smallest acceleration limit over the axes [rad/s^2], used only for
        /// the scalar grad_norm overload.
        double min_acceleration_ = 0.0;
    };

}  // namespace microi_mpc::cbf
