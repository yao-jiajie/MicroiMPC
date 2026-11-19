/* Bounded performance acceptance for a fully validated geometric restoration. */
#pragma once
#include <algorithm>
#include <cmath>

namespace microi_mpc::runtime_detail
{
    /// The caller still verifies all physical/affine rows, complete geometry
    /// and the deadline. This predicate only permits a bounded merit increase
    /// when raw geometric infeasibility falls by at least one half. The 10 nm
    /// floor excludes changes at floating-point noise scale; it is not a new
    /// physical clearance tolerance. Box allowance matches the normalized
    /// native output check and does not replace continuous physical limits.
    inline bool restorationMeritAcceptable(double before, double after, double initial_h,
                                          double candidate_h, double box_violation,
                                          double tolerance_m, double fraction) noexcept
    {
        if (!std::isfinite(before) || !std::isfinite(after) || !std::isfinite(initial_h) ||
            !std::isfinite(candidate_h) || !std::isfinite(box_violation) ||
            !std::isfinite(tolerance_m) || !std::isfinite(fraction) ||
            tolerance_m <= 0 || fraction <= 0 || fraction > .1 ||
            box_violation < 0 || box_violation > 1e-9)
            return false;
        const double initial_violation = std::max(0.0, -initial_h);
        const double violation = std::max(0.0, -candidate_h);
        return initial_violation >= 1e-8 && violation <= .5 * initial_violation &&
               violation <= tolerance_m && after <= before + fraction * std::max(1.0, std::abs(before));
    }
}
