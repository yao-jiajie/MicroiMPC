#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "microi_mpc/estimation/servo_feedback.h"
#include "microi_mpc/safety/analytic_limits.h"

namespace microi_mpc::detail
{
    // Initialization only. Intersect the command backend's original endpoint
    // boxes for ONE appended segment. There is no component repair of a sent
    // state, collision approximation, reference curve or terminal constraint.
    inline std::optional<JointPosition> boundedTerminalJerkSeed(
        const estimation::CommandState& state, const JointPosition& previous,
        const robot_model::JointLimit& limits, double period)
    {
        if (!std::isfinite(period) || period <= 0) return std::nullopt;
        auto jerk = previous;
        for (std::size_t j = 0; j < limits.dof; ++j)
        {
            double lower = -limits.jerk_max[j], upper = limits.jerk_max[j];
            const auto intersect = [&](double value, double gain, double minimum, double maximum)
            {
                lower = std::max(lower, (minimum-value)/gain);
                upper = std::min(upper, (maximum-value)/gain);
            };
            const double T = period;
            const double qmargin = limits.acceleration_max[j]*T*T/8;
            double vmax = limits.velocity_max[j]-limits.jerk_max[j]*T*T/8;
            if (vmax <= 0) vmax = limits.velocity_max[j];
            const double amax = limits.acceleration_max[j]-1e-7*limits.jerk_max[j]*T;
            if (!std::isfinite(previous[j]) || !std::isfinite(state.q[j]) ||
                !std::isfinite(state.v[j]) || !std::isfinite(state.a[j]) || vmax < 0 || amax < 0)
                return std::nullopt;
            intersect(state.q[j]+state.v[j]*T+state.a[j]*T*T/2, T*T*T/6,
                      limits.position_min[j]+qmargin, limits.position_max[j]-qmargin);
            intersect(state.v[j]+state.a[j]*T, T*T/2, -vmax, vmax);
            intersect(state.a[j], T, -amax, amax);
            if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) return std::nullopt;
            jerk[j] = std::clamp(previous[j], lower, upper);
        }
        if (!safety::checkCubicSegment(limits,state.q,state.v,state.a,jerk,period).valid)
            return std::nullopt;
        return jerk;
    }
}
