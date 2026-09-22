#include "microi_mpc/safety/analytic_limits.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace microi_mpc::safety
{
    namespace
    {
        void check(LimitCheck& out, size_t axis, const char* quantity, double t, double value, double lo,
                   double hi) noexcept
        {
            const double tolerance =
                kLimitAbsoluteTolerance + kLimitRelativeTolerance * std::max(std::abs(lo), std::abs(hi));
            if (out.valid && (!std::isfinite(value) || !std::isfinite(lo) || !std::isfinite(hi) || lo > hi ||
                              value < lo - tolerance || value > hi + tolerance))
            {
                out.valid = false;
                out.axis = axis;
                out.quantity = quantity;
                out.time_s = t;
                out.value = value;
                out.lower = lo;
                out.upper = hi;
            }
        }
    }  // namespace

    std::string LimitCheck::message() const
    {
        char text[256];
        std::snprintf(text, sizeof(text), "analytic limit: joint %zu %s=%.17g outside [%.17g, %.17g] at t=%.17g s",
                      axis + 1, quantity, value, lower, upper, time_s);
        return valid ? std::string{} : std::string(text);
    }

    LimitCheck checkAnalyticState(const robot_model::JointLimit& limit, const JointPosition& q, const JointPosition& v,
                                  const JointPosition& a, const JointPosition& jerk) noexcept
    {
        LimitCheck out;
        if (limit.dof == 0 || limit.dof > q.size())
        {
            out.valid = false;
            out.quantity = "invalid dof";
            return out;
        }
        for (size_t j = 0; j < limit.dof; ++j)
        {
            check(out, j, "position", 0, q[j], limit.position_min[j], limit.position_max[j]);
            check(out, j, "velocity", 0, v[j], -limit.velocity_max[j], limit.velocity_max[j]);
            check(out, j, "acceleration", 0, a[j], -limit.acceleration_max[j], limit.acceleration_max[j]);
            check(out, j, "jerk", 0, jerk[j], -limit.jerk_max[j], limit.jerk_max[j]);
            if (limit.velocity_max[j] > 0)
                out.max_derivative_ratio = std::max(out.max_derivative_ratio, std::abs(v[j]) / limit.velocity_max[j]);
            if (limit.acceleration_max[j] > 0)
                out.max_derivative_ratio =
                    std::max(out.max_derivative_ratio, std::abs(a[j]) / limit.acceleration_max[j]);
            if (limit.jerk_max[j] > 0)
                out.max_derivative_ratio = std::max(out.max_derivative_ratio, std::abs(jerk[j]) / limit.jerk_max[j]);
        }
        return out;
    }

    LimitCheck checkCubicSegment(const robot_model::JointLimit& limit, const JointPosition& q, const JointPosition& v,
                                 const JointPosition& a, const JointPosition& jerk, double duration_s) noexcept
    {
        auto out = checkAnalyticState(limit, q, v, a, jerk);
        if (!out.valid) return out;
        if (!std::isfinite(duration_s) || duration_s < 0)
        {
            out.valid = false;
            out.quantity = "duration";
            out.value = duration_s;
            return out;
        }
        for (size_t j = 0; j < limit.dof; ++j)
        {
            auto evaluate = [&](double t)
            {
                if (!(t >= 0 && t <= duration_s)) return;
                const double at = a[j] + jerk[j] * t;
                const double vt = v[j] + (a[j] + 0.5 * jerk[j] * t) * t;
                const double qt = q[j] + (v[j] + (0.5 * a[j] + jerk[j] * t / 6.0) * t) * t;
                check(out, j, "position", t, qt, limit.position_min[j], limit.position_max[j]);
                check(out, j, "velocity", t, vt, -limit.velocity_max[j], limit.velocity_max[j]);
                check(out, j, "acceleration", t, at, -limit.acceleration_max[j], limit.acceleration_max[j]);
                if (limit.velocity_max[j] > 0)
                    out.max_derivative_ratio = std::max(out.max_derivative_ratio, std::abs(vt) / limit.velocity_max[j]);
                if (limit.acceleration_max[j] > 0)
                    out.max_derivative_ratio =
                        std::max(out.max_derivative_ratio, std::abs(at) / limit.acceleration_max[j]);
            };
            evaluate(duration_s);
            if (jerk[j] != 0)
            {
                evaluate(-a[j] / jerk[j]);
                // Stable quadratic roots of v(t), scaled to avoid overflow.
                const double scale = std::max({std::abs(0.5 * jerk[j]), std::abs(a[j]), std::abs(v[j])});
                const double aa = 0.5 * jerk[j] / scale;
                const double bb = a[j] / scale;
                const double cc = v[j] / scale;
                const double disc = bb * bb - 4 * aa * cc;
                if (disc >= 0)
                {
                    const double z = -0.5 * (bb + std::copysign(std::sqrt(disc), bb));
                    if (z != 0)
                    {
                        evaluate(z / aa);
                        evaluate(cc / z);
                    }
                    else
                        evaluate(0);
                }
            }
            else if (a[j] != 0)
                evaluate(-v[j] / a[j]);
        }
        return out;
    }
}  // namespace microi_mpc::safety
