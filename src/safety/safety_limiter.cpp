#include "microi_mpc/safety/safety_limiter.h"

#include <algorithm>
#include <cmath>

namespace microi_mpc::safety
{

    namespace
    {
        constexpr double kAbsolutePositionSanityRad = 1e3;  // generous absolute bound [rad]
    }

    SafetyLimiter::SafetyLimiter(robot_model::JointLimit limit, double control_period_seconds)
        : limit_(std::move(limit)), dt_(control_period_seconds)
    {
    }

    JointPosition SafetyLimiter::clampCommand(const estimation::StateEstimator& estimator,
                                              const JointPosition& desired_rad) const
    {
        JointPosition out = desired_rad;

        const auto q_cmd = estimator.commandPosition();
        const auto v_cmd = estimator.commandVelocity();
        const auto a_cmd = estimator.commandAcceleration();

        // Each limit defines an interval for the next command position.
        // Intersect the intervals in priority order: position, velocity,
        // acceleration, then jerk. If a lower-priority interval has no
        // intersection, narrow() leaves the previously accepted interval intact.
        //
        // Earlier sequential clamps let the final jerk clamp override velocity
        // limits (up to 12% in the recorded case). Such states can make the next
        // QP infeasible when it cannot return within the limits in one step.
        // This utility therefore preserves higher-priority limits when their
        // intersection with a later limit is empty; it does not guarantee all
        // limits in that case. The runtime commits the accepted QP analytic
        // state directly and does not use this clamp to repair it.
        for (size_t i = 0; i < out.size(); ++i)
        {
            double lo = limit_.position_min[i];
            double hi = limit_.position_max[i];

            const auto narrow = [&lo, &hi](double interval_lo, double interval_hi)
            {
                const double next_lo = std::max(lo, interval_lo);
                const double next_hi = std::min(hi, interval_hi);
                if (next_lo <= next_hi)
                {
                    lo = next_lo;
                    hi = next_hi;
                }
            };

            const double dv = limit_.velocity_max[i] * dt_;
            narrow(q_cmd[i] - dv, q_cmd[i] + dv);

            // One step of the exact constant-jerk plant:
            //   q(dt) = q + v dt + 0.5 a dt^2 + j dt^3 / 6
            // so the acceleration row is the constant-acceleration displacement
            // half-width, and the jerk row is the constant-jerk one. The old
            // a dt^2 +/- j dt^3 bounds sat on the wrong center: at nonzero a
            // their lower edge could cut off cubic commands the QP had just
            // proved feasible, and every clamped window then fell back to a
            // backward-difference state commit.
            const double da = limit_.acceleration_max[i] * dt_;
            narrow(q_cmd[i] + v_cmd[i] * dt_ - 0.5 * da * dt_, q_cmd[i] + v_cmd[i] * dt_ + 0.5 * da * dt_);

            const double dj = limit_.jerk_max[i] * dt_ * dt_ * dt_ / 6.0;
            const double dq_free = q_cmd[i] + v_cmd[i] * dt_ + 0.5 * a_cmd[i] * dt_ * dt_;
            narrow(dq_free - dj, dq_free + dj);

            out[i] = std::clamp(out[i], lo, hi);
        }

        return out;
    }

    bool SafetyLimiter::isSanityValid(const JointPosition& command_rad) const
    {
        for (double q : command_rad)
        {
            if (!std::isfinite(q) || std::abs(q) > kAbsolutePositionSanityRad)
            {
                return false;
            }
        }
        return true;
    }

}  // namespace microi_mpc::safety
