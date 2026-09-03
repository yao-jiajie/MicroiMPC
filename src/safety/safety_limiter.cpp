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

    JointPosition SafetyLimiter::clampCommand(const estimation::StateEstimator &estimator,
                                              const JointPosition &desired_rad) const
    {
        JointPosition out = desired_rad;

        const auto q_cmd = estimator.commandPosition();
        const auto v_cmd = estimator.commandVelocity();
        const auto a_cmd = estimator.commandAcceleration();

        // Each limit is an interval the next command may lie in. Project onto
        // their intersection rather than applying them one after another: when
        // the state arrives infeasible the intervals can be disjoint, and
        // whichever limit is applied last then wins outright.
        //
        // Sequential clamping gave jerk that last word, which let the velocity
        // box out by up to 12% -- and once the command velocity is above v_max,
        // the QP's own first step becomes self-contradictory: its velocity row
        // insists |v1| <= v_max while the starting state it was handed already
        // carries v0 > v_max. The next command comes back worse, so the escape
        // feeds itself; that runaway is what made the closed loop on the C12A
        // cell depend on where ADMM happened to stop (see the solver tolerance
        // notes in docs/regulate.md). A drive rejects a command over its
        // velocity, not over its jerk, so the ordering here is position,
        // velocity, acceleration, jerk, and a box that cannot be honoured is
        // dropped instead of overriding the ones above it.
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

            const double da = limit_.acceleration_max[i] * dt_;
            narrow(q_cmd[i] + (v_cmd[i] - da) * dt_, q_cmd[i] + (v_cmd[i] + da) * dt_);

            const double dj = limit_.jerk_max[i] * dt_;
            narrow(q_cmd[i] + (v_cmd[i] + (a_cmd[i] - dj) * dt_) * dt_,
                   q_cmd[i] + (v_cmd[i] + (a_cmd[i] + dj) * dt_) * dt_);

            out[i] = std::clamp(out[i], lo, hi);
        }

        return out;
    }

    bool SafetyLimiter::isSanityValid(const JointPosition &command_rad) const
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
