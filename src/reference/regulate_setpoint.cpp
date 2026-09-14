#include "microi_mpc/reference/regulate_setpoint.h"

#include <algorithm>
#include <cmath>

#include "microi_mpc/constants.h"

namespace microi_mpc::reference
{

    namespace
    {

        constexpr double kInfSpeed = 1e30;
        /// Smallest displacement the rest-reach algebra treats as real; below
        /// it the axis is at rest / already there and numerical noise decides.
        constexpr double kEpsilon = 1e-15;

        bool hasJerkBox(double j_max) { return j_max > 0.0 && std::isfinite(j_max); }

        double clampAbs(double v, double v_max)
        {
            if (!(v_max > 0.0) || !std::isfinite(v_max))
            {
                return 0.0;
            }
            return std::clamp(v, -v_max, v_max);
        }

        /// Time-optimal stop from (|v|, a = 0): ramp the deceleration in, hold
        /// it if there is room, ramp it back out.
        double stopTime(double v, double a_max, double j_max)
        {
            v = std::abs(v);
            if (!(a_max > 0.0))
            {
                return 0.0;
            }
            if (!hasJerkBox(j_max))
            {
                return v / a_max;
            }
            return (v <= a_max * a_max / j_max) ? 2.0 * std::sqrt(v / j_max) : v / a_max + a_max / j_max;
        }

        /// Distance covered by that stop, signed like v.
        double stopDistance(double v, double a_max, double j_max)
        {
            const double s = (v >= 0.0) ? 1.0 : -1.0;
            const double mag = std::abs(v);
            if (!(a_max > 0.0))
            {
                return 0.0;
            }
            if (!hasJerkBox(j_max))
            {
                return s * mag * mag / (2.0 * a_max);
            }
            if (mag <= a_max * a_max / j_max)
            {
                // Symmetric S-curve: mean speed is half the entry speed.
                return s * mag * std::sqrt(mag / j_max);
            }
            return s * (mag * mag / (2.0 * a_max) + mag * a_max / (2.0 * j_max));
        }

        /// Displacement of accelerate / coast / brake, from vf >= 0 to rest, in
        /// exactly `horizon_s`. Both ends of the acceleration plateau cost a
        /// jerk ramp of a_max / j_max, so a window shorter than two of those
        /// never reaches a_max at all and the jerk box is what caps the move:
        /// a rest-to-rest hop under jerk alone covers j T^3 / 32.
        double accelCoastBrake(double vf, double v_max, double a_max, double j_max, double horizon_s)
        {
            if (!(horizon_s > 0.0) || !(a_max > 0.0))
            {
                return 0.0;
            }
            const double ramp = hasJerkBox(j_max) ? a_max / j_max : 0.0;
            const double usable = horizon_s - 2.0 * ramp;
            if (!(usable > 0.0))
            {
                // Too short to reach a_max. The plan still has to end at rest:
                // coast the spare time, then stop; from rest that stop is the
                // pure jerk hop j T^3 / 32.
                if (vf > 0.0)
                {
                    const double left = std::max(0.0, horizon_s - stopTime(vf, a_max, j_max));
                    return vf * left + stopDistance(vf, a_max, j_max);
                }
                const double reach = a_max * horizon_s * horizon_s / 4.0;
                return (ramp > 0.0) ? std::min(reach, j_max * horizon_s * horizon_s * horizon_s / 32.0) : reach;
            }
            const double v_cap = (v_max > 0.0 && std::isfinite(v_max)) ? v_max : kInfSpeed;
            const double v_peak = std::clamp(0.5 * (a_max * usable + vf), vf, v_cap);
            const double t_acc = (v_peak - vf) / a_max;
            const double d_acc = (v_peak * v_peak - vf * vf) / (2.0 * a_max);
            const double t_brake = stopTime(v_peak, a_max, j_max);
            const double d_brake = stopDistance(v_peak, a_max, j_max);
            const double t_coast = std::max(0.0, horizon_s - t_acc - t_brake);
            return d_acc + v_peak * t_coast + d_brake;
        }

        /// Displacement of braking as hard as the boxes allow for exactly
        /// `horizon_s`, from (v, a = 0). Never past the full stop.
        ///
        /// This is what the setpoint has to aim at when the stop does not fit
        /// in the horizon. Aiming at the full stop point instead asks for a
        /// position the window cannot deliver, so the QP coasts to reach it,
        /// the speed does not fall, and the point runs away again next cycle.
        double brakeWithin(double v, double a_max, double j_max, double horizon_s)
        {
            const double s = (v >= 0.0) ? 1.0 : -1.0;
            const double mag = std::abs(v);
            const double full = std::abs(stopDistance(mag, a_max, j_max));
            if (!(horizon_s > 0.0) || !(a_max > 0.0) || mag <= 0.0)
            {
                return 0.0;
            }
            if (!hasJerkBox(j_max))
            {
                const double t = std::min(horizon_s, mag / a_max);
                return s * std::min(full, mag * t - 0.5 * a_max * t * t);
            }
            const double t_ramp = a_max / j_max;
            if (horizon_s <= t_ramp)
            {
                const double t = horizon_s;
                return s * std::min(full, mag * t - j_max * t * t * t / 6.0);
            }
            const double v1 = mag - 0.5 * j_max * t_ramp * t_ramp;
            const double d1 = mag * t_ramp - j_max * t_ramp * t_ramp * t_ramp / 6.0;
            const double t2 = std::min(horizon_s - t_ramp, std::max(0.0, v1 / a_max));
            const double d2 = v1 * t2 - 0.5 * a_max * t2 * t2;
            return s * std::min(full, d1 + d2);
        }

        /// Farthest rest displacement in direction `dir` (±1).
        ///
        /// Every candidate below is one plan the axis can actually fly, so the
        /// largest of them is a point the horizon reaches and stops at. What
        /// makes them jerk-aware is `stopTime` / `stopDistance`: braking from v
        /// costs v/A + A/J, not v/A, and that extra ramp is worth v A / (2J) of
        /// travel. Ignoring it is what used to put the setpoint where the
        /// horizon could not stop, leaving the QP to trade tracking against its
        /// terminal cost and overshoot.
        double restReachToward(double v, double v_max, double a_max, double j_max, double horizon_s, double dir)
        {
            if (!(a_max > 0.0) || !(horizon_s > 0.0))
            {
                return 0.0;
            }
            const double s = (dir >= 0.0) ? 1.0 : -1.0;
            // Callers pass an already-clamped v (restReachableInterval).
            const double vf = v * s;
            const double t_stop = stopTime(vf, a_max, j_max);
            const double d_stop = stopDistance(vf, a_max, j_max);

            if (t_stop > horizon_s)
            {
                return s * brakeWithin(vf, a_max, j_max, horizon_s);
            }
            const double left = horizon_s - t_stop;
            if (vf < 0.0)
            {
                // Reverse first, then start over from rest.
                return s * (d_stop + accelCoastBrake(0.0, v_max, a_max, j_max, left));
            }
            // Coast then brake, or brake then hop, or one accelerate-coast-brake.
            const double coast_then_brake = vf * left + d_stop;
            const double brake_then_hop = d_stop + accelCoastBrake(0.0, v_max, a_max, j_max, left);
            const double one_pass = accelCoastBrake(vf, v_max, a_max, j_max, horizon_s);
            return s * std::max(std::max(coast_then_brake, brake_then_hop), one_pass);
        }

    }  // namespace

    double restStopTime(double v, double a_max, double j_max) { return stopTime(v, a_max, j_max); }

    double restStopDistance(double v, double a_max, double j_max) { return stopDistance(v, a_max, j_max); }

    RestReachInterval restReachableInterval(double v, double v_max, double a_max, double j_max, double horizon_s)
    {
        RestReachInterval out;
        if (!(a_max > 0.0) || !(horizon_s > 0.0))
        {
            out.can_stop = std::abs(v) < kEpsilon;
            return out;
        }
        v = clampAbs(v, v_max);
        out.hi = restReachToward(v, v_max, a_max, j_max, horizon_s, 1.0);
        out.lo = restReachToward(v, v_max, a_max, j_max, horizon_s, -1.0);
        if (out.lo > out.hi)
        {
            std::swap(out.lo, out.hi);
        }
        out.can_stop = stopTime(v, a_max, j_max) <= horizon_s + kEpsilon;
        return out;
    }

    JointPosition regulateSetpoint(const JointPosition& q, const JointPosition& v, const JointPosition& goal,
                                   const robot_model::JointLimit& limit, double horizon_s)
    {
        JointPosition out = q;
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            const auto reach = restReachableInterval(v[j], limit.velocity_max[j], limit.acceleration_max[j],
                                                     limit.jerk_max[j], horizon_s);
            const double to_goal = goal[j] - q[j];
            const double delta = std::clamp(to_goal, reach.lo, reach.hi);
            double q_s = q[j] + delta;
            // Every stage of the window sits on this one setpoint, so anything
            // ahead of q asks the QP for speed, not for a stop. Hold q instead
            // whenever the window has nothing better to ask for: when the axis
            // cannot stop inside the horizon at all, and when the rest set has
            // receded past the goal so sat(to_goal, lo, hi) moves away from it.
            if (!reach.can_stop || std::abs(q_s - goal[j]) > std::abs(to_goal) + kEpsilon)
            {
                q_s = q[j];
            }
            q_s = std::clamp(q_s, limit.position_min[j], limit.position_max[j]);
            out[j] = q_s;
        }
        return out;
    }

}  // namespace microi_mpc::reference
