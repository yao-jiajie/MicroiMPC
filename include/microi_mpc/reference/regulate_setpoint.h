/*
 * microi_mpc - Rest-reachable setpoint for Regulate
 *
 * Regulate has no timed reference. Putting the raw goal in every stage cost
 * is point stabilization over 64 ms, which is shorter than the brake time
 * v/a, so the QP accelerates the whole way and the command overshoots.
 *
 * The usable form aims the window at a rest point the horizon can actually
 * stop at (Limon's artificial equilibrium, computed outside the QP) and
 * asks the terminal cost for (v_N, a_N) → 0. Jerk stays a hard box.
 */

#pragma once

#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// Signed displacements [lo, hi] from the origin that a jerk-limited axis
    /// can occupy at rest within `horizon_s`, starting at velocity `v` (and at
    /// zero acceleration), with |v| ≤ v_max, |a| ≤ a_max and |j| ≤ j_max.
    ///
    /// Jerk is not optional here. Over a short horizon it is the binding limit
    /// by a wide margin -- at 64 ms on C12A joint 0 the double integrator says
    /// 6.1 mrad rest to rest while the jerk box allows 0.49 mrad -- and a
    /// setpoint placed on the optimistic bound is one the QP cannot stop at, so
    /// it trades tracking against the terminal cost and overshoots instead.
    ///
    /// If the state cannot stop in time, both ends collapse to how far it gets
    /// while braking as hard as the boxes allow for the whole horizon, and
    /// `can_stop` is false.
    struct RestReachInterval
    {
        double lo = 0.0;
        double hi = 0.0;
        bool can_stop = true;
    };

    [[nodiscard]] RestReachInterval restReachableInterval(double v, double v_max, double a_max, double j_max,
                                                          double horizon_s);

    /// Time-optimal stop time from velocity `v` at zero acceleration [s],
    /// against |a| <= a_max and |j| <= j_max. Zero when there is nothing to
    /// stop; `v / a_max` when jerk is unavailable.
    [[nodiscard]] double restStopTime(double v, double a_max, double j_max);

    /// Signed displacement covered by that stop [rad], same sign as `v`.
    [[nodiscard]] double restStopDistance(double v, double a_max, double j_max);

    /// Per-axis projection of `goal` onto the rest-reachable set of `(q, v)`
    /// in `horizon_s`. Axes past the model dof are copied from `q`.
    ///
    /// When the goal is inside the set the result is the goal (the guide target
    /// locks). When it is not, the result is the farthest rest point toward
    /// it — unless that point is farther from the goal than `q` (velocity
    /// points the other way and the rest interval lies entirely on that
    /// side). Then the guide target stays at `q` so the window is a stop, not a
    /// receding lead. The same hold applies when the axis cannot stop inside
    /// the horizon: aiming at the braking coast would ask the QP for speed,
    /// not for the stop the window is meant to provide.
    [[nodiscard]] JointPosition regulateSetpoint(const JointPosition& q, const JointPosition& v,
                                                 const JointPosition& goal, const robot_model::JointLimit& limit,
                                                 double horizon_s);

}  // namespace microi_mpc::reference
