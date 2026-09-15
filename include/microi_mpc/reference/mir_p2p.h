/*
 * microi_mpc - Jerk-limited reference via MicroiRuckig::plan
 *
 * The tracking layer needs a reference that is already kinematically feasible.
 * A curve that merely looks smooth is not enough: what the QP sees is finite
 * differences of the sampled reference, so any discontinuity in the reference's
 * acceleration turns into a jerk spike that grows as dt shrinks, and the safety
 * limiter then clips the command. MIR plans against vel / acc / jerk boxes, so
 * the sampled result is feasible by construction at any dt.
 *
 * All synthesized references go through mirPlan(), which builds a WaypointPath
 * and calls MicroiRuckig::plan(path). Positions always stay fixed. By default
 * every waypoint also keeps its q / v / a and intermediate waypoints are at
 * rest. MirPlanOptions::optimize_intermediate_states lets multi-point callers
 * ask MIR to optimize the interior velocity / acceleration for continuous,
 * time-optimal pass-through. The two endpoints always keep the states supplied
 * in MirPlanOptions.
 *
 * Not RT-safe: MIR allocates and solves. The batch sender and demos call it
 * off the control path.
 */

#pragma once

#include <cstddef>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// Sampling and start-state options for mirPlan().
    struct MirPlanOptions
    {
        /// Sampling period [s]; normally the control period.
        double dt = constants::kDefaultControlPeriodSeconds;

        /// Uniform time dilation in (0, 1]. Scaling by s multiplies the velocity,
        /// acceleration and jerk boxes by s, s^2 and s^3, which stretches time
        /// without changing the shape of the profile. See
        /// constants::kDefaultReferenceSpeedScale for why the default is below 1.
        double speed_scale = constants::kDefaultReferenceSpeedScale;

        /// Dwell on the last waypoint [s]. MIR 1.3 inserts a standing
        /// segment there and samples it on the same dt grid; without it a
        /// tracker only aims at the goal and the window can run out while
        /// the arm is still closing. Ignored when max_frames truncates the
        /// sample before the end of the profile.
        double hold_seconds = 0.5;

        /// Start of the profile [rad/s] and [rad/s^2]. Zero means rest, which
        /// is what a one-shot plan from a parked arm wants. A receding plan
        /// must pass the estimator's command derivatives, or each replan
        /// would look like a start-from-rest and the discrete jerk would spike.
        JointPosition start_velocity{};
        JointPosition start_acceleration{};

        /// End of the profile [rad/s] and [rad/s^2]. Zero means the arm comes
        /// to a full stop on the last waypoint, which is what a one-shot plan
        /// wants but is wrong for a window of a receding plan: the last
        /// waypoint is then a guide target one step ahead, far too close to brake
        /// into, so MIR answers with the head of a braking profile and the
        /// window crawls. A batch send must pass the state the coarse layer
        /// intends to be in at the guide target -- for the QP, its own step-1
        /// analytically integrated velocity and acceleration, which its state
        /// and jerk rows already proved reachable from
        /// (start_velocity, start_acceleration) in one period.
        JointPosition goal_velocity{};
        JointPosition goal_acceleration{};

        /// Keep at most this many samples, counted from t = 0. 0 means the
        /// whole profile (plus hold).
        std::size_t max_frames = 0;

        /// Lower bound on each point-to-point duration [s]; <= 0 disables.
        /// MIR slows the profile down instead of widening the boxes, and the
        /// boundary states stay exact, so a short hop spans the whole window
        /// rather than arriving early and leaving repeated samples behind.
        /// Ruckig rejects this together with intermediate positions, so use
        /// it only on two-waypoint plans.
        double minimum_duration_s = 0.0;

        /// Let MIR optimize velocity and acceleration at interior waypoints.
        /// Positions and both endpoint states remain fixed. False preserves
        /// rest-at-via behavior; useful multi-point paths normally enable it.
        bool optimize_intermediate_states = false;
    };

    /// One sampled frame with the state MIR itself planned.
    ///
    /// The wire carries velocity and acceleration next to every position, and
    /// re-differentiating positions to fill them loses exactly the boundary
    /// state the next window has to start from. Callers that need a state, not
    /// just a path, take these.
    struct MirFrame
    {
        double time_s = 0.0;
        JointPosition position{};      // [rad]
        JointPosition velocity{};      // [rad/s]
        JointPosition acceleration{};  // [rad/s^2]
        JointPosition jerk{};          // [rad/s^3]
    };

    /// Plan a jerk-limited trajectory through waypoints_rad via MIR::plan,
    /// insert a standing segment for options.hold_seconds, and sample on a
    /// single global dt grid (SamplingMode::Continuous).
    ///
    /// Only the first constants::kNumArmAxes entries of each waypoint are used.
    /// Fails on fewer than two waypoints, a non-positive dt, a speed_scale
    /// outside (0, 1], a negative hold, or a non-finite / non-positive limit;
    /// MIR planning failures come back as kSolverFailed rather than an
    /// exception.
    [[nodiscard]] Result<std::vector<JointPosition>> mirPlan(const std::vector<JointPosition>& waypoints_rad,
                                                             const robot_model::JointLimit& limit,
                                                             const MirPlanOptions& options = {});

    /// Same plan and sampling as mirPlan(), keeping MIR's own velocity,
    /// acceleration and jerk per frame. Frame 0 is the start state, so a
    /// caller streaming the profile has already sent it.
    [[nodiscard]] Result<std::vector<MirFrame>> mirPlanStates(const std::vector<JointPosition>& waypoints_rad,
                                                              const robot_model::JointLimit& limit,
                                                              const MirPlanOptions& options = {});

}  // namespace microi_mpc::reference
