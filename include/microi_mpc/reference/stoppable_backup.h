/*
 * microi_mpc - Stoppable backup (0.3.0 Track safety contract)
 *
 * Track may aim at a moving nominal instead of a rest point, so the safety
 * question changes: "does a stopping plan still exist from the state this
 * window commits to?" StoppableBackup answers it with a deterministic brake
 * rollout, not with the per-axis rest-reachable interval alone -- the latter
 * ignores collisions and the current acceleration.
 *
 * The stop point is analytic: ramp the current acceleration out at j_max,
 * then run the jerk-limited stop from the resulting velocity. The rollout
 * itself comes from MIR (reference::mirPlanStates) so it follows the same
 * "synthesized trajectories go through MIR" rule as every other reference,
 * and is then validated on the samples the caller would actually execute:
 * finite, inside all four boxes, ends at rest, inside the duration cap.
 * A valid plan is an inner approximation of the fallback set, not a proof
 * that no other stop exists.
 */

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// One brake rollout sampled on the backup dt grid, ending at rest.
    struct BackupPlan
    {
        std::vector<NominalState> samples;
        double duration_s = 0.0;
        /// True only when every sample passed validation.
        bool valid = false;
        /// Peak utilization of each box over the rollout (1.0 = at the box).
        double max_velocity_ratio = 0.0;
        double max_acceleration_ratio = 0.0;
        double max_jerk_ratio = 0.0;
        /// Why the rollout was rejected; empty when valid.
        std::string message;
    };

    /// Deterministic brake generator / validator. Not RT-allocation-free:
    /// mirPlanStates allocates and solves, so callers either accept that on
    /// the window path (MIR plans in microseconds) or run it on a slow
    /// thread with a latest-only handoff. Either way, only a plan that passes
    /// validate() may be reported as a usable fallback.
    class StoppableBackup
    {
       public:
        struct Config
        {
            /// Sample period of the rollout [s]; normally the wire period.
            double dt = constants::kAgilebotSamplePeriodSeconds;
            /// A rollout longer than this is not a usable fallback.
            double max_duration_s = 3.0;
            /// MIR speed scale in (0, 1]. The backup is the safety case, so
            /// it uses the full box by default.
            double speed_scale = 1.0;
            /// Relative slack on the start-state velocity / acceleration box.
            /// The QP stops at its solver tolerance, so a committed endpoint
            /// can sit a few eps outside a box; that is a numerical artifact,
            /// not a state outside the fallback domain. Beyond this the plan
            /// is rejected, since the verifier would be extrapolating.
            double start_box_tolerance = 1e-3;
            /// |v| and |a| tolerance on the final sample [rad/s, rad/s^2].
            double rest_tolerance = 1e-9;
        };

        StoppableBackup() = default;
        explicit StoppableBackup(Config config) : config_(config) {}

        /// Build a brake rollout from (position, velocity, acceleration).
        /// Never throws: an unplannable or out-of-box stop comes back with
        /// `valid == false` and a message, which the caller treats as "no
        /// verified backup" rather than as an error.
        [[nodiscard]] BackupPlan plan(const JointPosition& position, const JointPosition& velocity,
                                      const JointPosition& acceleration, const robot_model::JointLimit& limit) const;

        /// Validate an existing rollout against the boxes and the "ends at
        /// rest" contract, using this instance's dt and duration cap.
        [[nodiscard]] BackupPlan validate(const std::vector<NominalState>& samples,
                                          const robot_model::JointLimit& limit) const;

        [[nodiscard]] const Config& config() const noexcept { return config_; }

       private:
        Config config_{};
    };

}  // namespace microi_mpc::reference
