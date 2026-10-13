/*
 * microi_mpc - Offline waypoint-chain walk over the SCM fast layer
 *
 * The 0.2.0 hand-off: an RRT plan produces a joint-space waypoint chain and
 * this walk feeds it to Regulate one waypoint at a time (setGoal), stepping
 * computeStep() until the arm settles on the via, then moving on to the next.
 * Because every via is rest-reachable from the previous one, the fast layer
 * never sees a straight deep-penetration pair and does not stall at a local
 * minimum.
 *
 * This is caller-side orchestration, not part of the fast layer: the runtime
 * stays pure SGR and never sees the chain. The future planning thread
 * replaces this function's loop with the via mailbox (docs/threads.md).
 *
 * Not RT-safe: meant for offline evaluation and tests.
 */

#pragma once

#include <cstddef>
#include <functional>
#include <limits>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/types.h"

namespace microi_mpc::planner
{

    struct ViaWalkOptions
    {
        /// A via counts as reached once every axis is this close [rad].
        double settle_rad = constants::kGoalSettleRad;
        /// Control-period step cap per via. Reaching it aborts the walk.
        size_t max_steps_per_via = 4000;
        /// Extra control steps after reaching the final waypoint, allowing
        /// the command velocity and acceleration to settle.
        size_t settle_steps_after_goal = 16;
        /// Abort when a soft CBF constraint's relaxation exceeds this [m].
        double max_slack_m = constants::kBarrierHoldM;
        /// Also run barrierClearanceAt() every step and report the true signed
        /// clearance (a second MORA query; offline only).
        bool track_true_clearance = false;
    };

    /// One computeStep() outcome plus the walk's bookkeeping.
    struct ViaWalkProgress
    {
        size_t via_index = 0;
        size_t steps_in_via = 0;
        size_t total_steps = 0;
        JointPosition command_rad{};
        const ControlStepResult *step = nullptr;
        /// True when this step settled the via and the walk advanced.
        bool via_reached = false;
    };

    struct ViaWalkResult
    {
        /// computeStep() calls spent on each via.
        std::vector<size_t> steps_per_via;
        size_t total_steps = 0;
        /// Max |command - final via| over axes [rad] at the end.
        double final_goal_error_rad = 0.0;
        /// Smallest barrier h over the walk [m] (distance minus air gap).
        double min_barrier_h = std::numeric_limits<double>::infinity();
        /// Smallest true signed clearance [m] when track_true_clearance.
        double min_true_clearance_m = std::numeric_limits<double>::infinity();
        double max_slack_m = 0.0;
        int max_active_cbf_rows = 0;
        bool opposing_rows_seen = false;
        size_t failed_via_index = 0;
    };

    /// Walk `waypoints` through the configured fast layer.
    ///
    /// waypoints[0] should be the current command (it is settled trivially).
    /// The walk fails when computeStep fails, when a via is not reached
    /// within max_steps_per_via, or when slack crosses max_slack_m; the
    /// failed via is in ViaWalkResult::failed_via_index.
    [[nodiscard]] Result<ViaWalkResult> walkViaChain(MicroiMPC &mpc, const std::vector<JointPosition> &waypoints,
                                                     const ViaWalkOptions &options = {},
                                                     const std::function<void(const ViaWalkProgress &)> &on_step = {});

}  // namespace microi_mpc::planner
