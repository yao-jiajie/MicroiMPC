/*
 * microi_mpc - Offline workspace planner (fixed goal, variable start)
 *
 * Not RT-safe: MIR and CollisionQuery allocate. Call off the control path,
 * then walk the sampled path with Regulate.
 */

#pragma once

#include <cstddef>
#include <limits>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/planner/cell_planner_base.h"
#include "microi_mpc/types.h"

namespace microi_mpc::planner
{

    struct WorkspacePlannerConfig
    {
        double dt = constants::kDefaultControlPeriodSeconds;
        /// Accept a reference when every checked sample is at least this far
        /// from the obstacles [m]. Below it we still accept a non-negative
        /// path; a penetrating path is a failure, not an itinerary.
        double min_clearance_m = 0.005;
        /// Start and goal must themselves be this far out [m]. 0 means
        /// non-penetrating.
        double pose_clearance_m = 0.0;
        /// How far the planner looks [m]. Wider than the tracking activation
        /// band so a shallow penetration is visible before the 150 mm CBF window.
        double activation_distance_m = 0.30;
        int query_max_rows = 12;
        /// Check every Nth MIR sample (plus endpoints).
        size_t sample_stride = 4;
        double speed_scale_min = 0.10;
        double speed_scale_max = 0.25;
        /// Clearance [m] at which speed_scale_max is used. Below
        /// min_clearance_m the scale sits on the minimum.
        double speed_clearance_ref_m = 0.08;
        double hold_seconds = 0.3;
    };

    struct WorkspacePlan
    {
        std::vector<JointPosition> reference_rad;
        std::vector<JointPosition> waypoints_rad;
        /// Model dof the plan was computed for (JointLimit::dof).
        std::size_t dof = 0;
        double min_clearance_m = -std::numeric_limits<double>::infinity();
        double speed_scale = 0.0;
        size_t candidate_index = 0;
    };

    /// Offline geometric planner for the C12A cell.
    ///
    /// Goal defaults to the load pose. Start is supplied per plan() and must
    /// be collision-free. The only seed is the joint-space line start→goal.
    /// The line is time-parameterized by MIR; speed_scale follows the path's
    /// minimum clearance. A penetrating line is a failure.
    class WorkspacePlanner : public CellPlannerBase
    {
       public:
        [[nodiscard]] Result<void> configure(const WorkspacePlannerConfig& config);

        /// Plan from a collision-free start [rad] to the named goal.
        [[nodiscard]] Result<WorkspacePlan> plan(const JointPosition& start_rad);

       protected:
        [[nodiscard]] double poseClearanceM() const noexcept override { return config_.pose_clearance_m; }
        [[nodiscard]] double activationDistanceM() const noexcept override { return config_.activation_distance_m; }
        [[nodiscard]] int queryMaxRows() const noexcept override { return config_.query_max_rows; }
        [[nodiscard]] double clearanceSafeDistanceM() const noexcept override { return config_.min_clearance_m; }

       private:
        [[nodiscard]] Result<double> minClearanceAlong(const std::vector<JointPosition>& path);
        [[nodiscard]] Result<WorkspacePlan> evaluateLine(const JointPosition& start_rad);

        WorkspacePlannerConfig config_{};
    };

}  // namespace microi_mpc::planner
