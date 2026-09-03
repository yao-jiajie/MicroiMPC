/*
 * microi_mpc - Offline workspace planner (fixed goal, variable start)
 *
 * Not RT-safe: MIR and CollisionQuery allocate. Call off the control path,
 * then walk the sampled path with Regulate.
 */

#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"
#include "microi_mpc/types.h"

namespace microi_mpc::planner
{

    inline JointPosition defaultC12aPark() noexcept
    {
        JointPosition q{};
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            q[j] = constants::kDefaultC12aPark[j];
        }
        return q;
    }

    inline JointPosition defaultC12aLoadGoal() noexcept
    {
        JointPosition q{};
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            q[j] = constants::kDefaultC12aLoadGoal[j];
        }
        return q;
    }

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
    class WorkspacePlanner
    {
       public:
        WorkspacePlanner();

        [[nodiscard]] Result<void> configure(const WorkspacePlannerConfig& config);

        [[nodiscard]] Result<void> loadScene(const std::string& scene_dir,
                                             const collision::SceneLoaderOptions& options = {});

        [[nodiscard]] bool hasScene() const noexcept { return query_.initialized(); }

        /// Name the joint goal [rad]. Defaults to the C12A load pose.
        [[nodiscard]] Result<void> setGoal(const JointPosition& goal_rad);

        [[nodiscard]] bool hasGoal() const noexcept { return has_goal_; }
        [[nodiscard]] const JointPosition& goal() const noexcept { return goal_; }

        /// Plan from a collision-free start [rad] to the named goal.
        [[nodiscard]] Result<WorkspacePlan> plan(const JointPosition& start_rad);

        /// Signed distance at q [m]. No contact inside the activation band
        /// reports the band itself (a lower bound).
        [[nodiscard]] Result<double> clearance(const JointPosition& q_rad);

        [[nodiscard]] robot_model::RobotModelAdapter& model() noexcept { return model_; }
        [[nodiscard]] collision::CollisionQuery& query() noexcept { return query_; }

       private:
        [[nodiscard]] std::string clearanceMessage(const char* what, double clearance_m) const;
        [[nodiscard]] Result<double> clearanceModel(const JointPosition& q_model);
        [[nodiscard]] Result<double> minClearanceAlong(const std::vector<JointPosition>& path);
        [[nodiscard]] Result<WorkspacePlan> evaluateLine(const JointPosition& start_rad);

        WorkspacePlannerConfig config_{};
        robot_model::RobotModelAdapter model_;
        collision::CollisionQuery query_;
        JointPosition goal_{};
        bool has_goal_ = false;
    };

}  // namespace microi_mpc::planner
