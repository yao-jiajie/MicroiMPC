/*
 * microi_mpc - Shared scene / goal / clearance plumbing for the offline planners
 *
 * WorkspacePlanner and RrtPlanner differ in how they produce a path; the
 * loaded scene, the named goal, the clearance query and the input checks are
 * the same contract. Keeping them here means the two planners cannot drift
 * apart on safety-distance handling, error codes or message wording.
 */

#pragma once

#include <string>

#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"
#include "microi_mpc/types.h"

namespace microi_mpc::planner
{

    inline JointPosition defaultC12aPark() noexcept
    {
        JointPosition q{};
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            q[j] = robot_model::kDefaultC12aPark[j];
        }
        return q;
    }

    inline JointPosition defaultC12aLoadGoal() noexcept
    {
        JointPosition q{};
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            q[j] = robot_model::kDefaultC12aLoadGoal[j];
        }
        return q;
    }

    /// Scene / goal / clearance contract shared by the offline planners.
    ///
    /// Derived classes supply the config accessors below; scene loading,
    /// goal validation, clearance at a pose and the error wording live here.
    class CellPlannerBase
    {
       public:
        CellPlannerBase();
        virtual ~CellPlannerBase() = default;

        [[nodiscard]] Result<void> loadScene(const std::string& scene_dir,
                                             const collision::SceneLoaderOptions& options = {});

        [[nodiscard]] bool hasScene() const noexcept { return query_.initialized(); }

        /// Name the joint goal [rad]. Defaults to the C12A load pose.
        [[nodiscard]] Result<void> setGoal(const JointPosition& goal_rad);

        [[nodiscard]] bool hasGoal() const noexcept { return has_goal_; }
        [[nodiscard]] const JointPosition& goal() const noexcept { return goal_; }

        /// Signed distance at q [m]. No contact inside the activation band
        /// reports the band itself (a lower bound).
        [[nodiscard]] Result<double> clearance(const JointPosition& q_rad);

        [[nodiscard]] robot_model::RobotModelAdapter& model() noexcept { return model_; }
        [[nodiscard]] collision::CollisionQuery& query() noexcept { return query_; }

       protected:
        /// Start / goal clearance required by the derived config [m].
        [[nodiscard]] virtual double poseClearanceM() const noexcept = 0;
        /// Query activation band [m] and row cap.
        [[nodiscard]] virtual double activationDistanceM() const noexcept = 0;
        [[nodiscard]] virtual int queryMaxRows() const noexcept = 0;
        /// Air gap the loaded query deducts from contacts [m].
        [[nodiscard]] virtual double clearanceSafeDistanceM() const noexcept = 0;

        [[nodiscard]] std::string clearanceMessage(const char* what, double clearance_m) const;
        [[nodiscard]] Result<double> clearanceModel(const JointPosition& q_model);

        robot_model::RobotModelAdapter model_;
        collision::CollisionQuery query_;
        JointPosition goal_{};
        bool has_goal_ = false;
    };

}  // namespace microi_mpc::planner
