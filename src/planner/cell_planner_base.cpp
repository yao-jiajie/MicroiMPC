#include "microi_mpc/planner/cell_planner_base.h"

#include <algorithm>
#include <limits>
#include <utility>

namespace microi_mpc::planner
{

    CellPlannerBase::CellPlannerBase() : goal_(defaultC12aLoadGoal()), has_goal_(true) {}

    Result<void> CellPlannerBase::loadScene(const std::string& scene_dir, const collision::SceneLoaderOptions& options)
    {
        auto scene = collision::SceneLoader::load(scene_dir, 0u, options);
        if (!scene)
        {
            return Result<void>::failure(scene.code, std::move(scene.message));
        }
        collision::CollisionQuery::Config qcfg;
        qcfg.activation_distance_m = activationDistanceM();
        qcfg.max_rows = queryMaxRows();
        qcfg.safe_distance_m = clearanceSafeDistanceM();
        qcfg.include_self_collision = true;
        return query_.initialize(std::move(scene.value), qcfg);
    }

    Result<void> CellPlannerBase::setGoal(const JointPosition& goal_rad)
    {
        if (robot_model::firstOutsideAxis(model_.jointLimit(), goal_rad) >= 0)
        {
            return Result<void>::failure(
                ErrorCode::kInvalidArgument,
                robot_model::positionBoxMessage("goal is outside the position box", model_.jointLimit(), goal_rad));
        }
        if (query_.initialized())
        {
            auto d = clearance(goal_rad);
            if (!d)
            {
                return Result<void>::failure(d.code, std::move(d.message));
            }
            if (d.value < poseClearanceM())
            {
                return Result<void>::failure(ErrorCode::kInfeasible, clearanceMessage("goal is in collision", d.value));
            }
        }
        goal_ = goal_rad;
        has_goal_ = true;
        return Result<void>::success();
    }

    Result<double> CellPlannerBase::clearance(const JointPosition& q_rad)
    {
        if (!query_.initialized())
        {
            return Result<double>::failure(ErrorCode::kSessionNotReady, "call loadScene() before clearance()");
        }
        return clearanceModel(model_.commandToModel(q_rad));
    }

    Result<double> CellPlannerBase::clearanceModel(const JointPosition& q_model)
    {
        query_.resetHysteresis();
        std::vector<collision::ContactRow> rows;
        auto n = query_.query(q_model, rows);
        if (!n)
        {
            return Result<double>::failure(n.code, std::move(n.message));
        }
        if (rows.empty())
        {
            return Result<double>::success(activationDistanceM());
        }
        double best = std::numeric_limits<double>::infinity();
        for (const auto& row : rows)
        {
            best = std::min(best, row.h + query_.config().deductedSafeDistanceM(row.is_self_collision));
        }
        return Result<double>::success(best);
    }

    std::string CellPlannerBase::clearanceMessage(const char* what, double clearance_m) const
    {
        return std::string(what) + ": clearance " + std::to_string(clearance_m) + " m < required " +
               std::to_string(poseClearanceM()) + " m";
    }

}  // namespace microi_mpc::planner
