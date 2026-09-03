#include "microi_mpc/planner/workspace_planner.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "microi_mpc/reference/mir_p2p.h"

namespace microi_mpc::planner
{

    namespace
    {
        double clip(double v, double lo, double hi) { return std::min(hi, std::max(lo, v)); }
    }  // namespace

    WorkspacePlanner::WorkspacePlanner() : goal_(defaultC12aLoadGoal()), has_goal_(true) {}

    Result<void> WorkspacePlanner::configure(const WorkspacePlannerConfig &config)
    {
        if (!(config.dt > 0.0) || !std::isfinite(config.dt))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "dt must be positive and finite (got " + std::to_string(config.dt) + ")");
        }
        if (config.sample_stride == 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "sample_stride must be >= 1 (got 0)");
        }
        if (!(config.speed_scale_min > 0.0) || config.speed_scale_min > config.speed_scale_max ||
            config.speed_scale_max > 1.0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "speed_scale bounds must satisfy 0 < min <= max <= 1 (got min=" +
                                             std::to_string(config.speed_scale_min) +
                                             ", max=" + std::to_string(config.speed_scale_max) + ")");
        }
        config_ = config;
        return Result<void>::success();
    }

    Result<void> WorkspacePlanner::loadScene(const std::string &scene_dir, const collision::SceneLoaderOptions &options)
    {
        auto scene = collision::SceneLoader::load(scene_dir, 0u, options);
        if (!scene)
        {
            return Result<void>::failure(scene.code, std::move(scene.message));
        }
        collision::CollisionQuery::Config qcfg;
        qcfg.activation_distance_m = config_.activation_distance_m;
        qcfg.max_rows = config_.query_max_rows;
        qcfg.safe_distance_m = config_.min_clearance_m;
        qcfg.include_self_collision = true;
        return query_.initialize(std::move(scene.value), qcfg);
    }

    Result<void> WorkspacePlanner::setGoal(const JointPosition &goal_rad)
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
            if (d.value < config_.pose_clearance_m)
            {
                return Result<void>::failure(ErrorCode::kInfeasible, clearanceMessage("goal is in collision", d.value));
            }
        }
        goal_ = goal_rad;
        has_goal_ = true;
        return Result<void>::success();
    }

    Result<double> WorkspacePlanner::clearance(const JointPosition &q_rad)
    {
        if (!query_.initialized())
        {
            return Result<double>::failure(ErrorCode::kSessionNotReady, "call loadScene() before clearance()");
        }
        return clearanceModel(model_.commandToModel(q_rad));
    }

    Result<double> WorkspacePlanner::clearanceModel(const JointPosition &q_model)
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
            return Result<double>::success(config_.activation_distance_m);
        }
        double best = std::numeric_limits<double>::infinity();
        for (const auto &row : rows)
        {
            best = std::min(best, row.h + query_.config().deductedSafeDistanceM(row.is_self_collision));
        }
        return Result<double>::success(best);
    }

    std::string WorkspacePlanner::clearanceMessage(const char *what, double clearance_m) const
    {
        return std::string(what) + ": clearance " + std::to_string(clearance_m) + " m < required " +
               std::to_string(config_.pose_clearance_m) + " m";
    }

    Result<double> WorkspacePlanner::minClearanceAlong(const std::vector<JointPosition> &path)
    {
        if (path.empty())
        {
            return Result<double>::failure(ErrorCode::kInvalidArgument, "empty path");
        }
        double worst = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < path.size(); ++i)
        {
            if (i != 0 && i + 1 != path.size() && (i % config_.sample_stride) != 0)
            {
                continue;
            }
            auto d = clearance(path[i]);
            if (!d)
            {
                return d;
            }
            worst = std::min(worst, d.value);
        }
        return Result<double>::success(worst);
    }

    Result<WorkspacePlan> WorkspacePlanner::evaluateLine(const JointPosition &start_rad)
    {
        const std::vector<JointPosition> waypoints{start_rad, goal_};
        reference::MirPlanOptions probe;
        probe.dt = config_.dt;
        probe.speed_scale = config_.speed_scale_min;
        probe.hold_seconds = config_.hold_seconds;
        auto probed = reference::mirPlan(waypoints, model_.jointLimit(), probe);
        if (!probed)
        {
            return Result<WorkspacePlan>::failure(probed.code, std::move(probed.message));
        }
        auto d = minClearanceAlong(probed.value);
        if (!d)
        {
            return Result<WorkspacePlan>::failure(d.code, std::move(d.message));
        }

        const double span = std::max(1e-6, config_.speed_clearance_ref_m - config_.min_clearance_m);
        const double t = clip((d.value - config_.min_clearance_m) / span, 0.0, 1.0);
        const double scale = config_.speed_scale_min + t * (config_.speed_scale_max - config_.speed_scale_min);

        std::vector<JointPosition> reference = std::move(probed.value);
        if (std::abs(scale - config_.speed_scale_min) > 1e-3)
        {
            reference::MirPlanOptions timed = probe;
            timed.speed_scale = scale;
            auto retimed = reference::mirPlan(waypoints, model_.jointLimit(), timed);
            if (!retimed)
            {
                return Result<WorkspacePlan>::failure(retimed.code, std::move(retimed.message));
            }
            auto d2 = minClearanceAlong(retimed.value);
            if (!d2)
            {
                return Result<WorkspacePlan>::failure(d2.code, std::move(d2.message));
            }
            reference = std::move(retimed.value);
            d.value = d2.value;
        }

        WorkspacePlan out;
        out.reference_rad = std::move(reference);
        out.waypoints_rad = waypoints;
        out.min_clearance_m = d.value;
        out.speed_scale = scale;
        out.candidate_index = 0;
        return Result<WorkspacePlan>::success(std::move(out));
    }

    Result<WorkspacePlan> WorkspacePlanner::plan(const JointPosition &start_rad)
    {
        if (!query_.initialized())
        {
            return Result<WorkspacePlan>::failure(ErrorCode::kSessionNotReady, "call loadScene() before plan()");
        }
        if (!has_goal_)
        {
            return Result<WorkspacePlan>::failure(ErrorCode::kSessionNotReady, "call setGoal() before plan()");
        }
        if (robot_model::firstOutsideAxis(model_.jointLimit(), start_rad) >= 0)
        {
            return Result<WorkspacePlan>::failure(
                ErrorCode::kInvalidArgument,
                robot_model::positionBoxMessage("start is outside the position box", model_.jointLimit(), start_rad));
        }

        auto d_start = clearance(start_rad);
        if (!d_start)
        {
            return Result<WorkspacePlan>::failure(d_start.code, std::move(d_start.message));
        }
        if (d_start.value < config_.pose_clearance_m)
        {
            return Result<WorkspacePlan>::failure(ErrorCode::kInfeasible,
                                                  clearanceMessage("start is in collision", d_start.value));
        }
        auto d_goal = clearance(goal_);
        if (!d_goal)
        {
            return Result<WorkspacePlan>::failure(d_goal.code, std::move(d_goal.message));
        }
        if (d_goal.value < config_.pose_clearance_m)
        {
            return Result<WorkspacePlan>::failure(ErrorCode::kInfeasible,
                                                  clearanceMessage("goal is in collision", d_goal.value));
        }

        auto evaluated = evaluateLine(start_rad);
        if (!evaluated)
        {
            return evaluated;
        }
        if (evaluated.value.min_clearance_m < 0.0)
        {
            return Result<WorkspacePlan>::failure(ErrorCode::kInfeasible,
                                                  "start→goal line is in collision: min clearance " +
                                                      std::to_string(evaluated.value.min_clearance_m) + " m");
        }
        return evaluated;
    }

}  // namespace microi_mpc::planner
