#include "microi_mpc/planner/rrt_planner.h"

#include <mora/planner/goal.h>
#include <mora/planner/plan_problem.h>
#include <mora/planner/solver/rrt/rrt.h>

#include <algorithm>
#include <cmath>
#include <thread>
#include <utility>

#include "microi_mpc/constants.h"
#include "microi_mpc/planner/workspace_planner.h"

namespace microi_mpc::planner
{

    namespace
    {
        unsigned resolveThreadCount(unsigned configured)
        {
            if (configured != 0)
            {
                return configured;
            }
            const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
            const unsigned max_threads = hw > 2 ? hw - 2 : 1u;
            return std::min(max_threads, 8u);
        }

        mora::PathSimplifyLevel toMoraSimplify(RrtSimplifyLevel level)
        {
            switch (level)
            {
                case RrtSimplifyLevel::kNone:
                    return mora::PathSimplifyLevel::kNone;
                case RrtSimplifyLevel::kNormal:
                    return mora::PathSimplifyLevel::kNormal;
                case RrtSimplifyLevel::kStrong:
                    return mora::PathSimplifyLevel::kStrong;
                case RrtSimplifyLevel::kSuper:
                    return mora::PathSimplifyLevel::kSuper;
            }
            return mora::PathSimplifyLevel::kStrong;
        }

        mora::MotionCheckOrder toMoraCheckOrder(RrtCheckOrder order)
        {
            switch (order)
            {
                case RrtCheckOrder::kHead:
                    return mora::MotionCheckOrder::kHead;
                case RrtCheckOrder::kMiddle:
                    return mora::MotionCheckOrder::kMiddle;
                case RrtCheckOrder::kTail:
                    return mora::MotionCheckOrder::kTail;
                case RrtCheckOrder::kHeadAsymptotic:
                    return mora::MotionCheckOrder::kHeadAsymptotic;
                case RrtCheckOrder::kTailAsymptotic:
                    return mora::MotionCheckOrder::kTailAsymptotic;
            }
            return mora::MotionCheckOrder::kHeadAsymptotic;
        }

        mora::MotionInterpType toMoraMoveType(RrtMoveType type)
        {
            switch (type)
            {
                case RrtMoveType::kLinearJoint:
                    return mora::MotionInterpType::kLinearJoint;
                case RrtMoveType::kRuckigJoint:
                    return mora::MotionInterpType::kRuckigJoint;
                case RrtMoveType::kLinearCartesian:
                    return mora::MotionInterpType::kLinearCartesian;
            }
            return mora::MotionInterpType::kLinearJoint;
        }

        mora::SolverLoggerLevel toMoraLoggerLevel(RrtLoggerLevel level)
        {
            return level == RrtLoggerLevel::kVerbose ? mora::SolverLoggerLevel::kVerbosity
                                                     : mora::SolverLoggerLevel::kBrief;
        }

        mora::JointArray toMoraArray(const JointPosition &q)
        {
            mora::JointArray out(constants::kNumArmAxes);
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                out(static_cast<Eigen::Index>(j)) = q[j];
            }
            return out;
        }

        JointPosition fromMoraArray(const mora::Vector &q)
        {
            JointPosition out{};
            for (size_t j = 0; j < constants::kNumArmAxes && j < static_cast<size_t>(q.size()); ++j)
            {
                out[j] = q(static_cast<Eigen::Index>(j));
            }
            return out;
        }
    }  // namespace

    RrtPlanner::RrtPlanner() : goal_(defaultC12aLoadGoal()), has_goal_(true) {}

    Result<void> RrtPlanner::configure(const RrtPlannerConfig &config)
    {
        if (!(config.expand_step_size_rad > 0.0) || !std::isfinite(config.expand_step_size_rad))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "expand_step_size_rad must be positive and finite (got " +
                                             std::to_string(config.expand_step_size_rad) + ")");
        }
        if (!(config.goal_threshold_rad > 0.0) || !std::isfinite(config.goal_threshold_rad))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "goal_threshold_rad must be positive and finite (got " +
                                             std::to_string(config.goal_threshold_rad) + ")");
        }
        if (config.goal_bias < 0.0 || config.goal_bias > 1.0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "goal_bias must be in [0, 1] (got " + std::to_string(config.goal_bias) + ")");
        }
        if (!(config.max_time_s > 0.0) || !std::isfinite(config.max_time_s))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "max_time_s must be positive and finite (got " +
                                             std::to_string(config.max_time_s) + ")");
        }
        if (config.max_iteration == 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "max_iteration must be >= 1 (got 0)");
        }
        if (!(config.safe_distance_m >= 0.0) || !std::isfinite(config.safe_distance_m))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "safe_distance_m must be >= 0 and finite (got " +
                                             std::to_string(config.safe_distance_m) + ")");
        }
        if (config.pose_clearance_m < 0.0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "pose_clearance_m must be >= 0 (got " +
                                             std::to_string(config.pose_clearance_m) + ")");
        }
        if (!(config.discrete_check_resolution_rad > 0.0))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "discrete_check_resolution_rad must be positive (got " +
                                             std::to_string(config.discrete_check_resolution_rad) + ")");
        }
        if (!(config.discrete_check_resolution_m > 0.0))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "discrete_check_resolution_m must be positive (got " +
                                             std::to_string(config.discrete_check_resolution_m) + ")");
        }
        if (!(config.discrete_check_time_s > 0.0))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "discrete_check_time_s must be positive (got " +
                                             std::to_string(config.discrete_check_time_s) + ")");
        }
        if (!(config.joint_step_size_limit > 0.0))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "joint_step_size_limit must be positive (got " +
                                             std::to_string(config.joint_step_size_limit) + ")");
        }
        if (config.batch_size == 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "batch_size must be >= 1 (got 0)");
        }
        if (!config.joint_weight.empty() && config.joint_weight.size() != constants::kNumArmAxes)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "joint_weight must be empty or have " +
                                             std::to_string(constants::kNumArmAxes) + " entries (got " +
                                             std::to_string(config.joint_weight.size()) + ")");
        }
        for (const double w : config.joint_weight)
        {
            if (!(w > 0.0) || !std::isfinite(w))
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "joint_weight entries must be positive and finite");
            }
        }
        if (config.connect_progress_angle < 0.0 || config.connect_progress_angle > 3.141592653589793)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "connect_progress_angle must be in [0, pi] rad (got " +
                                             std::to_string(config.connect_progress_angle) + ")");
        }
        if (config.reward_local_sampling_probability < 0.0 || config.reward_local_sampling_probability > 1.0)
        {
            return Result<void>::failure(
                ErrorCode::kInvalidArgument,
                "reward_local_sampling_probability must be in [0, 1] (got " +
                    std::to_string(config.reward_local_sampling_probability) + ")");
        }
        if (!(config.gaussian_sampling_radius_rate > 0.0))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "gaussian_sampling_radius_rate must be positive (got " +
                                             std::to_string(config.gaussian_sampling_radius_rate) + ")");
        }
        if (config.sample_stride == 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "sample_stride must be >= 1 (got 0)");
        }
        if (config.seed_mode == RrtSeedMode::kFixed && config.random_seed == 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "kFixed seed mode requires random_seed > 0");
        }
        config_ = config;
        return Result<void>::success();
    }

    Result<void> RrtPlanner::loadScene(const std::string &scene_dir, const collision::SceneLoaderOptions &options)
    {
        auto scene = collision::SceneLoader::load(scene_dir, 0u, options);
        if (!scene)
        {
            return Result<void>::failure(scene.code, std::move(scene.message));
        }
        collision::CollisionQuery::Config qcfg;
        qcfg.activation_distance_m = config_.activation_distance_m;
        qcfg.max_rows = config_.query_max_rows;
        qcfg.safe_distance_m = config_.safe_distance_m;
        qcfg.include_self_collision = true;
        return query_.initialize(std::move(scene.value), qcfg);
    }

    Result<void> RrtPlanner::setGoal(const JointPosition &goal_rad)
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

    Result<double> RrtPlanner::clearance(const JointPosition &q_rad)
    {
        if (!query_.initialized())
        {
            return Result<double>::failure(ErrorCode::kSessionNotReady, "call loadScene() before clearance()");
        }
        return clearanceModel(model_.commandToModel(q_rad));
    }

    Result<double> RrtPlanner::clearanceModel(const JointPosition &q_model)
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

    std::string RrtPlanner::clearanceMessage(const char *what, double clearance_m) const
    {
        return std::string(what) + ": clearance " + std::to_string(clearance_m) + " m < required " +
               std::to_string(config_.pose_clearance_m) + " m";
    }

    Result<RrtPlan> RrtPlanner::solveRrt(const JointPosition &start_rad)
    {
        auto problem_env = query_.scene().env->Clone();
        if (problem_env == nullptr)
        {
            return Result<RrtPlan>::failure(ErrorCode::kModelError, "PlanEnvironment::Clone failed");
        }

        auto problem = std::make_shared<mora::PlanProblem>();
        problem->env = problem_env;
        problem->start = toMoraArray(model_.commandToModel(start_rad));
        problem->goal = std::make_shared<mora::Goal>(toMoraArray(model_.commandToModel(goal_)));

        auto options = std::make_shared<mora::RRT::Options>();
        options->max_time = config_.max_time_s;
        options->max_iteration = config_.max_iteration;
        options->expand_step_size = config_.expand_step_size_rad;
        options->goal_threshold = config_.goal_threshold_rad;
        options->goal_bias = config_.goal_bias;
        options->batch_size = config_.batch_size;
        if (!config_.joint_weight.empty())
        {
            options->joint_weight = mora::Vector(constants::kNumArmAxes);
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                options->joint_weight(static_cast<Eigen::Index>(j)) = config_.joint_weight[j];
            }
        }
        options->lazy_validation = config_.lazy_validation;
        options->try_one_shot = config_.try_one_shot;
        options->sample_in_informed_set = config_.sample_in_informed_set;
        options->random_seed_type = config_.seed_mode == RrtSeedMode::kFixed
                                        ? mora::RandomSeedType::kFixLifeLong
                                        : mora::RandomSeedType::kNewSeed;
        options->random_seed = config_.random_seed;
        options->check_order = toMoraCheckOrder(config_.check_order);
        options->move_type = toMoraMoveType(config_.move_type);
        options->joint_step_size_limit = config_.joint_step_size_limit;
        options->simplify_path = toMoraSimplify(config_.simplify_level);
        options->number_of_multithreading = resolveThreadCount(config_.number_of_multithreading);
        options->discrete_check_resolution =
            mora::DiscreteStepSize(config_.discrete_check_resolution_rad, config_.discrete_check_resolution_m,
                                   config_.discrete_check_time_s);
        options->safe_distance = std::make_shared<mora::SafeDistance>(config_.safe_distance_m);
        options->post_check_trajectory = config_.post_check_trajectory;
        options->connect_progress_angle = config_.connect_progress_angle;
        options->reward_local_sampling_probability = config_.reward_local_sampling_probability;
        options->gaussian_sampling_radius_rate = config_.gaussian_sampling_radius_rate;
        options->maximum_allowable_node_cost = config_.maximum_allowable_node_cost;
        options->sanity_check_option = config_.sanity_check_option;
        options->sanity_check_problem = config_.sanity_check_problem;
        options->sanity_check_start = config_.sanity_check_start;
        options->sanity_check_goal = config_.sanity_check_goal;
        options->dump_detail_info = config_.dump_detail_info;
        options->serialize_dump = config_.serialize_dump;
        options->serialization_on_failure = config_.serialization_on_failure;
        options->logger_level = toMoraLoggerLevel(config_.logger_level);

        mora::RRT solver(problem);
        solver.SetOptions(options);
        auto base = solver.Solve();
        auto result = std::dynamic_pointer_cast<mora::RRTResult>(base);
        if (result == nullptr)
        {
            return Result<RrtPlan>::failure(ErrorCode::kSolverFailed, "RRT returned no result");
        }
        if (!result->success)
        {
            return Result<RrtPlan>::failure(
                ErrorCode::kSolverFailed,
                "RRT failed: " + (result->fail_reason.empty() ? std::string("unknown reason") : result->fail_reason));
        }
        if (result->solution.cols() < 2)
        {
            return Result<RrtPlan>::failure(ErrorCode::kSolverFailed,
                                            "RRT solution has " + std::to_string(result->solution.cols()) +
                                                " waypoint(s); expected at least 2");
        }

        RrtPlan out;
        out.solve_time_ms = result->total_solve_time;
        out.direct_connect = result->directly_connect;
        out.sampled_nodes = result->all_nodes.size();
        out.waypoints_rad.reserve(static_cast<size_t>(result->solution.cols()));
        JointPosition previous{};
        bool has_previous = false;
        for (Eigen::Index col = 0; col < result->solution.cols(); ++col)
        {
            const JointPosition q = model_.modelToCommand(fromMoraArray(result->solution.col(col)));
            if (robot_model::firstOutsideAxis(model_.jointLimit(), q) >= 0)
            {
                return Result<RrtPlan>::failure(
                    ErrorCode::kSolverFailed,
                    robot_model::positionBoxMessage("RRT waypoint is outside the position box", model_.jointLimit(), q));
            }
            out.waypoints_rad.push_back(q);
            if (has_previous)
            {
                double step_len = 0.0;
                for (size_t j = 0; j < constants::kNumArmAxes; ++j)
                {
                    const double d = q[j] - previous[j];
                    step_len += d * d;
                }
                out.path_length_rad += std::sqrt(step_len);
            }
            previous = q;
            has_previous = true;
        }

        double worst = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < out.waypoints_rad.size(); ++i)
        {
            if (i != 0 && i + 1 != out.waypoints_rad.size() && (i % config_.sample_stride) != 0)
            {
                continue;
            }
            auto d = clearance(out.waypoints_rad[i]);
            if (!d)
            {
                return Result<RrtPlan>::failure(d.code, std::move(d.message));
            }
            worst = std::min(worst, d.value);
        }
        out.min_clearance_m = worst;
        if (worst < 0.0)
        {
            return Result<RrtPlan>::failure(ErrorCode::kInfeasible,
                                            "RRT path penetrates: min clearance " + std::to_string(worst) + " m");
        }
        return Result<RrtPlan>::success(std::move(out));
    }

    Result<RrtPlan> RrtPlanner::plan(const JointPosition &start_rad)
    {
        if (!query_.initialized())
        {
            return Result<RrtPlan>::failure(ErrorCode::kSessionNotReady, "call loadScene() before plan()");
        }
        if (!has_goal_)
        {
            return Result<RrtPlan>::failure(ErrorCode::kSessionNotReady, "call setGoal() before plan()");
        }
        if (robot_model::firstOutsideAxis(model_.jointLimit(), start_rad) >= 0)
        {
            return Result<RrtPlan>::failure(
                ErrorCode::kInvalidArgument,
                robot_model::positionBoxMessage("start is outside the position box", model_.jointLimit(), start_rad));
        }

        auto d_start = clearance(start_rad);
        if (!d_start)
        {
            return Result<RrtPlan>::failure(d_start.code, std::move(d_start.message));
        }
        if (d_start.value < config_.pose_clearance_m)
        {
            return Result<RrtPlan>::failure(ErrorCode::kInfeasible, clearanceMessage("start is in collision", d_start.value));
        }
        auto d_goal = clearance(goal_);
        if (!d_goal)
        {
            return Result<RrtPlan>::failure(d_goal.code, std::move(d_goal.message));
        }
        if (d_goal.value < config_.pose_clearance_m)
        {
            return Result<RrtPlan>::failure(ErrorCode::kInfeasible, clearanceMessage("goal is in collision", d_goal.value));
        }

        return solveRrt(start_rad);
    }

}  // namespace microi_mpc::planner
