#include "microi_mpc/planner/rrt_walk.h"

#include <algorithm>
#include <cmath>

namespace microi_mpc::planner
{

    namespace
    {
        double maxAbsDiff(const JointPosition &a, const JointPosition &b)
        {
            double worst = 0.0;
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                worst = std::max(worst, std::abs(a[j] - b[j]));
            }
            return worst;
        }
    }  // namespace

    Result<ViaWalkResult> walkViaChain(MicroiMPC &mpc, const std::vector<JointPosition> &waypoints,
                                       const ViaWalkOptions &options,
                                       const std::function<void(const ViaWalkProgress &)> &on_step)
    {
        if (waypoints.empty())
        {
            return Result<ViaWalkResult>::failure(ErrorCode::kInvalidArgument, "walkViaChain: empty waypoint chain");
        }
        if (!(options.settle_rad > 0.0) || !std::isfinite(options.settle_rad))
        {
            return Result<ViaWalkResult>::failure(ErrorCode::kInvalidArgument, "walkViaChain: settle_rad must be > 0");
        }
        if (options.max_steps_per_via == 0)
        {
            return Result<ViaWalkResult>::failure(ErrorCode::kInvalidArgument,
                                                  "walkViaChain: max_steps_per_via must be >= 1");
        }

        ViaWalkResult out;
        out.steps_per_via.reserve(waypoints.size());

        for (size_t via = 0; via < waypoints.size(); ++via)
        {
            if (auto aimed = mpc.setGoal(waypoints[via]); !aimed)
            {
                out.failed_via_index = via;
                return Result<ViaWalkResult>::failure(aimed.code, std::move(aimed.message));
            }

            size_t steps = 0;
            bool settled = false;
            while (steps < options.max_steps_per_via)
            {
                auto stepped = mpc.computeStep();
                if (!stepped)
                {
                    out.failed_via_index = via;
                    return Result<ViaWalkResult>::failure(stepped.code, std::move(stepped.message));
                }
                const auto &step = stepped.value;
                ++steps;
                ++out.total_steps;
                out.max_slack_m = std::max(out.max_slack_m, step.max_slack);
                out.max_active_cbf_rows = std::max(out.max_active_cbf_rows, step.active_cbf_rows);
                out.opposing_rows_seen = out.opposing_rows_seen || step.opposing_rows;
                if (std::isfinite(step.min_barrier_h))
                {
                    out.min_barrier_h = std::min(out.min_barrier_h, step.min_barrier_h);
                }
                if (options.track_true_clearance)
                {
                    auto clearance = mpc.barrierClearanceAt(step.command_rad);
                    if (clearance)
                    {
                        out.min_true_clearance_m = std::min(out.min_true_clearance_m, clearance.value.signed_distance_m);
                    }
                }

                ViaWalkProgress progress;
                progress.via_index = via;
                progress.steps_in_via = steps;
                progress.total_steps = out.total_steps;
                progress.command_rad = step.command_rad;
                progress.step = &step;

                if (step.max_slack > options.max_slack_m)
                {
                    out.failed_via_index = via;
                    return Result<ViaWalkResult>::failure(
                        ErrorCode::kInfeasible,
                        "QP bought the barrier at via " + std::to_string(via) + ": slack " +
                            std::to_string(step.max_slack) + " m > " + std::to_string(options.max_slack_m) + " m");
                }

                if (maxAbsDiff(step.command_rad, waypoints[via]) <= options.settle_rad)
                {
                    settled = true;
                    progress.via_reached = true;
                }
                if (on_step)
                {
                    on_step(progress);
                }
                if (settled)
                {
                    break;
                }
            }

            out.steps_per_via.push_back(steps);
            if (!settled)
            {
                out.failed_via_index = via;
                return Result<ViaWalkResult>::failure(
                    ErrorCode::kTimeout, "walkViaChain: via " + std::to_string(via) + " not reached within " +
                                             std::to_string(options.max_steps_per_via) + " steps");
            }
        }

        for (size_t k = 0; k < options.settle_steps_after_goal; ++k)
        {
            auto stepped = mpc.computeStep();
            if (!stepped)
            {
                out.failed_via_index = waypoints.size() - 1;
                return Result<ViaWalkResult>::failure(stepped.code, std::move(stepped.message));
            }
            const auto &step = stepped.value;
            ++out.total_steps;
            out.max_slack_m = std::max(out.max_slack_m, step.max_slack);
            out.max_active_cbf_rows = std::max(out.max_active_cbf_rows, step.active_cbf_rows);
            out.opposing_rows_seen = out.opposing_rows_seen || step.opposing_rows;
            if (std::isfinite(step.min_barrier_h))
            {
                out.min_barrier_h = std::min(out.min_barrier_h, step.min_barrier_h);
            }
            if (options.track_true_clearance)
            {
                auto clearance = mpc.barrierClearanceAt(step.command_rad);
                if (clearance)
                {
                    out.min_true_clearance_m = std::min(out.min_true_clearance_m, clearance.value.signed_distance_m);
                }
            }
            ViaWalkProgress progress;
            progress.via_index = waypoints.size() - 1;
            progress.steps_in_via = out.steps_per_via.back() + k + 1;
            progress.total_steps = out.total_steps;
            progress.command_rad = step.command_rad;
            progress.step = &step;
            if (on_step)
            {
                on_step(progress);
            }
        }

        out.final_goal_error_rad = maxAbsDiff(mpc.estimator().commandPosition(), waypoints.back());
        return Result<ViaWalkResult>::success(std::move(out));
    }

}  // namespace microi_mpc::planner
