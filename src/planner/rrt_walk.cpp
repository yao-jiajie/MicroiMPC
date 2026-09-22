#include "microi_mpc/planner/rrt_walk.h"

#include <algorithm>
#include <cmath>

namespace microi_mpc::planner
{

    namespace
    {
        /// Fold one control step into the walk's running diagnostics.
        void accumulateStep(ViaWalkResult &out, MicroiMPC &mpc, const ControlStepResult &step,
                            const ViaWalkOptions &options)
        {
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
        }

        ViaWalkProgress makeProgress(const ControlStepResult &step, size_t via, size_t steps_in_via, size_t total_steps)
        {
            ViaWalkProgress progress;
            progress.via_index = via;
            progress.steps_in_via = steps_in_via;
            progress.total_steps = total_steps;
            progress.command_rad = step.command_rad;
            progress.step = &step;
            return progress;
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
                accumulateStep(out, mpc, step, options);

                ViaWalkProgress progress = makeProgress(step, via, steps, out.total_steps);

                if (step.max_slack > options.max_slack_m)
                {
                    out.failed_via_index = via;
                    return Result<ViaWalkResult>::failure(
                        ErrorCode::kInfeasible, "QP bought the barrier at via " + std::to_string(via) + ": slack " +
                                                    std::to_string(step.max_slack) + " m > " +
                                                    std::to_string(options.max_slack_m) + " m");
                }

                if (jointMaxAbsDiff(step.command_rad, waypoints[via]) <= options.settle_rad)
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
            accumulateStep(out, mpc, step, options);
            ViaWalkProgress progress =
                makeProgress(step, waypoints.size() - 1, out.steps_per_via.back() + k + 1, out.total_steps);
            if (on_step)
            {
                on_step(progress);
            }
        }

        out.final_goal_error_rad = jointMaxAbsDiff(mpc.estimator().commandPosition(), waypoints.back());
        return Result<ViaWalkResult>::success(std::move(out));
    }

}  // namespace microi_mpc::planner
