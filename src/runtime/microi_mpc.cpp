#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

#include "microi_mpc/constants.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"

namespace microi_mpc
{

    namespace
    {

        double regulateHorizonSeconds(const MicroiMPCConfig& config) noexcept
        {
            return config.control_period * static_cast<double>(std::max(1, config.mpc.horizon));
        }

        /// A Regulate setpoint has to be checked here, or the position rows
        /// would keep the command legal while the cost pulls at a goal it can
        /// never reach. The shared box helper reports the offending axis.

        double maxAbsDiff(const JointPosition& a, const JointPosition& b)
        {
            double worst = 0.0;
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                worst = std::max(worst, std::abs(a[j] - b[j]));
            }
            return worst;
        }

        /// Both nullspace mechanisms share the same "preferred position" box
        /// check; the message carries which knob owns it.
        Result<void> validatePreferredPosition(const JointPosition& preferred, const robot_model::JointLimit& limit,
                                               const char* knob)
        {
            for (size_t joint = 0; joint < constants::kNumArmAxes; ++joint)
            {
                const double value = preferred[joint];
                if (!std::isfinite(value) || value < limit.position_min[joint] || value > limit.position_max[joint])
                {
                    return Result<void>::failure(
                        ErrorCode::kInvalidArgument,
                        std::string(knob) + " preferred position is outside the position box at joint " +
                            std::to_string(joint + 1));
                }
            }
            return Result<void>::success();
        }
    }  // namespace

    MicroiMPC::MicroiMPC() : estimator_(constants::kDefaultControlPeriodSeconds) {}

    MicroiMPC::~MicroiMPC() = default;

    Result<void> MicroiMPC::loadRobotModel(const std::string& urdf_file) { return model_.loadFromUrdf(urdf_file); }

    Result<void> MicroiMPC::configure(const MicroiMPCConfig& config)
    {
        if (config.cbf.enabled && config.cbf.max_rows <= 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "CbfConfig::enabled requires max_rows > 0 (got " +
                                                                          std::to_string(config.cbf.max_rows) + ")");
        }
        if (config.nullspace_cost.enabled && !config.cbf.enabled)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                          "nullspace_cost requires CbfConfig::enabled");
        }
        if (config.nullspace_cost.enabled &&
            (!(config.nullspace_cost.gain > 0.0) || !std::isfinite(config.nullspace_cost.gain)))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "nullspace_cost.gain must be positive when enabled");
        }
        if (config.nullspace_cost.enabled &&
            (!(config.nullspace_cost.tangent_step_rad > 0.0) || !std::isfinite(config.nullspace_cost.tangent_step_rad)))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "nullspace_cost.tangent_step_rad must be positive when enabled");
        }
        if (config.nullspace_cost.enabled &&
            (!(config.nullspace_cost.yield_band_rad > 0.0) || !std::isfinite(config.nullspace_cost.yield_band_rad)))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "nullspace_cost.yield_band_rad must be positive when enabled");
        }
        if (config.nullspace_cost.enabled)
        {
            if (auto checked = validatePreferredPosition(config.nullspace_cost.preferred_position_rad,
                                                         model_.jointLimit(), "nullspace_cost"); !checked)
            {
                return checked;
            }
        }

        // One clock for the whole chain: the estimator's differences, the
        // limiter's boxes and the QP plant must all live on the same period.
        // control_period wins; 0 defers to MpcConfig::dt. Normalizing here
        // removes the per-call fallback that used to let the three drift apart.
        const double dt = (config.control_period > 0.0) ? config.control_period : config.mpc.dt;
        if (!(dt > 0.0) || !std::isfinite(dt))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "configure() needs a positive control period (control_period or mpc.dt)");
        }

        config_ = config;
        config_.control_period = dt;
        config_.mpc.dt = dt;
        estimator_ = estimation::StateEstimator(dt);
        safety_ = std::make_unique<safety::SafetyLimiter>(model_.jointLimit(), dt);
        mpc_.reset();
        rebuildMpc();
        cbf_builder_ = cbf::CbfConstraintBuilder(config.cbf, model_.jointLimit());
        cbf_rows_.clear();
        cbf_rows_.reserve(static_cast<size_t>(std::max(0, config.cbf.max_rows)));
        min_barrier_h_ = std::numeric_limits<double>::infinity();
        goal_status_ = Result<void>::success();
        last_active_cbf_rows_ = 0;

        if (has_goal_)
        {
            return installRegulateReference();
        }
        return Result<void>::success();
    }

    Result<void> MicroiMPC::loadScene(const std::string& scene_dir, const collision::SceneLoaderOptions& options)
    {
        auto scene = collision::SceneLoader::load(scene_dir, 0u, options);
        if (!scene)
        {
            return Result<void>::failure(scene.code, std::move(scene.message));
        }
        query_ = std::make_unique<collision::CollisionQuery>();
        auto initialized = query_->initialize(std::move(scene.value), config_.collision);
        if (!initialized)
        {
            return initialized;
        }
        const auto& dynamic_ids = query_->scene().dynamic_device_ids;
        dynamic_mailbox_ = dynamic_ids.empty() ? nullptr
                                               : std::make_unique<collision::DynamicObstacleMailbox>(
                                                     std::vector<std::string>(dynamic_ids.begin(), dynamic_ids.end()));

        scene_dir_ = scene_dir;
        return Result<void>::success();
    }

    collision::DynamicFrameRejectReason MicroiMPC::submitDynamicObstacleFrame(
        const collision::DynamicObstacleFrame& frame)
    {
        if (dynamic_mailbox_ == nullptr)
        {
            return collision::DynamicFrameRejectReason::UnknownOrMissingDevice;
        }
        return dynamic_mailbox_->submit(frame);
    }

    Result<void> MicroiMPC::addDynamicBox(const std::string& id, const Eigen::Vector3d& side, const mora::SE3& tf)
    {
        if (query_ == nullptr)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady, "addDynamicBox needs loadScene()");
        }
        auto added = query_->addDynamicBox(id, side, tf);
        if (!added)
        {
            return added;
        }
        if (dynamic_mailbox_ == nullptr)
        {
            dynamic_mailbox_ = std::make_unique<collision::DynamicObstacleMailbox>(
                std::vector<std::string>(query_->scene().dynamic_device_ids.begin(),
                                         query_->scene().dynamic_device_ids.end()));
        }
        else if (!dynamic_mailbox_->registerObstacle(id))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "dynamic obstacle id already registered: " + id);
        }
        return Result<void>::success();
    }

    Result<void> MicroiMPC::addDynamicSphere(const std::string& id, double radius, const mora::SE3& tf)
    {
        if (query_ == nullptr)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady, "addDynamicSphere needs loadScene()");
        }
        auto added = query_->addDynamicSphere(id, radius, tf);
        if (!added)
        {
            return added;
        }
        if (dynamic_mailbox_ == nullptr)
        {
            dynamic_mailbox_ = std::make_unique<collision::DynamicObstacleMailbox>(
                std::vector<std::string>(query_->scene().dynamic_device_ids.begin(),
                                         query_->scene().dynamic_device_ids.end()));
        }
        else if (!dynamic_mailbox_->registerObstacle(id))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "dynamic obstacle id already registered: " + id);
        }
        return Result<void>::success();
    }

    collision::DynamicObstacleDiagnostics MicroiMPC::dynamicObstacleDiagnostics() const
    {
        return dynamic_mailbox_ != nullptr ? dynamic_mailbox_->diagnostics() : collision::DynamicObstacleDiagnostics{};
    }

    bool MicroiMPC::hasScene() const noexcept { return query_ != nullptr && query_->initialized(); }

    const collision::Scene* MicroiMPC::scene() const noexcept { return hasScene() ? &query_->scene() : nullptr; }

    void MicroiMPC::reset(const JointPosition& initial_command_rad)
    {
        estimator_.reset(initial_command_rad);
        min_barrier_h_ = std::numeric_limits<double>::infinity();
        opposing_rows_ = false;
        goal_status_ = Result<void>::success();
        last_active_cbf_rows_ = 0;
        if (query_ != nullptr)
        {
            query_->resetHysteresis();
        }
        if (has_goal_)
        {
            goal_status_ = installRegulateReference();
        }
    }

    Result<void> MicroiMPC::setGoal(const JointPosition& goal_rad)
    {
        if (!isConfigured())
        {
            goal_ = goal_rad;
            has_goal_ = true;
            return Result<void>::success();
        }

        const JointPosition previous_goal = goal_;
        const bool had_goal = has_goal_;

        goal_ = goal_rad;
        has_goal_ = true;
        if (auto installed = installRegulateReference(); !installed)
        {
            goal_ = previous_goal;
            has_goal_ = had_goal;
            return installed;
        }
        goal_status_ = Result<void>::success();
        return Result<void>::success();
    }

    void MicroiMPC::rebuildMpc()
    {
        mpc_ = std::make_unique<mpc::PositionMpc>(config_.mpc, model_.jointLimit(), config_.cbf,
                                                  config_.nullspace_cost);
    }

    Result<void> MicroiMPC::installRegulateReference()
    {
        // No timed reference. The index stays at 0 because there is no time
        // axis to walk; filling the whole horizon (not one frame) is required
        // because PositionMpc holds q0 on a missing frame. With SGR on, the
        // window tracks a rest-reachable clip of the goal; with it off, the
        // raw setGoal().
        if (robot_model::firstOutsideAxis(model_.jointLimit(), goal_) >= 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         robot_model::positionBoxMessage("Regulate goal is outside the position box",
                                                                         model_.jointLimit(), goal_));
        }

        JointPosition q_s = goal_;
        if (config_.sgr.enabled)
        {
            // Rest point the horizon can stop at: the true goal when that is
            // rest-reachable, otherwise the farthest rest point toward it.
            q_s = reference::regulateSetpoint(estimator_.commandPosition(), estimator_.commandVelocity(), goal_,
                                              model_.jointLimit(), regulateHorizonSeconds(config_));
        }
        const auto frames = static_cast<size_t>(std::max(1, config_.mpc.horizon));
        reference_.setSetpoint(q_s, frames);
        return Result<void>::success();
    }

    void MicroiMPC::pushServoObservation(const JointPosition& servo_rad, uint32_t time_stamp_ms)
    {
        estimator_.pushServoObservation(servo_rad, time_stamp_ms);
    }

    Result<void> MicroiMPC::collectCbfRows()
    {
        cbf_rows_.clear();
        min_barrier_h_ = std::numeric_limits<double>::infinity();
        if (!config_.cbf.enabled)
        {
            return Result<void>::success();
        }

        if (query_ == nullptr || !query_->initialized())
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady,
                                         "CBF is enabled; call loadScene() before computeStep()");
        }

        const JointPosition q_model = model_.commandToModel(estimator_.commandPosition());
        if (auto n = query_->queryCbfRows(q_model, cbf_rows_); !n)
        {
            return Result<void>::failure(n.code, std::move(n.message));
        }
        for (const auto& row : cbf_rows_)
        {
            if (row.active)
            {
                min_barrier_h_ = std::min(min_barrier_h_, row.h);
            }
        }
        auto kept = cbf_builder_.finalize(estimator_, cbf_rows_);
        if (!kept)
        {
            return Result<void>::failure(kept.code, std::move(kept.message));
        }
        cbf_rows_.resize(static_cast<size_t>(std::max(0, kept.value)));
        opposing_rows_ = cbf::hasOpposingActiveRows(cbf_rows_);
        // Aggregation comes after the opposing-rows stall signal: folding
        // opposing pairs into one row would hide them (cbf_row.h).
        if (config_.cbf.soft_min_temperature_m > 0.0)
        {
            cbf_rows_ = cbf::CbfConstraintBuilder::aggregateSoftMin(cbf_rows_, config_.cbf.soft_min_temperature_m);
        }
        return Result<void>::success();
    }

    Result<double> MicroiMPC::barrierAt(const JointPosition& command_rad)
    {
        auto clearance = barrierClearanceAt(command_rad);
        if (!clearance)
        {
            return Result<double>::failure(clearance.code, std::move(clearance.message));
        }
        return Result<double>::success(clearance.value.h);
    }

    Result<BarrierClearance> MicroiMPC::barrierClearanceAt(const JointPosition& command_rad)
    {
        if (!config_.cbf.enabled)
        {
            return Result<BarrierClearance>::success({});
        }
        if (query_ == nullptr || !query_->initialized())
        {
            return Result<BarrierClearance>::failure(ErrorCode::kSessionNotReady,
                                                     "barrierClearanceAt() needs loadScene()");
        }
        barrier_scratch_.clear();
        const JointPosition q_model = model_.commandToModel(command_rad);
        if (auto n = query_->query(q_model, barrier_scratch_); !n)
        {
            return Result<BarrierClearance>::failure(n.code, std::move(n.message));
        }
        BarrierClearance out;
        for (const auto& row : barrier_scratch_)
        {
            if (row.h < out.h)
            {
                out.h = row.h;
                out.closest_pair = row.pair_key;
            }
            const double signed_distance = row.h + query_->config().deductedSafeDistanceM(row.is_self_collision);
            out.signed_distance_m = std::min(out.signed_distance_m, signed_distance);
        }
        return Result<BarrierClearance>::success(out);
    }

    Result<ControlStepResult> MicroiMPC::computeStep()
    {
        if (!isConfigured())
        {
            return Result<ControlStepResult>::failure(ErrorCode::kSessionNotReady,
                                                      "call configure() before computeStep()");
        }
        if (!has_goal_)
        {
            return Result<ControlStepResult>::failure(ErrorCode::kSessionNotReady,
                                                      "Regulate requires setGoal() before computeStep()");
        }
        if (!goal_status_)
        {
            return Result<ControlStepResult>::failure(goal_status_.code, goal_status_.message);
        }
        // Dynamic obstacles: apply the newest frame at the top of the
        // window, then let the query see the moved devices. Hysteresis resets
        // because the pairs themselves may have changed.
        if (dynamic_mailbox_ != nullptr)
        {
            collision::DynamicObstacleFrame frame;
            if (dynamic_mailbox_->drain(&frame))
            {
                if (auto applied = query_->applyDynamicFrame(frame); !applied)
                {
                    return Result<ControlStepResult>::failure(applied.code, std::move(applied.message));
                }
                query_->resetHysteresis();
            }
        }

        if (auto rows = collectCbfRows(); !rows)
        {
            return Result<ControlStepResult>::failure(rows.code, std::move(rows.message));
        }
        if (auto aimed = installRegulateReference(); !aimed)
        {
            return Result<ControlStepResult>::failure(aimed.code, std::move(aimed.message));
        }

        auto mpc_out = mpc_->compute(estimator_, reference_, 0, cbf_rows_);
        if (!mpc_out)
        {
            return Result<ControlStepResult>::failure(mpc_out.code, std::move(mpc_out.message));
        }

        auto safe_cmd = safety_->clampCommand(estimator_, mpc_out.value.next_command_rad);
        if (!safety_->isSanityValid(safe_cmd))
        {
            return Result<ControlStepResult>::failure(ErrorCode::kLimitViolation, "command sanity check failed");
        }

        // Commit the end state of the cubic the QP just solved, not a backward
        // difference of the sampled positions. The two are not the same -- a
        // difference lags the true derivative by half a window -- and feeding
        // the lagged one back means the next solve plans from a state its own
        // plan never passes through, so an acceleration the QP is ramping never
        // accumulates. If the limiter had to move the command, its position is
        // no longer on that cubic and only the difference chain is honest.
        const double dt = config_.control_period;
        if (maxAbsDiff(safe_cmd, mpc_out.value.next_command_rad) < 1e-12)
        {
            JointPosition v_end{};
            JointPosition a_end{};
            const auto& v0 = estimator_.commandVelocity();
            const auto& a0 = estimator_.commandAcceleration();
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                const double w = mpc_out.value.next_jerk_rad_s3[j];
                v_end[j] = v0[j] + a0[j] * dt + 0.5 * w * dt * dt;
                a_end[j] = a0[j] + w * dt;
            }
            estimator_.setCommandState(safe_cmd, v_end, a_end);
        }
        else
        {
            estimator_.pushCommand(safe_cmd);
        }
        last_active_cbf_rows_ = mpc_out.value.active_cbf_rows;

        ControlStepResult out;
        out.command_rad = safe_cmd;
        out.jerk_rad_s3 = mpc_out.value.next_jerk_rad_s3;
        out.solver_success = mpc_out.value.solver_success;
        out.solve_time_ms = mpc_out.value.solve_time_ms;
        out.max_slack = mpc_out.value.max_slack;
        out.min_predicted_h = mpc_out.value.min_predicted_h;
        out.min_barrier_h = min_barrier_h_;
        out.active_cbf_rows = mpc_out.value.active_cbf_rows;
        out.solver_iterations = mpc_out.value.solver_iterations;
        out.solver_converged = mpc_out.value.solver_converged;
        out.solver_status = mpc_out.value.solver_status;
        out.solver_primal_residual = mpc_out.value.solver_primal_residual;
        out.max_w_tilde = mpc_out.value.max_w_tilde;
        out.max_w0_tilde = mpc_out.value.max_w0_tilde;
        out.n_w_outside = mpc_out.value.n_w_outside;
        out.opposing_rows = opposing_rows_;
        out.tangent_cost_norm_rad = mpc_out.value.tangent_cost_norm_rad;
        return Result<ControlStepResult>::success(out);
    }

}  // namespace microi_mpc
