#include <algorithm>
#include <cmath>
#include <utility>

#include "microi_mpc/constants.h"
#include "microi_mpc/logger.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"

namespace microi_mpc
{

    const char* referencePolicyToString(ReferencePolicy policy) noexcept
    {
        switch (policy)
        {
            case ReferencePolicy::kRegulate:
                return "regulate";
            case ReferencePolicy::kTrack:
                return "track";
        }
        return "unknown";
    }

    const char* executionStateToString(ExecutionState state) noexcept
    {
        switch (state)
        {
            case ExecutionState::kFollowing:
                return "following";
            case ExecutionState::kDeviating:
                return "deviating";
            case ExecutionState::kFallbackBraking:
                return "fallback_braking";
            case ExecutionState::kHeld:
                return "held";
        }
        return "unknown";
    }

    const char* controlModeToString(ControlMode mode) noexcept
    {
        switch (mode)
        {
            case ControlMode::kRegulate:
                return "regulate";
            case ControlMode::kTrack:
                return "track";
            case ControlMode::kFallback:
                return "fallback";
        }
        return "unknown";
    }

    ControlMode controlModeFromPolicy(ReferencePolicy policy, ExecutionState state) noexcept
    {
        if (policy == ReferencePolicy::kTrack)
        {
            return (state == ExecutionState::kFallbackBraking || state == ExecutionState::kHeld)
                       ? ControlMode::kFallback
                       : ControlMode::kTrack;
        }
        return ControlMode::kRegulate;
    }

    ControlMode MicroiMPC::controlMode() const noexcept
    {
        return controlModeFromPolicy(reference_policy_, execution_state_);
    }

    RuntimeStatus MicroiMPC::runtimeStatus() const noexcept
    {
        RuntimeStatus status;
        status.reference_policy = reference_policy_;
        status.execution_state = execution_state_;
        status.backup_valid = last_backup_valid_;
        status.reference_age_s = last_reference_age_s_;
        status.reference_deviation_rad = last_reference_deviation_rad_;
        status.max_slack = last_max_slack_;
        status.reference_sequence = last_reference_sequence_;
        return status;
    }

    namespace
    {

        /// The shared "preferred position" box check for the nullspace knobs;
        /// the message carries which knob owns it.
        Result<void> validatePreferredPosition(const JointPosition& preferred, const robot_model::JointLimit& limit,
                                               const char* knob)
        {
            for (size_t joint = 0; joint < limit.dof; ++joint)
            {
                const double value = preferred[joint];
                if (!std::isfinite(value) || value < limit.position_min[joint] || value > limit.position_max[joint])
                {
                    return Result<void>::failure(ErrorCode::kInvalidArgument,
                                                 std::string(knob) +
                                                     " preferred position is outside the position box at joint " +
                                                     std::to_string(joint + 1));
                }
            }
            return Result<void>::success();
        }

        /// End state of the constant-jerk window the QP just solved. JBT does
        /// not validate the stream's velocity / acceleration, and differencing
        /// sent positions would lag the true state, so the next window must
        /// continue from exactly this analytic state.
        void cubicEndState(const JointPosition& v0, const JointPosition& a0, const JointPosition& jerk, double dt,
                           JointPosition& v_end, JointPosition& a_end)
        {
            // Full fixed-size loop: unused padding stays zero, a unified
            // dual-arm model has all 12 entries active.
            for (size_t j = 0; j < v0.size(); ++j)
            {
                v_end[j] = v0[j] + a0[j] * dt + 0.5 * jerk[j] * dt * dt;
                a_end[j] = a0[j] + jerk[j] * dt;
            }
        }
    }  // namespace

    MicroiMPC::MicroiMPC() : estimator_(constants::kDefaultControlPeriodSeconds) {}

    MicroiMPC::~MicroiMPC() = default;

    Result<void> MicroiMPC::loadRobotModel(const std::string& urdf_file) { return model_.loadFromUrdf(urdf_file); }

    Result<void> MicroiMPC::loadDualArmModel(const std::string& urdf_file_a, const std::string& urdf_file_b)
    {
        return model_.loadDualFromUrdf(urdf_file_a, urdf_file_b);
    }

    Result<void> MicroiMPC::configure(const MicroiMPCConfig& requested)
    {
        // Reference-strategy resolution: MicroiMPCConfig::reference_policy is
        // authoritative, but a legacy config that selects Track through
        // track.enabled or mpc.reference_mode is still honored (either switch
        // resolves to Track) so 0.3.0 callers keep working. The resolved
        // policy is written back into both legacy fields, so a contradictory
        // combination cannot reach the QP or the Track input.
        MicroiMPCConfig config = requested;
        const bool legacy_track = config.track.enabled || config.mpc.reference_mode == mpc::ReferenceMode::kTrack;
        if (config.reference_policy != ReferencePolicy::kTrack && legacy_track)
        {
            MIM_LOG_WARN(
                "MicroiMPC: TrackConfig::enabled / MpcConfig::reference_mode are deprecated; set "
                "MicroiMPCConfig::reference_policy = ReferencePolicy::kTrack");
            config.reference_policy = ReferencePolicy::kTrack;
        }
        const bool track_enabled = config.reference_policy == ReferencePolicy::kTrack;
        config.track.enabled = track_enabled;
        config.mpc.reference_mode = track_enabled ? mpc::ReferenceMode::kTrack : mpc::ReferenceMode::kRegulate;

        if (config.cbf.enabled && config.cbf.max_rows <= 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "CbfConfig::enabled requires max_rows > 0 (got " +
                                                                          std::to_string(config.cbf.max_rows) + ")");
        }
        if (config.nullspace_cost.enabled && !config.cbf.enabled)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "nullspace_cost requires CbfConfig::enabled");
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
                                                         model_.jointLimit(), "nullspace_cost");
                !checked)
            {
                return checked;
            }
        }
        if (config.track.enabled)
        {
            if (!(config.track.deviation_budget_rad > 0.0) || !std::isfinite(config.track.deviation_budget_rad))
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "TrackConfig::deviation_budget_rad must be positive");
            }
            if (!(config.track.stale_after_s >= 0.0) || !std::isfinite(config.track.stale_after_s))
            {
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    "TrackConfig::stale_after_s must be non-negative (0 disables the stale stop)");
            }
            if (!(config.track.backup_max_duration_s > 0.0) || !std::isfinite(config.track.backup_max_duration_s))
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "TrackConfig::backup_max_duration_s must be positive");
            }
            if (config.track.backup_collision_stride < 0)
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "TrackConfig::backup_collision_stride must be non-negative");
            }
            if (!(config.track.backup_dt >= 0.0) || !std::isfinite(config.track.backup_dt))
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "TrackConfig::backup_dt must be non-negative");
            }
            if (config.track.verify_backup && config.track.backup_collision_stride > 0 && !config.cbf.enabled)
            {
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    "Track backup collision checking needs CbfConfig::enabled (barrierAt is infinite otherwise)");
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

        // Moving-reference input and the brake rollout contract. One clock for
        // both: the backup samples at the same period the QP fills.
        if (config_.track.enabled)
        {
            track_mailbox_ = std::make_unique<reference::NominalReferenceMailbox>(model_.jointLimit());
            reference::StoppableBackup::Config backup_config;
            backup_config.dt = (config_.track.backup_dt > 0.0) ? config_.track.backup_dt : dt;
            backup_config.max_duration_s = config_.track.backup_max_duration_s;
            backup_ = reference::StoppableBackup(backup_config);
        }
        else
        {
            track_mailbox_.reset();
        }
        reference_policy_ = ReferencePolicy::kRegulate;
        execution_state_ = ExecutionState::kHeld;
        has_track_reference_ = false;
        track_index_ = 0;
        fallback_index_ = 0;
        track_sequence_ = 0;
        track_source_time_s_ = 0.0;
        track_rejoin_rejections_ = 0;
        has_hold_anchor_ = false;
        track_landing_ = false;
        last_backup_valid_ = true;
        last_reference_age_s_ = 0.0;
        last_reference_deviation_rad_ = 0.0;
        last_max_slack_ = 0.0;
        last_reference_sequence_ = 0;

        if (has_goal_)
        {
            if (auto installed = installRegulateReference(); !installed)
            {
                return installed;
            }
            execution_state_ = atRestAtSetpoint() ? ExecutionState::kHeld : ExecutionState::kFollowing;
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
        return ensureDynamicMailbox(id);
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
        return ensureDynamicMailbox(id);
    }

    Result<void> MicroiMPC::ensureDynamicMailbox(const std::string& id)
    {
        if (dynamic_mailbox_ == nullptr)
        {
            const auto& ids = query_->scene().dynamic_device_ids;
            dynamic_mailbox_ =
                std::make_unique<collision::DynamicObstacleMailbox>(std::vector<std::string>(ids.begin(), ids.end()));
            return Result<void>::success();
        }
        if (!dynamic_mailbox_->registerObstacle(id))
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
        reference_policy_ = ReferencePolicy::kRegulate;
        execution_state_ = ExecutionState::kHeld;
        has_track_reference_ = false;
        track_index_ = 0;
        fallback_index_ = 0;
        track_sequence_ = 0;
        track_source_time_s_ = 0.0;
        has_hold_anchor_ = false;
        track_landing_ = false;
        last_backup_valid_ = true;
        last_reference_age_s_ = 0.0;
        last_reference_deviation_rad_ = 0.0;
        last_max_slack_ = 0.0;
        last_reference_sequence_ = 0;
        if (query_ != nullptr)
        {
            query_->resetHysteresis();
        }
        if (has_goal_)
        {
            goal_status_ = installRegulateReference();
            if (goal_status_)
            {
                execution_state_ = atRestAtSetpoint() ? ExecutionState::kHeld : ExecutionState::kFollowing;
            }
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
        // A named rest goal takes over from a moving reference; the next
        // accepted submitTrackReference() switches the policy back to Track.
        reference_policy_ = ReferencePolicy::kRegulate;
        execution_state_ = atRestAtSetpoint() ? ExecutionState::kHeld : ExecutionState::kFollowing;
        has_track_reference_ = false;
        track_index_ = 0;
        fallback_index_ = 0;
        has_hold_anchor_ = false;
        track_landing_ = false;
        goal_status_ = Result<void>::success();
        return Result<void>::success();
    }

    void MicroiMPC::rebuildMpc()
    {
        mpc_ =
            std::make_unique<mpc::PositionMpc>(config_.mpc, model_.jointLimit(), config_.cbf, config_.nullspace_cost);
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
        installRestSetpointReference(q_s);
        return Result<void>::success();
    }

    void MicroiMPC::installRestSetpointReference(const JointPosition& q_s)
    {
        regulate_setpoint_ = q_s;
        const auto frames = static_cast<size_t>(std::max(1, config_.mpc.horizon));
        if (config_.mpc.reference_mode == mpc::ReferenceMode::kTrack)
        {
            // A rest target in Track configuration: the same rest-reachable
            // setpoint, expressed as a state sequence with zero derivatives so
            // the QP sees one reference type only.
            std::vector<reference::NominalState> states(frames);
            for (size_t i = 0; i < frames; ++i)
            {
                states[i].position = q_s;
                states[i].time_s = static_cast<double>(i) * config_.control_period;
            }
            reference_.setStateReference(std::move(states));
        }
        else
        {
            reference_.setSetpoint(q_s, frames);
        }
    }

    void MicroiMPC::installHoldReference()
    {
        if (!has_hold_anchor_)
        {
            hold_anchor_ = estimator_.commandPosition();
            has_hold_anchor_ = true;
        }
        // Re-project the fixed anchor onto the rest-reachable set every
        // window, exactly like Regulate: an anchor the horizon cannot stop at
        // would let the QP coast past it.
        JointPosition q_s = hold_anchor_;
        if (config_.sgr.enabled)
        {
            q_s = reference::regulateSetpoint(estimator_.commandPosition(), estimator_.commandVelocity(), hold_anchor_,
                                              model_.jointLimit(), regulateHorizonSeconds(config_));
        }
        installRestSetpointReference(q_s);
    }

    reference::BackupPlan MicroiMPC::planBackup(const JointPosition& position, const JointPosition& velocity,
                                                const JointPosition& acceleration)
    {
        auto plan = backup_.plan(position, velocity, acceleration, model_.jointLimit());
        if (!plan.valid || config_.track.backup_collision_stride <= 0 || !config_.cbf.enabled || query_ == nullptr)
        {
            return plan;
        }
        const auto stride = static_cast<size_t>(config_.track.backup_collision_stride);
        for (size_t i = 0; i < plan.samples.size(); i += stride)
        {
            auto h = barrierAt(plan.samples[i].position);
            if (!h)
            {
                plan.valid = false;
                plan.message = "backup collision check failed: " + h.message;
                return plan;
            }
            if (h.value < 0.0)
            {
                plan.valid = false;
                plan.message = "backup rollout penetrates the air gap at sample " + std::to_string(i);
                return plan;
            }
        }
        return plan;
    }

    void MicroiMPC::enterFallbackBraking()
    {
        track_landing_ = false;
        const auto plan =
            planBackup(estimator_.commandPosition(), estimator_.commandVelocity(), estimator_.commandAcceleration());
        execution_state_ = plan.valid ? ExecutionState::kFallbackBraking : ExecutionState::kHeld;
        if (plan.valid)
        {
            // The QP reads a full horizon of knots, so a brake profile shorter
            // than that is padded with its own end state. The emergency hold
            // aims at the profile's endpoint, not at wherever the command
            // happens to be when the profile runs out: anchoring mid-braking
            // would make the arm reverse afterwards.
            std::vector<reference::NominalState> samples = plan.samples;
            hold_anchor_ = samples.back().position;
            has_hold_anchor_ = true;
            const auto padding = 2 * static_cast<size_t>(std::max(1, config_.mpc.horizon));
            const reference::NominalState end_state = samples.back();
            const double end_time = samples.back().time_s;
            for (size_t i = 0; i < padding; ++i)
            {
                reference::NominalState held = end_state;
                held.time_s = end_time + static_cast<double>(i + 1) * config_.control_period;
                samples.push_back(held);
            }
            reference_.setStateReference(std::move(samples));
        }
        else
        {
            // No verified stop from here: hold the current command with the
            // rest machinery. This is the "lost the fallback basis" case and
            // is reported through backup_valid == false.
            has_hold_anchor_ = false;
            installHoldReference();
        }
        fallback_index_ = 0;
    }

    void MicroiMPC::installTrackReference(const std::shared_ptr<const reference::NominalWindow>& window)
    {
        std::shared_ptr<const std::vector<reference::NominalState>> samples(window, &window->samples);
        reference_.setStateReference(std::move(samples));
        reference_policy_ = ReferencePolicy::kTrack;
        // The window is installed, not yet accepted: this step's candidate and
        // backup checks decide between Following / Deviating and a fallback.
        execution_state_ = ExecutionState::kFollowing;
        has_track_reference_ = true;
        track_index_ = 0;
        track_sequence_ = window->sequence;
        track_source_time_s_ = window->source_time_s;
        has_hold_anchor_ = false;
        track_landing_ = false;
    }

    bool MicroiMPC::atRestAtSetpoint() const noexcept
    {
        // Diagnostics-only classification of a Regulate window; no control
        // decision reads it. The bands leave room for solver noise while
        // still separating "driving to the setpoint" from "sitting on it".
        constexpr double kPositionEpsRad = 1e-4;
        constexpr double kVelocityEpsRadPerSec = 1e-4;
        constexpr double kAccelerationEpsRadPerSec2 = 1e-3;
        if (jointMaxAbsDiff(estimator_.commandPosition(), regulate_setpoint_) > kPositionEpsRad)
        {
            return false;
        }
        if (jointMaxAbsValue(estimator_.commandVelocity()) > kVelocityEpsRadPerSec)
        {
            return false;
        }
        return jointMaxAbsValue(estimator_.commandAcceleration()) <= kAccelerationEpsRadPerSec2;
    }

    reference::ReferenceRejectReason MicroiMPC::submitTrackReference(reference::NominalWindow window)
    {
        if (!isConfigured() || track_mailbox_ == nullptr)
        {
            return reference::ReferenceRejectReason::TrackDisabled;
        }
        return track_mailbox_->submit(std::move(window));
    }

    reference::NominalReferenceDiagnostics MicroiMPC::trackReferenceDiagnostics() const
    {
        return track_mailbox_ != nullptr ? track_mailbox_->diagnostics() : reference::NominalReferenceDiagnostics{};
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

    Result<int> MicroiMPC::reanchorCbfRows(const mpc::MpcOutput& plan)
    {
        if (query_ == nullptr || !query_->initialized() || mpc_ == nullptr)
        {
            return Result<int>::success(0);
        }
        const auto& steps = mpc_->constrainedSteps();
        if (steps.empty())
        {
            return Result<int>::success(0);
        }
        int updated = 0;
        for (auto& row : cbf_rows_)
        {
            if (!row.active)
            {
                continue;
            }
            // Rebuild the per-step arrays from the q0 anchor first, so a knot
            // that is stride-skipped or has no matching pair keeps the base
            // linearization rather than a stale one from the previous pass.
            row.step_h.assign(steps.size(), row.h);
            row.step_grad.assign(steps.size(), row.grad);
            row.step_anchor.assign(steps.size(), JointPosition{});
            row.step_anchored.assign(steps.size(), 0);
            const int stride = std::max(1, config_.cbf.scp_stride);
            for (size_t s = 0; s < steps.size(); ++s)
            {
                // Like constrained_step_stride, only every `stride`-th step is
                // re-anchored; the last constrained step is always included
                // because that is where the q0 linearization drifts most.
                if (stride > 1 && (s % static_cast<size_t>(stride)) != 0 && s + 1 != steps.size())
                {
                    continue;
                }
                const size_t knot = static_cast<size_t>(steps[s]);
                if (knot == 0 || knot > plan.predicted_knots.size())
                {
                    continue;
                }
                const JointPosition& q_cmd = plan.predicted_knots[knot - 1];
                const JointPosition q_model = model_.commandToModel(q_cmd);
                auto found = query_->queryCbfRows(q_model, scp_scratch_);
                if (!found)
                {
                    return Result<int>::failure(found.code, std::move(found.message));
                }
                // Match the same contact across configurations: among the rows
                // on the same link with the same self-collision flag, take the
                // one whose clearance is closest to the q0 anchor's. Picking
                // the closest h instead would silently swap in a different,
                // looser pair and drop the original constraint. A knot whose
                // pair is not near the original keeps the base anchor.
                const cbf::CbfRow* best = nullptr;
                double best_delta = 0.0;
                for (const auto& candidate : scp_scratch_)
                {
                    if (!candidate.active || candidate.link_index != row.link_index ||
                        candidate.is_self_collision != row.is_self_collision)
                    {
                        continue;
                    }
                    const double delta = std::abs(candidate.h - row.h);
                    if (best == nullptr || delta < best_delta)
                    {
                        best = &candidate;
                        best_delta = delta;
                    }
                }
                if (best == nullptr || best_delta > 0.1)
                {
                    continue;
                }
                // Keep the same margin policy as the q0-anchored rows in
                // CbfConstraintBuilder::finalize (charge the stopping distance
                // from the *current* command velocity), so this pass changes
                // the geometry anchor and nothing else.
                double v_n = 0.0;
                const JointPosition v_cmd = estimator_.commandVelocity();
                const size_t dof = model_.jointLimit().dof;
                for (size_t j = 0; j < dof; ++j)
                {
                    v_n -= best->grad[j] * v_cmd[j];
                }
                const double grad_norm = std::sqrt(cbf::gradientNormSq(*best));
                row.step_h[s] = cbf_builder_.brakeAwareMargin(best->h, grad_norm, v_n);
                row.step_grad[s] = best->grad;
                row.step_anchor[s] = q_cmd;
                row.step_anchored[s] = 1;
                ++updated;
            }
        }
        return Result<int>::success(updated);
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

    Result<void> MicroiMPC::setExternalRobotJoints(std::size_t arm_index, const JointPosition& command_rad)
    {
        if (query_ == nullptr || !query_->initialized())
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady, "setExternalRobotJoints() needs loadScene()");
        }
        return query_->setExternalRobotJoints(arm_index, model_.commandToModel(command_rad));
    }

    Result<ControlStepResult> MicroiMPC::computeStep()
    {
        if (!isConfigured())
        {
            return Result<ControlStepResult>::failure(ErrorCode::kSessionNotReady,
                                                      "call configure() before computeStep()");
        }
        if (!has_goal_ && !has_track_reference_ && track_mailbox_ == nullptr)
        {
            return Result<ControlStepResult>::failure(ErrorCode::kSessionNotReady,
                                                      "computeStep() requires setGoal() or a track reference");
        }
        const double dt = config_.control_period;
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

        // Moving reference: drain the newest window at the top of the window.
        // After a Track fallback it is accepted only if it rejoins from the
        // actual command state, otherwise it is dropped and counted.
        if (track_mailbox_ != nullptr)
        {
            std::shared_ptr<const reference::NominalWindow> window;
            if (track_mailbox_->drain(&window) && window != nullptr)
            {
                const double rejoin_error =
                    jointMaxAbsDiff(window->samples.front().position, estimator_.commandPosition());
                const bool waiting_rejoin =
                    execution_state_ == ExecutionState::kFallbackBraking ||
                    (reference_policy_ == ReferencePolicy::kTrack && execution_state_ == ExecutionState::kHeld);
                if (waiting_rejoin && rejoin_error > config_.track.deviation_budget_rad)
                {
                    ++track_rejoin_rejections_;
                }
                else
                {
                    installTrackReference(window);
                }
            }
        }
        const int horizon = std::max(1, config_.mpc.horizon);
        if (reference_policy_ == ReferencePolicy::kTrack && has_track_reference_ &&
            (execution_state_ == ExecutionState::kFollowing || execution_state_ == ExecutionState::kDeviating))
        {
            if (!track_landing_)
            {
                const double age = reference::steadyNowSeconds() - track_source_time_s_;
                if (config_.track.stale_after_s > 0.0 && age > config_.track.stale_after_s)
                {
                    // The nominal went stale mid-motion: brake with the
                    // verified backup and wait for a new window. The policy
                    // stays Track; only the execution state changes.
                    enterFallbackBraking();
                }
                else if (track_index_ + static_cast<size_t>(horizon) > reference_.size())
                {
                    // The nominal has been walked to its end. That is a normal
                    // ending, not a failure: land on its endpoint and keep
                    // tracking it until the command converges.
                    reference::NominalState last{};
                    if (reference_.getState(reference_.size() - 1, last))
                    {
                        hold_anchor_ = last.position;
                        has_hold_anchor_ = true;
                    }
                    track_landing_ = true;
                    installHoldReference();
                }
            }
            else
            {
                // Re-project the fixed endpoint onto the current horizon every
                // window until the command settles on it.
                installHoldReference();
            }
        }
        const bool fallback_bookkeeping =
            execution_state_ == ExecutionState::kFallbackBraking ||
            (execution_state_ == ExecutionState::kHeld && reference_policy_ == ReferencePolicy::kTrack);
        if (fallback_bookkeeping && fallback_index_ + static_cast<size_t>(horizon) > reference_.size())
        {
            // Brake profile played out (or never existed): hold the current
            // command until a new reference rejoins. The policy stays Track;
            // Held is the execution state, not a third reference strategy.
            installHoldReference();
            fallback_index_ = 0;
            execution_state_ = ExecutionState::kHeld;
        }

        if (auto rows = collectCbfRows(); !rows)
        {
            return Result<ControlStepResult>::failure(rows.code, std::move(rows.message));
        }

        std::size_t reference_index = 0;
        if (fallback_bookkeeping)
        {
            reference_index = fallback_index_;
        }
        else if (reference_policy_ == ReferencePolicy::kTrack)
        {
            reference_index = track_landing_ ? 0 : track_index_;
        }
        else if (has_goal_)
        {
            if (auto aimed = installRegulateReference(); !aimed)
            {
                return Result<ControlStepResult>::failure(aimed.code, std::move(aimed.message));
            }
            execution_state_ = atRestAtSetpoint() ? ExecutionState::kHeld : ExecutionState::kFollowing;
        }
        else
        {
            // Track configured, no reference received yet: hold the current
            // command instead of aiming at the default goal.
            installHoldReference();
            execution_state_ = ExecutionState::kHeld;
        }

        auto mpc_out = mpc_->compute(estimator_, reference_, reference_index, cbf_rows_);
        if (!mpc_out)
        {
            return Result<ControlStepResult>::failure(mpc_out.code, std::move(mpc_out.message));
        }

        // SCP passes: re-query geometry at the constrained knots the plan
        // predicts, re-anchor those rows and solve again. 1 pass (default)
        // skips this entirely; a failed re-solve keeps the previous window.
        if (config_.cbf.scp_iterations > 1 && config_.cbf.enabled && mpc_out.value.active_cbf_rows > 0)
        {
            for (int pass = 1; pass < config_.cbf.scp_iterations; ++pass)
            {
                auto re = reanchorCbfRows(mpc_out.value);
                if (!re)
                {
                    return Result<ControlStepResult>::failure(re.code, std::move(re.message));
                }
                if (re.value == 0)
                {
                    break;
                }
                auto next = mpc_->compute(estimator_, reference_, reference_index, cbf_rows_);
                if (!next)
                {
                    break;
                }
                mpc_out = std::move(next);
                if (mpc_out.value.active_cbf_rows == 0)
                {
                    break;
                }
            }
        }

        auto safe_cmd = safety_->clampCommand(estimator_, mpc_out.value.next_command);
        if (!safety_->isSanityValid(safe_cmd))
        {
            return Result<ControlStepResult>::failure(ErrorCode::kLimitViolation, "command sanity check failed");
        }

        // Track acceptance: the committed window must end at a state from
        // which a verified brake still exists. The check runs on the raw cubic
        // endpoint (what the sender would play); the limiter can only reduce
        // it. A window that fails is not sent -- re-solve against the fallback
        // brake and report backup_valid == false.
        double nominal_error = 0.0;
        bool backup_valid = true;
        std::string backup_message;
        if (reference_policy_ == ReferencePolicy::kTrack && has_track_reference_ &&
            (execution_state_ == ExecutionState::kFollowing || execution_state_ == ExecutionState::kDeviating))
        {
            JointPosition v_plan_end{};
            JointPosition a_plan_end{};
            cubicEndState(estimator_.commandVelocity(), estimator_.commandAcceleration(), mpc_out.value.next_jerk, dt,
                          v_plan_end, a_plan_end);
            reference::NominalState reference_state{};
            if (track_landing_)
            {
                // The reference is now the fixed endpoint: convergence is the
                // command settling on it, not a walk position.
                nominal_error = jointMaxAbsDiff(mpc_out.value.next_command, hold_anchor_);
            }
            else
            {
                const auto error_index = std::min(track_index_ + 1, reference_.size() > 0 ? reference_.size() - 1 : 0);
                if (reference_.getState(error_index, reference_state))
                {
                    nominal_error = jointMaxAbsDiff(mpc_out.value.next_command, reference_state.position);
                }
            }
            if (config_.track.verify_backup)
            {
                const auto plan = planBackup(mpc_out.value.next_command, v_plan_end, a_plan_end);
                backup_valid = plan.valid;
                if (!plan.valid)
                {
                    backup_message = plan.message;
                    enterFallbackBraking();
                    auto retry = mpc_->compute(estimator_, reference_, fallback_index_, cbf_rows_);
                    if (!retry)
                    {
                        return Result<ControlStepResult>::failure(retry.code, std::move(retry.message));
                    }
                    mpc_out = retry;
                    safe_cmd = safety_->clampCommand(estimator_, mpc_out.value.next_command);
                    if (!safety_->isSanityValid(safe_cmd))
                    {
                        return Result<ControlStepResult>::failure(ErrorCode::kLimitViolation,
                                                                  "fallback command sanity check failed");
                    }
                }
            }
        }

        // Commit the end state of the cubic the QP just solved. JBT uses the
        // stream's velocity / acceleration for control only and does not
        // validate them, so there is no reason to reconstruct a lagged state
        // by differencing sent positions: the analytic values are what the
        // next window must continue from. This holds even when the limiter
        // moved the command, because the arm never rejects the stream over
        // those values -- the position box is the binding contract.
        JointPosition v_end{};
        JointPosition a_end{};
        cubicEndState(estimator_.commandVelocity(), estimator_.commandAcceleration(), mpc_out.value.next_jerk, dt,
                      v_end, a_end);
        estimator_.setCommandState(safe_cmd, v_end, a_end);

        // One committed window advances the reference walk. A deviation above
        // budget means this nominal is not executable: brake next window.
        // While landing the reference is the fixed endpoint, so there is no
        // walk and no budget to exceed -- keep converging.
        if (reference_policy_ == ReferencePolicy::kTrack &&
            (execution_state_ == ExecutionState::kFollowing || execution_state_ == ExecutionState::kDeviating))
        {
            if (!track_landing_)
            {
                ++track_index_;
                if (nominal_error > config_.track.deviation_budget_rad)
                {
                    // The nominal is not executable inside the budget. Leave
                    // the Track policy in place; the execution state turns
                    // into the verified brake.
                    enterFallbackBraking();
                }
                else
                {
                    // A barrier that is active while the command is still off
                    // the nominal is the filter doing its job.
                    execution_state_ = (mpc_out.value.active_cbf_rows > 0 && nominal_error > 0.0)
                                           ? ExecutionState::kDeviating
                                           : ExecutionState::kFollowing;
                }
            }
            else
            {
                execution_state_ = (mpc_out.value.active_cbf_rows > 0 && nominal_error > 0.0)
                                       ? ExecutionState::kDeviating
                                       : ExecutionState::kFollowing;
            }
        }
        else if (execution_state_ == ExecutionState::kFallbackBraking ||
                 (execution_state_ == ExecutionState::kHeld && reference_policy_ == ReferencePolicy::kTrack))
        {
            // Includes the same-step hand-off of a rejected Track window: the
            // fallback window just solved above is the first brake window.
            ++fallback_index_;
        }

        ControlStepResult out;
        out.command_rad = safe_cmd;
        out.jerk = mpc_out.value.next_jerk;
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
        out.reference_policy = reference_policy_;
        out.execution_state = execution_state_;
        out.mode = controlModeFromPolicy(reference_policy_, execution_state_);
        out.nominal_error_rad = nominal_error;
        out.backup_valid = backup_valid;
        out.backup_message = std::move(backup_message);
        out.reference_sequence = has_track_reference_ ? track_sequence_ : 0;
        out.reference_age_s = has_track_reference_ ? (reference::steadyNowSeconds() - track_source_time_s_) : 0.0;
        last_backup_valid_ = backup_valid;
        last_reference_age_s_ = out.reference_age_s;
        last_reference_deviation_rad_ = nominal_error;
        last_max_slack_ = mpc_out.value.max_slack;
        last_reference_sequence_ = out.reference_sequence;
        return Result<ControlStepResult>::success(out);
    }

}  // namespace microi_mpc
