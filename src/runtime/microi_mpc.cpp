#include <algorithm>
#include <cmath>
#include <utility>

#include "microi_mpc/constants.h"
#include "microi_mpc/logger.h"
#include "microi_mpc/reference/regulate_setpoint.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/safety/analytic_limits.h"
#include "microi_mpc/mpc/hpipm_solver.h"

namespace microi_mpc
{

    const char* referencePolicyToString(ReferencePolicy policy) noexcept
    {
        switch (policy)
        {
            case ReferencePolicy::kRegulate:
                return "regulate";
            case ReferencePolicy::kPSF:
                return "psf";
        }
        return "unknown";
    }

    RuntimeStatus MicroiMPC::runtimeStatus() const noexcept
    {
        RuntimeStatus status;
        status.reference_policy = reference_policy_;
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
        mir_diagnostics_ = {};
        // The reference strategy is the sole runtime selector; derive the QP
        // interpretation and the external-window mailbox from it.
        MicroiMPCConfig config = requested;
        if (config.mpc.qp_backend == mpc::QpBackend::kHpipm)
        {
            auto valid = mpc::HpipmSolver::validate(config.mpc, config.cbf, config.nullspace_cost);
            if (!valid) return valid;
        }
        else if (config.cbf.prediction.enabled)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "prediction geometry requires the HPIPM backend");
        if (config.cbf.prediction.enabled &&
            (!std::isfinite(config.collision.activation_distance_m) || config.collision.activation_distance_m <= 0 ||
             !std::isfinite(config.collision.safe_distance_m) || config.collision.safe_distance_m < 0 ||
             config.cbf.prediction.environment_clearance_reduction_m > config.collision.safe_distance_m ||
             config.collision.activation_distance_m < config.collision.safe_distance_m ||
             (config.collision.include_self_collision &&
              (!std::isfinite(config.collision.self_activation_distance_m) ||
               config.collision.self_activation_distance_m < constants::kSelfCollisionSafeDistanceM))))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                          "prediction activation range must cover its finite safety distance");
        const bool psf = config.reference_strategy != reference::ReferenceStrategy::kRegulate;
        if (config.reference_strategy == reference::ReferenceStrategy::kMir &&
            (!(config.mir.speed_scale > 0.0 && config.mir.speed_scale <= 1.0) ||
             !std::isfinite(config.mir.look_ahead_time) || config.mir.look_ahead_time < 0.0 ||
             config.mir.max_iterations <= 0 ||
             (config.mir.mode != reference::MirTrackingMode::kDirect &&
              config.mir.mode != reference::MirTrackingMode::kPredictiveFast &&
              config.mir.mode != reference::MirTrackingMode::kPredictiveOptimized &&
              config.mir.mode != reference::MirTrackingMode::kPredictive)))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid MIR reference configuration");
        config.mpc.reference_mode = psf ? mpc::ReferenceMode::kPSF : mpc::ReferenceMode::kRegulate;

        if (config.cbf.enabled && config.cbf.max_rows <= 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "CbfConfig::enabled requires max_rows > 0 (got " +
                                                                          std::to_string(config.cbf.max_rows) + ")");
        }
        if (!config.cbf.prediction.enabled && !cbf::validRows(config.cbf))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid CBF knot selection or subset");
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
        if (config.reference_strategy == reference::ReferenceStrategy::kExternalWindow)
        {
            if (!(config.track.stale_after_s >= 0.0) || !std::isfinite(config.track.stale_after_s))
            {
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    "TrackConfig::stale_after_s must be non-negative (0 disables the stale stop)");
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

        if(config.feedback.mode!=estimation::FeedbackControlMode::kDisabled)
        {
            if(config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop&&config.cbf.prediction.terminal_rest)
                return Result<void>::failure(ErrorCode::kInvalidArgument,"feedback backend does not implement a hard terminal-rest constraint");
            if(config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop&&config.cbf.prediction.nonlinear_restoration_steps>0)
                return Result<void>::failure(ErrorCode::kInvalidArgument,"feedback backend does not implement nonlinear geometric restoration");
            const auto& f=config.feedback;
            if(config.mpc.qp_backend!=mpc::QpBackend::kHpipm||!config.cbf.prediction.enabled||
               config.reference_strategy!=reference::ReferenceStrategy::kMir||f.model_id.empty()||
               !std::isfinite(f.time_constant_s)||f.time_constant_s<.001||f.time_constant_s>.2||
               !std::isfinite(f.maximum_age_s)||f.maximum_age_s<=0||f.maximum_age_s>1||
               !std::isfinite(f.maximum_bias_rad)||f.maximum_bias_rad<=0||
               !std::isfinite(f.maximum_innovation_rad)||f.maximum_innovation_rad<=0||
               !std::isfinite(f.position_noise_rad)||f.position_noise_rad<=0||
               !std::isfinite(f.velocity_noise_rad_s)||f.velocity_noise_rad_s<=0||
               !std::isfinite(f.bias_walk_rad_sqrt_s)||f.bias_walk_rad_sqrt_s<0||
               !std::isfinite(f.position_uncertainty_rad)||f.position_uncertainty_rad<0||
               !std::isfinite(f.geometry_margin_m)||f.geometry_margin_m<0||
               f.maximum_qp_iterations<1||f.maximum_qp_iterations>200||f.qp_primal_check_after<0||
               f.qp_primal_check_after>=f.maximum_qp_iterations||!std::isfinite(f.qp_geometry_row_scale)||
               f.qp_geometry_row_scale<1||f.qp_geometry_row_scale>1e6||f.qp_seed_repair_budget<0||f.qp_seed_repair_budget>8||
               f.qp_condensed_horizon<0||f.qp_condensed_horizon>config.mpc.horizon)
                return Result<void>::failure(ErrorCode::kInvalidArgument,"feedback requires identified model, MIR, native HPIPM prediction and valid observer settings");
        }
        config_ = config;
        prediction_nonlinear_recovery_ = false;
        prediction_geometry_provider_.reset();
        prediction_geometry_validation_ = collision::PredictionGeometryValidation::kOriginal;
        if(query_)query_->enableFullGeometryStamps(false);
        config_.control_period = dt;
        config_.mpc.dt = dt;
        target_generator_ = std::make_unique<reference::TargetReferenceGenerator>(
            model_.jointLimit(), dt,
            config_.reference_strategy == reference::ReferenceStrategy::kMir
                ? std::optional<reference::MirTrackingConfig>(config_.mir)
                : std::nullopt,
            static_cast<size_t>(std::max(1, config.mpc.horizon)));
        command_sequence_ = 0;
        applied_target_sequence_ = 0;
        seed_command_sequence_ = 0;
        pending_step_ = false;
        audit_prediction_.reset();
        estimator_ = estimation::StateEstimator(dt);
        safety_ = std::make_unique<safety::SafetyLimiter>(model_.jointLimit(), dt);
        mpc_.reset();
        rebuildMpc();
        feedback_mpc_.reset();feedback_plan_.reset();servo_prediction_={};feedback_seed_refreshes_=0;
        feedback_geometry_samples_.clear();feedback_trial_samples_.clear();feedback_best_samples_.clear();
        feedback_prefix_samples_.clear();
        if(config.feedback.mode==estimation::FeedbackControlMode::kClosedLoop)
        {
            feedback_mpc_=std::make_unique<mpc::FeedbackMpcSolver>(config_.mpc,model_.jointLimit(),config.feedback,
                config.cbf.prediction.segment_samples,config.cbf.max_rows);
            if(config.feedback.reuse_geometry_storage)
            {
                const std::size_t first_samples=std::max(config.cbf.prediction.segment_samples,
                                                        config.feedback.execution_segment_samples);
                const std::size_t samples = 2 * (static_cast<std::size_t>(config.mpc.horizon-1) *
                                            config.cbf.prediction.segment_samples+first_samples);
                // Each buffer can become a linearization destination on a
                // later SCP iteration. Construct the full row capacity here,
                // before streaming, to touch pages as well as reserve space.
                for(auto* buffer : {&feedback_geometry_samples_, &feedback_trial_samples_, &feedback_best_samples_})
                {
                    if(buffer == &feedback_best_samples_ && !config.feedback.candidate_geometry_rows) continue;
                    buffer->resize(samples);
                    for(auto& sample : *buffer)
                    {
                        sample.geometry.rows.resize(config.cbf.max_rows);
                        sample.geometry.rows.clear();
                    }
                }
                feedback_prefix_samples_.reserve(503);
            }
        }
        cbf_builder_ = cbf::CbfConstraintBuilder(config.cbf, model_.jointLimit());
        cbf_rows_.clear();
        cbf_rows_.reserve(static_cast<size_t>(std::max(0, config.cbf.max_rows)));
        prediction_anchors_.clear();
        prediction_candidate_.clear();
        prediction_correction_base_.clear();
        if (config.cbf.prediction.enabled)
        {
            const auto samples = config.mpc.horizon * config.cbf.prediction.segment_samples;
            prediction_original_candidate_.resize(samples);
            prediction_original_accepted_.resize(samples);
            prediction_anchors_.resize(samples);
            prediction_candidate_.resize(samples);
            prediction_correction_base_.resize(samples);
            for (auto* knots : {&prediction_anchors_, &prediction_candidate_, &prediction_correction_base_})
                for (auto& knot : *knots)
                {
                    knot.rows.reserve(std::max(config.cbf.max_rows, config.collision.max_rows));
                    // reserve() alone leaves untouched anonymous pages. The
                    // first nonlinear correction used to fault these pages
                    // during a timed cycle. Initialize the expected hard-row
                    // storage now, retaining the larger query capacity.
                    knot.rows.resize(std::max(0,config.cbf.max_rows));
                    knot.rows.clear();
                }
        }
        min_barrier_h_ = std::numeric_limits<double>::infinity();
        goal_status_ = Result<void>::success();

        // Moving-reference mailbox: external sampled windows only. The MIR
        // strategy uses the built-in target generator instead.
        if (config_.reference_strategy == reference::ReferenceStrategy::kExternalWindow)
        {
            track_mailbox_ = std::make_unique<reference::NominalReferenceMailbox>(model_.jointLimit(),
                                                                                  reference::ReferenceValidator{}, dt);
        }
        else
        {
            track_mailbox_.reset();
        }
        reference_policy_ = ReferencePolicy::kRegulate;
        has_track_reference_ = false;
        track_index_ = 0;
        track_sequence_ = 0;
        track_source_time_s_ = 0.0;
        has_hold_anchor_ = false;
        track_landing_ = false;
        last_reference_age_s_ = 0.0;
        last_reference_deviation_rad_ = 0.0;
        last_max_slack_ = 0.0;
        last_reference_sequence_ = 0;

        if (has_goal_)
        {
            if (config_.reference_strategy == reference::ReferenceStrategy::kMir)
            {
                return updateTarget(goal_);
            }
            if (auto installed = installRegulateReference(); !installed)
            {
                return installed;
            }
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
        prediction_geometry_provider_.reset();
        prediction_geometry_validation_ = collision::PredictionGeometryValidation::kOriginal;
        return Result<void>::success();
    }

    Result<void> MicroiMPC::setPredictionGeometryProvider(
        std::shared_ptr<collision::PredictionGeometryProvider> provider,
        collision::PredictionGeometryValidation validation)
    {
        if (validation != collision::PredictionGeometryValidation::kOriginal &&
            validation != collision::PredictionGeometryValidation::kProvider)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid prediction geometry validation model");
        if (provider && (!isConfigured() || !hasScene() || !config_.cbf.prediction.enabled ||
                         config_.mpc.qp_backend != mpc::QpBackend::kHpipm))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                          "experimental geometry needs configured HPIPM prediction and a scene");
        if (pending_step_)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "cannot change geometry with a pending step");
        if (provider && config_.cbf.prediction.environment_clearance_reduction_m > 0 &&
            !provider->supportsScheduledClearance())
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                          "provider does not support scheduled environment clearance");
        prediction_geometry_provider_ = std::move(provider);
        prediction_nonlinear_recovery_ = false;
        prediction_geometry_validation_ = prediction_geometry_provider_ ? validation
                                                                       : collision::PredictionGeometryValidation::kOriginal;
        if (query_) query_->enableFullGeometryStamps(prediction_geometry_provider_ &&
                         prediction_geometry_validation_ == collision::PredictionGeometryValidation::kOriginal);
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
        prediction_nonlinear_recovery_ = false;
        feedback_plan_.reset();servo_prediction_={};feedback_seed_refreshes_=0;
        mir_diagnostics_ = {};
        estimator_.reset(initial_command_rad);
        audit_prediction_.reset();
        ++command_sequence_;
        pending_step_ = false;
        applied_target_sequence_ = 0;
        seed_command_sequence_ = 0;
        if (target_generator_)
        {
            target_generator_->resetSource();
        }
        min_barrier_h_ = std::numeric_limits<double>::infinity();
        opposing_rows_ = false;
        goal_status_ = Result<void>::success();
        reference_policy_ = ReferencePolicy::kRegulate;
        has_track_reference_ = false;
        track_index_ = 0;
        track_sequence_ = 0;
        track_source_time_s_ = 0.0;
        has_hold_anchor_ = false;
        track_landing_ = false;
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
        }
    }

    Result<void> MicroiMPC::setGoal(const JointPosition& goal_rad)
    {
        if (isConfigured() && config_.reference_strategy == reference::ReferenceStrategy::kMir)
            return updateTarget(goal_rad);
        if (isConfigured() && config_.reference_strategy == reference::ReferenceStrategy::kRegulate)
        {
            if (robot_model::firstOutsideAxis(model_.jointLimit(), goal_rad) >= 0)
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    robot_model::positionBoxMessage("Regulate goal is outside the position box", model_.jointLimit(),
                                                    goal_rad));
            auto updated = updateTarget(goal_rad);
            if (!updated) return updated;
        }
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
        // accepted window switches the reported policy back to PSF.
        reference_policy_ = ReferencePolicy::kRegulate;
        has_track_reference_ = false;
        track_index_ = 0;
        has_hold_anchor_ = false;
        track_landing_ = false;
        goal_status_ = Result<void>::success();
        return Result<void>::success();
    }

    void MicroiMPC::rebuildMpc()
    {
        mpc_ = std::make_unique<mpc::MPCSolver>(config_.mpc, model_.jointLimit(), config_.cbf, config_.nullspace_cost);
    }

    Result<void> MicroiMPC::installRegulateReference()
    {
        // No timed reference. The index stays at 0 because there is no time
        // axis to walk; filling the whole horizon (not one frame) is required
        // because MPCSolver holds q0 on a missing frame. With SGR on, the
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
        const auto frames = static_cast<size_t>(std::max(1, config_.mpc.horizon));
        if (config_.mpc.reference_mode == mpc::ReferenceMode::kPSF)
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

    void MicroiMPC::installTrackReference(const std::shared_ptr<const reference::NominalWindow>& window)
    {
        std::shared_ptr<const std::vector<reference::NominalState>> samples(window, &window->samples);
        reference_.setStateReference(std::move(samples));
        reference_policy_ = ReferencePolicy::kPSF;
        has_track_reference_ = true;
        // Sample zero anchors the reference at installation. QP knot one and
        // endpoint diagnostics both use the first future sample.
        track_index_ = 1;
        track_sequence_ = window->sequence;
        track_source_time_s_ = window->source_time_s;
        has_hold_anchor_ = false;
        track_landing_ = false;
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
            row.step_raw_h.assign(steps.size(), row.has_raw_h ? row.raw_h : row.h);
            row.step_raw_grad.assign(steps.size(), row.has_raw_h ? row.raw_grad : row.grad);
            row.step_raw_external_h_dot.assign(
                steps.size(), config_.cbf.enable_external_motion
                                  ? (row.has_raw_h ? row.raw_external_h_dot_m_s : row.external_h_dot_m_s)
                                  : 0.0);
            const double external_h_dot = config_.cbf.enable_external_motion ? row.external_h_dot_m_s : 0.0;
            row.step_external_h_dot.assign(steps.size(), external_h_dot);
            row.step_grad.assign(steps.size(), row.grad);
            row.step_anchor.assign(steps.size(), JointPosition{});
            row.step_anchored.assign(steps.size(), 0);
        }

        const int stride = std::max(1, config_.cbf.scp_stride);
        const JointPosition v_cmd = estimator_.commandVelocity();
        const size_t dof = model_.jointLimit().dof;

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

            for (auto& row : cbf_rows_)
            {
                if (!row.active)
                {
                    continue;
                }

                const cbf::CbfRow* best = nullptr;
                double best_delta = 0.0;
                for (const auto& candidate : scp_scratch_)
                {
                    if (!candidate.active || candidate.link_index != row.link_index ||
                        candidate.is_self_collision != row.is_self_collision ||
                        (!row.pair_key.empty() && candidate.pair_key != row.pair_key))
                    {
                        continue;
                    }
                    const double delta = std::abs(candidate.h - (row.has_raw_h ? row.raw_h : row.h));
                    if (best == nullptr || delta < best_delta)
                    {
                        best = &candidate;
                        best_delta = delta;
                    }
                }
                if (best == nullptr || (row.pair_key.empty() && best_delta > 0.1))
                {
                    continue;
                }

                // Keep the same margin policy as the q0-anchored rows in
                // CbfConstraintBuilder::finalize (charge the stopping distance
                // from the *current* command velocity), so this pass changes
                // the geometry anchor and nothing else.
                double v_n = config_.cbf.enable_external_motion ? -best->external_h_dot_m_s : 0.0;
                for (size_t j = 0; j < dof; ++j)
                {
                    v_n -= best->grad[j] * v_cmd[j];
                }
                row.step_h[s] = cbf_builder_.brakeAwareMargin(best->h, best->grad, v_n);
                row.step_raw_h[s] = best->h;
                row.step_raw_grad[s] = best->grad;
                row.step_raw_external_h_dot[s] = config_.cbf.enable_external_motion ? best->external_h_dot_m_s : 0.0;
                row.step_grad[s] = best->grad;
                row.step_external_h_dot[s] = config_.cbf.enable_external_motion ? best->external_h_dot_m_s : 0.0;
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

    Result<void> MicroiMPC::setExternalRobotJoints(std::size_t arm_index, const JointPosition& command_rad,
                                                   const JointPosition& velocity_rad_s)
    {
        if (query_ == nullptr || !query_->initialized())
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady, "setExternalRobotJoints() needs loadScene()");
        }
        // This API shares the controlled arm's command convention. The first
        // velocity-aware version supports identity command/model coordinates.
        const auto q_model = model_.commandToModel(command_rad);
        if (jointMaxAbsValue(velocity_rad_s) > 0.0)
        {
            // Probe every coordinate, not just this pose (a coupled map can
            // coincide with identity at the current pose). No time differencing.
            for (size_t j = 0; j < model_.jointLimit().dof; ++j)
            {
                auto basis = command_rad;
                basis[j] += 1.0;
                auto expected = q_model;
                expected[j] += 1.0;
                if (jointMaxAbsDiff(model_.commandToModel(basis), expected) > 1e-10)
                    return Result<void>::failure(ErrorCode::kInvalidArgument,
                                                 "external velocity requires uncoupled unit command/model axes; use "
                                                 "model-space CollisionQuery API");
            }
        }
        return query_->setExternalRobotJoints(arm_index, q_model, velocity_rad_s);
    }

    Result<ControlStepResult> MicroiMPC::computeStep()
    {
        auto step = prepareStep();
        if (!step) return step;
        auto committed = commitStep(step.value);
        if (!committed) return Result<ControlStepResult>::failure(committed.code, committed.message);
        return step;
    }

    reference::CommandSnapshot MicroiMPC::commandSnapshot() const
    {
        return {estimator_.commandPosition(), estimator_.commandVelocity(), estimator_.commandAcceleration(),
                command_sequence_};
    }

    Result<void> MicroiMPC::updateTarget(const JointPosition& q, const JointPosition& v, const JointPosition& a)
    {
        reference::TargetUpdate target;
        target.position = q;
        target.velocity = v;
        target.acceleration = a;
        return updateTarget(target);
    }

    Result<void> MicroiMPC::updateTarget(const reference::TargetUpdate& target)
    {
        if (!target_generator_ || config_.reference_strategy == reference::ReferenceStrategy::kExternalWindow)
            return Result<void>::failure(ErrorCode::kSessionNotReady, "configure a target reference strategy first");
        return target_generator_->update(target);
    }

    Result<void> MicroiMPC::warmupReference() { return refreshTargetReference(); }

    Result<void> MicroiMPC::resetPredictionWarmStart()
    {
        if (!mpc_ || config_.mpc.qp_backend != mpc::QpBackend::kHpipm || !config_.cbf.prediction.enabled)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "prediction seed reset requires HPIPM prediction");
        if (pending_step_)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "cannot reset prediction seed with a pending step");
        mpc_->resetPredictionWarmStart();
        prediction_nonlinear_recovery_ = false;
        audit_prediction_.reset();
        return Result<void>::success();
    }

    Result<void> MicroiMPC::refreshTargetReference()
    {
        mir_diagnostics_ = {};
        if (!target_generator_ || config_.reference_strategy == reference::ReferenceStrategy::kExternalWindow)
            return Result<void>::success();
        auto target = target_generator_->target();
        if (!target) return Result<void>::success();
        if (target->sequence != applied_target_sequence_)
            prediction_nonlinear_recovery_ = false;
        goal_ = target->position;
        has_goal_ = true;
        if (config_.reference_strategy == reference::ReferenceStrategy::kRegulate)
        {
            applied_target_sequence_ = target->sequence;
            reference_policy_ = ReferencePolicy::kRegulate;
            if (auto installed = installRegulateReference(); !installed) return installed;
            return Result<void>::success();
        }
        const auto snapshot = commandSnapshot();
        auto compensated=*target;
        if(config_.feedback.mode==estimation::FeedbackControlMode::kClosedLoop&&servo_prediction_.valid)
            for(std::size_t j=0;j<model_.jointLimit().dof;++j)
            {
                compensated.position[j]-=servo_prediction_.bias[j];
                if(compensated.position[j]<model_.jointLimit().position_min[j]||
                   compensated.position[j]>model_.jointLimit().position_max[j])
                    return Result<void>::failure(ErrorCode::kInfeasible,"feedback compensated target outside physical command limits");
            }
        auto produced = target_generator_->reference(snapshot, compensated);
        if (!produced) return Result<void>::failure(produced.code, produced.message);
        const auto& ref = produced.value;
        if (ref.window)
        {
            installTrackReference(ref.window);
            applied_target_sequence_ = ref.target_sequence;
            seed_command_sequence_ = ref.seed_command_sequence;
            mir_diagnostics_ = ref.mir_diagnostics;
        }
        return Result<void>::success();
    }

    Result<void> MicroiMPC::commitStep(const ControlStepResult& step)
    {
        if (!pending_step_ || step.command_sequence != command_sequence_ ||
            step.command_rad != pending_result_.command_rad || step.jerk != pending_result_.jerk ||
            step.velocity != pending_result_.velocity || step.acceleration != pending_result_.acceleration)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "stale or modified prepared step");
        estimator_.setCommandState(step.command_rad, step.velocity, step.acceleration);
        if (config_.reference_strategy == reference::ReferenceStrategy::kExternalWindow &&
            reference_policy_ == ReferencePolicy::kPSF && !track_landing_)
            ++track_index_;
        ++command_sequence_;
        pending_step_ = false;
        last_reference_age_s_ = step.reference_age_s;
        last_reference_deviation_rad_ = step.nominal_error_rad;
        last_reference_sequence_ = step.reference_sequence;
        last_max_slack_ = step.max_slack;
        return Result<void>::success();
    }

    Result<ControlStepResult> MicroiMPC::prepareStep() { return prepareStepWithBudget(0.0); }

    Result<ControlStepResult> MicroiMPC::prepareStepWithBudget(double wall_budget_s)
    {
        const auto cycle_begin = std::chrono::steady_clock::now();
        pending_step_ = false;
        audit_prediction_.reset();
        if (!std::isfinite(wall_budget_s) || wall_budget_s < 0.0)
            return Result<ControlStepResult>::failure(ErrorCode::kInvalidArgument, "invalid prediction wall budget");
        if (!isConfigured())
        {
            return Result<ControlStepResult>::failure(ErrorCode::kSessionNotReady,
                                                      "call configure() before computeStep()");
        }
        if (auto refreshed = refreshTargetReference(); !refreshed)
            return Result<ControlStepResult>::failure(refreshed.code, refreshed.message);
        if (!has_goal_ && !has_track_reference_ && track_mailbox_ == nullptr &&
            config_.reference_strategy != reference::ReferenceStrategy::kMir)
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

        // Moving reference: drain the newest window at the top of the step.
        if (track_mailbox_ != nullptr)
        {
            std::shared_ptr<const reference::NominalWindow> window;
            if (track_mailbox_->drain(&window) && window != nullptr)
            {
                installTrackReference(window);
            }
        }
        const int horizon = std::max(1, config_.mpc.horizon);
        if (config_.reference_strategy == reference::ReferenceStrategy::kExternalWindow &&
            reference_policy_ == ReferencePolicy::kPSF && has_track_reference_)
        {
            if (!track_landing_)
            {
                const double age = reference::steadyNowSeconds() - track_source_time_s_;
                if (config_.track.stale_after_s > 0.0 && age > config_.track.stale_after_s)
                {
                    // Stale reference: hold current position
                    track_landing_ = true;
                    installHoldReference();
                }
                else if (track_index_ + static_cast<size_t>(horizon) > reference_.size())
                {
                    // Nominal reached end: land on endpoint and hold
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
                installHoldReference();
            }
        }
        if (!config_.cbf.prediction.enabled)
        {
            if (auto rows = collectCbfRows(); !rows)
                return Result<ControlStepResult>::failure(rows.code, std::move(rows.message));
        }

        std::size_t reference_index = 0;
        if (reference_policy_ == ReferencePolicy::kPSF)
        {
            reference_index = track_landing_ ? 0 : track_index_;
        }
        else if (has_goal_)
        {
            // Target-driven Regulate was already installed by refreshTargetReference.
            if (config_.reference_strategy != reference::ReferenceStrategy::kRegulate)
            {
                if (auto aimed = installRegulateReference(); !aimed)
                    return Result<ControlStepResult>::failure(aimed.code, std::move(aimed.message));
            }
        }
        else
        {
            // No reference received yet: hold current position
            installHoldReference();
        }

        auto mpc_out = config_.cbf.prediction.enabled
                           ? (feedback_mpc_ ? computeFeedbackPredictionGeometry(reference_index,cycle_begin,wall_budget_s)
                                            : computePredictionGeometry(reference_index, cycle_begin, wall_budget_s))
                           : mpc_->compute(estimator_, reference_, reference_index, cbf_rows_);
        if (!mpc_out)
        {
            return Result<ControlStepResult>::failure(mpc_out.code, std::move(mpc_out.message));
        }

        // SCP passes: re-query geometry at the constrained knots the plan
        // predicts, re-anchor those rows and solve again. 1 pass (default)
        // skips this entirely; a failed re-solve keeps the previous window.
        if (!config_.cbf.prediction.enabled && config_.cbf.scp_iterations > 1 && config_.cbf.enabled && mpc_out.value.active_cbf_rows > 0)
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

        // Preserve the accepted cubic endpoint. Never repair one component
        // independently of its analytic derivatives.
        const auto& exec_jerk = mpc_out.value.next_jerk;
        const auto safe_cmd = mpc_out.value.next_command;
        if (!safety_->isSanityValid(safe_cmd))
        {
            return Result<ControlStepResult>::failure(ErrorCode::kLimitViolation, "command sanity check failed");
        }

        // Compute nominal tracking deviation for diagnostics.
        double nominal_error = 0.0;
        if (reference_policy_ == ReferencePolicy::kPSF && has_track_reference_)
        {
            reference::NominalState reference_state{};
            if (track_landing_)
            {
                nominal_error = jointMaxAbsDiff(safe_cmd, hold_anchor_);
            }
            else
            {
                if (reference_.getState(reference_index, reference_state))
                {
                    nominal_error = jointMaxAbsDiff(safe_cmd, reference_state.position);
                }
            }
        }

        // Prepare the analytic endpoint; only commitStep writes it back.
        JointPosition v_end{};
        JointPosition a_end{};
        cubicEndState(estimator_.commandVelocity(), estimator_.commandAcceleration(), exec_jerk, dt, v_end, a_end);
        // Shared physical acceptance is independent of solver status/eps.
        const auto segment_check =
            safety::checkCubicSegment(model_.jointLimit(), estimator_.commandPosition(), estimator_.commandVelocity(),
                                      estimator_.commandAcceleration(), exec_jerk, dt);
        if (!segment_check.valid)
        {
            return Result<ControlStepResult>::failure(
                ErrorCode::kLimitViolation,
                segment_check.message() + " (status=" + std::to_string(mpc_out.value.solver_status) + ")");
        }

        ControlStepResult out;
        out.dof = model_.jointLimit().dof;
        out.velocity = v_end;
        out.acceleration = a_end;
        out.command_sequence = command_sequence_;
        out.target_sequence = applied_target_sequence_;
        out.seed_command_sequence = seed_command_sequence_;
        static_cast<void>(reference_.get(reference_index, out.nominal_position));
        reference::NominalState nominal_state{};
        if (reference_.getState(reference_index, nominal_state))
        {
            out.nominal_velocity = nominal_state.velocity;
            out.nominal_acceleration = nominal_state.acceleration;
            out.nominal_jerk = nominal_state.jerk;
        }
        out.command_rad = safe_cmd;
        out.jerk = exec_jerk;
        out.solver_success = mpc_out.value.solver_success;
        out.solve_time_ms = mpc_out.value.solve_time_ms;
        out.geometry_iterations = mpc_out.value.geometry_iterations;
        out.geometry_queries = mpc_out.value.geometry_queries;
        out.feasibility_restorations = mpc_out.value.feasibility_restorations;
        out.seed_tail_restorations = mpc_out.value.seed_tail_restorations;
        out.working_set_updates = mpc_out.value.working_set_updates;
        out.geometry_backtracks = mpc_out.value.geometry_backtracks;
        out.nonlinear_restorations = mpc_out.value.nonlinear_restorations;
        out.nonlinear_recovery_active = mpc_out.value.nonlinear_recovery_active;
        out.recovery_accepted_without_descent = mpc_out.value.recovery_accepted_without_descent;
        out.geometry_step_length = mpc_out.value.geometry_step_length;
        out.reused_feasible_seed = mpc_out.value.reused_feasible_seed;
        out.inset_bound_violation = mpc_out.value.inset_bound_violation;
        out.projected_geometry_correction = mpc_out.value.projected_geometry_correction;
        out.geometry_converged = mpc_out.value.geometry_converged;
        out.min_geometry_h = mpc_out.value.min_geometry_h;
        out.max_slack = mpc_out.value.max_slack;
        out.min_predicted_h = mpc_out.value.min_predicted_h;
        out.min_barrier_h = min_barrier_h_;
        out.active_cbf_rows = mpc_out.value.active_cbf_rows;
        out.active_cbf = (mpc_out.value.active_cbf_rows > 0);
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
        out.nominal_error_rad = nominal_error;
        out.reference_sequence = has_track_reference_ ? track_sequence_ : 0;
        out.reference_age_s = has_track_reference_ ? (reference::steadyNowSeconds() - track_source_time_s_) : 0.0;
        out.mir_prediction_time_s = mir_diagnostics_.prediction_time_s;
        out.mir_diagnostics_valid = mir_diagnostics_.valid;
        out.mir_segment_duration_s = mir_diagnostics_.segment_duration_s;
        if (config_.cbf.prediction.enabled)
        {
            double budget = config_.cbf.prediction.wall_budget_s;
            if (wall_budget_s > 0) budget = budget > 0 ? std::min(budget, wall_budget_s) : wall_budget_s;
            const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_begin).count();
            if (budget > 0 && elapsed >= budget)
                return Result<ControlStepResult>::failure(ErrorCode::kSolverFailed,
                                                          "prediction deadline after final acceptance checks");
            out.solve_time_ms = elapsed * 1000;
        }
        if (capture_prediction_ && config_.cbf.prediction.enabled) audit_prediction_ = mpc_out.value;
        pending_result_ = out;
        pending_step_ = true;

        return Result<ControlStepResult>::success(std::move(out));
    }

}  // namespace microi_mpc
