/*
 * microi_mpc - High-level runtime orchestration (offline / transport-ready)
 */

#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/collision/prediction_geometry_provider.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/error.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/mpc_config.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/mpc/feedback_mpc_solver.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/reference/target_reference.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"
#include "microi_mpc/safety/safety_limiter.h"
#include "microi_mpc/types.h"

namespace microi_mpc
{

    /// Runtime view of the applied reference, reported by diagnostics: whether
    /// the last committed window was a rest setpoint (Regulate / SGR) or a
    /// timed nominal state sequence (PSF). Configuration selects this through
    /// reference::ReferenceStrategy, not through this enum.
    enum class ReferencePolicy : std::uint8_t
    {
        /// Rest setpoint (SGR). The 0.2.0 behavior.
        kRegulate = 0,
        /// Predictive Safety Filter (PSF) / Moving nominal reference.
        kPSF = 1
    };

    [[nodiscard]] const char* referencePolicyToString(ReferencePolicy policy) noexcept;

    /// Combined runtime status (diagnostics).
    struct RuntimeStatus
    {
        ReferencePolicy reference_policy = ReferencePolicy::kRegulate;
        /// Age of the applied moving reference [s]; 0 in Regulate.
        double reference_age_s = 0.0;
        /// |command - reference| at the committed endpoint [rad]; 0 in Regulate.
        double reference_deviation_rad = 0.0;
        /// Largest CBF slack of the last committed window [m].
        double max_slack = 0.0;
        /// Sequence of the applied moving reference; 0 in Regulate.
        std::uint64_t reference_sequence = 0;
    };

    /// Stoppable-goal regulation. Default on: each window tracks a rest point
    /// the horizon can reach and stop at. Off aims the QP at the raw setGoal()
    /// (the short-horizon overshoot form in docs/regulate.md §3).
    struct SgrConfig
    {
        bool enabled = true;
    };

    /// Predictive Safety Filter (PSF) moving reference configuration.
    struct TrackConfig
    {
        /// Reference age [s] above which the nominal is stale. 0 (default)
        /// keeps the reference valid until it is walked out; set a positive
        /// value only to watch a producer that must refresh every window.
        double stale_after_s = 0.0;
    };

    /// Runtime configuration. Agilebot I/O is `transport::AgilebotRealtimeClient`
    /// plus `RealtimeLoop`, not this struct.
    struct MicroiMPCConfig
    {
        /// Target-driven reference generation. ExternalWindow is the advanced
        /// sampled-reference API; ordinary callers only use updateTarget().
        reference::ReferenceStrategy reference_strategy = reference::ReferenceStrategy::kRegulate;
        reference::MirTrackingConfig mir;
        /// Control period [s] for the estimator, the limiter and the QP plant.
        /// 0 defers to mpc.dt. configure() normalizes both fields to the one
        /// value actually used, so the three consumers cannot drift apart.
        double control_period = constants::kAgilebotSegmentPeriodSeconds;
        SgrConfig sgr;
        /// Moving-reference windows submitted through submitTrackReference()
        /// instead of the built-in target generator.
        TrackConfig track;
        mpc::MpcConfig mpc;
        /// Experimental output-feedback MPC; disabled keeps the original path.
        estimation::ServoFeedbackConfig feedback;
        cbf::CbfConfig cbf;
        /// Experimental tangent cost on the SGR QP (default off). Keeps the
        /// original rest-reachable setpoint; see mpc::NullspaceCostConfig.
        mpc::NullspaceCostConfig nullspace_cost;
        collision::CollisionQuery::Config collision;
    };

    /// Effective length of the QP horizon [s]. configure() normalizes
    /// control_period and mpc.dt to one value, so either field is the window
    /// period; callers on the send path (landing trigger) use the same formula.
    [[nodiscard]] inline double regulateHorizonSeconds(const MicroiMPCConfig& config) noexcept
    {
        return config.control_period * static_cast<double>(std::max(1, config.mpc.horizon));
    }

    /// One control step result (offline or inside RealtimeLoop).
    struct ControlStepResult
    {
        JointPosition velocity{}, acceleration{};
        JointPosition nominal_position{}, nominal_velocity{}, nominal_acceleration{}, nominal_jerk{};
        /// nominal_jerk is instantaneous at the first future knot, not a window average.
        bool mir_diagnostics_valid = false;
        std::uint64_t command_sequence = 0;
        std::uint64_t target_sequence = 0;
        std::uint64_t seed_command_sequence = 0;
        JointPosition command_rad{};
        /// Constant jerk of the window the command ends; see mpc::MpcOutput.
        JointPosition jerk{};
        bool solver_success = false;
        double solve_time_ms = 0.0;
        int geometry_iterations = 0;
        int geometry_queries = 0;
        int feasibility_restorations = 0;
        int seed_tail_restorations = 0;
        int working_set_updates = 0;
        int geometry_backtracks = 0;
        int nonlinear_restorations = 0;
        bool nonlinear_recovery_active = false;
        bool recovery_accepted_without_descent = false;
        double geometry_step_length = 1.0;
        bool reused_feasible_seed = false;
        /// q/v/a maximum excess beyond nominal tightened bounds, SI units.
        std::array<double,3> inset_bound_violation{};
        bool projected_geometry_correction = false;
        bool geometry_converged = false;
        double min_geometry_h = std::numeric_limits<double>::infinity();

        /// Model dof this step was computed for (JointLimit::dof).
        std::size_t dof = 0;

        /// Largest CBF slack [m]. Above zero means a barrier was relaxed.
        double max_slack = 0.0;
        /// Smallest linearized clearance over the constrained steps [m].
        double min_predicted_h = std::numeric_limits<double>::infinity();
        /// Smallest raw barrier (distance - d_safe) from geometry this step [m].
        double min_barrier_h = std::numeric_limits<double>::infinity();
        int active_cbf_rows = 0;
        int solver_iterations = 0;
        bool solver_converged = false;
        /// OSQP status_val and the primal residual it stopped at; see
        /// mpc::MpcOutput for why both are worth carrying.
        int solver_status = 0;
        double solver_primal_residual = 0.0;
        /// Pre-clamp |w / j_max|; see mpc::MpcOutput.
        double max_w_tilde = 0.0;
        double max_w0_tilde = 0.0;
        int n_w_outside = 0;
        /// True when two active barrier rows push against each other
        /// (gradients oppose by more than cos 120°). The QP cannot satisfy
        /// both: this is the stall signal the replanning layer keys on.
        bool opposing_rows = false;
        /// Applied per-window tangent target norm of the experimental
        /// nullspace cost [rad]; 0 when off or without an active barrier row.
        double tangent_cost_norm_rad = 0.0;

        /// Reference strategy after this step.
        ReferencePolicy reference_policy = ReferencePolicy::kRegulate;
        /// True if any CBF barrier row was active during the solve.
        bool active_cbf = false;
        /// |command - reference| at the committed endpoint [rad]; 0 in Regulate.
        double nominal_error_rad = 0.0;
        /// Sequence and age of the applied moving reference. 0 in Regulate.
        std::uint64_t reference_sequence = 0;
        double reference_age_s = 0.0;
        /// MIR diagnostics for this synchronous reference generation; zero for non-MIR references.
        double mir_prediction_time_s = 0.0;
        double mir_segment_duration_s = 0.0;
    };

    struct BarrierClearance
    {
        double h = std::numeric_limits<double>::infinity();
        double signed_distance_m = std::numeric_limits<double>::infinity();
        /// "moving|other" identity of the closest pair, so a report can say
        /// which geometry is pinching the arm, not just how much.
        std::string closest_pair;
    };

    /// Main public class for MicroiMPC.
    ///
    /// Orchestrates estimator → (optional CBF query) → MPC → safety.
    /// Send the resulting command with RealtimeLoop / AgilebotRealtimeClient.
    class MicroiMPC
    {
       public:
        MicroiMPC();
        ~MicroiMPC();

        MicroiMPC(const MicroiMPC&) = delete;
        MicroiMPC& operator=(const MicroiMPC&) = delete;

        /// Load robot model from URDF (requires MORA).
        [[nodiscard]] Result<void> loadRobotModel(const std::string& urdf_file);

        /// Load one unified two-arm model: 12 command axes, arm A then arm B.
        /// The joint limits become the 12-axis C12A concatenation; the
        /// collision scene must be loaded with SceneLoaderOptions::drive_all_arms
        /// so both robots stay active and CBF rows carry both Jacobian blocks.
        [[nodiscard]] Result<void> loadDualArmModel(const std::string& urdf_file_a, const std::string& urdf_file_b);

        /// Configure period / MPC / CBF and (re)create solver + limiter.
        /// ReferenceStrategy is the sole selector: it derives the QP mode and
        /// whether the external-window mailbox exists.
        /// CBF row capacity is fixed here; changing
        /// CbfConfig::max_rows later needs another configure().
        [[nodiscard]] Result<void> configure(const MicroiMPCConfig& requested);

        /// Load a CNC scene and attach CollisionQuery. Required before
        /// computeStep() when CbfConfig::enabled is true.
        [[nodiscard]] Result<void> loadScene(const std::string& scene_dir,
                                             const collision::SceneLoaderOptions& options = {});

        [[nodiscard]] bool hasScene() const noexcept;

        /// C++ experimental HPIPM geometry source. Install after configure and
        /// loadScene, outside a running loop. Null restores MORA. Configure or
        /// scene replacement clears it. kOriginal independently validates the
        /// accepted horizon with MORA; kProvider accepts the provider's model
        /// and never retries original geometry. Not a Python RT callback.
        [[nodiscard]] Result<void> setPredictionGeometryProvider(
            std::shared_ptr<collision::PredictionGeometryProvider> provider,
            collision::PredictionGeometryValidation validation = collision::PredictionGeometryValidation::kOriginal);
        [[nodiscard]] collision::CollisionQuery::QueryCounts collisionQueryCounts() const noexcept
        {
            return query_ ? query_->queryCounts() : collision::CollisionQuery::QueryCounts{};
        }

        /// Slow thread: offer one dynamic-obstacle frame (pose mailbox).
        /// Validated against the devices registered at loadScene(); the newest
        /// frame wins, older pending frames are dropped and counted. Returns
        /// the rejection reason on invalid frames; nothing touches MORA here.
        [[nodiscard]] collision::DynamicFrameRejectReason submitDynamicObstacleFrame(
            const collision::DynamicObstacleFrame& frame);

        /// Mailbox counters (submitted / accepted / dropped / applied / per-
        /// reason rejects, last applied sequence and frame age).
        [[nodiscard]] collision::DynamicObstacleDiagnostics dynamicObstacleDiagnostics() const;

        /// Register a synthetic dynamic obstacle: a MORA box or
        /// sphere, movable per frame like any dynamic device. Needs a loaded
        /// scene; the id enters the frame registry, so every frame must then
        /// cover it exactly once.
        [[nodiscard]] Result<void> addDynamicBox(const std::string& id, const Eigen::Vector3d& side,
                                                 const mora::SE3& tf);
        [[nodiscard]] Result<void> addDynamicSphere(const std::string& id, double radius, const mora::SE3& tf);
        /// Loaded cell, or nullptr if loadScene() has not succeeded.
        [[nodiscard]] const collision::Scene* scene() const noexcept;
        [[nodiscard]] const std::string& sceneDir() const noexcept { return scene_dir_; }

        /// Reset command history to an initial joint position [rad].
        ///
        /// The rest setpoint is re-clipped from the new (q, v). A failure
        /// there is reported by the next computeStep(), since callers treat
        /// reset() as infallible bookkeeping.
        void reset(const JointPosition& initial_command_rad);

        /// Name a joint goal [rad]. Fails if the goal is unusable, leaving
        /// the previous setpoint. In Track configuration this installs a
        /// rest state reference, so both modes share one QP path.
        [[nodiscard]] Result<void> setGoal(const JointPosition& goal_rad);

        /// Thread-safe latest target update. No MIR/QP/scene work on the caller.
        /// Regulate uses position only; MIR also uses target velocity/acceleration.
        [[nodiscard]] Result<void> updateTarget(const reference::TargetUpdate& target);
        [[nodiscard]] Result<void> updateTarget(const JointPosition& position, const JointPosition& velocity = {},
                                                const JointPosition& acceleration = {});

        /// Prepare without committing. MIR is generated synchronously from this
        /// cycle's target/command snapshot. The deprecated bool overload is a
        /// source compatibility wrapper with identical synchronous behavior.
        [[nodiscard]] Result<ControlStepResult> prepareStep();
        /// Cabinet deadline for reference generation + predictive geometry.
        /// A single MORA/HPIPM call is not preemptible; expiry rejects before commit.
        [[nodiscard]] Result<ControlStepResult> prepareStepWithBudget(double wall_budget_s);
        [[deprecated("Reference generation is synchronous; use prepareStep()")]] [[nodiscard]] Result<ControlStepResult>
        prepareStep(bool)
        {
            return prepareStep();
        }
        [[nodiscard]] Result<void> commitStep(const ControlStepResult& step);

        /// Offline diagnostics; call after configure(), never concurrently with stepping.
        void captureFirstRejectedQp(bool enabled)
        {
            if (mpc_) mpc_->captureFirstRejectedQp(enabled);
        }
        [[nodiscard]] const mpc::RejectedQpSnapshot* firstRejectedQp() const noexcept
        {
            return mpc_ ? mpc_->firstRejectedQp() : nullptr;
        }
        [[nodiscard]] mpc::ReplayMetrics replayRejectedQp(mpc::QpBackend backend, int max_iterations = 0,
                                                          double tolerance = 0.0) const
        {
            return mpc_ ? mpc_->replayRejectedQp(backend, max_iterations, tolerance) : mpc::ReplayMetrics{};
        }
        [[nodiscard]] Result<void> warmupReference();
        /// Caller thread, between committed steps: discard the HPIPM prediction
        /// seed without changing command q/v/a, reference, scene or workspace.
        [[nodiscard]] Result<void> resetPredictionWarmStart();

        /// Slow thread: offer one moving reference window (low-level entry).
        /// Validated against the robot limit and the previous accepted
        /// sequence / source time; the newest window wins, older pending
        /// windows are dropped and counted. Returns the rejection reason;
        /// nothing touches the QP or MORA here. Needs configure() with
        /// reference_strategy == ReferenceStrategy::kExternalWindow.
        [[nodiscard]] reference::ReferenceRejectReason submitTrackReference(reference::NominalWindow window);

        /// Mailbox counters for the moving reference (submitted / accepted /
        /// dropped / applied / per-reason rejects, last accepted sequence).
        [[nodiscard]] reference::NominalReferenceDiagnostics trackReferenceDiagnostics() const;

        /// Reference strategy currently being executed.
        [[nodiscard]] ReferencePolicy referencePolicy() const noexcept { return reference_policy_; }

        /// Combined status: reference policy plus the last committed window's diagnostics.
        [[nodiscard]] RuntimeStatus runtimeStatus() const noexcept;

        /// Optional servo observation [rad] for logging / future closed-loop terms.
        void pushServoObservation(const JointPosition& servo_rad, uint32_t time_stamp_ms = 0);
        [[nodiscard]] Result<void> setServoPrediction(const estimation::ServoPredictionState& state);
        /// Optional C++ synchronous executor, installed outside a running loop.
        [[nodiscard]] Result<void> setFeedbackStageExecutor(mpc::FeedbackStageExecutor);
        [[nodiscard]] const estimation::ServoPredictionState& servoPrediction() const noexcept { return servo_prediction_; }
        [[nodiscard]] mpc::FeedbackQpDiagnostics feedbackQpDiagnostics() const noexcept
        {
            auto diagnostics=feedback_mpc_?feedback_mpc_->diagnostics():mpc::FeedbackQpDiagnostics{};
            diagnostics.stationary_seed_refreshes=feedback_seed_refreshes_;
            return diagnostics;
        }

        /// Run one control step: query → MPC → safety → commit the cubic's
        /// analytic end state.
        [[nodiscard]] Result<ControlStepResult> computeStep();

        /// Smallest raw barrier (signed distance minus air gap) at a command
        /// position [rad], over environment and self pairs inside the
        /// activation distance.
        ///
        /// The QP only constrains the coarse guide target, so a batch sender needs
        /// this to prove the 1 ms samples it is about to put on the wire are
        /// also clear. Returns infinity when CbfConfig::enabled is false.
        /// Not RT-safe: MORA allocates.
        [[nodiscard]] Result<double> barrierAt(const JointPosition& command_rad);

        /// Barrier and true signed clearance from one geometry query. The CBF
        /// uses h; negative signed_distance_m means actual penetration.
        [[nodiscard]] Result<BarrierClearance> barrierClearanceAt(const JointPosition& command_rad);

        /// Move a non-controlled arm of a multi-robot scene to a command
        /// position [rad], so CBF queries see arm-arm clearance against its
        /// real current pose. The scene must have been loaded with
        /// SceneLoaderOptions::controlled_arm_index pointing at another arm.
        /// The conversion goes through this arm's model, so the external arm
        /// is assumed to share the command joint semantics (e.g. a mirrored
        /// twin). Call once per control window, on the same thread as
        /// computeStep().
        [[nodiscard]] Result<void> setExternalRobotJoints(std::size_t arm_index, const JointPosition& command_rad,
                                                          const JointPosition& velocity_rad_s);

        /// Access subsystems for advanced use.
        [[nodiscard]] const MicroiMPCConfig& config() const noexcept { return config_; }
        [[nodiscard]] robot_model::RobotModelAdapter& model() noexcept { return model_; }
        [[nodiscard]] estimation::StateEstimator& estimator() noexcept { return estimator_; }
        [[nodiscard]] reference::ReferenceBuffer& reference() noexcept { return reference_; }
        [[nodiscard]] const reference::ReferenceBuffer& reference() const noexcept { return reference_; }

        [[nodiscard]] bool isConfigured() const noexcept { return mpc_ != nullptr && safety_ != nullptr; }
        /// Whether barrierAt() and the QP's CBF rows are live.
        [[nodiscard]] bool cbfEnabled() const noexcept { return config_.cbf.enabled; }
        [[nodiscard]] bool hasGoal() const noexcept { return has_goal_; }
        [[nodiscard]] const JointPosition& goal() const noexcept { return goal_; }
        /// Offline diagnostics only. Copies the accepted prediction, including
        /// its unexecuted tail; invalidated by the next prepare/reset/configure.
        /// No snapshot is retained or copied unless explicitly enabled.
        void capturePredictionForAudit(bool enabled) { capture_prediction_ = enabled; audit_prediction_.reset(); }
        [[nodiscard]] const mpc::MpcOutput* lastPredictionForAudit() const noexcept
        { return audit_prediction_ ? &*audit_prediction_ : nullptr; }

       private:
        [[nodiscard]] Result<void> installRegulateReference();
        /// Install a rest setpoint as the reference: one static setpoint in
        /// Regulate, a zero-derivative state sequence in PSF.
        void installRestSetpointReference(const JointPosition& q_s);
        /// Rest-reachable hold at the current command or external endpoint anchor.
        void installHoldReference();
        /// Apply a drained mailbox window to the reference buffer and select
        /// the PSF policy.
        void installTrackReference(const std::shared_ptr<const reference::NominalWindow>& window);
        void rebuildMpc();
        [[nodiscard]] Result<void> collectCbfRows();
        reference::CommandSnapshot commandSnapshot() const;
        [[nodiscard]] Result<void> refreshTargetReference();
        /// SCP pass: re-query geometry at each constrained knot of `plan` and
        /// attach per-step (h, grad, anchor) to the active rows. Returns how
        /// many (row, step) pairs were refreshed; 0 means nothing changed.
        [[nodiscard]] Result<int> reanchorCbfRows(const mpc::MpcOutput& plan);
        [[nodiscard]] Result<mpc::MpcOutput> computePredictionGeometry(
            size_t reference_index, std::chrono::steady_clock::time_point cycle_begin, double wall_budget_s);
        [[nodiscard]] Result<mpc::MpcOutput> computeFeedbackPredictionGeometry(
            size_t reference_index, std::chrono::steady_clock::time_point cycle_begin, double wall_budget_s);
        /// Lazily create the dynamic-obstacle mailbox from the scene's device
        /// list, or extend an existing one with `id`.
        [[nodiscard]] Result<void> ensureDynamicMailbox(const std::string& id);

        MicroiMPCConfig config_{};
        bool capture_prediction_ = false;
        std::optional<mpc::MpcOutput> audit_prediction_;
        robot_model::RobotModelAdapter model_;
        estimation::StateEstimator estimator_;
        reference::ReferenceBuffer reference_;
        std::unique_ptr<mpc::MPCSolver> mpc_;
        std::unique_ptr<mpc::FeedbackMpcSolver> feedback_mpc_;
        estimation::ServoPredictionState servo_prediction_;
        std::optional<mpc::FeedbackTrajectory> feedback_plan_;
        std::uint64_t feedback_plan_sequence_ = 0;
        std::uint64_t feedback_seed_refreshes_ = 0;
        std::vector<mpc::FeedbackGeometrySample> feedback_geometry_samples_, feedback_trial_samples_;
        std::vector<mpc::FeedbackGeometrySample> feedback_best_samples_, feedback_prefix_samples_;
        std::unique_ptr<safety::SafetyLimiter> safety_;
        cbf::CbfConstraintBuilder cbf_builder_{};
        std::vector<cbf::CbfRow> cbf_rows_;
        /// Reused by barrierClearanceAt() so the send-path gate does not
        /// allocate.
        std::vector<collision::ContactRow> barrier_scratch_;
        /// Scratch for the SCP re-anchor queries, one knot at a time.
        std::vector<cbf::CbfRow> scp_scratch_;
        std::vector<mpc::GeometryKnot> prediction_anchors_, prediction_candidate_, prediction_correction_base_;
        std::unique_ptr<collision::CollisionQuery> query_;
        std::shared_ptr<collision::PredictionGeometryProvider> prediction_geometry_provider_;
        collision::PredictionGeometryValidation prediction_geometry_validation_ =
            collision::PredictionGeometryValidation::kOriginal;
        std::vector<collision::CollisionQuery::FullGeometryStamp> prediction_original_candidate_, prediction_original_accepted_;
        /// Pose mailbox; created by loadScene() when the scene has
        /// dynamic devices. submit() runs on the slow thread, drain() at the
        /// top of computeStep().
        std::unique_ptr<collision::DynamicObstacleMailbox> dynamic_mailbox_;
        JointPosition goal_{};
        bool has_goal_ = false;
        double min_barrier_h_ = std::numeric_limits<double>::infinity();
        /// Whether the last collectCbfRows() found opposing active gradients.
        bool opposing_rows_ = false;
        /// Deferred failure from a replan inside the void reset(); surfaced by
        /// computeStep() so a stale setpoint is never tracked silently.
        Result<void> goal_status_ = Result<void>::success();

        /// Moving-reference mailbox (external sampled windows only). Created by
        /// configure() for ReferenceStrategy::kExternalWindow; submit() runs on
        /// the slow thread, drain() at the top of computeStep().
        std::unique_ptr<reference::NominalReferenceMailbox> track_mailbox_;
        /// Runtime view of the applied reference for diagnostics.
        ReferencePolicy reference_policy_ = ReferencePolicy::kRegulate;
        bool has_track_reference_ = false;
        /// First future sample: starts at 1; advances only on external-window commit.
        std::size_t track_index_ = 0;
        bool track_landing_ = false;
        std::uint64_t track_sequence_ = 0;
        double track_source_time_s_ = 0.0;
        JointPosition hold_anchor_{};
        bool has_hold_anchor_ = false;

        /// Last committed window's diagnostics for runtimeStatus().
        double last_reference_age_s_ = 0.0;
        double last_reference_deviation_rad_ = 0.0;
        double last_max_slack_ = 0.0;
        std::uint64_t last_reference_sequence_ = 0;
        std::string scene_dir_;
        std::unique_ptr<reference::TargetReferenceGenerator> target_generator_;
        std::uint64_t command_sequence_ = 0;
        std::uint64_t applied_target_sequence_ = 0;
        std::uint64_t seed_command_sequence_ = 0;
        reference::MirRealtimeSource::Diagnostics mir_diagnostics_{};
        bool pending_step_ = false;
        /// Numerical initialization policy for this target, owned by this
        /// controller instance. It never selects a command or bypasses gates.
        bool prediction_nonlinear_recovery_ = false;
        ControlStepResult pending_result_{};
    };

}  // namespace microi_mpc
