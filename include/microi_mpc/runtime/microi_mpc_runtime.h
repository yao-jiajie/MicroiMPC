/*
 * microi_mpc - High-level runtime orchestration (offline / transport-ready)
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/error.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/mpc_config.h"
#include "microi_mpc/mpc/position_mpc.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/reference/stoppable_backup.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"
#include "microi_mpc/safety/safety_limiter.h"
#include "microi_mpc/types.h"

namespace microi_mpc
{

    /// Guide mode. Regulate and Track are selected by configuration and the
    /// reference input; Fallback is entered automatically when the moving
    /// reference is stale, exhausted, too far from the command or fails the
    /// brake-rollout check, and returns to Track only when a new reference
    /// re-joins from the actual command state.
    enum class ControlMode : std::uint8_t
    {
        /// Rest setpoint (SGR). The 0.2.0 behavior.
        kRegulate = 0,
        /// Moving nominal reference (0.3.0 Track).
        kTrack,
        /// Brake / hold after losing the Track reference.
        kFallback
    };

    [[nodiscard]] const char* controlModeToString(ControlMode mode) noexcept;

    /// Stoppable-goal regulation. Default on: each window tracks a rest point
    /// the horizon can reach and stop at. Off aims the QP at the raw setGoal()
    /// (the short-horizon overshoot form in docs/regulate.md §3).
    struct SgrConfig
    {
        bool enabled = true;
    };

    /// Moving-reference tracking (0.3.0 Track). Requires
    /// `mpc.reference_mode == mpc::ReferenceMode::kTrack`; a moving window is
    /// offered through submitTrackReference() and drained at the top of
    /// computeStep().
    struct TrackConfig
    {
        /// Enable the Track input and QP semantics. When false,
        /// submitTrackReference() is rejected and the runtime stays in
        /// Regulate.
        bool enabled = false;

        /// Command-vs-reference deviation budget [rad]. Above it the nominal
        /// is treated as infeasible: report, brake with the verified backup
        /// and wait for a new reference instead of pulling harder.
        double deviation_budget_rad = 0.05;

        /// Reference age [s] above which the nominal is stale: Fallback, stop
        /// tracking. Matches the dynamic-obstacle stale default (3 update
        /// periods at 5 Hz). 0 disables the stale stop: a precomputed window
        /// is then valid until it has been walked out, and only exhaustion
        /// starts the landing.
        double stale_after_s = 0.6;

        /// Plan a brake rollout from the committed endpoint of every Track
        /// window and accept the window only if it ends at rest inside the
        /// boxes. This is the recursive-safety check, not a proof.
        bool verify_backup = true;

        /// Cap on the brake rollout duration [s]. A stop that would take
        /// longer is "no verified backup".
        double backup_max_duration_s = 3.0;

        /// Collision-check the brake rollout through the loaded scene every N
        /// samples (0 = kinematic checks only). MORA allocates per query, so
        /// this is off by default; enabling it spends from the 16 ms budget.
        int backup_collision_stride = 0;

        /// Sample period of the backup rollout [s]. 0 defers to
        /// control_period.
        double backup_dt = 0.0;
    };

    /// Runtime configuration. Agilebot I/O is `transport::AgilebotRealtimeClient`
    /// plus `RealtimeLoop`, not this struct.
    struct MicroiMPCConfig
    {
        /// Control period [s] for the estimator, the limiter and the QP plant.
        /// 0 defers to mpc.dt. configure() normalizes both fields to the one
        /// value actually used, so the three consumers cannot drift apart.
        double control_period = constants::kAgilebotSegmentPeriodSeconds;
        SgrConfig sgr;
        TrackConfig track;
        mpc::MpcConfig mpc;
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
        JointPosition command_rad{};
        /// Constant jerk of the window the command ends; see mpc::MpcOutput.
        JointPosition jerk{};
        bool solver_success = false;
        double solve_time_ms = 0.0;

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

        /// Guide mode that produced this step.
        ControlMode mode = ControlMode::kRegulate;
        /// |command - reference| at the committed endpoint [rad]; 0 in
        /// Regulate. A value above TrackConfig::deviation_budget_rad moves the
        /// next window to Fallback.
        double nominal_error_rad = 0.0;
        /// Whether the brake rollout from this window's committed endpoint
        /// passed. Always true in Regulate; false means the window was
        /// rejected and a fallback/brake window was sent instead.
        bool backup_valid = true;
        /// Why the brake rollout was rejected; empty when it passed.
        std::string backup_message;
        /// Sequence and age of the applied moving reference. 0 in Regulate.
        std::uint64_t reference_sequence = 0;
        double reference_age_s = 0.0;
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

        /// Configure period / MPC / CBF and (re)create solver + limiter.
        /// CBF row capacity is fixed here; changing CbfConfig::max_rows later
        /// needs another configure().
        [[nodiscard]] Result<void> configure(const MicroiMPCConfig& config);

        /// Load a CNC scene and attach CollisionQuery. Required before
        /// computeStep() when CbfConfig::enabled is true.
        [[nodiscard]] Result<void> loadScene(const std::string& scene_dir,
                                             const collision::SceneLoaderOptions& options = {});

        [[nodiscard]] bool hasScene() const noexcept;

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

        /// Slow thread: offer one moving reference window (0.3.0 Track).
        /// Validated against the robot limit and the previous accepted
        /// sequence / source time; the newest window wins, older pending
        /// windows are dropped and counted. Returns the rejection reason;
        /// nothing touches the QP or MORA here. Needs configure() with
        /// track.enabled.
        [[nodiscard]] reference::ReferenceRejectReason submitTrackReference(reference::NominalWindow window);

        /// Mailbox counters for the moving reference (submitted / accepted /
        /// dropped / applied / per-reason rejects, last accepted sequence).
        [[nodiscard]] reference::NominalReferenceDiagnostics trackReferenceDiagnostics() const;

        /// Windows discarded because they could not re-join from the current
        /// command after a fallback (first sample farther than the deviation
        /// budget).
        [[nodiscard]] std::uint64_t trackRejoinRejections() const noexcept { return track_rejoin_rejections_; }

        /// Current guide mode; see ControlMode.
        [[nodiscard]] ControlMode controlMode() const noexcept { return mode_; }

        /// Optional servo observation [rad] for logging / future closed-loop terms.
        void pushServoObservation(const JointPosition& servo_rad, uint32_t time_stamp_ms = 0);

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

       private:
        [[nodiscard]] Result<void> installRegulateReference();
        /// Install a rest setpoint as the reference: one static setpoint in
        /// Regulate, a zero-derivative state sequence in Track.
        void installRestSetpointReference(const JointPosition& q_s);
        /// Static hold at the current command; the Fallback reference when no
        /// brake rollout can be verified.
        void installHoldReference();
        /// Switch to Fallback and install the verified brake rollout from the
        /// command state, or the static hold when planning fails.
        void enterFallback();
        /// Plan and (optionally) collision-check a brake rollout.
        [[nodiscard]] reference::BackupPlan planBackup(const JointPosition& position, const JointPosition& velocity,
                                                       const JointPosition& acceleration);
        /// Apply a drained mailbox window to the reference buffer and mode.
        void installTrackReference(const std::shared_ptr<const reference::NominalWindow>& window);
        void rebuildMpc();
        [[nodiscard]] Result<void> collectCbfRows();
        /// Lazily create the dynamic-obstacle mailbox from the scene's device
        /// list, or extend an existing one with `id`.
        [[nodiscard]] Result<void> ensureDynamicMailbox(const std::string& id);

        MicroiMPCConfig config_{};
        robot_model::RobotModelAdapter model_;
        estimation::StateEstimator estimator_;
        reference::ReferenceBuffer reference_;
        std::unique_ptr<mpc::PositionMpc> mpc_;
        std::unique_ptr<safety::SafetyLimiter> safety_;
        cbf::CbfConstraintBuilder cbf_builder_{};
        std::vector<cbf::CbfRow> cbf_rows_;
        /// Reused by barrierClearanceAt() so the send-path gate does not
        /// allocate.
        std::vector<collision::ContactRow> barrier_scratch_;
        std::unique_ptr<collision::CollisionQuery> query_;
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

        /// Moving-reference mailbox (Track). Created by configure() when
        /// track.enabled; submit() runs on the slow thread, drain() at the top
        /// of computeStep().
        std::unique_ptr<reference::NominalReferenceMailbox> track_mailbox_;
        reference::StoppableBackup backup_;
        ControlMode mode_ = ControlMode::kRegulate;
        bool has_track_reference_ = false;
        /// Walk position inside the installed moving reference, in samples
        /// committed (one per control window).
        std::size_t track_index_ = 0;
        std::size_t fallback_index_ = 0;
        /// True once the moving reference has been walked to its end and the
        /// runtime is only converging on its fixed endpoint. This is a normal
        /// ending: the reference is re-projected through the SGR rest interval
        /// every window until the command settles, and a fresh window
        /// re-enters Track.
        bool track_landing_ = false;
        std::uint64_t track_sequence_ = 0;
        double track_source_time_s_ = 0.0;
        std::uint64_t track_rejoin_rejections_ = 0;
        /// Fixed rest point the emergency hold aims at. Anchored once (at
        /// fallback entry or when a brake profile ends) and re-projected
        /// through the SGR rest-reachable interval each window; re-anchoring
        /// it to the current command would let the QP walk the target and
        /// never kill velocity.
        JointPosition hold_anchor_{};
        bool has_hold_anchor_ = false;

        std::string scene_dir_;
    };

}  // namespace microi_mpc
