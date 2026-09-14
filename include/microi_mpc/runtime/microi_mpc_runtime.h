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
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"
#include "microi_mpc/safety/safety_limiter.h"
#include "microi_mpc/types.h"

namespace microi_mpc
{

    /// Stoppable-goal regulation. Default on: each window tracks a rest point
    /// the horizon can reach and stop at. Off aims the QP at the raw setGoal()
    /// (the short-horizon overshoot form in docs/regulate.md §3).
    struct SgrConfig
    {
        bool enabled = true;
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
        /// the previous setpoint.
        [[nodiscard]] Result<void> setGoal(const JointPosition& goal_rad);

        /// Optional servo observation [rad] for logging / future closed-loop terms.
        void pushServoObservation(const JointPosition& servo_rad, uint32_t time_stamp_ms = 0);

        /// Run one control step: query → MPC → safety → pushCommand.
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
        /// Reused by barrierAt() so the send-path gate does not allocate.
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

        std::string scene_dir_;
    };

}  // namespace microi_mpc
