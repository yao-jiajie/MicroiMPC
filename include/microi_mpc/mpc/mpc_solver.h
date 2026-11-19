/*
 * microi_mpc - Position-level MPC
 */

#pragma once

#include <Eigen/SparseCore>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/error.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/mpc_config.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::mpc
{
    /// HPIPM stopping codes do not certify primal infeasibility. Affine
    /// infeasibility below is reported only when a row cannot hold in its box.
    enum class PredictionQpFailure
    {
        kNone, kInvalidProblem, kTrustBounds, kAffineInfeasible,
        kIterationLimit, kMinimumStep, kNumerical, kOutputValidation
    };
    /// One knot's geometry queried at anchor, before any brake adjustment.
    struct GeometryKnot
    {
        JointPosition anchor{};
        std::vector<cbf::CbfRow> rows;
    };

    struct QpRowResidual
    {
        int row = -1;
        int axis = -1;
        int knot = -1;
        const char* quantity = "";
        double physical_violation = 0.0;
        double tolerance = 0.0;
    };

    /// Offline diagnostic capture; opt-in, allocates only on first rejection.
    /// Matrices are exactly those passed to the solver (P stores its upper triangle).
    struct RejectedQpSnapshot
    {
        Eigen::SparseMatrix<double> P, A;
        Eigen::VectorXd q, l, u, raw_solution, output_solution, row_physical_scale;
        JointPosition initial_position{}, initial_velocity{}, initial_acceleration{}, jerk_scale{};
        MpcConfig config;
        robot_model::JointLimit limits;
        double slack_scale = 1.0;
        double barrier_scale = 1.0;
        int status = 0;
        int iterations = 0;
        double primal_residual = 0.0;
        double dual_residual = 0.0;
        std::string reason;
    };

    /// Outcome of re-solving a captured rejected QP with a chosen backend.
    /// Diagnostics only: nothing here is committed to the command state.
    struct ReplayMetrics
    {
        bool ran = false;
        int status = 0;
        int iterations = 0;
        double solve_time_ms = 0.0;
        /// Worst hard q/v/a/j row violation after solving [rad-family SI].
        double kinematic_violation = 0.0;
        const char* kinematic_quantity = "";
        int kinematic_row = -1;
        /// Worst barrier/slack row violation including the returned slack [m].
        double barrier_violation = 0.0;
        double max_slack = 0.0;
    };

    /// Position-level MPC output for one control step.
    struct MpcOutput
    {
        JointPosition next_command{};
        /// Constant jerk the QP chose for the first window, clipped to the
        /// jerk box after solving. The command above is the cubic it defines
        /// evaluated at the end of that window, so a batch sender fills the
        /// window from this instead of re-deriving one.
        JointPosition next_jerk{};
        /// Predicted command position and velocity at each knot k = 1..N of
        /// the plan just solved (physical units). Used by the runtime's SCP
        /// pass to re-query geometry at the knots the rows will constrain.
        std::vector<JointPosition> predicted_knots;
        std::vector<JointPosition> predicted_velocities;
        std::vector<JointPosition> predicted_accelerations;
        std::vector<JointPosition> predicted_jerks;
        double objective_value = 0.0;
        /// Native rollout's maximum normalized violation of inset knot/input boxes.
        /// The shifted initial guess need not satisfy those boxes.
        double max_box_violation = 0.0;
        /// Maximum amount beyond the nominal inset over all joints/knots,
        /// in rad, rad/s, rad/s^2. Not a physical-limit violation or slack.
        std::array<double,3> inset_bound_violation{};
        bool projected_geometry_correction = false;
        int geometry_iterations = 0;
        int geometry_queries = 0;
        bool geometry_converged = false;
        double min_geometry_h = std::numeric_limits<double>::infinity();
        bool solver_success = false;
        PredictionQpFailure prediction_failure = PredictionQpFailure::kNone;
        int feasibility_restorations = 0;
        int seed_tail_restorations = 0;
        int working_set_updates = 0;
        int geometry_backtracks = 0;
        int nonlinear_restorations = 0;
        bool nonlinear_recovery_active = false;
        bool recovery_accepted_without_descent = false;
        double geometry_step_length = 1.0;
        bool reused_feasible_seed = false;
        double solve_time_ms = 0.0;

        /// Model dof the output was computed for (JointLimit::dof).
        std::size_t dof = 0;

        /// Largest CBF slack in the solution [m]. A finite-weight objective can
        /// return positive slack even when a zero-slack solution exists.
        /// Report it separately from numerical row residuals; acceptance does
        /// not prove geometric clearance.
        double max_slack = 0.0;

        /// Smallest predicted clearance over the constrained steps [m], using
        /// the linearized barrier. Infinite when no CBF row was enforced.
        double min_predicted_h = std::numeric_limits<double>::infinity();

        /// CBF rows actually enforced this step.
        int active_cbf_rows = 0;

        /// Solver iterations and convergence diagnostic, separate from acceptance.
        int solver_iterations = 0;
        bool solver_converged = false;

        /// Solver status and scaled primal residual. Neither alone determines
        /// physical feasibility; a capped solve is not proof of conditioning issues.
        int solver_status = 0;
        double solver_primal_residual = 0.0;

        /// Max |w / j_max| over the horizon, before the decode clamp. >1 means
        /// ADMM left the jerk box and the fill would have used an illegal w.
        double max_w_tilde = 0.0;
        /// Same, but only the first window (the six values that get played).
        double max_w0_tilde = 0.0;
        /// Horizon jerk decisions with |w_tilde| > 1 before clamp.
        int n_w_outside = 0;
        QpRowResidual raw_worst_row;
        QpRowResidual output_worst_row;
        /// Applied per-window tangent target norm ||d_perp|| [rad] of the
        /// experimental nullspace cost; 0 when it is off or has no active row.
        double tangent_cost_norm_rad = 0.0;
    };

    /// Joint-space position MPC over the command trajectory.
    ///
    /// The condensed backends decide the sequence of per-window constant jerks,
    /// optionally followed by one slack per reserved CBF row. Velocity,
    /// acceleration and jerk limits are imposed on the analytically integrated
    /// state of the resulting cubic command sequence.
    ///
    /// CBF rows and their slack variables are reserved at construction
    /// (CbfConfig::max_rows) because the QP sparsity structure cannot change
    /// afterwards. SafetyRowsConfig::hard_knots and DecayRowsConfig::hard_knots
    /// select which prediction rows may use the per-contact shared slack.
    /// HPIPM instead keeps a native state/input chain and accepts per-knot
    /// GeometryKnot data with hard inequalities, without relaxation variables.
    class MPCSolver
    {
       public:
        MPCSolver(MpcConfig config, robot_model::JointLimit limit, cbf::CbfConfig cbf = {},
                  NullspaceCostConfig nullspace_cost = {});
        ~MPCSolver();

        MPCSolver(const MPCSolver&) = delete;
        MPCSolver& operator=(const MPCSolver&) = delete;

        /// Compute next command position given current state and reference.
        ///
        /// `cbf_rows` must already be finalized by CbfConstraintBuilder: h is the
        /// brake-aware margin; raw_h and its gradient preserve geometry for hard
        /// safety rows. Rows are ordered closest-first. Rows past
        /// CbfConfig::max_rows are ignored; rows with active == false are parked
        /// so they cannot influence the solution.
        [[nodiscard]] Result<MpcOutput> compute(const estimation::StateEstimator& estimator,
                                                const reference::ReferenceBuffer& reference,
                                                size_t reference_start_index,
                                                const std::vector<cbf::CbfRow>& cbf_rows = {});

        /// Prediction steps carrying a safety row, counted from the current
        /// command (k = 1 is the first predicted step). Empty when CBF is off.
        [[nodiscard]] const std::vector<int>& constrainedSteps() const noexcept;

        /// Native-HPIPM path: initialize from the previous numerical plan or
        /// zero jerk, always repropagating from the actual command state.
        [[nodiscard]] Result<MpcOutput> initialPrediction(const estimation::StateEstimator& estimator,
                                                         const reference::ReferenceBuffer& reference, size_t start);
        void resetPredictionWarmStart() noexcept;
        [[nodiscard]] Result<MpcOutput> computePrediction(const estimation::StateEstimator& estimator,
                                                         const reference::ReferenceBuffer& reference, size_t start,
                                                         const std::vector<GeometryKnot>& geometry,
                                                         double trust_region_rad, bool feasibility_only = false);
        [[nodiscard]] Result<MpcOutput> restorePredictionTail(const estimation::StateEstimator&,
            const MpcOutput&, const reference::ReferenceBuffer&, size_t start,
            const std::vector<GeometryKnot>&, double trust_region_rad);
        [[nodiscard]] Result<MpcOutput> projectPrediction(const estimation::StateEstimator&,
            const MpcOutput&, const reference::ReferenceBuffer&, size_t start,
            const std::vector<GeometryKnot>&, double trust_region_rad);
        [[nodiscard]] Result<MpcOutput> dampPrediction(const MpcOutput& base, const MpcOutput& proposal,
            const reference::ReferenceBuffer&, size_t start, const std::vector<GeometryKnot>&,
            double trust_region_rad, double fraction);
        /// Preserve the accepted SCP step as the next primal seed; no command commit.
        [[nodiscard]] Result<void> retainPrediction(const MpcOutput&);

        /// Diagnostic/offline use only. Not thread-safe with compute().
        /// Enabling clears an earlier capture; no file I/O occurs in compute().
        void captureFirstRejectedQp(bool enabled);
        [[nodiscard]] const RejectedQpSnapshot* firstRejectedQp() const noexcept;

        /// Re-solve the captured rejected QP with `backend`, cold, and report
        /// physical row violations. With max_iterations == 0 the snapshot's
        /// configured cap is used; tolerance <= 0 uses its eps_abs. Diagnostics
        /// only: no state, warm start or solver workspace is carried over.
        [[nodiscard]] ReplayMetrics replayRejectedQp(QpBackend backend, int max_iterations = 0,
                                                     double tolerance = 0.0) const;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

}  // namespace microi_mpc::mpc
