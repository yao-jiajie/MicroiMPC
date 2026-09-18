/*
 * microi_mpc - Position-level MPC
 */

#pragma once

#include <limits>
#include <memory>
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

    /// Position-level MPC output for one control step.
    struct MpcOutput
    {
        JointPosition next_command{};
        /// Constant jerk the QP chose for the first window, clipped to the
        /// jerk box after OSQP. The command above is the cubic it defines
        /// evaluated at the end of that window, so a batch sender fills the
        /// window from this instead of re-deriving one.
        JointPosition next_jerk{};
        /// Predicted command position and velocity at each knot k = 1..N of
        /// the plan just solved (physical units). Used by the runtime's SCP
        /// pass to re-query geometry at the knots the rows will constrain.
        std::vector<JointPosition> predicted_knots;
        std::vector<JointPosition> predicted_velocities;
        bool solver_success = false;
        double solve_time_ms = 0.0;

        /// Largest CBF slack in the solution [m]. Anything above 0 means a
        /// barrier had to be violated to stay within the kinematic limits, and
        /// is a genuine alarm: log it, and consider slowing down or stopping.
        double max_slack = 0.0;

        /// Smallest predicted clearance over the constrained steps [m], using
        /// the linearized barrier. Infinite when no CBF row was enforced.
        double min_predicted_h = std::numeric_limits<double>::infinity();

        /// CBF rows actually enforced this step.
        int active_cbf_rows = 0;

        /// ADMM iterations, and whether they converged. A non-converged solve
        /// satisfies the CBF rows only approximately, so treat it like slack.
        int solver_iterations = 0;
        bool solver_converged = false;

        /// OSQP status_val, and the primal residual it stopped at. These separate
        /// the two ways a solve can be untrustworthy -- out of iterations versus
        /// an empty constraint set -- which need opposite responses: the first is
        /// a conditioning problem, the second means the state is already lost.
        int solver_status = 0;
        double solver_primal_residual = 0.0;

        /// Max |w / j_max| over the horizon, before the decode clamp. >1 means
        /// ADMM left the jerk box and the fill would have used an illegal w.
        double max_w_tilde = 0.0;
        /// Same, but only the first window (the six values that get played).
        double max_w0_tilde = 0.0;
        /// Horizon jerk decisions with |w_tilde| > 1 before clamp.
        int n_w_outside = 0;
        /// Applied per-window tangent target norm ||d_perp|| [rad] of the
        /// experimental nullspace cost; 0 when it is off or has no active row.
        double tangent_cost_norm_rad = 0.0;
    };

    /// Joint-space position MPC over the command trajectory.
    ///
    /// The decision variable is the sequence of per-window constant jerks,
    /// optionally followed by one slack per reserved CBF row. Velocity,
    /// acceleration and jerk limits are imposed on the analytically integrated
    /// state of the resulting cubic command sequence.
    ///
    /// CBF rows are reserved at construction (CbfConfig::max_rows) because the
    /// QP sparsity structure cannot change afterwards. With max_rows == 0 no
    /// slack variable and no barrier row exists at all, and the QP is the
    /// plain Regulate problem.
    class PositionMpc
    {
       public:
        PositionMpc(MpcConfig config, robot_model::JointLimit limit, cbf::CbfConfig cbf = {},
                    NullspaceCostConfig nullspace_cost = {});
        ~PositionMpc();

        PositionMpc(const PositionMpc&) = delete;
        PositionMpc& operator=(const PositionMpc&) = delete;

        /// Compute next command position given current state and reference.
        ///
        /// `cbf_rows` must already be finalized by CbfConstraintBuilder: h is the
        /// brake-aware margin and the rows are ordered closest-first. Rows past
        /// CbfConfig::max_rows are ignored; rows with active == false are parked
        /// so they cannot influence the solution.
        [[nodiscard]] Result<MpcOutput> compute(const estimation::StateEstimator& estimator,
                                                const reference::ReferenceBuffer& reference,
                                                size_t reference_start_index,
                                                const std::vector<cbf::CbfRow>& cbf_rows = {});

        /// Prediction steps carrying a safety row, counted from the current
        /// command (k = 1 is the first predicted step). Empty when CBF is off.
        [[nodiscard]] const std::vector<int>& constrainedSteps() const noexcept;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

}  // namespace microi_mpc::mpc
