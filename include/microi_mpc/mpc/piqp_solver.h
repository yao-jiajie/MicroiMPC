/*
 * microi_mpc - PIQP backend for the window QP
 *
 * PIQP (BSD-2, vendored under thirdparty/piqp) solves
 *
 *   min 1/2 x' P x + q' x
 *   s.t. h_l <= G x <= h_u,  x_l <= x <= x_u
 *
 * so MIM's l <= A x <= u maps one row to one range row with no cone row
 * doubling; the open side of a one-sided CBF row is PIQP_INF. The MIM
 * formulation carries the jerk box as rows today, so x_l/x_u stay unused.
 */

#pragma once

#include <Eigen/Sparse>
#include <memory>

#include "microi_mpc/error.h"
#include "microi_mpc/mpc/osqp_solver.h"  // SolveInfo

namespace microi_mpc::mpc
{

    /// Solves min 1/2 x' P x + q' x subject to l <= A x <= u, once per call.
    class PiqpSolver
    {
       public:
        /// IPM knobs mirroring the other backends so a run can be compared
        /// knob for knob. PIQP's stopping test is eps_abs + eps_rel * scale.
        struct Options
        {
            int max_iterations = 200;
            double eps_abs = 1e-6;
            double eps_rel = 1e-6;
            bool verbose = false;
        };

        PiqpSolver();
        ~PiqpSolver();

        PiqpSolver(const PiqpSolver&) = delete;
        PiqpSolver& operator=(const PiqpSolver&) = delete;

        void setOptions(const Options& options) noexcept;

        /// Diagnostics from the most recent solve(). `status` is the PIQP
        /// Status value; `converged` is true only for PIQP_SOLVED, because a
        /// MAX_ITER iterate only satisfies the rows asymptotically.
        [[nodiscard]] const SolveInfo& lastSolveInfo() const noexcept;

        [[nodiscard]] Result<Eigen::VectorXd> solve(const Eigen::SparseMatrix<double>& P, const Eigen::VectorXd& q,
                                                    const Eigen::SparseMatrix<double>& A, const Eigen::VectorXd& l,
                                                    const Eigen::VectorXd& u);

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

}  // namespace microi_mpc::mpc
