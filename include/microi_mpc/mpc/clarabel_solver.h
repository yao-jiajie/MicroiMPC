/*
 * microi_mpc - Optional Clarabel backend for the window QP
 *
 * Compiled only when MICROI_MPC_HAS_CLARABEL is defined (see
 * MICROI_MPC_BUILD_CLARABEL in CMakeLists.txt). This is an experiment /
 * comparison backend: OSQP stays the product default, and this class is a
 * one-shot solver -- it keeps no warm start and rebuilds the Clarabel problem
 * every cycle. Clarabel's own update_* API is not used here because the
 * finite/infinite bound pattern of the window QP changes as CBF rows activate.
 */

#pragma once

#ifdef MICROI_MPC_HAS_CLARABEL

#include <Eigen/Sparse>
#include <memory>

#include "microi_mpc/error.h"
#include "microi_mpc/mpc/osqp_solver.h"

namespace microi_mpc::mpc
{

    /// Solves min 1/2 x' P x + q' x subject to l <= A x <= u, once per call.
    ///
    /// The bounds are mapped onto Clarabel's nonnegative cone: one row for each
    /// finite upper bound (a'x <= u) and one negated row for each finite lower
    /// bound (-a'x <= -l); rows with both sides infinite are dropped and equal
    /// finite sides produce both rows. P is passed as built (full symmetric);
    /// Clarabel reads its upper triangle.
    class ClarabelSolver
    {
       public:
        /// IPM knobs. `max_iterations` and the tolerance mirror MpcConfig so a
        /// run can be compared with the OSQP path knob for knob.
        struct Options
        {
            int max_iterations = 200;
            double tolerance = 1e-8;
            bool equilibrate = true;
            bool verbose = false;
        };

        ClarabelSolver();
        ~ClarabelSolver();

        ClarabelSolver(const ClarabelSolver &) = delete;
        ClarabelSolver &operator=(const ClarabelSolver &) = delete;

        void setOptions(const Options &options) noexcept;

        [[nodiscard]] Result<Eigen::VectorXd> solve(const Eigen::SparseMatrix<double> &P,
                                                    const Eigen::VectorXd &q,
                                                    const Eigen::SparseMatrix<double> &A,
                                                    const Eigen::VectorXd &l,
                                                    const Eigen::VectorXd &u);

        /// Diagnostics from the most recent solve(). `status` is Clarabel's
        /// SolverStatus cast to int; `converged` is true only for Solved (not
        /// AlmostSolved), because barrier rows are checked against it.
        [[nodiscard]] const SolveInfo &lastSolveInfo() const noexcept;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

}  // namespace microi_mpc::mpc

#endif  // MICROI_MPC_HAS_CLARABEL
