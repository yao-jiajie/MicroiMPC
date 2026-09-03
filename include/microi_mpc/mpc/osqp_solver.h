/*
 * microi_mpc - Minimal OSQP wrapper for position MPC
 */

#pragma once

#include <Eigen/Sparse>
#include <memory>
#include <vector>

#include "microi_mpc/error.h"

namespace microi_mpc::mpc
{

    /// What the last solve actually did. `converged == false` means the returned
    /// point is whatever the iteration had reached, which for a safety-critical
    /// row is the difference between a constraint being honoured and merely
    /// approximated, so callers on the RT path must check it.
    struct SolveInfo
    {
        int iterations = 0;
        int status = 0;  // OSQP status_val
        bool converged = false;
        double primal_residual = 0.0;
        double dual_residual = 0.0;
    };

    /// Accuracy / effort knobs, applied at setup().
    struct SolverOptions
    {
        int max_iterations = 200;
        bool polish = true;
        /// Superseded by MpcConfig::solver_eps_abs, which is where the reasoning
        /// lives. These defaults are OSQP's; the earlier note here -- that
        /// tightening them bought nothing -- was measured before the command
        /// step was nondimensionalized, and no longer holds: with the O(1)
        /// formulation the tolerance is what decides whether the returned
        /// command respects its own jerk row.
        double eps_abs = 1e-3;
        double eps_rel = 1e-3;

        /// Reuse the previous cycle's iterate. Normally a large win, but when the
        /// CBF rows change witness point the previous point is a bad guess, so it
        /// is a knob rather than a constant.
        bool warm_start = true;

        /// Ruiz equilibration passes. 0 disables OSQP's own scaling, which is the
        /// default here: with CBF rows the equilibrated problem needs an order of
        /// magnitude more iterations than the raw one. Measured on the C12A scene
        /// over 9 point-to-point motions (200 iterations), turning it off never
        /// lost clearance and on the worst pair
        /// turned a 51.2 mm penetration into 15.4 mm of clearance, while the
        /// corrections the safety limiter had to apply fell from 701 to 94 urad.
        /// The likely reason is the parked CBF rows: a reserved row carries only
        /// structural zeros plus its slack coefficient and free bounds, so it
        /// contributes no information but still gets equilibrated, and the row and
        /// column factors it produces distort the live rows.
        int scaling = 0;

        /// ADMM step size. `adaptive_rho` lets OSQP retune it mid-solve, which
        /// costs a KKT refactorization each time it fires.
        double rho = 0.1;
        bool adaptive_rho = true;
    };

    /// Solves min 1/2 x' P x + q' x subject to l <= A x <= u.
    class OsqpSolver
    {
       public:
        OsqpSolver();
        ~OsqpSolver();

        OsqpSolver(const OsqpSolver &) = delete;
        OsqpSolver &operator=(const OsqpSolver &) = delete;

        /// Setup problem. Sparse matrices must remain valid until solve.
        [[nodiscard]] Result<void> setup(const Eigen::SparseMatrix<double> &P, const Eigen::VectorXd &q,
                                         const Eigen::SparseMatrix<double> &A, const Eigen::VectorXd &l,
                                         const Eigen::VectorXd &u);

        /// Solve and return solution.
        [[nodiscard]] Result<Eigen::VectorXd> solve();

        /// Diagnostics from the most recent solve().
        [[nodiscard]] const SolveInfo &lastSolveInfo() const noexcept;

        /// Must be called before setup() to take effect.
        void setOptions(const SolverOptions &options) noexcept;

        /// Update linear cost and bounds without changing sparsity.
        [[nodiscard]] Result<void> update(const Eigen::VectorXd &q, const Eigen::VectorXd &l, const Eigen::VectorXd &u);

        /// Overwrite the numerical values of P and/or A; pass nullptr to leave
        /// one unchanged. The sparsity structure must still be the one setup()
        /// saw, so rows whose coefficients vary per cycle (CBF rows) have to be
        /// present at setup with all their potential nonzeros, written as 0 and
        /// bounded so they are trivially satisfied while unused.
        ///
        /// The structure is re-verified on every call: adding or dropping a
        /// nonzero is reported as an error rather than silently solving a
        /// different QP. A rejected call leaves the solver's data untouched.
        [[nodiscard]] Result<void> updateMatrixValues(const Eigen::SparseMatrix<double> *P,
                                                      const Eigen::SparseMatrix<double> *A);

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

}  // namespace microi_mpc::mpc
