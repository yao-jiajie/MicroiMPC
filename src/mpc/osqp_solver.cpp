#include "microi_mpc/mpc/osqp_solver.h"

#include <osqp/osqp.h>

#include <string>
#include <utility>

namespace microi_mpc::mpc
{

    struct OsqpSolver::Impl
    {
        OSQPSolver *solver = nullptr;
        OSQPSettings *settings = nullptr;
        OSQPCscMatrix *P = nullptr;
        OSQPCscMatrix *A = nullptr;
        OSQPFloat *q = nullptr;
        OSQPFloat *l = nullptr;
        OSQPFloat *u = nullptr;
        OSQPInt n = 0;
        OSQPInt m = 0;
        SolveInfo info{};
        SolverOptions options{};
    };

    namespace
    {
        void freeCsc(OSQPCscMatrix *csc);
    }

    OsqpSolver::OsqpSolver() : impl_(std::make_unique<Impl>()) {}

    OsqpSolver::~OsqpSolver()
    {
        if (impl_->solver != nullptr)
        {
            osqp_cleanup(impl_->solver);
        }
        if (impl_->settings != nullptr)
        {
            delete impl_->settings;
        }
        freeCsc(impl_->P);
        freeCsc(impl_->A);
        delete[] impl_->q;
        delete[] impl_->l;
        delete[] impl_->u;
    }

    namespace
    {

        /// Copy an Eigen vector into an OSQP-owned raw buffer. The caller has
        /// already checked the sizes.
        void copyToRaw(const Eigen::VectorXd &src, OSQPFloat *dst, OSQPInt n)
        {
            for (OSQPInt i = 0; i < n; ++i)
            {
                dst[i] = src[i];
            }
        }

        OSQPCscMatrix *eigenSparseToCsc(const Eigen::SparseMatrix<double> &mat, bool upper_triangular_only = false)
        {
            const auto rows = static_cast<OSQPInt>(mat.rows());
            const auto cols = static_cast<OSQPInt>(mat.cols());

            // Count nonzeros after optional filtering.
            OSQPInt nnz = 0;
            for (int k = 0; k < mat.outerSize(); ++k)
            {
                for (Eigen::SparseMatrix<double>::InnerIterator it(mat, k); it; ++it)
                {
                    if (upper_triangular_only && it.row() > it.col())
                    {
                        continue;
                    }
                    ++nnz;
                }
            }

            auto *csc = new OSQPCscMatrix;
            csc->m = rows;
            csc->n = cols;
            csc->nzmax = nnz;
            csc->nz = -1;    // -1 marks compressed-column, not triplet, form
            csc->owned = 0;  // p/i/x are ours; OSQP must not free them
            csc->x = new OSQPFloat[nnz];
            csc->i = new OSQPInt[nnz];
            csc->p = new OSQPInt[cols + 1];

            OSQPInt idx = 0;
            for (OSQPInt col = 0; col < cols; ++col)
            {
                csc->p[col] = idx;
                for (Eigen::SparseMatrix<double>::InnerIterator it(mat, col); it; ++it)
                {
                    if (upper_triangular_only && it.row() > it.col())
                    {
                        continue;
                    }
                    csc->x[idx] = it.value();
                    csc->i[idx] = static_cast<OSQPInt>(it.row());
                    ++idx;
                }
            }
            csc->p[cols] = nnz;
            return csc;
        }

        void freeCsc(OSQPCscMatrix *csc)
        {
            if (csc == nullptr)
            {
                return;
            }
            delete[] csc->x;
            delete[] csc->i;
            delete[] csc->p;
            delete csc;
        }

        /// Rewrite csc->x from mat while checking that the pattern is unchanged.
        /// Walks in the same order as eigenSparseToCsc so P's lower triangle is
        /// skipped identically. On mismatch csc->x may be partly written, which
        /// is harmless: every accepted call rewrites all of it, and a rejected
        /// call never reaches osqp_update_data_mat.
        Result<void> refreshCscValues(const Eigen::SparseMatrix<double> &mat, OSQPCscMatrix *csc,
                                      bool upper_triangular_only, const char *what)
        {
            if (mat.rows() != csc->m || mat.cols() != csc->n)
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             std::string(what) + " dimensions differ from setup");
            }

            OSQPInt idx = 0;
            for (OSQPInt col = 0; col < csc->n; ++col)
            {
                if (csc->p[col] != idx)
                {
                    return Result<void>::failure(ErrorCode::kInvalidArgument,
                                                 std::string(what) + " sparsity changed since setup");
                }
                for (Eigen::SparseMatrix<double>::InnerIterator it(mat, col); it; ++it)
                {
                    if (upper_triangular_only && it.row() > it.col())
                    {
                        continue;
                    }
                    if (idx >= csc->nzmax || csc->i[idx] != static_cast<OSQPInt>(it.row()))
                    {
                        return Result<void>::failure(ErrorCode::kInvalidArgument,
                                                     std::string(what) + " sparsity changed since setup");
                    }
                    csc->x[idx++] = it.value();
                }
            }
            if (idx != csc->nzmax)
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             std::string(what) + " sparsity changed since setup");
            }
            return Result<void>::success();
        }

    }  // namespace

    Result<void> OsqpSolver::setup(const Eigen::SparseMatrix<double> &P, const Eigen::VectorXd &q,
                                   const Eigen::SparseMatrix<double> &A, const Eigen::VectorXd &l,
                                   const Eigen::VectorXd &u)
    {
        impl_->n = static_cast<OSQPInt>(P.cols());
        impl_->m = static_cast<OSQPInt>(A.rows());

        impl_->P = eigenSparseToCsc(P, true);  // OSQP expects upper-triangular P
        impl_->A = eigenSparseToCsc(A, false);
        impl_->q = new OSQPFloat[impl_->n];
        impl_->l = new OSQPFloat[impl_->m];
        impl_->u = new OSQPFloat[impl_->m];

        copyToRaw(q, impl_->q, impl_->n);
        copyToRaw(l, impl_->l, impl_->m);
        copyToRaw(u, impl_->u, impl_->m);

        impl_->settings = new OSQPSettings;
        osqp_set_default_settings(impl_->settings);
        impl_->settings->verbose = false;
        impl_->settings->warm_starting = impl_->options.warm_start;
        impl_->settings->polishing = impl_->options.polish;
        impl_->settings->max_iter = impl_->options.max_iterations;
        impl_->settings->eps_abs = impl_->options.eps_abs;
        impl_->settings->eps_rel = impl_->options.eps_rel;
        impl_->settings->scaling = impl_->options.scaling;
        impl_->settings->rho = impl_->options.rho;
        impl_->settings->adaptive_rho = impl_->options.adaptive_rho ? 1 : 0;

        const OSQPInt exitflag = osqp_setup(&impl_->solver, impl_->P, impl_->q, impl_->A, impl_->l, impl_->u, impl_->m,
                                            impl_->n, impl_->settings);
        if (exitflag != 0)
        {
            return Result<void>::failure(ErrorCode::kSolverFailed,
                                         "osqp_setup failed (exitflag " + std::to_string(exitflag) + ")");
        }
        return Result<void>::success();
    }

    Result<Eigen::VectorXd> OsqpSolver::solve()
    {
        if (impl_->solver == nullptr)
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed, "solver not initialized");
        }

        const OSQPInt exitflag = osqp_solve(impl_->solver);
        if (exitflag != 0 || impl_->solver->solution == nullptr)
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed,
                                                    "osqp_solve failed (exitflag " + std::to_string(exitflag) + ")");
        }

        if (impl_->solver->info != nullptr)
        {
            const auto *info = impl_->solver->info;
            impl_->info.iterations = static_cast<int>(info->iter);
            impl_->info.status = static_cast<int>(info->status_val);
            impl_->info.converged = (info->status_val == OSQP_SOLVED);
            impl_->info.primal_residual = info->prim_res;
            impl_->info.dual_residual = info->dual_res;

            // osqp_solve reports exitflag 0 for these too, but then x is a
            // certificate rather than a solution: on dual infeasibility it is an
            // unbounded direction, which reads as a command of ~1e12 rad.
            // OSQP_MAX_ITER_REACHED is deliberately not in this list; capping
            // iterations is a design choice (see MpcConfig::max_solver_iterations)
            // and its x is still a usable, warm-startable iterate.
            switch (info->status_val)
            {
                case OSQP_PRIMAL_INFEASIBLE:
                case OSQP_PRIMAL_INFEASIBLE_INACCURATE:
                case OSQP_DUAL_INFEASIBLE:
                case OSQP_DUAL_INFEASIBLE_INACCURATE:
                case OSQP_NON_CVX:
                    return Result<Eigen::VectorXd>::failure(
                        ErrorCode::kSolverFailed, std::string("osqp returned no usable solution: ") + info->status);
                case OSQP_SOLVED:
                case OSQP_SOLVED_INACCURATE:
                case OSQP_MAX_ITER_REACHED:
                    break;
                default:
                    return Result<Eigen::VectorXd>::failure(
                        ErrorCode::kSolverFailed,
                        std::string("osqp returned unsupported termination: ") + info->status);
            }
        }

        Eigen::VectorXd solution(impl_->n);
        for (OSQPInt i = 0; i < impl_->n; ++i)
        {
            solution[i] = impl_->solver->solution->x[i];
        }
        if (!solution.allFinite())
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed,
                                                    "osqp solution contains non-finite values");
        }
        return Result<Eigen::VectorXd>::success(std::move(solution));
    }

    const SolveInfo &OsqpSolver::lastSolveInfo() const noexcept { return impl_->info; }

    void OsqpSolver::setOptions(const SolverOptions &options) noexcept { impl_->options = options; }

    Result<void> OsqpSolver::update(const Eigen::VectorXd &q, const Eigen::VectorXd &l, const Eigen::VectorXd &u)
    {
        if (impl_->solver == nullptr)
        {
            return Result<void>::failure(ErrorCode::kSolverFailed, "solver not initialized");
        }
        if (q.size() != impl_->n || l.size() != impl_->m || u.size() != impl_->m)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "update size mismatch");
        }

        copyToRaw(q, impl_->q, impl_->n);
        copyToRaw(l, impl_->l, impl_->m);
        copyToRaw(u, impl_->u, impl_->m);

        const OSQPInt exitflag = osqp_update_data_vec(impl_->solver, impl_->q, impl_->l, impl_->u);
        if (exitflag != 0)
        {
            return Result<void>::failure(ErrorCode::kSolverFailed, "osqp_update_data_vec failed");
        }
        return Result<void>::success();
    }

    Result<void> OsqpSolver::updateMatrixValues(const Eigen::SparseMatrix<double> *P,
                                                const Eigen::SparseMatrix<double> *A)
    {
        if (impl_->solver == nullptr)
        {
            return Result<void>::failure(ErrorCode::kSolverFailed, "solver not initialized");
        }
        if (P == nullptr && A == nullptr)
        {
            return Result<void>::success();
        }

        if (P != nullptr)
        {
            if (auto refreshed = refreshCscValues(*P, impl_->P, true, "P"); !refreshed)
            {
                return refreshed;
            }
        }
        if (A != nullptr)
        {
            if (auto refreshed = refreshCscValues(*A, impl_->A, false, "A"); !refreshed)
            {
                return refreshed;
            }
        }

        const OSQPInt exitflag = osqp_update_data_mat(
            impl_->solver, P != nullptr ? impl_->P->x : OSQP_NULL, OSQP_NULL, P != nullptr ? impl_->P->nzmax : 0,
            A != nullptr ? impl_->A->x : OSQP_NULL, OSQP_NULL, A != nullptr ? impl_->A->nzmax : 0);
        if (exitflag != 0)
        {
            return Result<void>::failure(ErrorCode::kSolverFailed, "osqp_update_data_mat failed");
        }
        return Result<void>::success();
    }

}  // namespace microi_mpc::mpc
