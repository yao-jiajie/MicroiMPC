#include "microi_mpc/mpc/piqp_solver.h"

#include <algorithm>
#include <piqp/piqp.hpp>
#include <string>
#include <utility>
#include <vector>

namespace microi_mpc::mpc
{

    struct PiqpSolver::Impl
    {
        Options options{};
        SolveInfo info{};
    };

    PiqpSolver::PiqpSolver() : impl_(std::make_unique<Impl>()) {}

    PiqpSolver::~PiqpSolver() = default;

    void PiqpSolver::setOptions(const Options& options) noexcept { impl_->options = options; }

    const SolveInfo& PiqpSolver::lastSolveInfo() const noexcept { return impl_->info; }

    Result<Eigen::VectorXd> PiqpSolver::solve(const Eigen::SparseMatrix<double>& P, const Eigen::VectorXd& q,
                                              const Eigen::SparseMatrix<double>& A, const Eigen::VectorXd& l,
                                              const Eigen::VectorXd& u)
    {
        const auto n = P.cols();
        const auto m = A.rows();
        if (P.rows() != n || q.size() != n || A.cols() != n || l.size() != m || u.size() != m)
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kInvalidArgument,
                                                    "PiqpSolver::solve dimension mismatch");
        }

        // PIQP's precompiled instantiations take int-indexed ColMajor matrices.
        // MIM's matrices already are, but the storage index must be spelled out
        // so the Ref conversion binds to the instantiated template.
        Eigen::SparseMatrix<double, Eigen::ColMajor, int> P_cl = P;
        P_cl.makeCompressed();

        // Drop rows that are free on both sides (MIM's parked CBF
        // reservations). PIQP zeroes them internally and prints a warning
        // per row; removing them is equivalent and cheaper.
        constexpr double kOpenBound = 1e30;  // matches mpc_solver's kInf
        std::vector<int> new_row_of(static_cast<size_t>(m), -1);
        Eigen::Index kept = 0;
        for (Eigen::Index i = 0; i < m; ++i)
        {
            if (l[i] <= -kOpenBound && u[i] >= kOpenBound)
            {
                continue;
            }
            new_row_of[static_cast<size_t>(i)] = static_cast<int>(kept);
            ++kept;
        }
        std::vector<Eigen::Triplet<double, int>> triplets;
        triplets.reserve(static_cast<size_t>(A.nonZeros()));
        for (int col = 0; col < A.outerSize(); ++col)
        {
            for (Eigen::SparseMatrix<double>::InnerIterator it(A, col); it; ++it)
            {
                const int row = new_row_of[static_cast<size_t>(it.row())];
                if (row >= 0)
                {
                    triplets.emplace_back(row, it.col(), it.value());
                }
            }
        }
        Eigen::SparseMatrix<double, Eigen::ColMajor, int> G_cl(kept, n);
        G_cl.setFromTriplets(triplets.begin(), triplets.end());
        G_cl.makeCompressed();
        Eigen::VectorXd h_l(kept);
        Eigen::VectorXd h_u(kept);
        for (Eigen::Index i = 0; i < m; ++i)
        {
            const int row = new_row_of[static_cast<size_t>(i)];
            if (row >= 0)
            {
                h_l[row] = l[i];
                h_u[row] = u[i];
            }
        }

        piqp::SparseSolver<double> solver;
        solver.settings().max_iter = static_cast<piqp::isize>(std::max(1, impl_->options.max_iterations));
        solver.settings().eps_abs = impl_->options.eps_abs;
        solver.settings().eps_rel = impl_->options.eps_rel;
        solver.settings().verbose = impl_->options.verbose;

        try
        {
            solver.setup(P_cl, q, piqp::nullopt, piqp::nullopt, G_cl, h_l, h_u);
            const piqp::Status status = solver.solve();
            const auto& result = solver.result();

            impl_->info.iterations = static_cast<int>(result.info.iter);
            impl_->info.status = static_cast<int>(status);
            impl_->info.converged = (status == piqp::Status::PIQP_SOLVED);
            impl_->info.primal_residual = result.info.primal_res;
            impl_->info.dual_residual = result.info.dual_res;

            switch (status)
            {
                case piqp::Status::PIQP_SOLVED:
                case piqp::Status::PIQP_MAX_ITER_REACHED:
                    // A capped PIQP iterate is a candidate like OSQP's: the
                    // physical acceptance pass decides whether it may run.
                    break;
                default:
                    return Result<Eigen::VectorXd>::failure(
                        ErrorCode::kSolverFailed,
                        std::string("piqp returned no usable solution: ") + piqp::status_to_string(status));
            }

            Eigen::VectorXd solution = result.x;
            if (solution.size() != n || !solution.allFinite())
            {
                return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed,
                                                        "piqp solution contains non-finite values");
            }
            return Result<Eigen::VectorXd>::success(std::move(solution));
        }
        catch (const std::exception& exc)
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed, std::string("piqp threw: ") + exc.what());
        }
    }

}  // namespace microi_mpc::mpc
