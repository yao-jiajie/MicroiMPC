#include "microi_mpc/mpc/clarabel_solver.h"

#include <clarabel.hpp>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace microi_mpc::mpc
{

    namespace
    {
        bool finiteLower(double value) noexcept { return std::isfinite(value); }
        bool finiteUpper(double value) noexcept { return std::isfinite(value); }
    }  // namespace

    struct ClarabelSolver::Impl
    {
        Options options{};
        SolveInfo info{};
    };

    ClarabelSolver::ClarabelSolver() : impl_(std::make_unique<Impl>()) {}

    ClarabelSolver::~ClarabelSolver() = default;

    void ClarabelSolver::setOptions(const Options &options) noexcept { impl_->options = options; }

    const SolveInfo &ClarabelSolver::lastSolveInfo() const noexcept { return impl_->info; }

    Result<Eigen::VectorXd> ClarabelSolver::solve(const Eigen::SparseMatrix<double> &P, const Eigen::VectorXd &q,
                                                  const Eigen::SparseMatrix<double> &A, const Eigen::VectorXd &l,
                                                  const Eigen::VectorXd &u)
    {
        const auto n = P.cols();
        const auto m = A.rows();
        if (P.rows() != n || q.size() != n || A.cols() != n || l.size() != m || u.size() != m)
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kInvalidArgument,
                                                    "ClarabelSolver::solve dimension mismatch");
        }

        // One nonnegative-cone row per finite side. Rows with both sides
        // infinite carry no information and are dropped; a finite equal pair
        // contributes both rows, which is the same feasible set as an equality.
        int rows = 0;
        for (Eigen::Index r = 0; r < m; ++r)
        {
            if (finiteUpper(u[r]))
            {
                ++rows;
            }
            if (finiteLower(l[r]))
            {
                ++rows;
            }
        }

        // Row-major copy: Eigen's default is column-major, where
        // InnerIterator(A, r) walks column r, not row r. The window QP has
        // more constraint rows than variables, so walking columns here would
        // read past the end for r >= n.
        Eigen::SparseMatrix<double, Eigen::RowMajor> A_row = A;

        std::vector<Eigen::Triplet<double>> triplets;
        triplets.reserve(static_cast<size_t>(A.nonZeros()));
        Eigen::VectorXd b(rows);
        Eigen::Index out = 0;
        for (Eigen::Index r = 0; r < m; ++r)
        {
            if (finiteUpper(u[r]))
            {
                for (Eigen::SparseMatrix<double, Eigen::RowMajor>::InnerIterator it(A_row, r); it; ++it)
                {
                    triplets.emplace_back(out, it.col(), it.value());
                }
                b[out] = u[r];
                ++out;
            }
            if (finiteLower(l[r]))
            {
                for (Eigen::SparseMatrix<double, Eigen::RowMajor>::InnerIterator it(A_row, r); it; ++it)
                {
                    triplets.emplace_back(out, it.col(), -it.value());
                }
                b[out] = -l[r];
                ++out;
            }
        }
        Eigen::SparseMatrix<double> A_cl(rows, n);
        A_cl.setFromTriplets(triplets.begin(), triplets.end());
        A_cl.makeCompressed();

        if (rows == 0)
        {
            // Unconstrained QP: the IPM would still need a cone. This does not
            // happen for the window QP (the jerk box is always present), so
            // report it instead of inventing a cone.
            return Result<Eigen::VectorXd>::failure(ErrorCode::kInvalidArgument,
                                                    "ClarabelSolver::solve has no finite constraints");
        }

        clarabel::DefaultSettings<double> settings = clarabel::DefaultSettings<double>::default_settings();
        settings.max_iter = static_cast<uint32_t>(std::max(1, impl_->options.max_iterations));
        settings.tol_gap_abs = impl_->options.tolerance;
        settings.tol_gap_rel = impl_->options.tolerance;
        settings.tol_feas = impl_->options.tolerance;
        settings.time_limit =
            impl_->options.time_limit_s > 0.0 ? impl_->options.time_limit_s : std::numeric_limits<double>::infinity();
        settings.verbose = impl_->options.verbose;
        settings.equilibrate_enable = impl_->options.equilibrate;

        std::vector<clarabel::SupportedConeT<double>> cones{
            clarabel::NonnegativeConeT<double>(static_cast<uintptr_t>(rows))};

        try
        {
            // The C++ wrapper's constructor takes non-const Eigen::Ref for q
            // and b, so hand it mutable copies rather than the const inputs.
            Eigen::VectorXd q_copy = q;
            clarabel::DefaultSolver<double> solver(P, q_copy, A_cl, b, cones, settings);
            solver.solve();
            const clarabel::DefaultSolution<double> solution = solver.solution();
            const clarabel::DefaultInfo<double> info = solver.info();

            impl_->info.iterations = static_cast<int>(info.iterations);
            impl_->info.status = static_cast<int>(info.status);
            impl_->info.converged = (info.status == clarabel::SolverStatus::Solved);
            impl_->info.primal_residual = info.res_primal;
            impl_->info.dual_residual = info.res_dual;

            if (info.status != clarabel::SolverStatus::Solved && info.status != clarabel::SolverStatus::AlmostSolved)
            {
                return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed,
                                                        "clarabel returned status " +
                                                            std::to_string(static_cast<int>(info.status)) + " after " +
                                                            std::to_string(info.iterations) + " iterations");
            }

            Eigen::VectorXd x = solution.x;
            return Result<Eigen::VectorXd>::success(std::move(x));
        }
        catch (const std::exception &exc)
        {
            return Result<Eigen::VectorXd>::failure(ErrorCode::kSolverFailed,
                                                    std::string("clarabel threw: ") + exc.what());
        }
    }

}  // namespace microi_mpc::mpc
