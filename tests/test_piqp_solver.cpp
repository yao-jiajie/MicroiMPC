/*
 * microi_mpc - PIQP backend tests
 *
 * Direct solver-level coverage: range rows, one-sided (open) bounds, an
 * infeasible set, and the max-iteration candidate contract. Closed-loop
 * backend parity lives in test_qp_backends.cpp.
 */

#include <gtest/gtest.h>

#include <Eigen/Sparse>
#include <cmath>
#include <limits>
#include <string>

#include "microi_mpc/mpc/piqp_solver.h"

using microi_mpc::mpc::PiqpSolver;

namespace
{
    constexpr double kInf = 1e30;  // matches mpc_solver's open-bound marker

    Eigen::SparseMatrix<double> identity(int n)
    {
        Eigen::SparseMatrix<double> m(n, n);
        for (int i = 0; i < n; ++i)
        {
            m.insert(i, i) = 1.0;
        }
        return m;
    }
}  // namespace

TEST(PiqpSolver, SolvesRangeRowsWithOneSidedBounds)
{
    // min 1/2 ||x - [0.3, -0.4]||^2
    // s.t. -1 <= x0 <= 1, x0 + x1 >= 0.5, x1 <= 2.
    // The unconstrained optimum has x0 + x1 = -0.1, so the range row binds and
    // the projection is (0.6, -0.1).
    const Eigen::VectorXd reference{{0.3, -0.4}};
    PiqpSolver solver;
    Eigen::SparseMatrix<double> A(3, 2);
    A.insert(0, 0) = 1.0;
    A.insert(1, 0) = 1.0;
    A.insert(1, 1) = 1.0;
    A.insert(2, 1) = 1.0;
    Eigen::VectorXd l{{-1.0, 0.5, -kInf}};
    Eigen::VectorXd u{{1.0, kInf, 2.0}};

    const auto solved = solver.solve(identity(2), -reference, A, l, u);
    ASSERT_TRUE(solved.ok()) << solved.message;
    EXPECT_TRUE(solver.lastSolveInfo().converged);
    EXPECT_EQ(solver.lastSolveInfo().status, 1);  // PIQP_SOLVED
    EXPECT_NEAR(solved.value[0], 0.6, 1e-6);
    EXPECT_NEAR(solved.value[1], -0.1, 1e-6);
}

TEST(PiqpSolver, InfeasibleBoundsReturnAnUnconvergedViolatingCandidate)
{
    // x0 >= 1 and x0 <= 0 cannot hold together. PIQP has no infeasibility
    // certificate here: it hits the iteration cap and returns the
    // least-violating iterate (the midpoint). The candidate is marked
    // unconverged and MPCSolver's acceptance pass rejects it on the rows.
    PiqpSolver solver;
    Eigen::SparseMatrix<double> A(2, 1);
    A.insert(0, 0) = 1.0;
    A.insert(1, 0) = 1.0;
    Eigen::VectorXd l{{1.0, -kInf}};
    Eigen::VectorXd u{{kInf, 0.0}};
    Eigen::VectorXd q = Eigen::VectorXd::Zero(1);

    const auto solved = solver.solve(identity(1), q, A, l, u);
    ASSERT_TRUE(solved.ok());
    EXPECT_FALSE(solver.lastSolveInfo().converged);
    EXPECT_LT(solver.lastSolveInfo().status, 0);  // PIQP_MAX_ITER_REACHED
    const double violation = std::max(l[0] - solved.value[0], solved.value[0] - u[1]);
    EXPECT_GT(violation, 0.1);
}

TEST(PiqpSolver, DropsFreeRowsBeforeSolving)
{
    // Row 1 is free on both sides, MIM's parked CBF reservation. It must be
    // dropped (no PIQP warning, no effect on the solution).
    const Eigen::VectorXd reference{{0.3, -0.4}};
    PiqpSolver solver;
    Eigen::SparseMatrix<double> A(3, 2);
    A.insert(0, 0) = 1.0;
    A.insert(1, 0) = 1.0;  // parked row
    A.insert(1, 1) = 1.0;
    A.insert(2, 1) = 1.0;
    Eigen::VectorXd l{{-kInf, -kInf, -kInf}};
    Eigen::VectorXd u{{kInf, kInf, 0.0}};  // only x1 <= 0 is live

    const auto solved = solver.solve(identity(2), -reference, A, l, u);
    ASSERT_TRUE(solved.ok()) << solved.message;
    EXPECT_NEAR(solved.value[0], 0.3, 1e-6);
    EXPECT_NEAR(solved.value[1], -0.4, 1e-6);
}

TEST(PiqpSolver, MaxIterationsReturnsAnUnconvergedCandidate)
{
    // With a single iteration the iterate is far from convergence but still a
    // finite candidate; the acceptance layer is what decides on it.
    const Eigen::VectorXd reference{{0.3, -0.4}};
    PiqpSolver solver;
    PiqpSolver::Options options;
    options.max_iterations = 1;
    solver.setOptions(options);

    Eigen::SparseMatrix<double> A(3, 2);
    A.insert(0, 0) = 1.0;
    A.insert(1, 0) = 1.0;
    A.insert(1, 1) = 1.0;
    A.insert(2, 1) = 1.0;
    Eigen::VectorXd l{{-1.0, 0.5, -kInf}};
    Eigen::VectorXd u{{1.0, kInf, 2.0}};

    const auto solved = solver.solve(identity(2), -reference, A, l, u);
    ASSERT_TRUE(solved.ok()) << solved.message;
    EXPECT_TRUE(solved.value.allFinite());
    EXPECT_FALSE(solver.lastSolveInfo().converged);
    EXPECT_LT(solver.lastSolveInfo().status, 0);  // PIQP_MAX_ITER_REACHED
}
