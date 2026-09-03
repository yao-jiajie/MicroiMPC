#include <gtest/gtest.h>

#include <vector>

#include "microi_mpc/mpc/osqp_solver.h"

using microi_mpc::mpc::OsqpSolver;

namespace
{

    /// OsqpSolver runs ADMM with the default 1e-3 tolerances and no polishing,
    /// so exact optima are only reached to ~1e-4. Every optimum compared below
    /// differs from its neighbour by at least 0.15, well clear of this.
    constexpr double kTol = 2e-3;

    /// min 1/2 x' P x  s.t.  A x = b, with P diagonal and A a single row. Both
    /// have closed-form optima, so an update can be checked against arithmetic
    /// rather than against another solver run.
    struct TinyQp
    {
        Eigen::SparseMatrix<double> P{2, 2};
        Eigen::SparseMatrix<double> A{1, 2};
        Eigen::VectorXd q = Eigen::VectorXd::Zero(2);
        Eigen::VectorXd l = Eigen::VectorXd::Constant(1, 1.0);
        Eigen::VectorXd u = Eigen::VectorXd::Constant(1, 1.0);
    };

    void setP(Eigen::SparseMatrix<double> &P, double w0, double w1)
    {
        std::vector<Eigen::Triplet<double>> t{{0, 0, w0}, {1, 1, w1}};
        P.setFromTriplets(t.begin(), t.end());
    }

    void setA(Eigen::SparseMatrix<double> &A, double a0, double a1)
    {
        std::vector<Eigen::Triplet<double>> t{{0, 0, a0}, {0, 1, a1}};
        A.setFromTriplets(t.begin(), t.end());
    }

    TinyQp makeQp()
    {
        TinyQp qp;
        setP(qp.P, 1.0, 1.0);
        setA(qp.A, 1.0, 1.0);
        return qp;
    }

}  // namespace

// min 1/2||x||^2 s.t. a0 x0 + a1 x1 = 1 has the min-norm solution
// x = a / ||a||^2, which moves when a does.
TEST(OsqpSolverTest, UpdatedAValuesMoveTheOptimum)
{
    TinyQp qp = makeQp();
    OsqpSolver solver;
    ASSERT_TRUE(solver.setup(qp.P, qp.q, qp.A, qp.l, qp.u).ok());

    auto first = solver.solve();
    ASSERT_TRUE(first.ok()) << first.message;
    EXPECT_NEAR(first.value[0], 0.5, kTol);
    EXPECT_NEAR(first.value[1], 0.5, kTol);

    setA(qp.A, 3.0, 1.0);
    ASSERT_TRUE(solver.updateMatrixValues(nullptr, &qp.A).ok());

    auto second = solver.solve();
    ASSERT_TRUE(second.ok()) << second.message;
    EXPECT_NEAR(second.value[0], 0.3, kTol);
    EXPECT_NEAR(second.value[1], 0.1, kTol);
}

// min 1/2 (w0 x0^2 + w1 x1^2) s.t. x0 + x1 = 1 splits inversely to the weights.
TEST(OsqpSolverTest, UpdatedPValuesMoveTheOptimum)
{
    TinyQp qp = makeQp();
    OsqpSolver solver;
    ASSERT_TRUE(solver.setup(qp.P, qp.q, qp.A, qp.l, qp.u).ok());
    ASSERT_TRUE(solver.solve().ok());

    setP(qp.P, 4.0, 1.0);
    ASSERT_TRUE(solver.updateMatrixValues(&qp.P, nullptr).ok());

    auto solution = solver.solve();
    ASSERT_TRUE(solution.ok()) << solution.message;
    EXPECT_NEAR(solution.value[0], 0.2, kTol);
    EXPECT_NEAR(solution.value[1], 0.8, kTol);
}

// The reservation trick the CBF rows rely on: a coefficient present at setup
// with value 0 keeps its slot, so it can be switched on later without a
// structural change. The row is parked at 0 <= 0 while unused.
TEST(OsqpSolverTest, ZeroCoefficientRowCanBeActivatedLater)
{
    Eigen::SparseMatrix<double> P(2, 2);
    setP(P, 1.0, 1.0);

    // Row 0: x0 + x1 == 1. Row 1: reserved, 0 * x = 0.
    Eigen::SparseMatrix<double> A(2, 2);
    std::vector<Eigen::Triplet<double>> t{{0, 0, 1.0}, {0, 1, 1.0}, {1, 0, 0.0}, {1, 1, 0.0}};
    A.setFromTriplets(t.begin(), t.end());
    ASSERT_EQ(A.nonZeros(), 4);

    Eigen::VectorXd q = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd l(2);
    Eigen::VectorXd u(2);
    l << 1.0, 0.0;
    u << 1.0, 0.0;

    OsqpSolver solver;
    ASSERT_TRUE(solver.setup(P, q, A, l, u).ok());
    auto parked = solver.solve();
    ASSERT_TRUE(parked.ok()) << parked.message;
    EXPECT_NEAR(parked.value[0], 0.5, kTol);

    // Switch the reserved row on: x0 >= 0.8 while x0 + x1 stays at 1.
    A.coeffRef(1, 0) = 1.0;
    ASSERT_EQ(A.nonZeros(), 4);
    l << 1.0, 0.8;
    u << 1.0, 1e30;
    ASSERT_TRUE(solver.updateMatrixValues(nullptr, &A).ok());
    ASSERT_TRUE(solver.update(q, l, u).ok());

    auto active = solver.solve();
    ASSERT_TRUE(active.ok()) << active.message;
    EXPECT_NEAR(active.value[0], 0.8, kTol);
    EXPECT_NEAR(active.value[1], 0.2, kTol);
}

TEST(OsqpSolverTest, StructuralChangesAreRejected)
{
    TinyQp qp = makeQp();
    OsqpSolver solver;
    ASSERT_TRUE(solver.setup(qp.P, qp.q, qp.A, qp.l, qp.u).ok());

    Eigen::SparseMatrix<double> fewer(1, 2);
    std::vector<Eigen::Triplet<double>> one{{0, 0, 1.0}};
    fewer.setFromTriplets(one.begin(), one.end());
    EXPECT_FALSE(solver.updateMatrixValues(nullptr, &fewer).ok());

    Eigen::SparseMatrix<double> wrong_size(2, 2);
    setP(wrong_size, 1.0, 1.0);
    EXPECT_FALSE(solver.updateMatrixValues(nullptr, &wrong_size).ok());

    // A rejected call must not have disturbed the solver.
    auto solution = solver.solve();
    ASSERT_TRUE(solution.ok()) << solution.message;
    EXPECT_NEAR(solution.value[0], 0.5, kTol);
}

// Same nonzero count and same column pointers, but one coefficient sits in a
// different row. Only the per-entry row check catches this one.
TEST(OsqpSolverTest, RelocatedCoefficientIsRejected)
{
    Eigen::SparseMatrix<double> P(2, 2);
    setP(P, 1.0, 1.0);

    Eigen::SparseMatrix<double> A(3, 2);
    std::vector<Eigen::Triplet<double>> t{{0, 0, 1.0}, {2, 0, 1.0}, {0, 1, 1.0}};
    A.setFromTriplets(t.begin(), t.end());

    Eigen::VectorXd q = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd l(3);
    Eigen::VectorXd u(3);
    l << 1.0, -1e30, -1e30;
    u << 1.0, 1e30, 1e30;

    OsqpSolver solver;
    ASSERT_TRUE(solver.setup(P, q, A, l, u).ok());

    Eigen::SparseMatrix<double> relocated(3, 2);
    std::vector<Eigen::Triplet<double>> moved{{0, 0, 1.0}, {1, 0, 1.0}, {0, 1, 1.0}};
    relocated.setFromTriplets(moved.begin(), moved.end());
    ASSERT_EQ(relocated.nonZeros(), A.nonZeros());
    EXPECT_FALSE(solver.updateMatrixValues(nullptr, &relocated).ok());
}

TEST(OsqpSolverTest, UpdateBeforeSetupIsRejected)
{
    TinyQp qp = makeQp();
    OsqpSolver solver;
    EXPECT_FALSE(solver.updateMatrixValues(&qp.P, &qp.A).ok());
}

// P is passed to OSQP upper-triangular only; the filtering must not desync the
// value walk from the stored pattern.
TEST(OsqpSolverTest, SymmetricPUpdateSkipsTheLowerTriangle)
{
    Eigen::SparseMatrix<double> P(2, 2);
    std::vector<Eigen::Triplet<double>> t{{0, 0, 2.0}, {0, 1, 1.0}, {1, 0, 1.0}, {1, 1, 2.0}};
    P.setFromTriplets(t.begin(), t.end());

    Eigen::SparseMatrix<double> A(1, 2);
    setA(A, 1.0, 1.0);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd l = Eigen::VectorXd::Constant(1, 1.0);
    Eigen::VectorXd u = Eigen::VectorXd::Constant(1, 1.0);

    OsqpSolver solver;
    ASSERT_TRUE(solver.setup(P, q, A, l, u).ok());
    ASSERT_TRUE(solver.solve().ok());

    // Asymmetric weights: x' P x = 6 x0^2 + 2 x0 x1 + 2 x1^2, so with
    // x1 = 1 - x0 the minimum sits at x0 = 1/6.
    std::vector<Eigen::Triplet<double>> t2{{0, 0, 6.0}, {0, 1, 1.0}, {1, 0, 1.0}, {1, 1, 2.0}};
    P.setZero();
    P.setFromTriplets(t2.begin(), t2.end());
    ASSERT_TRUE(solver.updateMatrixValues(&P, nullptr).ok());

    auto solution = solver.solve();
    ASSERT_TRUE(solution.ok()) << solution.message;
    EXPECT_NEAR(solution.value[0], 1.0 / 6.0, kTol);
    EXPECT_NEAR(solution.value[1], 5.0 / 6.0, kTol);
}
