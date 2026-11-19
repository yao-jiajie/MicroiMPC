#include "microi_mpc/mpc/mpc_solver.h"

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "microi_mpc/cbf/constraint_rows.h"
#include "microi_mpc/mpc/clarabel_solver.h"
#include "microi_mpc/mpc/osqp_solver.h"
#include "microi_mpc/mpc/piqp_solver.h"
#include "microi_mpc/mpc/hpipm_solver.h"
#include "microi_mpc/safety/analytic_limits.h"

namespace microi_mpc::mpc
{

    namespace
    {

        constexpr double kInf = 1e30;  // OSQP's "no bound"

        /// What one unit of constant jerk held over window i contributes to the
        /// state at knot k, in units of T^3 / T^2 / T. Windows are k = 0..N-1
        /// and knots k = 1..N, so window i only reaches knot k when i < k.
        ///
        ///   a_k = a_0 + T sum_i w_i
        ///   v_k = v_0 + a_0 kT + T^2 sum_i (k-1-i + 1/2) w_i
        ///   q_k = q_0 + v_0 kT + a_0 (kT)^2/2 + T^3 sum_i (1/6 + m/2 + m^2/2) w_i
        struct Basis
        {
            double pos = 0.0;
            double vel = 0.0;
            double acc = 1.0;
        };

        Basis basisAt(int k, int i) noexcept
        {
            const double m = static_cast<double>(k - 1 - i);
            Basis b;
            b.pos = 1.0 / 6.0 + 0.5 * m + 0.5 * m * m;
            b.vel = m + 0.5;
            b.acc = 1.0;
            return b;
        }

        /// Row scalings that keep every coefficient in A inside (0, 1]. The
        /// leading window is the one a knot has integrated longest, so its
        /// coefficient is the largest.
        double posRowScale(int k) noexcept { return basisAt(k, 0).pos; }
        double velRowScale(int k) noexcept { return basisAt(k, 0).vel; }

        /// Largest deviation of a function from the chord through its endpoints
        /// when its second derivative is bounded by m over a window of T.
        /// Applied to v (|v''| <= j_max) and to q (|q''| <= a_max), it turns the
        /// knot-only rows into a guarantee for every sample in between.
        double chordMargin(double second_derivative_max, double T) noexcept
        {
            return second_derivative_max * T * T / 8.0;
        }

        /// Multiplier on the solver termination tolerance when pulling the
        /// acceleration rows in. The acceleration row is the shortest-scaled
        /// kinematic row (physical a = j_max * T * row residual), so an ADMM /
        /// IPM stop at eps can leak eps * j_max * T into the returned wire
        /// state. Measurements on the 32 ms configuration showed ~7.5x eps; 10x covers
        /// it with a negligible physical allowance (1e-3 * 40 * 0.032 =
        /// 1.3e-3 rad/s^2 for the C12A). Position and velocity rows already
        /// carry chordMargin, which dwarfs the solver leak.
        constexpr double kSolverResidualAllowance = 10.0;

        Eigen::VectorXd toEigen(const JointPosition& arr, size_t n_axes)
        {
            return Eigen::Map<const Eigen::VectorXd>(arr.data(), static_cast<Eigen::Index>(n_axes));
        }

        JointPosition toJointRad(const Eigen::VectorXd& vec, size_t n_axes)
        {
            JointPosition out{};
            const size_t n = std::min(n_axes, static_cast<size_t>(vec.size()));
            Eigen::Map<Eigen::VectorXd>(out.data(), static_cast<Eigen::Index>(n)) =
                vec.head(static_cast<Eigen::Index>(n));
            return out;
        }

        /// Prediction steps that carry a safety row. k = 1 is the first predicted
        /// step; the last constrained step is always included so the end of the
        /// horizon is covered even when the stride skips over it.
        std::vector<int> makeConstrainedSteps(int horizon, const cbf::CbfConfig& cbf)
        {
            std::vector<int> steps;
            if (!cbf.enabled || cbf.max_rows <= 0 || horizon <= 0)
            {
                return steps;
            }
            const int last = (cbf.constrained_steps <= 0) ? horizon : std::min(cbf.constrained_steps, horizon);
            const int stride = std::max(1, cbf.constrained_step_stride);
            for (int k = 1; k <= last; k += stride)
            {
                steps.push_back(k);
            }
            if (!steps.empty() && steps.back() != last)
            {
                steps.push_back(last);
            }
            return steps;
        }

        /// Index into mat.valuePtr() of the (row, col) entry, or -1. Only valid
        /// for a compressed matrix and only used at construction time.
        int valueIndex(const Eigen::SparseMatrix<double>& mat, Eigen::Index row, Eigen::Index col)
        {
            for (int idx = mat.outerIndexPtr()[col]; idx < mat.outerIndexPtr()[col + 1]; ++idx)
            {
                if (mat.innerIndexPtr()[idx] == row)
                {
                    return idx;
                }
            }
            return -1;
        }

        struct BarrierAnchor
        {
            const double* grad = nullptr;
            const double* position = nullptr;
            double h = 0.0;
            double external_h_dot = 0.0;
        };

        // Select a consistent geometric or brake-aware anchor, including the
        // gradient and exogenous speed (soft-min weights differ between them).
        BarrierAnchor barrierAnchor(const cbf::CbfRow& row, int step, bool geometric)
        {
            const bool raw = geometric && row.has_raw_h;
            BarrierAnchor out{raw ? row.raw_grad.data() : row.grad.data(), nullptr, raw ? row.raw_h : row.h,
                              raw ? row.raw_external_h_dot_m_s : row.external_h_dot_m_s};
            if (step < 0 || static_cast<size_t>(step) >= row.step_h.size()) return out;
            const size_t s = static_cast<size_t>(step);
            const bool raw_step = geometric && s < row.step_raw_h.size() && s < row.step_raw_grad.size() &&
                                  s < row.step_raw_external_h_dot.size();
            out.h = raw_step ? row.step_raw_h[s] : row.step_h[s];
            out.grad = raw_step ? row.step_raw_grad[s].data() : row.step_grad[s].data();
            out.external_h_dot =
                raw_step ? row.step_raw_external_h_dot[s]
                         : (s < row.step_external_h_dot.size() ? row.step_external_h_dot[s] : row.external_h_dot_m_s);
            if (s < row.step_anchored.size() && row.step_anchored[s] && s < row.step_anchor.size())
                out.position = row.step_anchor[s].data();
            return out;
        }

    }  // namespace

    struct MPCSolver::Impl
    {
        MpcConfig config;
        robot_model::JointLimit limit;
        cbf::CbfConfig cbf;
        OsqpSolver solver;
        bool solver_ready = false;
        bool capture_rejected = false;
        std::unique_ptr<RejectedQpSnapshot> rejected;
        ClarabelSolver clarabel;
        PiqpSolver piqp;
        std::unique_ptr<HpipmSolver> hpipm;

        // Problem dimensions. n_axes is the model dof: 6 for one arm, 12
        // for the unified dual-arm system.
        Eigen::Index n_axes = 0;   // set from JointLimit::dof in the constructor
        Eigen::Index n_u = 0;      // horizon * n_axes
        Eigen::Index n_slack = 0;  // reserved CBF rows
        Eigen::Index n_vars = 0;
        Eigen::Index n_constraints = 0;

        // Cached sparse matrices (sparsity fixed)
        Eigen::SparseMatrix<double> P;
        Eigen::SparseMatrix<double> A;
        Eigen::VectorXd q;
        Eigen::VectorXd l;
        Eigen::VectorXd u;

        /// Non-dimensionalization. The decision variables are the per-window
        /// constant jerks w = S * w_tilde with S = diag(jerk_scale), so the jerk
        /// box is exactly |w_tilde| <= 1 and eps_abs stops meaning a different
        /// physical accuracy on every robot and every window length.
        ///
        /// jerk_scale[j] cancels out of the position / velocity / acceleration
        /// rows entirely -- each couples a single joint, so the factor comes out
        /// of the whole row and lands in the bounds -- and only shows up as a
        /// coefficient in the CBF rows, which mix joints.
        ///
        /// slack_scale = 1 / sqrt(w_xi) keeps the slack column commensurate with
        /// the jerk block of P: it normalizes the slack penalty to unit
        /// curvature, and at the default w_xi = 1e6 it is 1 mm, which is also
        /// the right physical order for a slack in metres.
        std::array<double, constants::kMaxAxes> jerk_scale{};
        double slack_scale = 1.0;
        /// Divides the CBF rows -- gradient coefficients, slack coefficient and
        /// bounds alike -- so their bounds are O(1) like every other row's and
        /// the solver tolerance stops being a physical allowance. See
        /// cbf::CbfConfig::barrier_length_scale_m.
        double barrier_scale = 1.0;

        // CBF layout
        std::vector<int> constrained_steps;
        Eigen::Index row_cbf_safety = 0;  // first predicted-safety row
        Eigen::Index row_cbf_decay = 0;   // first decay-rate row
        Eigen::Index row_cbf_stop = 0;
        std::vector<cbf::ConstraintRowInfo> row_info;
        std::vector<std::pair<double, double>> stopping_envelopes;
        Eigen::Index row_slack_bound = 0;  // first slack >= 0 row
        /// One value-array slot of a reserved CBF row, with the position basis
        /// coefficient that multiplies grad[j] there. Unlike the position-step
        /// basis, a window's contribution to a knot depends on how long it has
        /// been integrated, so each slot carries its own factor.
        struct GradSlot
        {
            int index = 0;
            double coeff = 0.0;
            /// Constrained-step ordinal this coefficient belongs to, so an SCP
            /// re-anchor can select that step's own gradient. The decay row
            /// uses 0 (it constrains knot 1, always the first step).
            int step = 0;
            bool safety = false;
            double velocity_coeff = 0.0;
            bool stoppable = false;
        };
        std::vector<std::vector<std::vector<GradSlot>>> grad_slots;
        /// Set if a reserved coefficient could not be located after assembly,
        /// which would mean the triplet layout and the lookup disagree. Reported
        /// from compute() because a constructor cannot return an error.
        bool layout_broken = false;

        // Nullspace tangent cost layout. The term couples joints through the
        // dense 6x6 projector P_G, so every (window pair x joint pair) inside
        // each knot's reach must exist in P up front; the values are rewritten
        // per cycle from the cached slots below.
        NullspaceCostConfig ns_cost;
        struct NsSlot
        {
            int index = 0;       // slot into P.valuePtr()
            int j = 0;           // row joint
            int m = 0;           // column joint
            double coeff = 0.0;  // s_j dt^3 b_i * s_m dt^3 b_l
            /// Value the entry held at assembly: the constant tracking/jerk
            /// part where the patterns overlap, zero elsewhere. A cycle writes
            /// base + beta_eff * coeff * P_G[j][m].
            double base = 0.0;
        };
        std::vector<NsSlot> ns_slots;

        [[nodiscard]] bool cbfEnabled() const noexcept { return n_slack > 0 && !constrained_steps.empty(); }
        [[nodiscard]] bool geometricSafetyAt(int k) const noexcept
        {
            return !cbf::SafetyRows(cbf.safety).brakeMarginAt(k);
        }
    };

    MPCSolver::MPCSolver(MpcConfig config, robot_model::JointLimit limit, cbf::CbfConfig cbf,
                         NullspaceCostConfig nullspace_cost)
        : impl_(std::make_unique<Impl>())
    {
        impl_->config = config;
        impl_->limit = std::move(limit);
        impl_->cbf = cbf;
        impl_->ns_cost = nullspace_cost;
        if (config.qp_backend == QpBackend::kHpipm)
        {
            impl_->hpipm = std::make_unique<HpipmSolver>(config, impl_->limit, cbf);
            if (cbf.enabled && cbf.prediction.enabled)
                for (int k = 1; k <= config.horizon; ++k) impl_->constrained_steps.push_back(k);
            return;
        }

        impl_->n_axes = static_cast<Eigen::Index>(impl_->limit.dof);
        const size_t kNumAxes = static_cast<size_t>(impl_->n_axes);

        impl_->jerk_scale.fill(1.0);
        for (size_t j = 0; j < kNumAxes; ++j)
        {
            const double jm = impl_->limit.jerk_max[j];
            impl_->jerk_scale[j] = (jm > 0.0 && std::isfinite(jm)) ? jm : 1.0;
        }
        const double slack_weight = cbf.slack.weight_quadratic;
        impl_->slack_scale = (slack_weight > 0.0) ? 1.0 / std::sqrt(slack_weight) : 1.0;
        if (cbf.barrier_length_scale_m > 0.0)
        {
            impl_->barrier_scale = cbf.barrier_length_scale_m;
        }

        const int N = config.horizon;
        impl_->layout_broken = !cbf::validRows(cbf);
        impl_->n_u = static_cast<Eigen::Index>(N * kNumAxes);
        impl_->constrained_steps = makeConstrainedSteps(N, cbf);
        const auto num_steps = static_cast<Eigen::Index>(impl_->constrained_steps.size());
        impl_->n_slack = impl_->constrained_steps.empty() ? 0 : static_cast<Eigen::Index>(cbf.max_rows);
        impl_->n_vars = impl_->n_u + impl_->n_slack;

        // Constraints:
        // 1) position: N * n      2) velocity: N * n
        // 3) acceleration: N * n  4) jerk: N * n
        // 5) CBF predicted safety: B * |steps|
        // 6) CBF decay rate at k = 0: B
        // 7) slack >= 0 (and pinned to 0 while unused): B
        impl_->row_cbf_safety = 4 * impl_->n_u;
        impl_->row_cbf_stop = impl_->row_cbf_safety + impl_->n_slack * num_steps;
        impl_->row_cbf_decay = impl_->row_cbf_stop + impl_->n_slack * num_steps;
        const int decay_steps =
            (cbf.decay.knots == cbf::KnotSelection::kAll || cbf.decay.knots == cbf::KnotSelection::kAfterFirst) ? N : 1;
        impl_->row_slack_bound = impl_->row_cbf_decay + impl_->n_slack * decay_steps;
        impl_->n_constraints = impl_->row_slack_bound + impl_->n_slack;
        impl_->row_info.resize(static_cast<size_t>(impl_->row_slack_bound - impl_->row_cbf_safety));
        impl_->stopping_envelopes.resize(static_cast<size_t>(impl_->n_slack * num_steps));

        const auto n = impl_->n_vars;
        const auto m = impl_->n_constraints;

        impl_->P.resize(n, n);
        impl_->A.resize(m, n);
        impl_->q.resize(n);
        impl_->l.resize(m);
        impl_->u.resize(m);

        // Build A once. CBF coefficients are reserved as structural zeros: OSQP
        // cannot accept a sparsity change later, so every slot a gradient could
        // ever occupy has to exist now (see OsqpSolver::updateMatrixValues).
        std::vector<Eigen::Triplet<double>> a_triplets;
        a_triplets.reserve(static_cast<size_t>(m) * 3);

        const double dt = config.dt;
        const double dt2 = dt * dt;

        // Every row is written on the state basis above and then divided by its
        // own leading coefficient, so A holds numbers in (0, 1] and the limits
        // live in the bounds. Putting T, T^2 and T^3 into the matrix instead
        // would span 1e-9 at 1 ms, and OSQP's equilibration is off.
        for (int k = 1; k <= N; ++k)
        {
            const double pos_scale = posRowScale(k);
            const double vel_scale = velRowScale(k);
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                const auto idx = static_cast<Eigen::Index>((k - 1) * kNumAxes + j);
                const auto row_pos = idx;
                const auto row_vel = impl_->n_u + idx;
                const auto row_acc = 2 * impl_->n_u + idx;
                const auto row_jerk = 3 * impl_->n_u + idx;

                for (int i = 0; i < k; ++i)
                {
                    const auto col = static_cast<Eigen::Index>(i * kNumAxes + j);
                    const Basis b = basisAt(k, i);
                    a_triplets.emplace_back(row_pos, col, b.pos / pos_scale);
                    a_triplets.emplace_back(row_vel, col, b.vel / vel_scale);
                    a_triplets.emplace_back(row_acc, col, b.acc);
                }

                // The jerk box is the variable's own box: it is constant over
                // the window, so there is nothing to bound in between.
                a_triplets.emplace_back(row_jerk, idx, 1.0);
            }
        }

        for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
        {
            const Eigen::Index slack_col = impl_->n_u + b;
            const cbf::SafetyRows safety_rules(cbf.safety);
            const cbf::DecayRows decay_rules(cbf.decay);

            // Predicted safety: g' (q_k - q_0) + xi_b >= eps_k - h_b, and
            // q_k - q_0 carries every window before k.
            // Hard safety rows have no slack coefficient. This enforces the
            // linearized inequality, subject to numerical acceptance tolerance.
            for (Eigen::Index s = 0; s < num_steps; ++s)
            {
                const Eigen::Index row = impl_->row_cbf_safety + b * num_steps + s;
                const int k = impl_->constrained_steps[static_cast<size_t>(s)];
                for (int t = 0; t < k; ++t)
                {
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        a_triplets.emplace_back(row, static_cast<Eigen::Index>(t * kNumAxes + j), 0.0);
                    }
                }
                const bool step1_hard = safety_rules.activeAt(k) && safety_rules.hardAt(k);
                if (!step1_hard)
                {
                    a_triplets.emplace_back(row, slack_col, impl_->slack_scale / impl_->barrier_scale);
                }
                const Eigen::Index stop_row = impl_->row_cbf_stop + b * num_steps + s;
                for (int t = 0; t < k; ++t)
                    for (size_t j = 0; j < kNumAxes; ++j)
                        a_triplets.emplace_back(stop_row, static_cast<Eigen::Index>(t * kNumAxes + j), 0.0);
                if (safety_rules.activeAt(k) && !step1_hard)
                    a_triplets.emplace_back(stop_row, slack_col, impl_->slack_scale / impl_->barrier_scale);
                for (const auto r : {row, stop_row})
                    impl_->row_info[static_cast<size_t>(r - impl_->row_cbf_safety)] = {
                        cbf::RowKind::kSafety, static_cast<int>(b), k, step1_hard ? -1 : static_cast<int>(slack_col),
                        impl_->barrier_scale};
            }

            // Decay rate over the first window: g' (q_1 - q_0) >= -gamma h_b.
            // Decay is a Lyapunov convergence rate shaping term, NOT an absolute geometric clearance boundary.
            // Hardness is selected independently; soft rows use the contact's shared slack.
            for (int k = 1; k <= decay_steps; ++k)
            {
                const Eigen::Index decay_row = impl_->row_cbf_decay + b * decay_steps + k - 1;
                for (int t = 0; t < k; ++t)
                    for (size_t j = 0; j < kNumAxes; ++j)
                        a_triplets.emplace_back(decay_row, static_cast<Eigen::Index>(t * kNumAxes + j), 0.0);
                const bool hard = decay_rules.hardAt(k);
                if (!hard) a_triplets.emplace_back(decay_row, slack_col, impl_->slack_scale / impl_->barrier_scale);
                impl_->row_info[static_cast<size_t>(decay_row - impl_->row_cbf_safety)] = {
                    cbf::RowKind::kDecay, static_cast<int>(b), k, hard ? -1 : static_cast<int>(slack_col),
                    impl_->barrier_scale};
            }

            a_triplets.emplace_back(impl_->row_slack_bound + b, slack_col, 1.0);
        }
        impl_->A.setFromTriplets(a_triplets.begin(), a_triplets.end());
        impl_->A.makeCompressed();

        // Cache where each gradient component lands, so a cycle is a sequence of
        // stores into the value array instead of sparse lookups.
        impl_->grad_slots.assign(static_cast<size_t>(impl_->n_slack),
                                 std::vector<std::vector<Impl::GradSlot>>(kNumAxes));
        const auto record = [this](std::vector<Impl::GradSlot>& slots, Eigen::Index row, Eigen::Index col, double coeff,
                                   int step, bool safety = false)
        {
            const int at = valueIndex(impl_->A, row, col);
            if (at < 0)
            {
                impl_->layout_broken = true;
                return;
            }
            slots.push_back({at, coeff, step, safety});
        };
        const double dt3 = dt2 * dt;
        for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
        {
            auto& slots = impl_->grad_slots[static_cast<size_t>(b)];
            for (Eigen::Index s = 0; s < num_steps; ++s)
            {
                const Eigen::Index row = impl_->row_cbf_safety + b * num_steps + s;
                const int k = impl_->constrained_steps[static_cast<size_t>(s)];
                for (int t = 0; t < k; ++t)
                {
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        record(slots[j], row, static_cast<Eigen::Index>(t * kNumAxes + j), basisAt(k, t).pos * dt3,
                               static_cast<int>(s), true);
                        record(slots[j], impl_->row_cbf_stop + b * num_steps + s,
                               static_cast<Eigen::Index>(t * kNumAxes + j), basisAt(k, t).pos * dt3,
                               static_cast<int>(s), true);
                        slots[j].back().velocity_coeff = basisAt(k, t).vel * dt2;
                        slots[j].back().stoppable = true;
                    }
                }
            }
            for (int k = 1; k <= decay_steps; ++k)
            {
                const Eigen::Index decay_row = impl_->row_cbf_decay + b * decay_steps + k - 1;
                for (int t = 0; t < k; ++t)
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        const double previous = t < k - 1 ? basisAt(k - 1, t).pos : 0.0;
                        record(slots[j], decay_row, static_cast<Eigen::Index>(t * kNumAxes + j),
                               (basisAt(k, t).pos - (1.0 - cbf.decay.gamma) * previous) * dt3,
                               decay_steps > 1 ? -1 : 0);
                    }
            }
        }

        // Build P once (constant weights).
        std::vector<Eigen::Triplet<double>> p_triplets;
        p_triplets.reserve(static_cast<size_t>(n) * 8);

        const double wt = config.weight_tracking;
        const bool track = (config.reference_mode == ReferenceMode::kPSF);
        const double wtr_vel = track ? config.weight_track_velocity : config.weight_velocity;
        const double wtr_acc = track ? config.weight_track_acceleration : config.weight_acceleration;
        const double wj = track ? config.weight_track_jerk : config.weight_jerk;
        // The terminal rest penalties belong to Regulate; Track follows the
        // nominal's own terminal state.
        const double wtv = track ? 0.0 : config.weight_terminal_velocity;
        const double wta = track ? 0.0 : config.weight_terminal_acceleration;

        // Every knot quantity is affine in w: x_k = r' w_tilde + offset. Only
        // the r r' outer product is constant, so it lives here; the offsets are
        // state and reference dependent and land in q each cycle.
        //
        // Velocity and acceleration terms are scaled by T^2 so they penalize
        // v * T and a * T, keeping the same units as the position error q - q*.
        for (int k = 1; k <= N; ++k)
        {
            const double w_track = (k == N && !track) ? wt * config.terminal_weight_factor : wt;
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                const double s = impl_->jerk_scale[j];
                const double pos_gain = s * dt2 * dt;
                const double vel_gain = s * dt2;
                const double acc_gain = s * dt;

                // Quadratic weights on (position, velocity, acceleration) at
                // this knot, all in the same units the old step basis used.
                double w_pos = w_track;
                double w_vel = wtr_vel * dt2;
                double w_acc = wtr_acc * dt2;
                if (k == N)
                {
                    w_vel += wtv;
                    w_acc += wta * dt2;
                }

                for (int i = 0; i < k; ++i)
                {
                    const Basis bi = basisAt(k, i);
                    const auto col_i = static_cast<Eigen::Index>(i * kNumAxes + j);
                    for (int l = 0; l < k; ++l)
                    {
                        const Basis bl = basisAt(k, l);
                        const auto col_l = static_cast<Eigen::Index>(l * kNumAxes + j);
                        const double entry = 2.0 * (w_pos * pos_gain * pos_gain * bi.pos * bl.pos +
                                                    w_vel * vel_gain * vel_gain * bi.vel * bl.vel +
                                                    w_acc * acc_gain * acc_gain * bi.acc * bl.acc);
                        p_triplets.emplace_back(col_i, col_l, entry);
                    }
                }
            }
        }

        // The decision variable is jerk itself. Keep the option's original
        // units: weight_jerk penalizes (jerk * dt)^2, comparable to the
        // acceleration term that penalizes (acceleration * dt)^2.
        if (wj > 0.0)
        {
            for (int k = 0; k < N; ++k)
            {
                for (size_t j = 0; j < kNumAxes; ++j)
                {
                    const auto idx = static_cast<Eigen::Index>(k * kNumAxes + j);
                    const double gain = impl_->jerk_scale[j] * dt;
                    p_triplets.emplace_back(idx, idx, 2.0 * wj * gain * gain);
                }
            }
        }
        // Slack penalty: cost is 1/2 x'Px + q'x, so w * xi^2 needs 2w on the
        // diagonal. With xi = slack_scale * xi_tilde and slack_scale chosen as
        // 1 / sqrt(w), that diagonal is exactly 2. Constant, hence never updated.
        for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
        {
            const double weight = cbf.slack.weight_quadratic;
            const double slack_p = 2.0 * weight * impl_->slack_scale * impl_->slack_scale;
            const Eigen::Index col = impl_->n_u + b;
            p_triplets.emplace_back(col, col, slack_p);
        }

        // Nullspace tangent cost: reserve the dense upper-triangular coupling
        // pattern now (structural zeros), so the per-cycle value rewrite keeps
        // the sparsity the solver was set up with. Only the entries the QP's
        // knot reach can ever touch exist: windows i, l < k for knot k.
        if (impl_->ns_cost.enabled)
        {
            p_triplets.reserve(p_triplets.size() +
                               static_cast<size_t>(N) * (N + 1) * (2 * N + 1) / 6 * kNumAxes * kNumAxes);
            impl_->ns_slots.clear();
            for (int k = 1; k <= N; ++k)
            {
                for (int i = 0; i < k; ++i)
                {
                    const double bi = basisAt(k, i).pos;
                    for (int l = i; l < k; ++l)
                    {
                        const double bl = basisAt(k, l).pos;
                        for (size_t j = 0; j < kNumAxes; ++j)
                        {
                            for (size_t m = 0; m < kNumAxes; ++m)
                            {
                                const auto col_i = static_cast<Eigen::Index>(i * kNumAxes + j);
                                const auto col_l = static_cast<Eigen::Index>(l * kNumAxes + m);
                                p_triplets.emplace_back(col_i, col_l, 0.0);
                            }
                        }
                    }
                }
            }
        }
        impl_->P.setFromTriplets(p_triplets.begin(), p_triplets.end());
        impl_->P.makeCompressed();

        // Cache the value-array slot of every reserved nullspace entry, so a
        // cycle writes values instead of doing sparse lookups. coeff absorbs
        // everything but beta * P_G[j][m]; base keeps the constant part of an
        // entry whose position overlaps the tracking pattern.
        if (impl_->ns_cost.enabled)
        {
            const double dt3 = dt2 * dt;
            double* values = impl_->P.valuePtr();
            for (int k = 1; k <= N; ++k)
            {
                for (int i = 0; i < k; ++i)
                {
                    const double bi = basisAt(k, i).pos;
                    for (int l = i; l < k; ++l)
                    {
                        const double bl = basisAt(k, l).pos;
                        for (size_t j = 0; j < kNumAxes; ++j)
                        {
                            for (size_t m = 0; m < kNumAxes; ++m)
                            {
                                const auto col_i = static_cast<Eigen::Index>(i * kNumAxes + j);
                                const auto col_l = static_cast<Eigen::Index>(l * kNumAxes + m);
                                const int at = valueIndex(impl_->P, col_i, col_l);
                                if (at < 0)
                                {
                                    impl_->layout_broken = true;
                                    continue;
                                }
                                impl_->ns_slots.push_back(
                                    {at, static_cast<int>(j), static_cast<int>(m),
                                     impl_->jerk_scale[j] * dt3 * bi * impl_->jerk_scale[m] * dt3 * bl, values[at]});
                            }
                        }
                    }
                }
            }
        }
    }

    MPCSolver::~MPCSolver() = default;

    const std::vector<int>& MPCSolver::constrainedSteps() const noexcept { return impl_->constrained_steps; }

    Result<MpcOutput> MPCSolver::compute(const estimation::StateEstimator& estimator,
                                         const reference::ReferenceBuffer& reference, size_t reference_start_index,
                                         const std::vector<cbf::CbfRow>& cbf_rows)
    {
        if (impl_->hpipm)
        {
            auto valid = HpipmSolver::validate(impl_->config, impl_->cbf, impl_->ns_cost);
            if (!valid) return Result<MpcOutput>::failure(valid.code, valid.message);
            if (impl_->cbf.enabled)
                return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "HPIPM requires nodal prediction geometry");
            auto initial = impl_->hpipm->initialPrediction(estimator, reference, reference_start_index);
            if (!initial) return initial;
            return impl_->hpipm->solve(estimator, reference, reference_start_index, {}, 0.0);
        }
        const auto start = std::chrono::steady_clock::now();

        if (impl_->layout_broken)
        {
            return Result<MpcOutput>::failure(ErrorCode::kModelError,
                                              "reserved CBF coefficients not found in the assembled QP");
        }

        const int N = impl_->config.horizon;
        const size_t kNumAxes = static_cast<size_t>(impl_->n_axes);

        const auto q0 = toEigen(estimator.commandPosition(), kNumAxes);
        const auto v0 = toEigen(estimator.commandVelocity(), kNumAxes);
        const auto a0 = toEigen(estimator.commandAcceleration(), kNumAxes);

        const auto n = impl_->n_u;
        const double dt = impl_->config.dt;
        const double dt2 = dt * dt;
        const double dt3 = dt2 * dt;

        // Every knot quantity is affine in the jerks: x_k = r' w_tilde + off_k,
        // with off_k the free response of (q0, v0, a0). P holds r r'; the cross
        // term 2 W (off_k - target) r is what belongs here.
        // Track asks for feedforward only when the reference really carries a
        // state sequence; otherwise the window is Regulate's rest setpoint.
        const bool track = (impl_->config.reference_mode == ReferenceMode::kPSF) && reference.hasStateReference();

        impl_->q.setZero();
        for (int k = 1; k <= N; ++k)
        {
            reference::NominalState ref_state{};
            const bool has_state =
                track && reference.getState(reference_start_index + static_cast<size_t>(k - 1), ref_state);
            JointPosition ref_rad{};
            if (!reference.get(reference_start_index + static_cast<size_t>(k - 1), ref_rad))
            {
                ref_rad = estimator.commandPosition();  // hold current if no ref
            }
            const auto ref = toEigen(ref_rad, kNumAxes);
            const double w_track = (k == N && !track)
                                       ? impl_->config.weight_tracking * impl_->config.terminal_weight_factor
                                       : impl_->config.weight_tracking;
            const double t_k = static_cast<double>(k) * dt;
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                const auto ax = static_cast<Eigen::Index>(j);
                const double s = impl_->jerk_scale[j];
                const double pos_gain = s * dt3;
                const double vel_gain = s * dt2;
                const double acc_gain = s * dt;

                const double w_vel_ref = track ? impl_->config.weight_track_velocity : impl_->config.weight_velocity;
                const double w_acc_ref =
                    track ? impl_->config.weight_track_acceleration : impl_->config.weight_acceleration;
                double w_vel = w_vel_ref * dt2;
                double w_acc = w_acc_ref * dt2;
                if (k == N && !track)
                {
                    w_vel += impl_->config.weight_terminal_velocity;
                    w_acc += impl_->config.weight_terminal_acceleration * dt2;
                }

                const double pos_off = q0[ax] + v0[ax] * t_k + 0.5 * a0[ax] * t_k * t_k - ref[ax];
                const double vel_off = (v0[ax] + a0[ax] * t_k) - (has_state ? ref_state.velocity[ax] : 0.0);
                const double acc_off = a0[ax] - (has_state ? ref_state.acceleration[ax] : 0.0);

                for (int i = 0; i < k; ++i)
                {
                    const Basis b = basisAt(k, i);
                    impl_->q[static_cast<Eigen::Index>(i * kNumAxes + j)] +=
                        2.0 * (w_track * pos_off * pos_gain * b.pos + w_vel * vel_off * vel_gain * b.vel +
                               w_acc * acc_off * acc_gain * b.acc);
                }
            }
        }

        // Track's jerk term is a deviation from the nominal jerk, so the
        // linear pull lands here; the P diagonal was assembled with the same
        // weight. Regulate keeps its plain jerk regularization.
        if (track)
        {
            const double wj = impl_->config.weight_track_jerk;
            for (int i = 0; i < N; ++i)
            {
                reference::NominalState ref_state{};
                if (!reference.getState(reference_start_index + static_cast<size_t>(i), ref_state))
                {
                    continue;
                }
                for (size_t j = 0; j < kNumAxes; ++j)
                {
                    const double gain = impl_->jerk_scale[j] * dt;
                    // The decision variable is w / j_max, so the physical jerk
                    // reference is divided back by the same scale.
                    impl_->q[static_cast<Eigen::Index>(i * kNumAxes + j)] +=
                        -2.0 * wj * gain * gain * (ref_state.jerk[j] / impl_->jerk_scale[j]);
                }
            }
        }

        // Nullspace tangent cost: the SGR reference is left alone; this term
        // only rewrites the reserved P entries and adds a linear pull toward a
        // bounded tangent step inside the enforced rows' common nullspace.
        // The projector and the target are recomputed every window, which is
        // also why the solver must refactorize P each cycle.
        double tangent_norm = 0.0;
        if (impl_->ns_cost.enabled)
        {
            const auto enforced_count = [&]()
            {
                const size_t cap = static_cast<size_t>(impl_->n_slack);
                size_t count = 0;
                for (size_t slot = 0; slot < cap && slot < cbf_rows.size(); ++slot)
                {
                    if (cbf_rows[slot].active)
                    {
                        ++count;
                    }
                }
                return count;
            }();

            double beta_eff = 0.0;
            Eigen::MatrixXd projector =
                Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(kNumAxes), static_cast<Eigen::Index>(kNumAxes));
            if (enforced_count > 0 && impl_->ns_cost.gain > 0.0 && impl_->ns_cost.tangent_step_rad > 0.0)
            {
                Eigen::MatrixXd G(static_cast<Eigen::Index>(enforced_count), kNumAxes);
                {
                    Eigen::Index row = 0;
                    const size_t cap = static_cast<size_t>(impl_->n_slack);
                    for (size_t slot = 0; slot < cap && slot < cbf_rows.size(); ++slot)
                    {
                        if (!cbf_rows[slot].active)
                        {
                            continue;
                        }
                        for (size_t j = 0; j < kNumAxes; ++j)
                        {
                            G(row, static_cast<Eigen::Index>(j)) = cbf_rows[slot].grad[j];
                        }
                        ++row;
                    }
                }
                Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(G);
                const Eigen::MatrixXd pinv = cod.pseudoInverse();
                projector = Eigen::MatrixXd::Identity(static_cast<Eigen::Index>(kNumAxes),
                                                      static_cast<Eigen::Index>(kNumAxes)) -
                            pinv * G;

                const auto pref = toEigen(impl_->ns_cost.preferred_position_rad, kNumAxes);
                Eigen::VectorXd tangent = projector * (pref - q0);
                const double norm = tangent.norm();
                if (norm > 0.0)
                {
                    tangent *= std::min(1.0, impl_->ns_cost.tangent_step_rad / norm);
                }
                tangent_norm = tangent.norm();

                // Fade out as the setpoint approaches the goal: near arrival
                // the preference must yield to the tracking target.
                JointPosition ref1_rad{};
                if (!reference.get(reference_start_index, ref1_rad))
                {
                    ref1_rad = estimator.commandPosition();
                }
                const double dist = jointMaxAbsDiff(ref1_rad, estimator.commandPosition());
                beta_eff = impl_->ns_cost.gain * std::clamp(dist / impl_->ns_cost.yield_band_rad, 0.0, 1.0);

                if (beta_eff > 0.0)
                {
                    for (int k = 1; k <= N; ++k)
                    {
                        const double t_k = static_cast<double>(k) * dt;
                        const Eigen::VectorXd off = v0 * t_k + 0.5 * a0 * t_k * t_k;
                        const Eigen::VectorXd target = static_cast<double>(k) * tangent;
                        const Eigen::VectorXd pull = projector * off - target;
                        for (size_t j = 0; j < kNumAxes; ++j)
                        {
                            const double gain_j =
                                beta_eff * pull[static_cast<Eigen::Index>(j)] * impl_->jerk_scale[j] * dt3;
                            for (int i = 0; i < k; ++i)
                            {
                                impl_->q[static_cast<Eigen::Index>(i * kNumAxes + j)] += gain_j * basisAt(k, i).pos;
                            }
                        }
                    }
                }
            }

            // One write loop; beta_eff == 0 restores the assembly values, so
            // the no-enforced-row / faded-out cases need no separate path.
            double* values = impl_->P.valuePtr();
            for (const auto& slot : impl_->ns_slots)
            {
                values[slot.index] = slot.base + beta_eff * slot.coeff * projector(slot.j, slot.m);
            }
        }

        // Bounds. The rows were divided by their own leading coefficient at
        // assembly, so the free response and the limit go here, divided by the
        // same factor and by jerk_scale[j] because the variables are w / j_max.
        //
        // Position and velocity are bounded at the knots only, and a knot-only
        // bound is not a bound on the samples in between: q is cubic and v is
        // quadratic over a window. Both are pulled in by the chord margin
        // (max |f''| T^2 / 8), which makes the knot rows sufficient for every
        // instant of the window -- and therefore for every 1 ms sample of it.
        for (int k = 1; k <= N; ++k)
        {
            const double t_k = static_cast<double>(k) * dt;
            const double pos_scale = posRowScale(k);
            const double vel_scale = velRowScale(k);
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                const auto idx = static_cast<Eigen::Index>((k - 1) * kNumAxes + j);
                const auto ax = static_cast<Eigen::Index>(j);
                const double s = impl_->jerk_scale[j];
                const double a_max = impl_->limit.acceleration_max[j];
                const double j_max = impl_->limit.jerk_max[j];

                const double pos_off = q0[ax] + v0[ax] * t_k + 0.5 * a0[ax] * t_k * t_k;
                const double vel_off = v0[ax] + a0[ax] * t_k;

                // Position, pulled in so the cubic inside the window cannot
                // leave the box between two legal knots.
                double q_lo = impl_->limit.position_min[j] + chordMargin(a_max, dt);
                double q_hi = impl_->limit.position_max[j] - chordMargin(a_max, dt);
                if (q_lo > q_hi)
                {
                    q_lo = q_hi = 0.5 * (impl_->limit.position_min[j] + impl_->limit.position_max[j]);
                }
                const double pos_gain = s * dt3 * pos_scale;
                impl_->l[idx] = (q_lo - pos_off) / pos_gain;
                impl_->u[idx] = (q_hi - pos_off) / pos_gain;

                // Velocity, pulled in by the same argument on the parabola.
                double v_lim = impl_->limit.velocity_max[j] - chordMargin(j_max, dt);
                if (!(v_lim > 0.0))
                {
                    v_lim = impl_->limit.velocity_max[j];
                }
                const double vel_gain = s * dt2 * vel_scale;
                impl_->l[n + idx] = (-v_lim - vel_off) / vel_gain;
                impl_->u[n + idx] = (v_lim - vel_off) / vel_gain;

                // Acceleration is linear between knots. This heuristic inset
                // gives the solver room for residual error; it is not a bound
                // on OSQP's abs+rel termination test. Acceptance checks the
                // decoded physical trajectory independently.
                const double solver_allowance =
                    kSolverResidualAllowance * std::max(impl_->config.solver_eps_abs, impl_->config.solver_eps_rel);
                double a_lim = a_max - solver_allowance * j_max * dt;
                if (!(a_lim > 0.0))
                {
                    a_lim = a_max;
                }
                const double acc_gain = s * dt;
                impl_->l[2 * n + idx] = (-a_lim - a0[ax]) / acc_gain;
                impl_->u[2 * n + idx] = (a_lim - a0[ax]) / acc_gain;

                // Jerk is the variable itself, scaled by its own limit.
                impl_->l[3 * n + idx] = (j_max > 0.0) ? -1.0 : 0.0;
                impl_->u[3 * n + idx] = (j_max > 0.0) ? 1.0 : 0.0;
            }
        }

        int active_rows = 0;
        if (impl_->cbfEnabled())
        {
            const auto num_steps = static_cast<Eigen::Index>(impl_->constrained_steps.size());
            double* values = impl_->A.valuePtr();

            for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
            {
                const auto slot = static_cast<size_t>(b);
                const bool enforced = slot < cbf_rows.size() && cbf_rows[slot].active &&
                                      (impl_->cbf.safety.knots != cbf::KnotSelection::kNone ||
                                       impl_->cbf.decay.knots != cbf::KnotSelection::kNone);
                const cbf::CbfRow* row = enforced ? &cbf_rows[slot] : nullptr;
                const cbf::SafetyRows safety_rules(impl_->cbf.safety);
                const cbf::DecayRows decay_rules(impl_->cbf.decay);
                const auto stoppingEnvelope = [&](const BarrierAnchor& data, int k)
                {
                    double acceleration = 0.0;
                    double max_closing = impl_->cbf.enable_external_motion ? std::max(0.0, -data.external_h_dot) : 0.0;
                    double center = impl_->cbf.enable_external_motion ? -data.external_h_dot : 0.0;
                    double radius = 0.0;
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        acceleration += std::abs(data.grad[j]) * impl_->limit.acceleration_max[j];
                        max_closing += std::abs(data.grad[j]) * impl_->limit.velocity_max[j];
                        center -= data.grad[j] *
                                  (v0[static_cast<Eigen::Index>(j)] + k * dt * a0[static_cast<Eigen::Index>(j)]);
                        radius += std::abs(data.grad[j]) * impl_->limit.jerk_max[j] * 0.5 * k * k * dt2;
                    }
                    const double upper = std::min(max_closing, std::max(0.0, center + radius));
                    const double lower = std::min(upper, std::max(0.0, center - radius));
                    // Chord over the reachable positive-speed interval is an upper bound.
                    // The separate geometric row covers receding states.
                    return acceleration > 1e-12 ? std::pair<double, double>{(lower + upper) / (2.0 * acceleration),
                                                                            -lower * upper / (2.0 * acceleration)}
                                                : std::pair<double, double>{0.0, 0.0};
                };

                for (Eigen::Index s = 0; s < num_steps; ++s)
                {
                    const int k = impl_->constrained_steps[static_cast<size_t>(s)];
                    impl_->stopping_envelopes[static_cast<size_t>(b * num_steps + s)] =
                        enforced && safety_rules.stoppableAt(k)
                            ? stoppingEnvelope(barrierAnchor(*row, static_cast<int>(s), impl_->geometricSafetyAt(k)), k)
                            : std::pair<double, double>{0.0, 0.0};
                }

                // The CBF rows are the only ones that mix joints, so this is
                // where jerk_scale survives as a coefficient rather than
                // cancelling into the bounds. Each slot also carries how long
                // its window has been integrated by the knot it constrains.
                for (size_t j = 0; j < kNumAxes; ++j)
                {
                    for (const auto& slot_at : impl_->grad_slots[slot][j])
                    {
                        double g = 0.0;
                        double coeff = slot_at.coeff;
                        if (enforced)
                        {
                            const bool geometric =
                                slot_at.safety
                                    ? impl_->geometricSafetyAt(
                                          impl_->constrained_steps[static_cast<size_t>(slot_at.step)])
                                    : !decay_rules.brakeMarginAt(
                                          impl_
                                              ->row_info[static_cast<size_t>(impl_->A.innerIndexPtr()[slot_at.index] -
                                                                             impl_->row_cbf_safety)]
                                              .knot);
                            const auto data = barrierAnchor(*row, slot_at.step, geometric);
                            g = data.grad[j] * impl_->jerk_scale[j] / impl_->barrier_scale;
                            if (slot_at.stoppable)
                                coeff +=
                                    impl_->stopping_envelopes[static_cast<size_t>(b * num_steps + slot_at.step)].first *
                                    slot_at.velocity_coeff;
                        }
                        values[slot_at.index] = g * coeff;
                    }
                }

                // Splitting q_k into the known free response and the jerk terms leaves
                // the free response plus the anchor displacement in the bound.
                const auto freeResponse = [&](const double* grad, int k)
                {
                    const double t_k = static_cast<double>(k) * dt;
                    double sum = 0.0;
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        const auto ax = static_cast<Eigen::Index>(j);
                        sum += grad[j] * (v0[ax] * t_k + 0.5 * a0[ax] * t_k * t_k);
                    }
                    return sum;
                };
                const auto anchorTerm = [&](const double* grad, const double* anchor)
                {
                    if (anchor == nullptr)
                    {
                        return 0.0;
                    }
                    double sum = 0.0;
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        sum += grad[j] * (anchor[j] - q0[static_cast<Eigen::Index>(j)]);
                    }
                    return sum;
                };

                for (Eigen::Index s = 0; s < num_steps; ++s)
                {
                    const Eigen::Index qp_row = impl_->row_cbf_safety + b * num_steps + s;
                    const int k = impl_->constrained_steps[static_cast<size_t>(s)];
                    const Eigen::Index stop_row = impl_->row_cbf_stop + b * num_steps + s;
                    impl_->l[stop_row] = -kInf;
                    impl_->u[stop_row] = kInf;
                    if (!enforced || !safety_rules.activeAt(k))
                    {
                        impl_->l[qp_row] = -kInf;
                        impl_->u[qp_row] = kInf;
                        continue;
                    }
                    const auto data = barrierAnchor(*row, static_cast<int>(s), impl_->geometricSafetyAt(k));
                    const double* grad = data.grad;
                    const double* anchor = data.position;
                    const double h = data.h;
                    const double b_ext = impl_->cbf.enable_external_motion ? data.external_h_dot : 0.0;

                    const double eps = impl_->cbf.safety.margin.epsilon_m +
                                       impl_->cbf.safety.margin.growth_per_step_m * static_cast<double>(k);

                    impl_->l[qp_row] = (eps - h + anchorTerm(grad, anchor) - freeResponse(grad, k) - b_ext * k * dt) /
                                       impl_->barrier_scale;
                    impl_->u[qp_row] = kInf;
                    if (safety_rules.stoppableAt(k))
                    {
                        double free_v = 0.0;
                        for (size_t j = 0; j < kNumAxes; ++j)
                            free_v += grad[j] *
                                      (v0[static_cast<Eigen::Index>(j)] + a0[static_cast<Eigen::Index>(j)] * k * dt);
                        const auto envelope = impl_->stopping_envelopes[static_cast<size_t>(b * num_steps + s)];
                        impl_->l[stop_row] = impl_->l[qp_row] + (envelope.second - envelope.first * (free_v + b_ext)) /
                                                                    impl_->barrier_scale;
                    }
                }

                const int decay_steps = (impl_->cbf.decay.knots == cbf::KnotSelection::kAll ||
                                         impl_->cbf.decay.knots == cbf::KnotSelection::kAfterFirst)
                                            ? N
                                            : 1;
                for (int k = 1; k <= decay_steps; ++k)
                {
                    const Eigen::Index decay_row = impl_->row_cbf_decay + b * decay_steps + k - 1;
                    if (!enforced || !decay_rules.activeAt(k))
                    {
                        impl_->l[decay_row] = -kInf;
                    }
                    else
                    {
                        const auto data = barrierAnchor(*row, decay_steps > 1 ? -1 : 0, !decay_rules.brakeMarginAt(k));
                        const double* grad = data.grad;
                        const double* anchor = data.position;
                        const double h = data.h;
                        const double b_ext = impl_->cbf.enable_external_motion ? data.external_h_dot : 0.0;
                        // Knot zero is measured, not re-anchored. For first-step
                        // decay use h_hat(q1) - (1-gamma) * h(q0), including when
                        // the future geometry anchor differs from q0.
                        const auto initial = barrierAnchor(*row, -1, !decay_rules.brakeMarginAt(k));
                        const double offset = decay_steps == 1
                                                  ? (1.0 - impl_->cbf.decay.gamma) * initial.h - h
                                                  : -impl_->cbf.decay.gamma * h;
                        impl_->l[decay_row] =
                            (offset + anchorTerm(grad, anchor) - freeResponse(grad, k) +
                             (1.0 - impl_->cbf.decay.gamma) * freeResponse(grad, k - 1) -
                             b_ext * dt * (1.0 + impl_->cbf.decay.gamma * (k - 1))) /
                            impl_->barrier_scale;
                    }
                    impl_->u[decay_row] = kInf;
                }

                // The contact's shared slack is non-negative when either row
                // family has an active soft row. Otherwise, fix it to zero.
                {
                    bool allow_slack = false;
                    if (enforced)
                    {
                        for (const int k : impl_->constrained_steps)
                            allow_slack |= safety_rules.activeAt(k) && !safety_rules.hardAt(k);
                        for (int k = 1; k <= decay_steps; ++k)
                            allow_slack |= decay_rules.activeAt(k) && !decay_rules.hardAt(k);
                    }
                    impl_->l[impl_->row_slack_bound + b] = 0.0;
                    impl_->u[impl_->row_slack_bound + b] = allow_slack ? kInf : 0.0;
                    impl_->q[impl_->n_u + b] = allow_slack ? impl_->cbf.slack.weight_linear * impl_->slack_scale : 0.0;
                }

                if (enforced)
                {
                    ++active_rows;
                }
            }
        }

        Eigen::VectorXd solution;
        SolveInfo info;
        if (impl_->config.qp_backend == QpBackend::kClarabel)
        {
            // One-shot IPM: the stacked nonnegative-cone form is rebuilt every
            // cycle because the finite/infinite bound pattern follows the CBF
            // rows. No warm start (Clarabel has none) and no OSQP state is
            // touched, so a backend switch mid-run is clean.
            ClarabelSolver::Options clarabel_options;
            clarabel_options.max_iterations = impl_->config.max_solver_iterations;
            clarabel_options.tolerance = impl_->config.solver_eps_abs;
            clarabel_options.time_limit_s = impl_->config.clarabel_time_limit_s;
            impl_->clarabel.setOptions(clarabel_options);
            auto solved = impl_->clarabel.solve(impl_->P, impl_->q, impl_->A, impl_->l, impl_->u);
            if (!solved)
            {
                return Result<MpcOutput>::failure(solved.code, std::move(solved.message));
            }
            solution = std::move(solved.value);
            info = impl_->clarabel.lastSolveInfo();
        }
        else if (impl_->config.qp_backend == QpBackend::kPiqp)
        {
            // One-shot IPM over range rows: h_l <= A x <= h_u, one row per
            // MIM constraint, no cone row doubling.
            PiqpSolver::Options piqp_options;
            piqp_options.max_iterations = impl_->config.max_solver_iterations;
            piqp_options.eps_abs = impl_->config.solver_eps_abs;
            piqp_options.eps_rel = impl_->config.solver_eps_abs;
            impl_->piqp.setOptions(piqp_options);
            auto solved = impl_->piqp.solve(impl_->P, impl_->q, impl_->A, impl_->l, impl_->u);
            if (!solved)
            {
                const auto n_steps = static_cast<Eigen::Index>(impl_->constrained_steps.size());
                const int d_steps = (impl_->cbf.decay.knots == cbf::KnotSelection::kAll ||
                                     impl_->cbf.decay.knots == cbf::KnotSelection::kAfterFirst)
                                        ? N
                                        : 1;
                std::string diag;
                for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
                {
                    if (static_cast<size_t>(b) >= cbf_rows.size() || !cbf_rows[b].active) continue;
                    const auto& r = cbf_rows[b];
                    const Eigen::Index qp_s0 = impl_->row_cbf_safety + b * n_steps;
                    const Eigen::Index qp_d0 = impl_->row_cbf_decay + b * d_steps;
                    double jerk_box_max = 0.0;
                    for (size_t j = 0; j < kNumAxes; ++j)
                        jerk_box_max += std::abs(impl_->A.coeff(qp_s0, static_cast<Eigen::Index>(j)));
                    if (cbf::SafetyRows(impl_->cbf.safety).hardAt(1) && impl_->l[qp_s0] > jerk_box_max)
                    {
                        const auto data = barrierAnchor(r, 0, true);
                        char message[512];
                        std::snprintf(message, sizeof(message),
                                      "; hard geometric safety row slot=%d: h=%.9g m, "
                                      "required_jerk_displacement=%.9g m, jerk_box_max=%.9g m",
                                      static_cast<int>(b), data.h, impl_->l[qp_s0] * impl_->barrier_scale,
                                      jerk_box_max * impl_->barrier_scale);
                        return Result<MpcOutput>::failure(solved.code,
                                                          solved.message + message + " pair=" + r.pair_key);
                    }
                    diag += " [slot " + std::to_string(b) + " " + r.pair_key + " h=" + std::to_string(r.h) +
                            " s0_l=" + std::to_string(impl_->l[qp_s0]) + " d0_l=" + std::to_string(impl_->l[qp_d0]) +
                            "]";
                }
                return Result<MpcOutput>::failure(solved.code, solved.message + diag);
            }
            solution = std::move(solved.value);
            info = impl_->piqp.lastSolveInfo();
        }
        else
        {
            if (!impl_->solver_ready)
            {
                SolverOptions solver_options;
                solver_options.max_iterations = impl_->config.max_solver_iterations;
                solver_options.polish = impl_->config.polish;
                solver_options.eps_abs = impl_->config.solver_eps_abs;
                solver_options.eps_rel = impl_->config.solver_eps_rel;
                solver_options.warm_start = impl_->config.solver_warm_start;
                solver_options.scaling = impl_->config.solver_scaling;
                solver_options.rho = impl_->config.solver_rho;
                solver_options.adaptive_rho = impl_->config.solver_adaptive_rho;
                impl_->solver.setOptions(solver_options);
                auto setup = impl_->solver.setup(impl_->P, impl_->q, impl_->A, impl_->l, impl_->u);
                if (!setup)
                {
                    return Result<MpcOutput>::failure(setup.code, std::move(setup.message));
                }
                impl_->solver_ready = true;
            }
            else
            {
                if (impl_->cbfEnabled())
                {
                    // P changes whenever the nullspace cost rewrote it this cycle,
                    // which also forces the solver to refactorize.
                    auto mat =
                        impl_->solver.updateMatrixValues(impl_->ns_cost.enabled ? &impl_->P : nullptr, &impl_->A);
                    if (!mat)
                    {
                        return Result<MpcOutput>::failure(mat.code, std::move(mat.message));
                    }
                }
                auto update = impl_->solver.update(impl_->q, impl_->l, impl_->u);
                if (!update)
                {
                    return Result<MpcOutput>::failure(update.code, std::move(update.message));
                }
            }

            auto solved = impl_->solver.solve();
            if (!solved)
            {
                return Result<MpcOutput>::failure(solved.code, std::move(solved.message));
            }
            solution = std::move(solved.value);
            info = impl_->solver.lastSolveInfo();
        }

        MpcOutput out;
        out.dof = static_cast<std::size_t>(impl_->n_axes);
        out.solver_success = true;
        out.active_cbf_rows = active_rows;
        out.solver_iterations = info.iterations;
        out.solver_converged = info.converged;
        out.solver_status = info.status;
        out.solver_primal_residual = info.primal_residual;
        // Back to radians and metres: the solver worked in w / j_max and
        // xi / slack_scale. ADMM's x can leave |w_tilde| <= 1 when polish is
        // off or the iterate is capped; the 1 ms fill plays this jerk and the
        // analytic wire-state gate checks it directly. Project the jerk block
        // back before anything consumes it. Slack stays as returned.
        out.tangent_cost_norm_rad = tangent_norm;

        const auto w_block = solution.head(impl_->n_u);
        out.max_w_tilde = w_block.cwiseAbs().maxCoeff();
        out.max_w0_tilde = w_block.head(static_cast<Eigen::Index>(kNumAxes)).cwiseAbs().maxCoeff();
        out.n_w_outside = static_cast<int>((w_block.cwiseAbs().array() > 1.0).count());

        Eigen::VectorXd w_tilde = solution;
        double raw_hard_violation = 0.0;
        if (impl_->cbfEnabled())
        {
            const Eigen::VectorXd raw_ax = impl_->A * w_tilde;
            for (Eigen::Index r = impl_->row_cbf_safety; r < impl_->row_slack_bound; ++r)
            {
                if (impl_->row_info[static_cast<size_t>(r - impl_->row_cbf_safety)].slack_column >= 0) continue;
                raw_hard_violation = std::max(raw_hard_violation, impl_->l[r] - raw_ax[r]);
            }
            raw_hard_violation = std::max(0.0, raw_hard_violation * impl_->barrier_scale);
        }
        w_tilde.head(impl_->n_u) = w_tilde.head(impl_->n_u).cwiseMax(-1.0).cwiseMin(1.0);
        if (impl_->cbfEnabled())
        {
            // Clipping the jerk block changes the CBF left-hand side.
            // Soft CBF slack is an explicit decision variable, so repair
            // only that variable to the least non-negative value that
            // makes the *executed* jerk plan satisfy every live row. This
            // is not a trajectory fallback and does not alter q/v/a.
            Eigen::VectorXd ax = impl_->A * w_tilde;
            for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
            {
                if (impl_->u[impl_->row_slack_bound + b] == 0.0)
                {
                    w_tilde[impl_->n_u + b] = 0.0;
                    continue;
                }
                double required = w_tilde[impl_->n_u + b];
                for (Eigen::Index r = impl_->row_cbf_safety; r < impl_->row_slack_bound; ++r)
                {
                    const auto& metadata = impl_->row_info[static_cast<size_t>(r - impl_->row_cbf_safety)];
                    if (metadata.slack_column == impl_->n_u + b && ax[r] < impl_->l[r])
                    {
                        required =
                            std::max(required, w_tilde[impl_->n_u + b] +
                                                   (impl_->l[r] - ax[r]) * impl_->barrier_scale / impl_->slack_scale);
                    }
                }
                w_tilde[impl_->n_u + b] = std::max(0.0, required);
            }
        }

        // Acceptance is independent of OSQP's convergence flag. Recover each
        // row's physical units rather than compare a global scaled residual.
        auto rowScale = [&](Eigen::Index r)
        {
            if (r < 4 * n)
            {
                const auto idx = r % n;
                const int k = static_cast<int>(idx / impl_->n_axes) + 1;
                const auto j = static_cast<size_t>(idx % impl_->n_axes);
                const double s = impl_->jerk_scale[j];
                if (r < n) return s * dt3 * posRowScale(k);
                if (r < 2 * n) return s * dt2 * velRowScale(k);
                if (r < 3 * n) return s * dt;
                return s;
            }
            if (r < impl_->row_slack_bound) return impl_->barrier_scale;
            return impl_->slack_scale;
        };
        auto checkRows = [&](const Eigen::VectorXd& x)
        {
            const Eigen::VectorXd ax = impl_->A * x;
            QpRowResidual worst;
            double worst_ratio = -1.0;
            for (Eigen::Index r = 0; r < ax.size(); ++r)
            {
                const double scale = rowScale(r);
                const double violation = std::isfinite(ax[r])
                                             ? std::max({0.0, impl_->l[r] - ax[r], ax[r] - impl_->u[r]}) * scale
                                             : std::numeric_limits<double>::infinity();
                double magnitude = 1.0;
                int axis = -1, knot = -1;
                const char* quantity = r < impl_->row_slack_bound ? "barrier_m" : "slack_m";
                if (r < 4 * n)
                {
                    axis = static_cast<int>((r % n) % impl_->n_axes);
                    knot = static_cast<int>((r % n) / impl_->n_axes) + 1;
                    if (r < n)
                    {
                        quantity = "position_rad";
                        magnitude = std::max(std::abs(impl_->limit.position_min[axis]),
                                             std::abs(impl_->limit.position_max[axis]));
                    }
                    else if (r < 2 * n)
                    {
                        quantity = "velocity_rad_s";
                        magnitude = impl_->limit.velocity_max[axis];
                    }
                    else if (r < 3 * n)
                    {
                        quantity = "acceleration_rad_s2";
                        magnitude = impl_->limit.acceleration_max[axis];
                    }
                    else
                    {
                        quantity = "jerk_rad_s3";
                        magnitude = impl_->limit.jerk_max[axis];
                    }
                }
                double tolerance = safety::kLimitAbsoluteTolerance + safety::kLimitRelativeTolerance * magnitude;
                // Rows are inset from the physical box. Spending that inset
                // is allowed only because the decoded cubic is checked below.
                if (r < n)
                    tolerance += chordMargin(impl_->limit.acceleration_max[axis], dt);
                else if (r < 2 * n)
                    tolerance += chordMargin(impl_->limit.jerk_max[axis], dt);
                else if (r < 3 * n)
                    tolerance += kSolverResidualAllowance *
                                 std::max(impl_->config.solver_eps_abs, impl_->config.solver_eps_rel) *
                                 impl_->limit.jerk_max[axis] * dt;
                // Preserve the existing hard-CBF physical row tolerance;
                // this is a linearized-row accuracy contract, not clearance.
                else if (r >= 4 * n)
                    tolerance = 1e-5;
                if (violation / tolerance > worst_ratio)
                {
                    worst_ratio = violation / tolerance;
                    worst = {static_cast<int>(r), axis, knot, quantity, violation, tolerance};
                }
            }
            return worst;
        };
        out.raw_worst_row = checkRows(solution);
        out.output_worst_row = checkRows(w_tilde);
        auto rejectCandidate = [&](const std::string& reason)
        {
            if (impl_->capture_rejected && !impl_->rejected)
            {
                auto snapshot = std::make_unique<RejectedQpSnapshot>();
                snapshot->P = impl_->P;
                snapshot->A = impl_->A;
                snapshot->q = impl_->q;
                snapshot->l = impl_->l;
                snapshot->u = impl_->u;
                snapshot->raw_solution = solution;
                snapshot->output_solution = w_tilde;
                snapshot->row_physical_scale.resize(impl_->A.rows());
                for (Eigen::Index r = 0; r < impl_->A.rows(); ++r) snapshot->row_physical_scale[r] = rowScale(r);
                snapshot->initial_position = estimator.commandPosition();
                snapshot->initial_velocity = estimator.commandVelocity();
                snapshot->initial_acceleration = estimator.commandAcceleration();
                snapshot->jerk_scale = impl_->jerk_scale;
                snapshot->config = impl_->config;
                snapshot->limits = impl_->limit;
                snapshot->slack_scale = impl_->slack_scale;
                snapshot->barrier_scale = impl_->barrier_scale;
                snapshot->status = info.status;
                snapshot->iterations = info.iterations;
                snapshot->primal_residual = info.primal_residual;
                snapshot->dual_residual = info.dual_residual;
                snapshot->reason = reason;
                impl_->rejected = std::move(snapshot);
            }
            return Result<MpcOutput>::failure(ErrorCode::kLimitViolation, reason);
        };
        if (out.output_worst_row.physical_violation > out.output_worst_row.tolerance)
        {
            const auto& r = out.output_worst_row;
            char message[320];
            std::snprintf(message, sizeof(message),
                          "QP candidate rejected: row=%d %s axis_index=%d knot=%d physical_violation=%.17g "
                          "allowance=%.17g status=%d",
                          r.row, r.quantity, r.axis, r.knot, r.physical_violation, r.tolerance, info.status);
            return rejectCandidate(message);
        }

        JointPosition segment_q = estimator.commandPosition();
        JointPosition segment_v = estimator.commandVelocity();
        JointPosition segment_a = estimator.commandAcceleration();
        for (int k = 0; k < N; ++k)
        {
            JointPosition jerk{};
            for (size_t j = 0; j < kNumAxes; ++j)
                jerk[j] = impl_->jerk_scale[j] * w_tilde[static_cast<Eigen::Index>(k * kNumAxes + j)];
            const auto checked = safety::checkCubicSegment(impl_->limit, segment_q, segment_v, segment_a, jerk, dt);
            if (!checked.valid)
                return rejectCandidate("QP segment " + std::to_string(k + 1) + ": " + checked.message());
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                segment_q[j] += segment_v[j] * dt + segment_a[j] * dt2 / 2 + jerk[j] * dt3 / 6;
                segment_v[j] += segment_a[j] * dt + jerk[j] * dt2 / 2;
                segment_a[j] += jerk[j] * dt;
            }
        }

        // A capped ADMM iterate is not necessarily feasible. In hard mode
        // evaluate the plan actually returned (including jerk projection),
        // with slack exactly zero, rather than trusting a status or penalty.
        if (impl_->cbfEnabled())
        {
            constexpr double kHardBarrierToleranceM = 1e-5;
            const Eigen::VectorXd ax = impl_->A * w_tilde;
            for (Eigen::Index r = impl_->row_cbf_safety; r < impl_->row_slack_bound; ++r)
            {
                if (impl_->row_info[static_cast<size_t>(r - impl_->row_cbf_safety)].slack_column >= 0) continue;
                if (!std::isfinite(ax[r]) || (impl_->l[r] - ax[r]) * impl_->barrier_scale > kHardBarrierToleranceM)
                {
                    return Result<MpcOutput>::failure(
                        ErrorCode::kSolverFailed,
                        "hard CBF rejected projected QP plan: raw residual=" +
                            std::to_string(raw_hard_violation * 1000.0) + " mm, projected residual=" +
                            std::to_string(std::max(0.0, (impl_->l[r] - ax[r]) * impl_->barrier_scale) * 1000.0) +
                            " mm");
                }
            }
        }

        // The first window's jerk is the whole plan for that window -- the
        // sender plays out the cubic it defines.
        Eigen::VectorXd w0(static_cast<Eigen::Index>(kNumAxes));
        for (size_t j = 0; j < kNumAxes; ++j)
        {
            const auto ax = static_cast<Eigen::Index>(j);
            w0[ax] = impl_->jerk_scale[j] * w_tilde[ax];
            out.next_jerk[j] = w0[ax];
        }
        out.next_command = toJointRad(q0 + v0 * dt + (0.5 * a0 + w0 * (dt / 6.0)) * dt2, kNumAxes);

        // Full predicted plan at every knot, in command units. The runtime's
        // SCP pass queries geometry at these positions; without SCP they are
        // diagnostics-only and cost one N x dof loop.
        out.predicted_knots.assign(static_cast<size_t>(N), JointPosition{});
        out.predicted_velocities.assign(static_cast<size_t>(N), JointPosition{});
        for (int k = 1; k <= N; ++k)
        {
            const double t_k = static_cast<double>(k) * dt;
            JointPosition q_k{};
            JointPosition v_k{};
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                double pos = q0[static_cast<Eigen::Index>(j)] + v0[static_cast<Eigen::Index>(j)] * t_k +
                             0.5 * a0[static_cast<Eigen::Index>(j)] * t_k * t_k;
                double vel = v0[static_cast<Eigen::Index>(j)] + a0[static_cast<Eigen::Index>(j)] * t_k;
                for (int i = 0; i < k; ++i)
                {
                    const Basis b = basisAt(k, i);
                    const double w_phys = impl_->jerk_scale[j] * w_tilde[static_cast<Eigen::Index>(i * kNumAxes + j)];
                    pos += b.pos * dt3 * w_phys;
                    vel += b.vel * dt2 * w_phys;
                }
                q_k[j] = pos;
                v_k[j] = vel;
            }
            out.predicted_knots[static_cast<size_t>(k - 1)] = q_k;
            out.predicted_velocities[static_cast<size_t>(k - 1)] = v_k;
        }

        if (active_rows > 0)
        {
            out.max_slack =
                std::max(out.max_slack, (w_tilde.segment(impl_->n_u, impl_->n_slack) * impl_->slack_scale).maxCoeff());

            // Predicted clearance from the linearized barrier, at the steps that
            // were constrained, using the same SCP anchor and external motion
            // as the safety lower bound (without adding slack).
            const auto num_steps = static_cast<Eigen::Index>(impl_->constrained_steps.size());
            for (Eigen::Index b = 0; b < impl_->n_slack; ++b)
            {
                const auto slot = static_cast<size_t>(b);
                if (slot >= cbf_rows.size() || !cbf_rows[slot].active)
                {
                    continue;
                }
                for (Eigen::Index s = 0; s < num_steps; ++s)
                {
                    const int k = impl_->constrained_steps[static_cast<size_t>(s)];
                    const double t_k = static_cast<double>(k) * dt;
                    const auto& row = cbf_rows[slot];
                    const auto data = barrierAnchor(row, static_cast<int>(s), impl_->geometricSafetyAt(k));
                    const double* grad = data.grad;
                    const double h = data.h;
                    const double b_ext = impl_->cbf.enable_external_motion ? data.external_h_dot : 0.0;
                    double g_dot_s = 0.0;
                    for (size_t j = 0; j < kNumAxes; ++j)
                    {
                        const auto ax = static_cast<Eigen::Index>(j);
                        double dq = v0[ax] * t_k + 0.5 * a0[ax] * t_k * t_k;
                        for (int t = 0; t < k; ++t)
                        {
                            dq += impl_->jerk_scale[j] * dt3 * basisAt(k, t).pos *
                                  w_tilde[static_cast<Eigen::Index>(t * kNumAxes + j)];
                        }
                        if (data.position != nullptr) dq += q0[ax] - data.position[j];
                        g_dot_s += grad[j] * dq;
                    }
                    out.min_predicted_h = std::min(out.min_predicted_h, h + g_dot_s + b_ext * t_k);
                }
            }
        }

        const auto end = std::chrono::steady_clock::now();
        out.solve_time_ms = std::chrono::duration<double, std::milli>(end - start).count();

        return Result<MpcOutput>::success(out);
    }

    void MPCSolver::captureFirstRejectedQp(bool enabled)
    {
        impl_->capture_rejected = enabled;
        impl_->rejected.reset();
    }

    void MPCSolver::resetPredictionWarmStart() noexcept
    {
        if (impl_->hpipm) impl_->hpipm->resetPredictionWarmStart();
    }

    Result<MpcOutput> MPCSolver::initialPrediction(const estimation::StateEstimator& estimator,
                                                   const reference::ReferenceBuffer& reference, size_t start)
    {
        if (!impl_->hpipm) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "prediction requires HPIPM");
        return impl_->hpipm->initialPrediction(estimator, reference, start);
    }

    Result<MpcOutput> MPCSolver::computePrediction(const estimation::StateEstimator& estimator,
                                                   const reference::ReferenceBuffer& reference, size_t start,
                                                   const std::vector<GeometryKnot>& geometry, double trust, bool feasibility_only)
    {
        if (!impl_->hpipm) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "prediction requires HPIPM");
        return impl_->hpipm->solve(estimator, reference, start, geometry, trust, feasibility_only);
    }

    const RejectedQpSnapshot* MPCSolver::firstRejectedQp() const noexcept { return impl_->rejected.get(); }

    Result<MpcOutput> MPCSolver::projectPrediction(const estimation::StateEstimator& estimator,
        const MpcOutput& seed, const reference::ReferenceBuffer& reference, size_t start,
        const std::vector<GeometryKnot>& geometry, double trust)
    {
        if (!impl_->hpipm) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "geometry projection requires HPIPM");
        return impl_->hpipm->projectPrediction(estimator, seed, reference, start, geometry, trust);
    }

    Result<MpcOutput> MPCSolver::restorePredictionTail(const estimation::StateEstimator& estimator,
        const MpcOutput& seed, const reference::ReferenceBuffer& reference, size_t start,
        const std::vector<GeometryKnot>& geometry, double trust)
    {
        if (!impl_->hpipm) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "tail repair requires HPIPM");
        return impl_->hpipm->restorePredictionTail(estimator, seed, reference, start, geometry, trust);
    }

    Result<MpcOutput> MPCSolver::dampPrediction(const MpcOutput& base, const MpcOutput& proposal,
                                                const reference::ReferenceBuffer& reference, size_t start,
                                                const std::vector<GeometryKnot>& geometry, double trust,
                                                double fraction)
    {
        if (!impl_->hpipm) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "damping requires HPIPM");
        return impl_->hpipm->dampPrediction(base, proposal, reference, start, geometry, trust, fraction);
    }

    Result<void> MPCSolver::retainPrediction(const MpcOutput& plan)
    {
        if (!impl_->hpipm) return Result<void>::failure(ErrorCode::kInvalidArgument, "prediction requires HPIPM");
        return impl_->hpipm->retainPrediction(plan);
    }

    ReplayMetrics MPCSolver::replayRejectedQp(QpBackend backend, int max_iterations, double tolerance) const
    {
        ReplayMetrics out;
        if (backend == QpBackend::kHpipm) return out;  // condensed snapshots have no OCP stage layout
        const RejectedQpSnapshot* qp = impl_->rejected.get();
        if (qp == nullptr)
        {
            return out;
        }

        const int max_iter = max_iterations > 0 ? max_iterations : qp->config.max_solver_iterations;
        const double eps = tolerance > 0.0 ? tolerance : qp->config.solver_eps_abs;

        const auto start = std::chrono::steady_clock::now();
        Eigen::VectorXd x;
        SolveInfo info;
        if (backend == QpBackend::kClarabel)
        {
            ClarabelSolver solver;
            ClarabelSolver::Options options;
            options.max_iterations = max_iter;
            options.tolerance = eps;
            solver.setOptions(options);
            auto solved = solver.solve(qp->P, qp->q, qp->A, qp->l, qp->u);
            if (!solved)
            {
                return out;
            }
            x = std::move(solved.value);
            info = solver.lastSolveInfo();
        }
        else if (backend == QpBackend::kPiqp)
        {
            PiqpSolver solver;
            PiqpSolver::Options options;
            options.max_iterations = max_iter;
            options.eps_abs = eps;
            options.eps_rel = eps;
            solver.setOptions(options);
            auto solved = solver.solve(qp->P, qp->q, qp->A, qp->l, qp->u);
            if (!solved)
            {
                return out;  // no candidate; ran stays false
            }
            x = std::move(solved.value);
            info = solver.lastSolveInfo();
        }
        else
        {
            OsqpSolver solver;
            SolverOptions options;
            options.max_iterations = max_iter;
            options.eps_abs = eps;
            options.eps_rel = eps;
            options.polish = qp->config.polish;
            options.warm_start = false;  // a frozen-QP replay is cold by definition
            options.scaling = qp->config.solver_scaling;
            options.rho = qp->config.solver_rho;
            options.adaptive_rho = qp->config.solver_adaptive_rho;
            solver.setOptions(options);
            auto setup = solver.setup(qp->P, qp->q, qp->A, qp->l, qp->u);
            if (!setup)
            {
                return out;
            }
            auto solved = solver.solve();
            if (!solved)
            {
                return out;
            }
            x = std::move(solved.value);
            info = solver.lastSolveInfo();
        }
        const auto end = std::chrono::steady_clock::now();

        out.ran = true;
        out.status = info.status;
        out.iterations = info.iterations;
        out.solve_time_ms = std::chrono::duration<double, std::milli>(end - start).count();

        const Eigen::Index n =
            static_cast<Eigen::Index>(qp->config.horizon) * static_cast<Eigen::Index>(qp->limits.dof);
        const Eigen::VectorXd ax = qp->A * x;
        for (Eigen::Index r = 0; r < ax.size(); ++r)
        {
            const double scale = r < qp->row_physical_scale.size() ? qp->row_physical_scale[r] : 1.0;
            const double violation = std::isfinite(ax[r]) ? std::max({0.0, qp->l[r] - ax[r], ax[r] - qp->u[r]}) * scale
                                                          : std::numeric_limits<double>::infinity();
            if (r < 4 * n)
            {
                if (violation > out.kinematic_violation)
                {
                    out.kinematic_violation = violation;
                    out.kinematic_row = static_cast<int>(r);
                    if (r < n)
                        out.kinematic_quantity = "position_rad";
                    else if (r < 2 * n)
                        out.kinematic_quantity = "velocity_rad_s";
                    else if (r < 3 * n)
                        out.kinematic_quantity = "acceleration_rad_s2";
                    else
                        out.kinematic_quantity = "jerk_rad_s3";
                }
            }
            else if (violation > out.barrier_violation)
            {
                out.barrier_violation = violation;
            }
        }
        const Eigen::Index n_slack = qp->q.size() - n;
        if (n_slack > 0)
        {
            out.max_slack = (x.segment(n, n_slack) * qp->slack_scale).maxCoeff();
        }
        return out;
    }

}  // namespace microi_mpc::mpc
