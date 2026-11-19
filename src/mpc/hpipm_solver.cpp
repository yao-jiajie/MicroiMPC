#include "microi_mpc/mpc/hpipm_solver.h"
#include "feedback_lqr.h"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "microi_mpc/safety/analytic_limits.h"
extern "C"
{
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>
#include <hpipm_d_part_cond.h>
}

namespace microi_mpc::mpc
{
    namespace
    {
        thread_local HpipmDiagnostics native_diagnostics;
        thread_local std::size_t replay_capacity = 0;
        thread_local std::vector<HpipmReplayProblem> replay_problems;
    }  // namespace
    HpipmDiagnostics hpipmDiagnostics() noexcept { return native_diagnostics; }
    bool hpipmSupportsHotStart() noexcept
    {
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
        return true;
#else
        return false;
#endif
    }
    void captureHpipmReplay(std::size_t maximum)
    {
        replay_problems.clear();
        replay_capacity = maximum;
        replay_problems.reserve(maximum);
    }
    std::vector<HpipmReplayProblem> takeHpipmReplay()
    {
        replay_capacity = 0;
        return std::exchange(replay_problems, {});
    }
    Result<void> HpipmSolver::validate(const MpcConfig& c, const cbf::CbfConfig& b, const NullspaceCostConfig& ns)
    {
        if (c.horizon <= 0 || !std::isfinite(c.dt) || c.dt <= 0 || c.max_solver_iterations <= 0 ||
            !std::isfinite(c.solver_eps_abs) || c.solver_eps_abs <= 0 || !std::isfinite(c.solver_eps_rel) ||
            c.solver_eps_rel < 0)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid HPIPM horizon, period or tolerance");
        for (double w : {c.weight_tracking, c.weight_velocity, c.weight_acceleration, c.weight_jerk,
                         c.weight_terminal_velocity, c.weight_terminal_acceleration, c.terminal_weight_factor,
                         c.weight_track_velocity, c.weight_track_acceleration, c.weight_track_jerk})
            if (!std::isfinite(w) || w < 0)
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "HPIPM requires finite nonnegative cost weights");
        if (ns.enabled)
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "HPIPM does not implement the experimental nullspace cost");
        if (c.hpipm_hot_start && (!c.hpipm_dual_warm_start || !hpipmSupportsHotStart()))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "HPIPM hot start requires modern HPIPM and identity-matched dual reuse");
        if (c.hpipm_scp_hot_start && (!c.hpipm_dual_warm_start || !hpipmSupportsHotStart() ||
                                     !b.enabled || !b.prediction.enabled))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "SCP hot start requires modern HPIPM prediction and dual reuse");
        if (!std::isfinite(c.hpipm_scp_hot_start_max_violation) || c.hpipm_scp_hot_start_max_violation < 0)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid SCP hot start seed threshold");
        if (c.hpipm_primal_polish_iterations < 0 || c.hpipm_primal_polish_iterations > 256 ||
            (c.hpipm_primal_polish_iterations > 0 &&
             (!b.enabled || !b.prediction.enabled || !b.prediction.accept_primal_feasible_qp)))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "primal polish requires capped prediction recovery and 0..256 projections");
        if (c.hpipm_capped_hessian_repair && c.hpipm_primal_polish_iterations == 0)
            return Result<void>::failure(ErrorCode::kInvalidArgument,"capped Hessian repair requires positive bounded primal polish iterations");
        if (c.hpipm_seed_repair_iterations < 0 || c.hpipm_seed_repair_iterations > 8 ||
            (c.hpipm_seed_repair_iterations > 0 &&
             (c.hpipm_primal_check_after == 0 || c.hpipm_primal_polish_iterations == 0)))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                "seed repair requires a primal checkpoint, bounded recovery and 0..8 projections");
        if (!std::isfinite(c.hpipm_geometry_backoff_m) || c.hpipm_geometry_backoff_m < 0 ||
            c.hpipm_geometry_backoff_m > .001 ||
            (c.hpipm_geometry_backoff_m > 0 && (!b.enabled || !b.prediction.enabled)))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "geometry backoff requires prediction geometry and 0..1 mm");
        if (!std::isfinite(c.hpipm_inset_tolerance_fraction) || c.hpipm_inset_tolerance_fraction < 0 ||
            c.hpipm_inset_tolerance_fraction > 1 ||
            (c.hpipm_inset_tolerance_fraction > 0 &&
             (!b.enabled || !b.prediction.enabled || !b.prediction.accept_primal_feasible_qp)))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "inset tolerance requires capped prediction recovery and a fraction in 0..1");
        if (c.hpipm_riccati_algorithm < -1 || c.hpipm_riccati_algorithm > 1 || c.hpipm_condensed_horizon < 0 ||
            c.hpipm_condensed_horizon > c.horizon)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid native HPIPM algorithm configuration");
        if (!std::isfinite(c.hpipm_mu0) || c.hpipm_mu0 < 0 || c.hpipm_split_step < -1 || c.hpipm_split_step > 1)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid HPIPM initialization configuration");
        if (c.hpipm_primal_check_after < 0 || c.hpipm_primal_check_after >= c.max_solver_iterations ||
            (c.hpipm_primal_check_after > 0 &&
             (!hpipmSupportsHotStart() || !b.enabled || !b.prediction.enabled ||
              !b.prediction.accept_primal_feasible_qp ||
              (c.hpipm_condensed_horizon > 0 && c.hpipm_condensed_horizon < c.horizon))))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "primal checkpoint requires modern uncondensed prediction recovery and a point before the cap");
        if(c.hpipm_primal_check_interval<0 || c.hpipm_primal_check_interval>=c.max_solver_iterations ||
            (c.hpipm_primal_check_interval>0 && c.hpipm_primal_check_after==0))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                "repeated checkpoints require an initial checkpoint and an interval below the native cap");
        if (!std::isfinite(c.hpipm_acceleration_cost_shift) || c.hpipm_acceleration_cost_shift < 0 ||
            c.hpipm_acceleration_cost_shift >= 1)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "HPIPM acceleration cost shift requires a fraction in [0,1)");
        if (!std::isfinite(c.hpipm_constraint_margin_m) || c.hpipm_constraint_margin_m < 0 ||
            c.hpipm_constraint_max_refinements < 0 || c.hpipm_constraint_max_refinements > 4)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid HPIPM constraint generation settings");
        if ((c.hpipm_constraint_generation || c.hpipm_optimality_screening) &&
            (!b.enabled || !b.prediction.enabled || !b.prediction.compact_qp))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "HPIPM constraint screening requires compact prediction geometry");
        if (c.hpipm_reference_row_hint && !c.hpipm_constraint_generation)
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "HPIPM reference row hint requires constraint generation");
        if (c.hpipm_lqr_row_hint && !c.hpipm_constraint_generation)
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "HPIPM LQR row hint requires constraint generation");
        if (b.enabled && (!b.prediction.enabled || b.max_rows <= 0))
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "HPIPM collision constraints require cbf.prediction.enabled");
        const auto& p = b.prediction;
        if (p.enabled &&
            (!b.enabled || p.max_iterations <= 0 || p.segment_samples < 1 || !std::isfinite(p.trust_region_rad) ||
             p.trust_region_rad <= 0 || !std::isfinite(p.minimum_trust_region_rad) || p.minimum_trust_region_rad <= 0 ||
             p.minimum_trust_region_rad > p.trust_region_rad || !std::isfinite(p.step_tolerance_rad) ||
             p.step_tolerance_rad <= 0 || !std::isfinite(p.tolerance_m) || p.tolerance_m <= 0 || p.tolerance_m > 1e-5 ||
             !std::isfinite(p.wall_budget_s) || p.wall_budget_s < 0 || !std::isfinite(p.restoration_trust_region_rad) ||
             (p.feasibility_recovery && p.restoration_trust_region_rad < p.trust_region_rad) ||
             p.backtracking_steps < 0 || p.backtracking_steps > 4 ||
             p.correction_projection_iterations < 0 || p.correction_projection_iterations > 256 ||
             (p.correction_projection_iterations > 0 && p.max_iterations < 2) ||
             p.nonlinear_restoration_steps < 0 || p.nonlinear_restoration_steps > 8 ||
             (p.nonlinear_restoration_steps > 0 &&
              (p.correction_projection_iterations <= 0 || p.reuse_feasible_seed)) ||
             !std::isfinite(p.restoration_cost_increase_fraction) ||
             p.restoration_cost_increase_fraction < 0 || p.restoration_cost_increase_fraction > .1 ||
             (p.restoration_cost_increase_fraction > 0 && p.nonlinear_restoration_steps == 0) ||
             (p.reuse_feasible_seed && p.max_iterations != 1) ||
             p.seed_tail_steps < 0 || p.seed_tail_steps > c.horizon ||
             (p.seed_tail_steps > 0 && (!p.reuse_feasible_seed || p.terminal_rest)) ||
             (p.seed_tail_steps > 0 && p.restoration_trust_region_rad < p.minimum_trust_region_rad) ||
             (p.terminal_rest && (c.horizon < 3 ||
                                  (c.hpipm_condensed_horizon > 0 && c.hpipm_condensed_horizon < c.horizon))) ||
             !std::isfinite(p.environment_clearance_reduction_m) || p.environment_clearance_reduction_m < 0 ||
             p.environment_clearance_full_steps < 1 || p.environment_clearance_full_steps > c.horizon ||
             !std::isfinite(p.near_stationary_cost_tolerance) || p.near_stationary_cost_tolerance < 0))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid prediction geometry configuration");
        return Result<void>::success();
    }

    struct HpipmSolver::Impl
    {
        struct Stage
        {
            struct Contact
            {
                std::string key;
                int probe = -1;
                JointPosition normal{};
                double lam_lower = .1, lam_upper = .1;
                double reference_h = 0;
            };
            Eigen::MatrixXd Q, R, S, C, D, scaled_Q, scaled_S, scaled_C;
            Eigen::VectorXd q, r, lower, upper, state_lower, state_upper;
            Eigen::VectorXd accepted_lower, accepted_upper;
            Eigen::VectorXd scaled_q, scaled_lower, scaled_upper;
            Eigen::VectorXd reachable_lower, reachable_upper;
            Eigen::VectorXd repair_row_values;
            Eigen::VectorXd repair_coefficients;
            std::vector<int> used_rows, all_rows;
            std::vector<unsigned char> selected_rows;
            std::vector<double> packed_c, packed_d, packed_lower, packed_upper;
            std::vector<Contact> contacts, saved_contacts;
            Eigen::VectorXd box_lam_lower, box_lam_upper, saved_lower, saved_upper;
            Eigen::VectorXd saved_pi;
            JointPosition reference_position{};
        };
        MpcConfig config;
        robot_model::JointLimit limits;
        cbf::CbfConfig cbf;
        int N, n, nx, capacity;
        double T;
        std::string invalid;
        bool have_plan = false;
        bool replaying = false;
        std::uint64_t prediction_epoch = 0, dual_epoch = 0;
        double hot_seed_violation = 0;
        Eigen::MatrixXd A, B, scaled_A, scaled_B;
        Eigen::VectorXd state_scale;
        Eigen::VectorXd initial, last_initial, scratch, state, scale, lower, upper, input_lower, input_upper;
        Eigen::VectorXd accepted_lower, accepted_upper;
        std::vector<int> idx_x, idx_u;
        std::vector<Stage> stages;
        std::vector<Eigen::VectorXd> inputs, previous, damped_inputs, raw_states, free_states, seed_backup;
        std::vector<Eigen::VectorXd> seed_states;
        Eigen::MatrixXd polish_direction, polish_gradient;
        std::unique_ptr<HpipmSolver> tail_solver;
        std::vector<GeometryKnot> tail_geometry;
        struct OptimalityAxis
        {
            Eigen::MatrixXd position, velocity, acceleration, samples, hessian;
            Eigen::LLT<Eigen::MatrixXd> factor;
            detail::JointLqrCurvature curvature;
            Eigen::VectorXd variance, linear, center, seed, scratch;
        };
        struct OptimalityModel
        {
            std::vector<OptimalityAxis> axes;
            bool valid = false;
        };
        OptimalityModel regulate_optimality, track_optimality;
        std::vector<JointPosition> optimality_centers, seed_positions, lqr_positions;
        d_ocp_qp_dim dim{};
        d_ocp_qp qp{};
        d_ocp_qp_sol solution{};
        d_ocp_qp_ipm_arg arg{};
        d_ocp_qp_ipm_ws workspace{};
        std::vector<char> dim_memory, qp_memory, solution_memory, arg_memory, workspace_memory;
        int condensed_N = 0;
        bool dual_valid = false;
        bool hot_seed_feasible = false;
        bool seed_incumbent_valid = false;
        d_ocp_qp_dim condensed_dim{};
        d_ocp_qp condensed_qp{};
        d_ocp_qp_sol condensed_solution{};
        d_ocp_qp_ipm_ws condensed_workspace{};
        d_part_cond_qp_arg cond_arg{};
        d_part_cond_qp_ws cond_workspace{};
        std::vector<int> blocks;
        std::vector<char> condensed_dim_memory, condensed_qp_memory, condensed_solution_memory,
            condensed_workspace_memory, cond_arg_memory, cond_workspace_memory;

        void buildOptimality(OptimalityModel& model, bool track)
        {
            const int samples = N * cbf.prediction.segment_samples;
            model.axes.resize(n);
            model.valid = true;
            for (int j = 0; j < n; ++j)
            {
                auto& axis = model.axes[j];
                axis.position = axis.velocity = axis.acceleration = Eigen::MatrixXd::Zero(N, N);
                axis.samples = Eigen::MatrixXd::Zero(samples, N);
                axis.linear = axis.center = axis.seed = axis.scratch = Eigen::VectorXd::Zero(N);
                Eigen::MatrixXd response = Eigen::MatrixXd::Zero(3, N);
                Eigen::VectorXd wp(N), wv(N), wa(N);
                for (int k = 0; k < N; ++k)
                {
                    response.row(0) += T * response.row(1) + T * T / 2 * response.row(2);
                    response.row(1) += T * response.row(2);
                    response(0, k) += B(j, j);
                    response(1, k) += B(n + j, j);
                    response(2, k) += B(2 * n + j, j);
                    axis.position.row(k) = response.row(0);
                    axis.velocity.row(k) = response.row(1);
                    axis.acceleration.row(k) = response.row(2);
                    axis.samples.row(k) = response.row(0);
                    wp[k] = 2 * config.weight_tracking * ((k == N - 1 && !track) ? config.terminal_weight_factor : 1);
                    wv[k] = 2 * ((track ? config.weight_track_velocity : config.weight_velocity) * T * T +
                                 ((k == N - 1 && !track) ? config.weight_terminal_velocity : 0));
                    wa[k] = 2 * ((track ? config.weight_track_acceleration : config.weight_acceleration) * T * T +
                                 ((k == N - 1 && !track) ? config.weight_terminal_acceleration * T * T : 0));
                }
                for (int segment = 0; segment < N; ++segment)
                    for (int probe = 0; probe < cbf.prediction.segment_samples - 1; ++probe)
                    {
                        const int sample = N + segment * (cbf.prediction.segment_samples - 1) + probe;
                        const double tau = T * (probe + 1) / cbf.prediction.segment_samples;
                        if (segment > 0)
                            axis.samples.row(sample) = axis.position.row(segment - 1) +
                                                       tau * axis.velocity.row(segment - 1) +
                                                       tau * tau / 2 * axis.acceleration.row(segment - 1);
                        axis.samples(sample, segment) += scale[j] * tau * tau * tau / 6;
                    }
                axis.hessian = axis.position.transpose() * wp.asDiagonal() * axis.position +
                               axis.velocity.transpose() * wv.asDiagonal() * axis.velocity +
                               axis.acceleration.transpose() * wa.asDiagonal() * axis.acceleration;
                axis.hessian.diagonal().array() +=
                    2 * (track ? config.weight_track_jerk : config.weight_jerk) * T * T * scale[j] * scale[j];
                axis.factor.compute(axis.hessian);
                if (axis.factor.info() != Eigen::Success)
                {
                    model.valid = false;
                    continue;
                }
                if (config.hpipm_riccati_metric)
                {
                    Eigen::Matrix3d dynamics=Eigen::Matrix3d::Identity();
                    dynamics(0,1)=T;dynamics(0,2)=T*T/2;dynamics(1,2)=T;
                    const Eigen::Vector3d input(B(j,j),B(n+j,j),B(2*n+j,j));
                    const double input_weight=2*(track ? config.weight_track_jerk : config.weight_jerk)*
                        T*T*scale[j]*scale[j];
                    axis.curvature.initialize(N,dynamics,input,[&](int k)->Eigen::Matrix3d
                    {
                        Eigen::Matrix3d q=Eigen::Matrix3d::Zero();
                        if(k)q.diagonal()<<wp[k-1],wv[k-1],wa[k-1];
                        return q;
                    },[&](int){return input_weight;});
                }
                axis.variance.resize(samples);
                for (int sample = 0; sample < samples; ++sample)
                {
                    axis.scratch = axis.samples.row(sample).transpose();
                    axis.factor.solveInPlace(axis.scratch);
                    axis.variance[sample] = axis.samples.row(sample).dot(axis.scratch);
                }
                model.valid &= axis.variance.allFinite() && (axis.variance.array() >= 0).all();
            }
        }

        bool lqrHint(OptimalityModel& model)
        {
            if (!model.valid) return false;
            for (int j = 0; j < n; ++j)
            {
                auto& axis = model.axes[j];
                for(int k=0;k<N;++k)axis.seed[k]=inputs[k][j];
                bool structured=false;
                if(config.hpipm_riccati_metric)
                {
                    bool clipped=false;
                    structured=axis.curvature.solve([&](int k)->Eigen::Vector3d
                    {
                        if(!k)return Eigen::Vector3d::Zero();
                        return {stages[k].q[j],stages[k].q[n+j],stages[k].q[2*n+j]};
                    },[&](int k){return stages[k].r[j];},[&](int k,double u){axis.center[k]=u;},clipped,false);
                }
                if(structured)++native_diagnostics.riccati_hint_solves;
                else
                {
                    axis.linear.setZero();
                    for (int k = 0; k < N; ++k)
                    {
                        axis.linear.noalias() += axis.position.row(k).transpose() * stages[k + 1].q[j] +
                                                 axis.velocity.row(k).transpose() * stages[k + 1].q[n + j] +
                                                 axis.acceleration.row(k).transpose() * stages[k + 1].q[2 * n + j];
                        axis.linear[k] += stages[k].r[j];
                    }
                    axis.center = -axis.linear;
                    axis.factor.solveInPlace(axis.center);
                    ++native_diagnostics.dense_hint_solves;
                }
                if (!axis.center.allFinite()) return false;
                axis.center = axis.center.cwiseMax(input_lower[j]).cwiseMin(input_upper[j]);
                for (int sample = 0; sample < N * cbf.prediction.segment_samples; ++sample)
                {
                    const double free = seed_positions[sample][j] - axis.samples.row(sample).dot(axis.seed);
                    lqr_positions[sample][j] = free + axis.samples.row(sample).dot(axis.center);
                    if (!std::isfinite(lqr_positions[sample][j])) return false;
                }
            }
            return true;
        }

        void seedTrajectory()
        {
            seed_states[0] = initial;
            for (int k = 0; k < N; ++k) seed_states[k + 1].noalias() = A * seed_states[k] + B * inputs[k];
            for (int sample = 0; sample < static_cast<int>(seed_positions.size()); ++sample)
            {
                if (sample < N)
                    for (int j = 0; j < n; ++j) seed_positions[sample][j] = seed_states[sample + 1][j];
                else
                {
                    const int segment = (sample - N) / (cbf.prediction.segment_samples - 1);
                    const double tau =
                        T * ((sample - N) % (cbf.prediction.segment_samples - 1) + 1) / cbf.prediction.segment_samples;
                    for (int j = 0; j < n; ++j)
                        seed_positions[sample][j] = seed_states[segment][j] + tau * seed_states[segment][n + j] +
                                                    tau * tau / 2 * seed_states[segment][2 * n + j] +
                                                    tau * tau * tau / 6 * scale[j] * inputs[segment][j];
                }
            }
        }

        double rowValue(int k, int row, const std::vector<Eigen::VectorXd>& trajectory) const
        {
            const auto& s = stages[k];
            double value = 0;
            if (k > 0)
                for (int j = 0; j < nx; ++j) value += s.C(row, j) * (trajectory[k][j] - free_states[k][j]);
            if (k < N)
                for (int j = 0; j < n; ++j) value += s.D(row, j) * inputs[k][j];
            return value;
        }

        bool probeNativePrimal(bool& no_descent)
        {
            no_descent = false;
            // Inspect a canonical jerk rollout without modifying the native
            // primal/dual/slack vectors that a continuation must resume.
            inputs.swap(damped_inputs);
            struct Restore { Impl& p; ~Restore(){p.inputs.swap(p.damped_inputs);} } restore{*this};
            for (int k = 0; k < N; ++k)
            {
                d_ocp_qp_sol_get_u(k, &solution, inputs[k].data());
                if (!inputs[k].allFinite()) return false;
                inputs[k] = inputs[k].cwiseMax(input_lower).cwiseMin(input_upper);
            }
            seed_states[0] = initial;
            for (int k = 0; k < N; ++k)
                seed_states[k+1].noalias() = A*seed_states[k] + B*inputs[k];
            const double allowance = std::min(config.solver_eps_abs, 1e-9) / state_scale.maxCoeff();
            for (int k = 1; k <= N; ++k)
            {
                if (!seed_states[k].allFinite()) return false;
                for (int j = 0; j < nx; ++j)
                {
                    const double value = seed_states[k][j] - free_states[k][j];
                    if (value < stages[k].accepted_lower[j] - allowance ||
                        value > stages[k].accepted_upper[j] + allowance) return false;
                }
            }
            for (int k = 0; k <= N; ++k)
            {
                for (int row : stages[k].all_rows)
                {
                    const double value = rowValue(k, row, seed_states);
                    if (!std::isfinite(value) || value < stages[k].lower[row] - allowance ||
                        value > stages[k].upper[row] + allowance) return false;
                }
            }
            for (int k = 0; k < N; ++k)
            {
                JointPosition q{}, v{}, a{}, jerk{};
                for (int j = 0; j < n; ++j)
                {
                    q[j] = seed_states[k][j];v[j] = seed_states[k][n+j];a[j] = seed_states[k][2*n+j];
                    jerk[j] = scale[j]*inputs[k][j];
                }
                if (!safety::checkCubicSegment(limits, q, v, a, jerk, T).valid) return false;
            }
            // Full feasibility alone can worsen tracking near contact. Compare
            // the assembled original quadratic against this QP's warm seed.
            // Q/R are diagonal; S contains the exact cost-shift cross terms.
            // Differences avoid subtracting large common reference constants.
            const auto& objective_seed=seed_incumbent_valid ? seed_backup : damped_inputs;
            double cost_change = 0;
            state = initial;
            for (int k = 0; k <= N; ++k)
            {
                const auto& stage = stages[k];
                if (k > 0)
                    for (int j = 0; j < nx; ++j)
                    {
                        const double current = seed_states[k][j] - free_states[k][j];
                        const double prior = state[j] - free_states[k][j];
                        cost_change += (current-prior) *
                            (.5*stage.Q(j,j)*(current+prior) + stage.q[j]);
                    }
                if (k < N)
                {
                    for (int j = 0; j < n; ++j)
                    {
                        const double current = inputs[k][j], prior = objective_seed[k][j];
                        cost_change += (current-prior) *
                            (.5*stage.R(j,j)*(current+prior) + stage.r[j]);
                        if (k > 0)
                            for (int col = 0; col < nx; ++col)
                                if (stage.S(j,col) != 0)
                                    cost_change += stage.S(j,col) *
                                        (current*(seed_states[k][col]-free_states[k][col]) -
                                         prior*(state[col]-free_states[k][col]));
                    }
                    scratch.noalias() = A*state + B*objective_seed[k];
                    state = scratch;
                }
            }
            no_descent = !std::isfinite(cost_change) || cost_change > 0;
            return !no_descent;
        }

        // A bounded feasibility search in the original jerk coordinates.
        // Dynamics are eliminated analytically only for projection directions;
        // all states and original affine rows are scanned again after each
        // change. This finds a proposal, not an optimum or a feasibility proof.
        void polishPrimal(double allowance, std::chrono::steady_clock::time_point begin, int maximum_iterations,
                          OptimalityModel* metric = nullptr)
        {
            bool packed_rows = false;
            for (int iteration = 0; iteration < maximum_iterations; ++iteration)
            {
                if (cbf.prediction.wall_budget_s > 0 &&
                    std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count() >=
                        cbf.prediction.wall_budget_s) return;
                seed_states[0] = initial;
                for (int k = 0; k < N; ++k)
                    seed_states[k+1].noalias() = A*seed_states[k] + B*inputs[k];
                int stage_index = -1, state_axis = -1, general_row = -1;
                double largest = allowance, sign = 1, width = 0;
                const auto consider = [&](int k, int axis, int row, double value, double lo, double hi)
                {
                    if (!std::isfinite(value)) return false;
                    const double residual = std::max(lo-value, value-hi);
                    if (residual > largest)
                    {
                        largest = residual; stage_index = k; state_axis = axis; general_row = row;
                        sign = lo-value >= value-hi ? 1 : -1;
                        width = hi-lo;
                    }
                    return true;
                };
                for (int k = 1; k <= N; ++k)
                    for (int axis = 0; axis < nx; ++axis)
                        if (!consider(k, axis, -1, seed_states[k][axis]-free_states[k][axis],
                                      stages[k].accepted_lower[axis], stages[k].accepted_upper[axis])) return;
                for (int k = 0; k <= N; ++k)
                {
                    auto& s=stages[k];
                    const bool column_scan=config.hpipm_column_repair_scan && iteration>0;
                    const int count=static_cast<int>(s.all_rows.size());
                    if(column_scan && count)
                    {
                        Eigen::Map<Eigen::MatrixXd> coefficients(s.repair_coefficients.data(),count,
                                                                s.C.cols()+s.D.cols());
                        if(!packed_rows)
                        {
                            for(int col=0;col<s.C.cols();++col)
                                for(int i=0;i<count;++i)coefficients(i,col)=s.C(s.all_rows[i],col);
                            for(int col=0;col<s.D.cols();++col)
                                for(int i=0;i<count;++i)coefficients(i,s.C.cols()+col)=s.D(s.all_rows[i],col);
                        }
                        auto values=s.repair_row_values.head(count);
                        values.setZero();
                        if(k>0)
                            for(int j=0;j<nx;++j)
                                values.array() += coefficients.col(j).array() *
                                    (seed_states[k][j]-free_states[k][j]);
                        if(k<N)
                            for(int j=0;j<n;++j)
                                values.array() += coefficients.col(s.C.cols()+j).array() * inputs[k][j];
                    }
                    for(int i=0;i<count;++i)
                    {
                        const int row=s.all_rows[i];
                        if (!consider(k, -1, row,
                                      column_scan ? s.repair_row_values[i] : rowValue(k,row,seed_states),
                                      stages[k].lower[row], stages[k].upper[row])) return;
                    }
                }
                if(iteration>0)packed_rows=true;
                if (stage_index < 0) return;
                polish_direction.setZero();
                for (int t = 0; t < stage_index; ++t)
                {
                    const double m = stage_index-t;
                    const double sq = T*T*T*(3*m*m-3*m+1)/6;
                    const double sv = T*T*(2*m-1)/2;
                    for (int j = 0; j < n; ++j)
                    {
                        double coefficient = 0;
                        if (state_axis >= 0)
                        {
                            if (j == state_axis%n)
                                coefficient = state_axis < n ? sq : state_axis < 2*n ? sv : T;
                        }
                        else
                        {
                            const auto& C = stages[stage_index].C;
                            coefficient = C(general_row,j)*sq + C(general_row,n+j)*sv +
                                          C(general_row,2*n+j)*T;
                        }
                        polish_direction(t,j) = sign*scale[j]*coefficient;
                    }
                }
                if (general_row >= 0 && stage_index < N)
                    for (int j = 0; j < n; ++j)
                        polish_direction(stage_index,j) = sign*stages[stage_index].D(general_row,j);
                bool weighted=metric && metric->valid;
                if(weighted)
                {
                    polish_gradient=polish_direction;
                    // H^-1*g minimizes the H-norm displacement to one half-
                    // space. At the unconstrained quadratic minimizer this
                    // also minimizes objective increase. Other rows/boxes
                    // still require the full scan and bounded corrections.
                    for(int j=0;j<n;++j)
                    {
                        auto& axis=metric->axes[j];
                        bool structured=false;
                        if(config.hpipm_riccati_metric)
                        {
                            bool clipped=false;
                            structured=axis.curvature.solve([](int)->Eigen::Vector3d{return Eigen::Vector3d::Zero();},
                                [&](int k){return -polish_gradient(k,j);},
                                [&](int k,double value){axis.scratch[k]=value;},clipped,false);
                        }
                        if(structured)++native_diagnostics.riccati_metric_directions;
                        else
                        {
                            axis.scratch=polish_gradient.col(j);
                            axis.factor.solveInPlace(axis.scratch);
                            ++native_diagnostics.dense_metric_directions;
                        }
                        if(!axis.scratch.allFinite()){weighted=false;break;}
                        polish_direction.col(j)=axis.scratch;
                    }
                    if(!weighted)polish_direction=polish_gradient;
                }
                // Components already blocked by the original jerk box cannot
                // reduce this violation. Clipping the remaining proposal is
                // followed by a new full scan, never by a state-component fix.
                for (int t = 0; t < N; ++t)
                    for (int j = 0; j < n; ++j)
                        if ((inputs[t][j] <= input_lower[j] && polish_direction(t,j) < 0) ||
                            (inputs[t][j] >= input_upper[j] && polish_direction(t,j) > 0))
                            polish_direction(t,j) = 0;
                double norm = weighted ? polish_gradient.cwiseProduct(polish_direction).sum() :
                                         polish_direction.squaredNorm();
                if(weighted && (!std::isfinite(norm) || norm<=1e-300))
                {
                    weighted=false;
                    // Clipping blocked variables can remove the positive
                    // directional derivative. Retain the original bounded
                    // Euclidean proposal rather than trusting that metric step.
                    polish_direction=polish_gradient;
                    for(int t=0;t<N;++t)for(int j=0;j<n;++j)
                        if((inputs[t][j]<=input_lower[j] && polish_direction(t,j)<0) ||
                           (inputs[t][j]>=input_upper[j] && polish_direction(t,j)>0))
                            polish_direction(t,j)=0;
                    norm=polish_direction.squaredNorm();
                }
                if (!std::isfinite(norm) || norm <= 1e-300) return;
                const double guard = std::min(2*allowance, .1*width);
                const double alpha = (largest+guard)/norm;
                if (!std::isfinite(alpha)) return;
                for (int t = 0; t < N; ++t)
                    for (int j = 0; j < n; ++j)
                        inputs[t][j] = std::clamp(inputs[t][j]+alpha*polish_direction(t,j), input_lower[j], input_upper[j]);
                ++native_diagnostics.primal_polish_projections;
                if (weighted) ++native_diagnostics.primal_polish_metric_projections;
            }
        }

        bool feasibleSeed() const
        {
            // Exact-sign checks deliberately decline the certificate for a
            // seed with even a small negative affine margin. Final full-row
            // scans remain mandatory for both certified and heuristic removal.
            for (int k = 0; k < N; ++k)
                if ((inputs[k].array() < input_lower.array()).any() || (inputs[k].array() > input_upper.array()).any())
                    return false;
            for (int k = 1; k <= N; ++k)
                for (int j = 0; j < nx; ++j)
                {
                    const double x = seed_states[k][j] - free_states[k][j];
                    if (x < stages[k].state_lower[j] || x > stages[k].state_upper[j]) return false;
                }
            for (int k = 0; k <= N; ++k)
                for (int row : stages[k].all_rows)
                {
                    const double value = rowValue(k, row, seed_states);
                    if (!std::isfinite(value) || value < stages[k].lower[row] || value > stages[k].upper[row])
                        return false;
                }
            return true;
        }

        bool analyticSeed() const
        {
            for(int k=0;k<N;++k)
            {
                JointPosition q{},v{},a{},jerk{};
                for(int j=0;j<n;++j)
                {
                    q[j]=seed_states[k][j];v[j]=seed_states[k][n+j];a[j]=seed_states[k][2*n+j];
                    jerk[j]=scale[j]*inputs[k][j];
                }
                if(!safety::checkCubicSegment(limits,q,v,a,jerk,T).valid)return false;
            }
            return true;
        }

        void repairSeed(std::chrono::steady_clock::time_point begin,OptimalityModel& metric)
        {
            seed_incumbent_valid=false;
            seedTrajectory();
            if(feasibleSeed() && analyticSeed())
            {
                for(int k=0;k<N;++k)seed_backup[k]=inputs[k];
                seed_incumbent_valid=true;
                return;
            }
            const auto started=std::chrono::steady_clock::now();
            ++native_diagnostics.seed_repair_attempts;
            for(int k=0;k<N;++k)seed_backup[k]=inputs[k];
            const auto before=native_diagnostics.primal_polish_projections;
            polishPrimal(std::min(config.solver_eps_abs,1e-9)/state_scale.maxCoeff(),begin,
                         config.hpipm_seed_repair_iterations,&metric);
            seedTrajectory();
            if(feasibleSeed() && analyticSeed())
            {
                ++native_diagnostics.seed_repair_successes;
                for(int k=0;k<N;++k)seed_backup[k]=inputs[k];
                seed_incumbent_valid=true;
            }
            else
            {
                for(int k=0;k<N;++k)inputs[k]=seed_backup[k];
                seedTrajectory();
                ++native_diagnostics.seed_repair_rollbacks;
            }
            native_diagnostics.seed_repair_projections+=native_diagnostics.primal_polish_projections-before;
            native_diagnostics.seed_repair_ms+=
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
        }

        double optimalityCenters(OptimalityModel& model)
        {
            double radius_squared = 0;
            for (int j = 0; j < n; ++j)
            {
                auto& axis = model.axes[j];
                axis.linear.setZero();
                for (int k = 0; k < N; ++k)
                {
                    axis.linear.noalias() += axis.position.row(k).transpose() * stages[k + 1].q[j] +
                                             axis.velocity.row(k).transpose() * stages[k + 1].q[n + j] +
                                             axis.acceleration.row(k).transpose() * stages[k + 1].q[2 * n + j];
                    axis.linear[k] += stages[k].r[j];
                    axis.seed[k] = inputs[k][j];
                }
                axis.center = -axis.linear;
                axis.factor.solveInPlace(axis.center);
                axis.scratch = axis.seed - axis.center;
                axis.linear.noalias() = axis.hessian * axis.scratch;
                radius_squared += .25 * axis.scratch.dot(axis.linear);
                axis.center += axis.seed;
                axis.center *= .5;
                for (int sample = 0; sample < N * cbf.prediction.segment_samples; ++sample)
                {
                    // Recover the same physical free response used by assembly.
                    const double free = seed_positions[sample][j] - axis.samples.row(sample).dot(axis.seed);
                    optimality_centers[sample][j] = free + axis.samples.row(sample).dot(axis.center);
                }
            }
            return radius_squared;
        }

        // The classical allocation contains the additional P matrices. Both
        // algorithms may use it, including after a compact shape change.
        void createCondensed(bool allocate)
        {
            d_part_cond_qp_compute_dim(&dim, blocks.data(), &condensed_dim);
            if (allocate)
            {
                condensed_qp_memory.resize(d_ocp_qp_memsize(&condensed_dim));
                condensed_solution_memory.resize(d_ocp_qp_sol_memsize(&condensed_dim));
                condensed_workspace_memory.resize(d_ocp_qp_ipm_ws_memsize(&condensed_dim, &arg));
                cond_workspace_memory.resize(d_part_cond_qp_ws_memsize(&dim, blocks.data(), &condensed_dim, &cond_arg));
            }
            if (d_ocp_qp_memsize(&condensed_dim) > condensed_qp_memory.size() ||
                d_ocp_qp_sol_memsize(&condensed_dim) > condensed_solution_memory.size() ||
                d_ocp_qp_ipm_ws_memsize(&condensed_dim, &arg) > condensed_workspace_memory.size() ||
                d_part_cond_qp_ws_memsize(&dim, blocks.data(), &condensed_dim, &cond_arg) >
                    cond_workspace_memory.size())
                throw std::runtime_error("partial condensing exceeds configured maximum arenas");
            d_ocp_qp_create(&condensed_dim, &condensed_qp, condensed_qp_memory.data());
            d_ocp_qp_set_all_zero(&condensed_qp);
            d_ocp_qp_sol_create(&condensed_dim, &condensed_solution, condensed_solution_memory.data());
            d_ocp_qp_ipm_ws_create(&condensed_dim, &arg, &condensed_workspace, condensed_workspace_memory.data());
            d_part_cond_qp_ws_create(&dim, blocks.data(), &condensed_dim, &cond_arg, &cond_workspace,
                                     cond_workspace_memory.data());
        }

        // Inverse of HPIPM's expand-sol ordering: inputs and constraints run
        // backwards inside each block. Eliminated state boxes become general
        // rows. No inequalities disappear and no soft rows are introduced.
        void condenseGuess(bool duals)
        {
            int first = 0;
            for (int block = 0; block <= condensed_N; ++block)
            {
                const int last = first + blocks[block] - (block < condensed_N ? 1 : 0);
                int input = 0, box = 0, general = 0;
                for (int k = last; k >= first; --k)
                {
                    std::copy_n(solution.ux[k].pa, dim.nu[k], condensed_solution.ux[block].pa + input);
                    input += dim.nu[k];
                }
                std::copy_n(solution.ux[first].pa + dim.nu[first], dim.nx[first],
                            condensed_solution.ux[block].pa + input);
                if (!duals)
                {
                    first += blocks[block];
                    continue;
                }
                const auto copyDual = [&](int k, int source, bool is_general, int destination)
                {
                    const int target = (is_general ? condensed_dim.nb[block] : 0) + destination;
                    const int old_upper = dim.nb[k] + dim.ng[k] + source;
                    const int new_upper = condensed_dim.nb[block] + condensed_dim.ng[block] + target;
                    condensed_solution.lam[block].pa[target] = solution.lam[k].pa[source];
                    condensed_solution.lam[block].pa[new_upper] = solution.lam[k].pa[old_upper];
                    condensed_solution.t[block].pa[target] = solution.t[k].pa[source];
                    condensed_solution.t[block].pa[new_upper] = solution.t[k].pa[old_upper];
                };
                for (int k = last; k >= first; --k)
                    for (int j = 0; j < dim.nb[k]; ++j)
                    {
                        const bool eliminated = k > first && qp.idxb[k][j] >= dim.nu[k];
                        copyDual(k, j, eliminated, eliminated ? general++ : box++);
                    }
                for (int k = last; k >= first; --k)
                    for (int j = 0; j < dim.ng[k]; ++j) copyDual(k, dim.nb[k] + j, true, general++);
                if (box != condensed_dim.nb[block] || general != condensed_dim.ng[block])
                    throw std::runtime_error("partial condensing warm-start dimension mismatch");
                if (block < condensed_N) std::fill_n(condensed_solution.pi[block].pa, condensed_dim.nx[block + 1], 0.0);
                first += blocks[block];
            }
        }

        int initializeDuals(bool reuse)
        {
            hot_seed_feasible = true;
            hot_seed_violation = 0;
            const bool hot = config.hpipm_hot_start || config.hpipm_scp_hot_start;
            const double minimum = hot ? 1e-9 : .1;
            const int shift = (initial - last_initial).cwiseAbs().maxCoeff() > 1e-12 ? 1 : 0;
            int matches = 0;
            for (int k = 0; k <= N; ++k)
            {
                const auto& s = stages[k];
                const int nb = dim.nb[k], ng = dim.ng[k], half = nb + ng;
                std::fill_n(solution.lam[k].pa, 2 * half, .1);
                if (k < N) std::fill_n(solution.pi[k].pa, dim.nx[k + 1], 0.0);
                const Stage* old = reuse && k + shift <= N ? &stages[k + shift] : nullptr;
                if (hot && old && k < N && k + shift < N)
                    std::copy_n(old->saved_pi.data(), nx, solution.pi[k].pa);
                for (int j = 0; j < nb; ++j)
                {
                    const bool input = j < dim.nbu[k];
                    const int axis = input ? j : j - dim.nbu[k];
                    const double lo = input ? input_lower[axis] : s.state_lower[axis];
                    const double hi = input ? input_upper[axis] : s.state_upper[axis];
                    const double factor = input ? 1 : state_scale[axis];
                    const double value = solution.ux[k].pa[qp.idxb[k][j]] * factor;
                    hot_seed_feasible &= value >= lo - 1e-9 && value <= hi + 1e-9;
                    hot_seed_violation = std::max({hot_seed_violation, (lo-value)/factor, (value-hi)/factor});
                    solution.t[k].pa[j] = std::max(minimum, (value - lo) / factor);
                    solution.t[k].pa[half + j] = std::max(minimum, (hi - value) / factor);
                    const int old_j = old ? (input ? axis : dim.nbu[k + shift] + axis) : 0;
                    if (!old || (input && k + shift == N)) continue;
                    const double physical_lo = lo + (input ? 0 : free_states[k][axis]);
                    const double physical_hi = hi + (input ? 0 : free_states[k][axis]);
                    if (std::abs(physical_lo - old->saved_lower[old_j]) <= 1e-9 &&
                        std::abs(physical_hi - old->saved_upper[old_j]) <= 1e-9)
                    {
                        solution.lam[k].pa[j] = std::max(minimum, old->box_lam_lower[old_j]);
                        solution.lam[k].pa[half + j] = std::max(minimum, old->box_lam_upper[old_j]);
                        matches += 2;
                    }
                }
                for (int j = 0; j < ng; ++j)
                {
                    const int slot = cbf.prediction.compact_qp ? s.used_rows[j] : j;
                    const auto& contact = s.contacts[slot];
                    double value = 0;
                    for (int a = 0; a < dim.nu[k]; ++a) value += s.D(slot, a) * solution.ux[k].pa[a];
                    for (int a = 0; a < dim.nx[k]; ++a)
                        value += s.C(slot, a) * state_scale[a] * solution.ux[k].pa[dim.nu[k] + a];
                    solution.t[k].pa[nb + j] = std::max(minimum, value - s.lower[slot]);
                    solution.t[k].pa[half + nb + j] = std::max(minimum, s.upper[slot] - value);
                    hot_seed_feasible &= value >= s.lower[slot] - 1e-9 && value <= s.upper[slot] + 1e-9;
                    hot_seed_violation = std::max({hot_seed_violation, s.lower[slot]-value, value-s.upper[slot]});
                    if (!old || contact.probe < 0) continue;
                    const auto found =
                        std::find_if(old->saved_contacts.begin(), old->saved_contacts.end(),
                                     [&](const auto& previous)
                                     { return previous.probe == contact.probe && previous.key == contact.key; });
                    if (found == old->saved_contacts.end()) continue;
                    double dot = 0, aa = 0, bb = 0;
                    for (int a = 0; a < n; ++a)
                    {
                        dot += contact.normal[a] * found->normal[a];
                        aa += contact.normal[a] * contact.normal[a];
                        bb += found->normal[a] * found->normal[a];
                    }
                    // A changed closest witness may keep the pair identity.
                    // Reuse only for nearby normals and comparable row scales.
                    if (aa <= 0 || bb <= 0 || dot < .95 * std::sqrt(aa * bb) || aa < .81 * bb || aa > 1.21 * bb)
                        continue;
                    solution.lam[k].pa[nb + j] = std::max(minimum, found->lam_lower);
                    solution.lam[k].pa[half + nb + j] = std::max(minimum, found->lam_upper);
                    matches += 2;
                }
            }
            return matches;
        }

        void saveDuals()
        {
            dual_epoch = prediction_epoch;
            for (int k = 0; k <= N; ++k)
            {
                auto& s = stages[k];
                const int nb = dim.nb[k], ng = dim.ng[k], half = nb + ng;
                for (int j = 0; j < nb; ++j)
                {
                    s.box_lam_lower[j] = solution.lam[k].pa[j];
                    s.box_lam_upper[j] = solution.lam[k].pa[half + j];
                    const bool input = j < dim.nbu[k];
                    const int axis = input ? j : j - dim.nbu[k];
                    s.saved_lower[j] = input ? input_lower[axis] : s.state_lower[axis] + free_states[k][axis];
                    s.saved_upper[j] = input ? input_upper[axis] : s.state_upper[axis] + free_states[k][axis];
                }
                s.saved_contacts = s.contacts;
                if (k < N) std::copy_n(solution.pi[k].pa, nx, s.saved_pi.data());
                for (int j = 0; j < ng; ++j)
                {
                    const int slot = cbf.prediction.compact_qp ? s.used_rows[j] : j;
                    s.saved_contacts[slot].lam_lower = solution.lam[k].pa[nb + j];
                    s.saved_contacts[slot].lam_upper = solution.lam[k].pa[half + nb + j];
                }
            }
            dual_valid = true;
        }

        Impl(MpcConfig c, robot_model::JointLimit l, cbf::CbfConfig b)
            : config(c),
              limits(std::move(l)),
              cbf(b),
              N(c.horizon),
              n(static_cast<int>(limits.dof)),
              nx(3 * n),
              capacity(b.enabled ? b.max_rows : 0),
              T(c.dt)
        {
            const auto valid = HpipmSolver::validate(c, b);
            if (!valid)
            {
                invalid = valid.message;
                return;
            }
            if (n <= 0 || n > static_cast<int>(constants::kMaxAxes))
            {
                invalid = "invalid HPIPM model dof";
                return;
            }
            for (int j = 0; j < n; ++j)
                if (!std::isfinite(limits.position_min[j]) || !std::isfinite(limits.position_max[j]) ||
                    limits.position_min[j] > limits.position_max[j] || !std::isfinite(limits.velocity_max[j]) ||
                    limits.velocity_max[j] < 0 || !std::isfinite(limits.acceleration_max[j]) ||
                    limits.acceleration_max[j] < 0 || !std::isfinite(limits.jerk_max[j]) || limits.jerk_max[j] < 0)
                {
                    invalid = "invalid HPIPM joint limits";
                    return;
                }
            A = Eigen::MatrixXd::Identity(nx, nx);
            B = Eigen::MatrixXd::Zero(nx, n);
            initial = last_initial = scratch = state = Eigen::VectorXd::Zero(nx);
            scale.resize(n);
            state_scale = Eigen::VectorXd::Ones(nx);
            lower.resize(nx);
            upper.resize(nx);
            input_lower.resize(n);
            input_upper.resize(n);
            idx_x.resize(nx);
            idx_u.resize(n);
            std::iota(idx_x.begin(), idx_x.end(), 0);
            std::iota(idx_u.begin(), idx_u.end(), 0);
            for (int j = 0; j < n; ++j)
            {
                scale[j] = limits.jerk_max[j] > 0 ? limits.jerk_max[j] : 1;
                A(j, n + j) = T;
                A(j, 2 * n + j) = T * T / 2;
                A(n + j, 2 * n + j) = T;
                B(j, j) = T * T * T * scale[j] / 6;
                B(n + j, j) = T * T * scale[j] / 2;
                B(2 * n + j, j) = T * scale[j];
                double lo = limits.position_min[j] + limits.acceleration_max[j] * T * T / 8;
                double hi = limits.position_max[j] - limits.acceleration_max[j] * T * T / 8;
                if (lo > hi) lo = hi = (limits.position_min[j] + limits.position_max[j]) / 2;
                lower[j] = lo;
                upper[j] = hi;
                double v = limits.velocity_max[j] - limits.jerk_max[j] * T * T / 8;
                if (!(v > 0)) v = limits.velocity_max[j];
                lower[n + j] = -v;
                upper[n + j] = v;
                double a = limits.acceleration_max[j] -
                           10 * std::max(c.solver_eps_abs, c.solver_eps_rel) * limits.jerk_max[j] * T;
                if (!(a > 0)) a = limits.acceleration_max[j];
                lower[2 * n + j] = -a;
                upper[2 * n + j] = a;
                input_upper[j] = limits.jerk_max[j] > 0 ? 1 : 0;
                input_lower[j] = -input_upper[j];
                if (c.hpipm_state_scaling)
                {
                    state_scale[n + j] = std::max(1.0, limits.velocity_max[j]);
                    state_scale[2 * n + j] = std::max(1.0, limits.acceleration_max[j]);
                }
            }
            scaled_A = state_scale.cwiseInverse().asDiagonal() * A * state_scale.asDiagonal();
            accepted_lower = lower;
            accepted_upper = upper;
            for (int j = 0; j < nx; ++j)
            {
                const int derivative = j/n, axis = j%n;
                const double physical_lo = derivative == 0 ? limits.position_min[axis] :
                    derivative == 1 ? -limits.velocity_max[axis] : -limits.acceleration_max[axis];
                const double physical_hi = derivative == 0 ? limits.position_max[axis] :
                    derivative == 1 ? limits.velocity_max[axis] : limits.acceleration_max[axis];
                // An explicit fraction of the existing inset, never an extra
                // allowance beyond the model's true physical limits.
                accepted_lower[j] -= c.hpipm_inset_tolerance_fraction*std::max(0.0,lower[j]-physical_lo);
                accepted_upper[j] += c.hpipm_inset_tolerance_fraction*std::max(0.0,physical_hi-upper[j]);
                accepted_lower[j] = std::max(accepted_lower[j],physical_lo);
                accepted_upper[j] = std::min(accepted_upper[j],physical_hi);
            }
            scaled_B = state_scale.cwiseInverse().asDiagonal() * B;
            stages.resize(N + 1);
            inputs.assign(N, Eigen::VectorXd::Zero(n));
            previous = inputs;
            damped_inputs = inputs;
            if(c.hpipm_seed_repair_iterations>0)seed_backup=inputs;
            raw_states.assign(N + 1, Eigen::VectorXd::Zero(nx));
            free_states = raw_states;
            seed_states = raw_states;
            if (c.hpipm_primal_polish_iterations > 0 || b.prediction.correction_projection_iterations > 0)
            {
                polish_direction = Eigen::MatrixXd::Zero(N,n);
                polish_gradient = Eigen::MatrixXd::Zero(N,n);
            }
            if (c.hpipm_constraint_generation || c.hpipm_optimality_screening)
                seed_positions.resize(N * b.prediction.segment_samples);
            optimality_centers.resize(seed_positions.size());
            if (c.hpipm_lqr_row_hint) lqr_positions.resize(seed_positions.size());
            if (c.hpipm_optimality_screening || c.hpipm_lqr_row_hint || c.hpipm_capped_hessian_repair ||
                c.hpipm_seed_repair_iterations>0 ||
                (c.hpipm_constraint_generation && c.hpipm_primal_polish_iterations>0))
            {
                buildOptimality(regulate_optimality, false);
                buildOptimality(track_optimality, true);
            }
            dim_memory.resize(d_ocp_qp_dim_memsize(N));
            d_ocp_qp_dim_create(N, &dim, dim_memory.data());
            for (int k = 0; k <= N; ++k)
            {
                const int ng =
                    capacity * ((k > 0 ? 1 : 0) + (k < N ? std::max(0, b.prediction.segment_samples - 1) : 0));
                d_ocp_qp_dim_set_nx(k, k == 0 ? 0 : nx, &dim);
                d_ocp_qp_dim_set_nu(k, k == N ? 0 : n, &dim);
                d_ocp_qp_dim_set_nbx(k, k == 0 ? 0 : nx, &dim);
                d_ocp_qp_dim_set_nbu(k, k == N ? 0 : n, &dim);
                d_ocp_qp_dim_set_ng(k, ng, &dim);
                auto& s = stages[k];
                s.Q = Eigen::MatrixXd::Zero(k == 0 ? 0 : nx, k == 0 ? 0 : nx);
                s.R = Eigen::MatrixXd::Zero(k == N ? 0 : n, k == N ? 0 : n);
                s.S = Eigen::MatrixXd::Zero(k == N ? 0 : n, k == 0 ? 0 : nx);
                s.C = Eigen::MatrixXd::Zero(ng, k == 0 ? 0 : nx);
                s.D = Eigen::MatrixXd::Zero(ng, k == N ? 0 : n);
                s.q = Eigen::VectorXd::Zero(k == 0 ? 0 : nx);
                s.r = Eigen::VectorXd::Zero(k == N ? 0 : n);
                s.lower = Eigen::VectorXd::Constant(ng, -1);
                s.upper = Eigen::VectorXd::Ones(ng);
                if(c.hpipm_column_repair_scan)
                {
                    s.repair_row_values=Eigen::VectorXd::Zero(ng);
                    s.repair_coefficients=Eigen::VectorXd::Zero(ng*(s.C.cols()+s.D.cols()));
                }
                s.state_lower = lower;
                s.state_upper = upper;
                s.accepted_lower = accepted_lower;
                s.accepted_upper = accepted_upper;
                s.scaled_Q = s.Q;
                s.scaled_S = s.S;
                s.scaled_C = s.C;
                s.scaled_q = s.q;
                s.scaled_lower = s.state_lower;
                s.scaled_upper = s.state_upper;
                s.reachable_lower = lower;
                s.reachable_upper = upper;
                s.used_rows.reserve(ng);
                s.all_rows.reserve(ng);
                s.selected_rows.resize(ng);
                s.packed_c.resize(ng * (k == 0 ? 0 : nx));
                s.packed_d.resize(ng * (k == N ? 0 : n));
                s.packed_lower.resize(ng);
                s.packed_upper.resize(ng);
                s.contacts.resize(ng);
                s.saved_contacts.resize(ng);
                // Pair identities are copied as contacts change. Reserve a
                // small ordinary key at setup, without limiting longer keys.
                for (auto* contacts : {&s.contacts,&s.saved_contacts})
                    for (auto& contact : *contacts) contact.key.reserve(32);
                s.box_lam_lower = s.box_lam_upper = s.saved_lower = s.saved_upper = Eigen::VectorXd::Zero(dim.nb[k]);
                s.saved_pi = Eigen::VectorXd::Zero(k < N ? nx : 0);
            }
            qp_memory.resize(d_ocp_qp_memsize(&dim));
            d_ocp_qp_create(&dim, &qp, qp_memory.data());
            d_ocp_qp_set_all_zero(&qp);
            solution_memory.resize(d_ocp_qp_sol_memsize(&dim));
            d_ocp_qp_sol_create(&dim, &solution, solution_memory.data());
            arg_memory.resize(d_ocp_qp_ipm_arg_memsize(&dim));
            d_ocp_qp_ipm_arg_create(&dim, &arg, arg_memory.data());
            d_ocp_qp_ipm_arg_set_default(b.enabled && !c.hpipm_speed_mode ? BALANCE : SPEED, &arg);
            // Square-root Riccati requires a positive stage Hessian; classical
            // Riccati also covers callers selecting semidefinite stage costs.
            int max_iter = c.max_solver_iterations, warm = 1, riccati = 0, split_step = b.enabled ? 0 : 1;
            if (c.hpipm_split_step >= 0) split_step = c.hpipm_split_step;
            if (c.hpipm_mu0 > 0)
            {
                double mu0 = c.hpipm_mu0;
                d_ocp_qp_ipm_arg_set_mu0(&mu0, &arg);
            }
            double stat = c.solver_eps_abs;
            const double original_feasibility = std::min(stat, 1e-9);
            // r_stat,physical = S^-1*r_stat,scaled, with S >= I. Equality
            // and state-box residuals map in the opposite direction. Tighten
            // those thresholds so no physical stopping test is weakened.
            double feasibility = original_feasibility / state_scale.maxCoeff();
            d_ocp_qp_ipm_arg_set_iter_max(&max_iter, &arg);
            d_ocp_qp_ipm_arg_set_warm_start(&warm, &arg);
            d_ocp_qp_ipm_arg_set_ric_alg(&riccati, &arg);
            d_ocp_qp_ipm_arg_set_split_step(&split_step, &arg);
            d_ocp_qp_ipm_arg_set_tol_stat(&stat, &arg);
            d_ocp_qp_ipm_arg_set_tol_eq(&feasibility, &arg);
            d_ocp_qp_ipm_arg_set_tol_ineq(&feasibility, &arg);
            double complementarity = original_feasibility;
            d_ocp_qp_ipm_arg_set_tol_comp(&complementarity, &arg);
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
            double hot_minimum = 1e-9;
            d_ocp_qp_ipm_arg_set_lam0_min(&hot_minimum, &arg);
            d_ocp_qp_ipm_arg_set_t0_min(&hot_minimum, &arg);
#endif
            workspace_memory.resize(d_ocp_qp_ipm_ws_memsize(&dim, &arg));
            d_ocp_qp_ipm_ws_create(&dim, &arg, &workspace, workspace_memory.data());
            condensed_N = c.hpipm_condensed_horizon > 0 ? c.hpipm_condensed_horizon : N;
            if (condensed_N < N)
            {
                condensed_dim_memory.resize(d_ocp_qp_dim_memsize(condensed_N));
                d_ocp_qp_dim_create(condensed_N, &condensed_dim, condensed_dim_memory.data());
                blocks.resize(condensed_N + 1);
                d_part_cond_qp_compute_block_size(N, condensed_N, blocks.data());
                cond_arg_memory.resize(d_part_cond_qp_arg_memsize(condensed_N));
                d_part_cond_qp_arg_create(condensed_N, &cond_arg, cond_arg_memory.data());
                d_part_cond_qp_arg_set_default(&cond_arg);
                d_part_cond_qp_arg_set_ric_alg(0, &cond_arg);
                d_part_cond_qp_arg_set_comp_dual_sol_eq(1, &cond_arg);
                d_part_cond_qp_arg_set_comp_dual_sol_ineq(1, &cond_arg);
                createCondensed(true);
            }
            for (int k = 0; k <= N; ++k)
            {
                if (k < N)
                {
                    if (k > 0) d_ocp_qp_set_A(k, scaled_A.data(), &qp);
                    d_ocp_qp_set_B(k, scaled_B.data(), &qp);
                    d_ocp_qp_set_idxbu(k, idx_u.data(), &qp);
                    d_ocp_qp_set_lbu(k, input_lower.data(), &qp);
                    d_ocp_qp_set_ubu(k, input_upper.data(), &qp);
                }
                if (k > 0) d_ocp_qp_set_idxbx(k, idx_x.data(), &qp);
            }
            if (b.prediction.enabled && b.prediction.seed_tail_steps > 0)
            {
                auto tail_config = c;
                auto tail_cbf = b;
                tail_config.horizon = b.prediction.seed_tail_steps;
                tail_config.hpipm_condensed_horizon = 0;
                tail_config.hpipm_constraint_generation = tail_config.hpipm_lqr_row_hint = false;
                tail_config.hpipm_reference_row_hint = tail_config.hpipm_optimality_screening = false;
                tail_config.hpipm_dual_warm_start = tail_config.hpipm_hot_start = false;
                tail_config.hpipm_scp_hot_start = false;
                tail_cbf.prediction.seed_tail_steps = 0;
                tail_cbf.prediction.reuse_feasible_seed = false;
                tail_cbf.prediction.environment_clearance_full_steps =
                    std::min(tail_config.horizon, b.prediction.environment_clearance_full_steps);
                tail_solver = std::make_unique<HpipmSolver>(tail_config, limits, tail_cbf);
                tail_geometry.resize(tail_config.horizon * b.prediction.segment_samples);
                for (auto& knot : tail_geometry) knot.rows.reserve(capacity);
            }
        }

        bool setInitial(const estimation::StateEstimator& estimator)
        {
            for (int j = 0; j < n && !replaying; ++j)
            {
                initial[j] = estimator.commandPosition()[j];
                initial[n + j] = estimator.commandVelocity()[j];
                initial[2 * n + j] = estimator.commandAcceleration()[j];
            }
            if (!initial.allFinite()) return false;
            free_states[0] = initial;
            for (int k = 0; k < N; ++k) free_states[k + 1].noalias() = A * free_states[k];
            return true;
        }

        MpcOutput rollout(const reference::ReferenceBuffer& reference, size_t start)
        {
            MpcOutput out;
            out.dof = limits.dof;
            out.predicted_knots.resize(N);
            out.predicted_velocities.resize(N);
            out.predicted_accelerations.resize(N);
            out.predicted_jerks.resize(N);
            state = initial;
            const bool track = config.reference_mode == ReferenceMode::kPSF && reference.hasStateReference();
            for (int k = 0; k < N; ++k)
            {
                scratch.noalias() = A * state + B * inputs[k];
                state = scratch;
                JointPosition q_ref{};
                reference::NominalState ref{};
                if (!reference.get(start + k, q_ref))
                    for (int j = 0; j < n; ++j) q_ref[j] = initial[j];
                const bool has_state = track && reference.getState(start + k, ref);
                double wp = config.weight_tracking * ((k == N - 1 && !track) ? config.terminal_weight_factor : 1);
                double wv = (track ? config.weight_track_velocity : config.weight_velocity) * T * T +
                            ((k == N - 1 && !track) ? config.weight_terminal_velocity : 0);
                double wa = (track ? config.weight_track_acceleration : config.weight_acceleration) * T * T +
                            ((k == N - 1 && !track) ? config.weight_terminal_acceleration * T * T : 0);
                double wj = (track ? config.weight_track_jerk : config.weight_jerk) * T * T;
                for (int j = 0; j < n; ++j)
                {
                    const double jerk = scale[j] * inputs[k][j];
                    out.predicted_knots[k][j] = state[j];
                    out.predicted_velocities[k][j] = state[n + j];
                    out.predicted_accelerations[k][j] = state[2 * n + j];
                    out.predicted_jerks[k][j] = jerk;
                    const auto violation = [](double value, double lo, double hi, double normalization) {
                        return std::max({0.0, lo - value, value - hi}) / std::max(1.0, normalization);
                    };
                    out.max_box_violation = std::max(
                        {out.max_box_violation,
                         violation(state[j], accepted_lower[j], accepted_upper[j], limits.position_max[j] - limits.position_min[j]),
                         violation(state[n + j], accepted_lower[n + j], accepted_upper[n + j], limits.velocity_max[j]),
                         violation(state[2 * n + j], accepted_lower[2 * n + j], accepted_upper[2 * n + j], limits.acceleration_max[j]),
                         violation(jerk, -limits.jerk_max[j], limits.jerk_max[j], limits.jerk_max[j])});
                    for (int derivative = 0; derivative < 3; ++derivative)
                    {
                        const int axis = derivative*n+j;
                        out.inset_bound_violation[derivative] = std::max({out.inset_bound_violation[derivative],
                            lower[axis]-state[axis], state[axis]-upper[axis]});
                    }
                    if (k == N - 1 && cbf.prediction.terminal_rest)
                    {
                        // Fixed zero terminal bounds are solved at the ordinary
                        // HPIPM tolerances. This additional physical rollout
                        // gate allows 0.1 urad/s and 0.1 urad/s^2, without
                        // repairing either component of the analytic state.
                        out.max_box_violation = std::max({out.max_box_violation,
                            violation(state[n+j], -1e-7, 1e-7, limits.velocity_max[j]),
                            violation(state[2*n+j], -1e-7, 1e-7, limits.acceleration_max[j])});
                    }
                    out.objective_value += wp * std::pow(state[j] - q_ref[j], 2) +
                                           wv * std::pow(state[n + j] - (has_state ? ref.velocity[j] : 0), 2) +
                                           wa * std::pow(state[2 * n + j] - (has_state ? ref.acceleration[j] : 0), 2) +
                                           wj * std::pow(jerk - (has_state ? ref.jerk[j] : 0), 2);
                }
            }
            out.next_command = out.predicted_knots.front();
            out.next_jerk = out.predicted_jerks.front();
            return out;
        }
    };

    HpipmSolver::HpipmSolver(MpcConfig c, robot_model::JointLimit l, cbf::CbfConfig b)
        : impl_(std::make_unique<Impl>(c, std::move(l), b))
    {
    }
    HpipmSolver::~HpipmSolver() = default;

    Result<MpcOutput> HpipmSolver::replay(const HpipmReplayProblem& problem)
    {
        auto& p = *impl_;
        if (problem.config.horizon != p.N || problem.config.dt != p.T || problem.limits.dof != p.limits.dof)
            return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "replay problem shape changed");
        const auto seed = setReplaySeed(problem.normalized_seed);
        if (!seed) return Result<MpcOutput>::failure(seed.code, seed.message);
        for (int j = 0; j < p.n; ++j)
        {
            p.initial[j] = problem.position[j];
            p.initial[p.n + j] = problem.velocity[j];
            p.initial[2 * p.n + j] = problem.acceleration[j];
        }
        reference::ReferenceBuffer reference;
        if (problem.timed_reference)
            reference.setStateReference(problem.reference);
        else
        {
            std::vector<JointPosition> positions;
            for (const auto& state : problem.reference) positions.push_back(state.position);
            reference.setReference(std::move(positions));
        }
        estimation::StateEstimator estimator(p.T);
        p.replaying = true;
        struct Reset
        {
            bool& flag;
            ~Reset() { flag = false; }
        } reset{p.replaying};
        return solve(estimator, reference, 0, problem.geometry, problem.trust_region_rad, problem.feasibility_only);
    }

    Result<void> HpipmSolver::setReplaySeed(const std::vector<JointPosition>& seed)
    {
        auto& p = *impl_;
        if (!p.invalid.empty() || seed.size() != static_cast<std::size_t>(p.N))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid replay seed shape");
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j)
                if (!std::isfinite(seed[k][j]))
                    return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite replay seed");
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j) p.inputs[k][j] = seed[k][j];
        return Result<void>::success();
    }

    Result<MpcOutput> HpipmSolver::dampPrediction(const MpcOutput& base, const MpcOutput& proposal,
                                                  const reference::ReferenceBuffer& reference, size_t start,
                                                  const std::vector<GeometryKnot>& geometry, double trust,
                                                  double fraction)
    {
        auto& p = *impl_;
        const auto fail = [](const std::string& message)
        { return Result<MpcOutput>::failure(ErrorCode::kSolverFailed, "damped prediction: " + message); };
        if (!p.invalid.empty() || (!p.have_plan && !p.cbf.prediction.reuse_feasible_seed) ||
            !std::isfinite(fraction) || fraction <= 0 || fraction >= 1 ||
            !std::isfinite(trust) || trust <= 0 || base.predicted_jerks.size() != static_cast<size_t>(p.N) ||
            proposal.predicted_jerks.size() != static_cast<size_t>(p.N) ||
            geometry.size() != static_cast<size_t>(p.N * p.cbf.prediction.segment_samples))
            return fail("invalid inputs");
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j)
                if (!std::isfinite(base.predicted_jerks[k][j]) || !std::isfinite(proposal.predicted_jerks[k][j]))
                    return fail("nonfinite jerk");
        p.inputs.swap(p.damped_inputs);
        struct RestoreInputs
        {
            Impl& p;
            ~RestoreInputs() { p.inputs.swap(p.damped_inputs); }
        } restore{p};
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j)
                p.inputs[k][j] = (base.predicted_jerks[k][j] +
                                  fraction * (proposal.predicted_jerks[k][j] - base.predicted_jerks[k][j])) /
                                 p.scale[j];
        auto physical = p.rollout(reference, start);
        if (physical.max_box_violation > 1e-12 || !std::isfinite(physical.objective_value))
            return fail("inset state/input boxes");
        JointPosition q{}, v{}, a{};
        for (int j = 0; j < p.n; ++j)
        {
            q[j] = p.initial[j];
            v[j] = p.initial[p.n + j];
            a[j] = p.initial[2 * p.n + j];
        }
        for (int k = 0; k < p.N; ++k)
        {
            const auto check = safety::checkCubicSegment(p.limits, q, v, a, physical.predicted_jerks[k], p.T);
            if (!check.valid) return fail(check.message());
            if (jointMaxAbsDiff(physical.predicted_knots[k], geometry[k].anchor) > trust + 1e-10)
                return fail("trust region");
            q = physical.predicted_knots[k];
            v = physical.predicted_velocities[k];
            a = physical.predicted_accelerations[k];
        }
        physical.min_predicted_h = std::numeric_limits<double>::infinity();
        for (size_t sample = 0; sample < geometry.size(); ++sample)
        {
            JointPosition position{};
            if (sample < static_cast<size_t>(p.N))
                position = physical.predicted_knots[sample];
            else
            {
                const size_t segment = (sample - p.N) / (p.cbf.prediction.segment_samples - 1);
                const double tau = p.T * ((sample - p.N) % (p.cbf.prediction.segment_samples - 1) + 1) /
                                   p.cbf.prediction.segment_samples;
                for (int j = 0; j < p.n; ++j)
                    position[j] =
                        (segment ? physical.predicted_knots[segment - 1][j] : p.initial[j]) +
                        (segment ? physical.predicted_velocities[segment - 1][j] : p.initial[p.n + j]) * tau +
                        (segment ? physical.predicted_accelerations[segment - 1][j] : p.initial[2 * p.n + j]) * tau *
                            tau / 2 +
                        physical.predicted_jerks[segment][j] * tau * tau * tau / 6;
            }
            for (const auto& row : geometry[sample].rows)
            {
                if (!row.active) continue;
                double h = row.h;
                for (int j = 0; j < p.n; ++j) h += row.grad[j] * (position[j] - geometry[sample].anchor[j]);
                if (!std::isfinite(h) || h < p.config.hpipm_geometry_backoff_m - p.cbf.prediction.tolerance_m)
                    return fail("full affine geometry scan");
                physical.min_predicted_h = std::min(physical.min_predicted_h, h);
            }
        }
        auto out = proposal;
        out.next_command = physical.next_command;
        out.next_jerk = physical.next_jerk;
        out.predicted_knots = std::move(physical.predicted_knots);
        out.predicted_velocities = std::move(physical.predicted_velocities);
        out.predicted_accelerations = std::move(physical.predicted_accelerations);
        out.predicted_jerks = std::move(physical.predicted_jerks);
        out.objective_value = physical.objective_value;
        out.max_box_violation = physical.max_box_violation;
        out.inset_bound_violation = physical.inset_bound_violation;
        out.min_predicted_h = physical.min_predicted_h;
        out.geometry_step_length = fraction;
        // This is a feasible line-search trial, not the QP minimizer.
        out.solver_converged = false;
        return Result<MpcOutput>::success(std::move(out));
    }

    Result<void> HpipmSolver::retainPrediction(const MpcOutput& plan)
    {
        auto& p = *impl_;
        if (!p.invalid.empty() || plan.predicted_jerks.size() != static_cast<size_t>(p.N))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid accepted prediction shape");
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j)
                if (!std::isfinite(plan.predicted_jerks[k][j]))
                    return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite accepted prediction");
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j) p.inputs[k][j] = plan.predicted_jerks[k][j] / p.scale[j];
        p.previous = p.inputs;
        p.last_initial = p.initial;
        p.have_plan = true;
        p.dual_valid = false;
        return Result<void>::success();
    }

    Result<MpcOutput> HpipmSolver::restorePredictionTail(const estimation::StateEstimator& estimator,
        const MpcOutput& seed, const reference::ReferenceBuffer& reference, size_t start,
        const std::vector<GeometryKnot>& geometry, double trust)
    {
        auto& p = *impl_;
        const int K = p.cbf.prediction.seed_tail_steps;
        if (!p.tail_solver || K <= 0 || K > p.N || seed.predicted_jerks.size() != static_cast<size_t>(p.N) ||
            seed.predicted_knots.size() != static_cast<size_t>(p.N) ||
            seed.predicted_velocities.size() != static_cast<size_t>(p.N) ||
            seed.predicted_accelerations.size() != static_cast<size_t>(p.N) ||
            geometry.size() != static_cast<size_t>(p.N * p.cbf.prediction.segment_samples))
            return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "invalid seed tail repair shape");
        if (!p.setInitial(estimator))
            return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "nonfinite seed tail initial command");
        const int prefix = p.N - K;
        auto& tail = *p.tail_solver->impl_;
        for (int j = 0; j < p.n; ++j)
        {
            tail.initial[j] = prefix ? seed.predicted_knots[prefix-1][j] : p.initial[j];
            tail.initial[p.n+j] = prefix ? seed.predicted_velocities[prefix-1][j] : p.initial[p.n+j];
            tail.initial[2*p.n+j] = prefix ? seed.predicted_accelerations[prefix-1][j] : p.initial[2*p.n+j];
        }
        for (int k = 0; k < K; ++k)
        {
            for (int j = 0; j < p.n; ++j) tail.inputs[k][j] = seed.predicted_jerks[prefix+k][j] / p.scale[j];
            p.tail_geometry[k] = geometry[prefix+k];
            for (int s = 0; s < p.cbf.prediction.segment_samples-1; ++s)
                p.tail_geometry[K+k*(p.cbf.prediction.segment_samples-1)+s] =
                    geometry[p.N+(prefix+k)*(p.cbf.prediction.segment_samples-1)+s];
        }
        // The prefix endpoint is an analytic state, not estimator history.
        // Reuse the direct-state mechanism without changing the real estimator.
        tail.replaying = true;
        struct ResetDirectState { bool& flag; ~ResetDirectState() { flag = false; } } reset{tail.replaying};
        auto repaired = p.tail_solver->solve(estimator, reference, start + prefix, p.tail_geometry, trust, true);
        if (!repaired) return repaired;
        auto composed = seed;
        for (int k = 0; k < K; ++k) composed.predicted_jerks[prefix+k] = repaired.value.predicted_jerks[k];
        // Repropagate the full horizon and check every original affine row,
        // inset bound and analytic segment. Runtime still queries full geometry.
        return dampPrediction(composed, composed, reference, start, geometry, trust, .5);
    }

    void HpipmSolver::resetPredictionWarmStart() noexcept
    {
        impl_->have_plan = false;
        impl_->dual_valid = false;
        if (impl_->tail_solver) impl_->tail_solver->resetPredictionWarmStart();
    }

    Result<MpcOutput> HpipmSolver::initialPrediction(const estimation::StateEstimator& estimator,
                                                     const reference::ReferenceBuffer& reference, size_t start)
    {
        auto& p = *impl_;
        if (!p.invalid.empty()) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, p.invalid);
        if (!p.setInitial(estimator))
            return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, "nonfinite initial command");
        ++p.prediction_epoch;
        const int shift = (p.initial - p.last_initial).cwiseAbs().maxCoeff() > 1e-12 ? 1 : 0;
        for (int k = 0; k < p.N; ++k)
            if (p.have_plan && p.config.solver_warm_start && k + shift < p.N)
                p.inputs[k] = p.previous[k + shift];
            else
                p.inputs[k].setZero();
        return Result<MpcOutput>::success(p.rollout(reference, start));
    }

    Result<MpcOutput> HpipmSolver::solve(const estimation::StateEstimator& estimator,
                                         const reference::ReferenceBuffer& reference, size_t start,
                                         const std::vector<GeometryKnot>& geometry, double trust, bool feasibility_only)
    {
        return solveImpl(estimator,reference,start,geometry,trust,feasibility_only,false);
    }

    Result<MpcOutput> HpipmSolver::projectPrediction(const estimation::StateEstimator& estimator,
        const MpcOutput& seed, const reference::ReferenceBuffer& reference, size_t start,
        const std::vector<GeometryKnot>& geometry, double trust)
    {
        auto& p = *impl_;
        const auto begin = std::chrono::steady_clock::now();
        ++native_diagnostics.geometry_projection_calls;
        struct Timer
        {
            std::chrono::steady_clock::time_point begin;
            ~Timer() { native_diagnostics.geometry_projection_ms +=
                std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count(); }
        } timer{begin};
        if (!p.invalid.empty() || !p.cbf.enabled || !p.cbf.prediction.enabled ||
            p.cbf.prediction.correction_projection_iterations <= 0 ||
            seed.predicted_jerks.size() != static_cast<size_t>(p.N))
            return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument,"invalid geometry projection configuration or seed");
        for (const auto& input : seed.predicted_jerks)
            for (int j = 0; j < p.n; ++j)
                if (!std::isfinite(input[j]))
                    return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument,"nonfinite geometry projection seed");
        p.inputs.swap(p.damped_inputs);
        struct Restore { Impl& p; ~Restore() { p.inputs.swap(p.damped_inputs); } } restore{p};
        for (int k = 0; k < p.N; ++k)
            for (int j = 0; j < p.n; ++j)
                p.inputs[k][j] = std::clamp(seed.predicted_jerks[k][j]/p.scale[j],p.input_lower[j],p.input_upper[j]);
        return solveImpl(estimator,reference,start,geometry,trust,false,true);
    }

    Result<MpcOutput> HpipmSolver::solveImpl(const estimation::StateEstimator& estimator,
        const reference::ReferenceBuffer& reference, size_t start,
        const std::vector<GeometryKnot>& geometry, double trust, bool feasibility_only, bool projection_only)
    {
        auto& p = *impl_;
        const auto begin = std::chrono::steady_clock::now();
        p.seed_incumbent_valid=false;
        if (!projection_only) ++native_diagnostics.calls;
        bool assembly_recorded = projection_only;
        struct RecordAssembly
        {
            std::chrono::steady_clock::time_point begin;
            bool& recorded;
            ~RecordAssembly()
            {
                if (!recorded)
                    native_diagnostics.assembly_ms +=
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
            }
        } record{begin, assembly_recorded};
        const auto fail = [&](ErrorCode code, const std::string& reason,
                              PredictionQpFailure kind = PredictionQpFailure::kInvalidProblem)
        {
            if (!projection_only) { p.have_plan = false; p.dual_valid = false; }
            auto result = Result<MpcOutput>::failure(code, reason);
            result.value.prediction_failure = kind;
            return result;
        };
        if (!p.invalid.empty()) return fail(ErrorCode::kInvalidArgument, p.invalid);
        if (!p.setInitial(estimator)) return fail(ErrorCode::kInvalidArgument, "nonfinite initial command");
        if (feasibility_only && !p.cbf.enabled)
            return fail(ErrorCode::kInvalidArgument, "hard restoration requires prediction geometry");
        if (p.cbf.enabled && (geometry.size() < static_cast<size_t>(p.N) ||
                              geometry.size() > static_cast<size_t>(p.N * p.cbf.prediction.segment_samples) ||
                              !std::isfinite(trust) || trust <= 0))
            return fail(ErrorCode::kInvalidArgument, "missing HPIPM prediction geometry or trust region");
        if (!projection_only && replay_capacity && replay_problems.size() < replay_capacity)
        {
            HpipmReplayProblem record;
            record.config = p.config;
            record.limits = p.limits;
            record.cbf = p.cbf;
            for (int j = 0; j < p.n; ++j)
            {
                record.position[j] = p.initial[j];
                record.velocity[j] = p.initial[p.n + j];
                record.acceleration[j] = p.initial[2 * p.n + j];
            }
            record.timed_reference = reference.hasStateReference();
            record.reference.resize(p.N);
            record.normalized_seed.resize(p.N);
            for (int k = 0; k < p.N; ++k)
            {
                if (record.timed_reference)
                {
                    if (!reference.getState(start + k, record.reference[k]))
                        record.reference[k].position = record.position;
                }
                else if (!reference.get(start + k, record.reference[k].position))
                    record.reference[k].position = record.position;
                for (int j = 0; j < p.n; ++j) record.normalized_seed[k][j] = p.inputs[k][j];
            }
            record.geometry = geometry;
            record.trust_region_rad = trust;
            record.feasibility_only = feasibility_only;
            replay_problems.push_back(std::move(record));
        }
        if (p.config.hpipm_reachable_screening && p.cbf.enabled)
        {
            p.stages[0].reachable_lower = p.stages[0].reachable_upper = p.initial;
            for (int k = 1; k <= p.N; ++k)
            {
                auto& current = p.stages[k];
                const auto& previous = p.stages[k - 1];
                current.reachable_lower.noalias() = p.A * previous.reachable_lower + p.B * p.input_lower;
                current.reachable_upper.noalias() = p.A * previous.reachable_upper + p.B * p.input_upper;
                for (int j = 0; j < p.nx; ++j)
                {
                    // A and B are nonnegative. Include arithmetic and solver
                    // allowance in this outer set; it is never a nominal tube.
                    const double guard = 1e-7 * (1 + std::max(std::abs(current.reachable_lower[j]),
                                                              std::abs(current.reachable_upper[j])));
                    double lo = p.accepted_lower[j], hi = p.accepted_upper[j];
                    if (j < p.n)
                    {
                        lo = std::max(lo, geometry[k - 1].anchor[j] - trust);
                        hi = std::min(hi, geometry[k - 1].anchor[j] + trust);
                    }
                    current.reachable_lower[j] = std::max(lo - guard, current.reachable_lower[j] - guard);
                    current.reachable_upper[j] = std::min(hi + guard, current.reachable_upper[j] + guard);
                }
            }
        }
        const bool track = p.config.reference_mode == ReferenceMode::kPSF && reference.hasStateReference();
        // Optimize deviations from the known zero-input response. This is an
        // affine coordinate change; physical constraints and cost are unchanged.
        // Segment probes are affine in the stage state and its jerk input.
        auto& first = p.stages[0];
        first.D.setZero();
        // Strictly redundant empty slots avoid the masked-slot centering
        // stagnation reproduced by the MIR regression: -1 <= 0 <= 1.
        first.lower.setConstant(-1);
        first.upper.setOnes();
        const double length = p.cbf.barrier_length_scale_m > 0 ? p.cbf.barrier_length_scale_m : 1;
        int installed_rows = 0;
        for (auto& stage : p.stages)
        {
            stage.used_rows.clear();
            stage.S.setZero();
            for (auto& contact : stage.contacts) contact.probe = -1;
        }
        for (int k = 0; k <= p.N; ++k)
        {
            auto& s = p.stages[k];
            if (k > 0)
            {
                JointPosition q_ref{};
                reference::NominalState ref{};
                if (!reference.get(start + k - 1, q_ref))
                    for (int j = 0; j < p.n; ++j) q_ref[j] = p.initial[j];
                const bool has_state = track && reference.getState(start + k - 1, ref);
                if (p.config.hpipm_reference_row_hint) s.reference_position = q_ref;
                const double wp =
                    p.config.weight_tracking * ((k == p.N && !track) ? p.config.terminal_weight_factor : 1);
                const double wv = (track ? p.config.weight_track_velocity : p.config.weight_velocity) * p.T * p.T +
                                  ((k == p.N && !track) ? p.config.weight_terminal_velocity : 0);
                const double wa =
                    (track ? p.config.weight_track_acceleration : p.config.weight_acceleration) * p.T * p.T +
                    ((k == p.N && !track) ? p.config.weight_terminal_acceleration * p.T * p.T : 0);
                s.state_lower = p.lower;
                s.state_upper = p.upper;
                s.accepted_lower = p.accepted_lower;
                s.accepted_upper = p.accepted_upper;
                s.C.setZero();
                s.D.setZero();
                s.lower.setConstant(-1);
                s.upper.setOnes();
                for (int j = 0; j < p.n; ++j)
                {
                    s.Q(j, j) = 2 * wp;
                    s.Q(p.n + j, p.n + j) = 2 * wv;
                    s.Q(2 * p.n + j, 2 * p.n + j) = 2 * wa;
                    s.q[j] = -2 * wp * (q_ref[j] - p.free_states[k][j]);
                    s.q[p.n + j] = -2 * wv * ((has_state ? ref.velocity[j] : 0) - p.free_states[k][p.n + j]);
                    s.q[2 * p.n + j] =
                        -2 * wa * ((has_state ? ref.acceleration[j] : 0) - p.free_states[k][2 * p.n + j]);
                    if (feasibility_only)
                    {
                        // A strictly convex projection onto the unchanged hard
                        // constraints, centered on the current geometric anchor.
                        s.Q(j, j) = s.Q(p.n + j, p.n + j) = s.Q(2 * p.n + j, 2 * p.n + j) = 2;
                        s.q[j] = -2 * (geometry[k - 1].anchor[j] - p.free_states[k][j]);
                        s.q[p.n + j] = s.q[2 * p.n + j] = 0;
                    }
                    if (p.cbf.enabled)
                    {
                        s.state_lower[j] = std::max(s.state_lower[j], geometry[k - 1].anchor[j] - trust);
                        s.state_upper[j] = std::min(s.state_upper[j], geometry[k - 1].anchor[j] + trust);
                        s.accepted_lower[j] = std::max(s.accepted_lower[j], geometry[k - 1].anchor[j] - trust);
                        s.accepted_upper[j] = std::min(s.accepted_upper[j], geometry[k - 1].anchor[j] + trust);
                    }
                }
                if ((s.state_lower.array() > s.state_upper.array()).any())
                    return fail(ErrorCode::kInfeasible, "HPIPM trust region outside joint bounds",
                                PredictionQpFailure::kTrustBounds);
                if (k == p.N && p.cbf.prediction.terminal_rest)
                    for (int j = p.n; j < p.nx; ++j)
                        s.state_lower[j] = s.state_upper[j] = s.accepted_lower[j] = s.accepted_upper[j] = 0;
                s.state_lower -= p.free_states[k];
                s.state_upper -= p.free_states[k];
                s.accepted_lower -= p.free_states[k];
                s.accepted_upper -= p.free_states[k];
                if (p.cbf.enabled)
                {
                    int slot = 0;
                    for (const auto& row : geometry[k - 1].rows)
                    {
                        if (!row.active) continue;
                        const double h = row.h - p.config.hpipm_geometry_backoff_m;
                        if (row.external_h_dot_m_s != 0)
                            return fail(ErrorCode::kInvalidArgument,
                                        "HPIPM prediction currently requires a static scene snapshot");
                        double radius = 0;
                        for (int j = 0; j < p.n; ++j) radius += std::abs(row.grad[j]) * trust;
                        // This affine inequality holds throughout the trust box.
                        // All contacts still participate in model and real-geometry validation.
                        if (h - radius >= p.cbf.prediction.tolerance_m) continue;
                        if (p.config.hpipm_reachable_screening)
                        {
                            double lower_h = h;
                            for (int j = 0; j < p.n; ++j)
                                lower_h +=
                                    row.grad[j] * ((row.grad[j] >= 0 ? s.reachable_lower[j] : s.reachable_upper[j]) -
                                                   geometry[k - 1].anchor[j]);
                            if ((s.reachable_lower.array() <= s.reachable_upper.array()).all() &&
                                lower_h >= p.cbf.prediction.tolerance_m + 1e-10)
                            {
                                ++native_diagnostics.reachable_rows_removed;
                                continue;
                            }
                        }
                        double maximum_h = h;
                        for (int j = 0; j < p.n; ++j)
                            maximum_h += row.grad[j] * ((row.grad[j] >= 0 ? s.state_upper[j] : s.state_lower[j]) +
                                                        p.free_states[k][j] - geometry[k - 1].anchor[j]);
                        if (maximum_h < -p.cbf.prediction.tolerance_m)
                            return fail(ErrorCode::kInfeasible, "HPIPM affine row cannot hold in state/trust box",
                                        PredictionQpFailure::kAffineInfeasible);
                        if (slot >= p.capacity)
                            return fail(ErrorCode::kInvalidArgument,
                                        "HPIPM nonredundant contact row capacity exceeded");
                        const int r = slot++;
                        s.contacts[r].key = row.pair_key;
                        s.contacts[r].probe = row.pair_key.empty() ? -1 : 0;
                        s.contacts[r].normal = row.grad;
                        if (p.config.hpipm_reference_row_hint)
                        {
                            s.contacts[r].reference_h = h;
                            for (int j = 0; j < p.n; ++j)
                                s.contacts[r].reference_h +=
                                    row.grad[j] * (s.reference_position[j] - geometry[k - 1].anchor[j]);
                        }
                        s.used_rows.push_back(r);
                        ++installed_rows;
                        double offset = -h;
                        const double length = p.cbf.barrier_length_scale_m > 0 ? p.cbf.barrier_length_scale_m : 1;
                        for (int j = 0; j < p.n; ++j)
                        {
                            s.C(r, j) = row.grad[j] / length;
                            offset += row.grad[j] * (geometry[k - 1].anchor[j] - p.free_states[k][j]);
                        }
                        s.lower[r] = offset / length;
                        // The extra upper bound follows from the state/trust box.
                        for (int j = 0; j < p.n; ++j)
                            s.upper[r] += s.C(r, j) * (s.C(r, j) >= 0 ? s.accepted_upper[j] : s.accepted_lower[j]);
                    }
                }
                if (!s.C.allFinite() || !s.lower.allFinite() || !s.upper.allFinite() || !s.q.allFinite())
                    return fail(ErrorCode::kModelError, "nonfinite HPIPM geometry/reference");
            }
            if (k < p.N)
            {
                reference::NominalState ref{};
                const bool has_state = track && reference.getState(start + k, ref);
                const double wj = (track ? p.config.weight_track_jerk : p.config.weight_jerk) * p.T * p.T;
                for (int j = 0; j < p.n; ++j)
                {
                    s.R(j, j) = 2 * wj * p.scale[j] * p.scale[j];
                    s.r[j] = -2 * wj * p.scale[j] * (has_state ? ref.jerk[j] : 0);
                    if (feasibility_only)
                    {
                        s.R(j, j) = 2e-3;
                        s.r[j] = 0;
                    }
                }
                if (!s.r.allFinite()) return fail(ErrorCode::kInvalidArgument, "nonfinite HPIPM jerk reference");
            }
        }
        if (!feasibility_only && !projection_only && p.config.hpipm_acceleration_cost_shift > 0)
        {
            // Deviation dynamics give a[k+1] = a[k] + T*scale*u[k].
            // Substitute exactly into a fraction of the next acceleration
            // quadratic, retaining the remainder at that next knot. Forward
            // order reads its original weight before future shares are added.
            const double fraction = p.config.hpipm_acceleration_cost_shift;
            for (int k = 0; k < p.N; ++k)
            {
                auto& current = p.stages[k];
                auto& next = p.stages[k + 1];
                for (int j = 0; j < p.n; ++j)
                {
                    const int a = 2 * p.n + j;
                    const double weight = fraction * next.Q(a, a);
                    const double linear = fraction * next.q[a];
                    const double input = p.T * p.scale[j];
                    next.Q(a, a) -= weight;
                    next.q[a] -= linear;
                    current.R(j, j) += weight * input * input;
                    current.r[j] += linear * input;
                    if (k > 0)
                    {
                        current.Q(a, a) += weight;
                        current.q[a] += linear;
                        current.S(j, a) = weight * input;
                    }
                }
            }
        }
        for (size_t sample = p.N; sample < geometry.size(); ++sample)
        {
            const int segment = static_cast<int>((sample - p.N) / (p.cbf.prediction.segment_samples - 1));
            const int probe = static_cast<int>((sample - p.N) % (p.cbf.prediction.segment_samples - 1));
            const double tau = p.T * (probe + 1) / p.cbf.prediction.segment_samples;
            auto& s = p.stages[segment];
            int slot = 0;
            for (const auto& row : geometry[sample].rows)
            {
                if (!row.active) continue;
                if (row.external_h_dot_m_s != 0)
                    return fail(ErrorCode::kInvalidArgument, "HPIPM sample requires a static scene snapshot");
                const double h = row.h - p.config.hpipm_geometry_backoff_m;
                double offset = -h, minimum_linear = 0, maximum_linear = 0;
                for (int j = 0; j < p.n; ++j)
                {
                    const double free = p.free_states[segment][j] + p.free_states[segment][p.n + j] * tau +
                                        p.free_states[segment][2 * p.n + j] * tau * tau / 2;
                    offset += row.grad[j] * (geometry[sample].anchor[j] - free);
                    minimum_linear -= std::abs(row.grad[j]) * p.limits.jerk_max[j] * tau * tau * tau / 6;
                    maximum_linear += std::abs(row.grad[j]) * p.limits.jerk_max[j] * tau * tau * tau / 6;
                    if (segment > 0)
                        for (int derivative = 0; derivative < 3; ++derivative)
                        {
                            const double c = row.grad[j] * (derivative == 0   ? 1
                                                            : derivative == 1 ? tau
                                                                              : tau * tau / 2);
                            const int col = derivative * p.n + j;
                            minimum_linear += c * (c >= 0 ? s.accepted_lower[col] : s.accepted_upper[col]);
                            maximum_linear += c * (c >= 0 ? s.accepted_upper[col] : s.accepted_lower[col]);
                        }
                }
                if (-offset + minimum_linear >= p.cbf.prediction.tolerance_m) continue;
                if (p.config.hpipm_reachable_screening)
                {
                    double lower_h = h;
                    for (int j = 0; j < p.n; ++j)
                    {
                        for (int d = 0; d < 3; ++d)
                        {
                            const double c = row.grad[j] * (d == 0 ? 1 : d == 1 ? tau : tau * tau / 2);
                            lower_h += c * (c >= 0 ? s.reachable_lower[d * p.n + j] : s.reachable_upper[d * p.n + j]);
                        }
                        lower_h -= row.grad[j] * geometry[sample].anchor[j];
                        lower_h -= std::abs(row.grad[j]) * p.limits.jerk_max[j] * tau * tau * tau / 6;
                    }
                    if ((s.reachable_lower.array() <= s.reachable_upper.array()).all() &&
                        lower_h >= p.cbf.prediction.tolerance_m + 1e-10)
                    {
                        ++native_diagnostics.reachable_rows_removed;
                        continue;
                    }
                }
                if (-offset + maximum_linear < -p.cbf.prediction.tolerance_m)
                {
                    std::ostringstream message;
                    message.precision(12);
                    message << "HPIPM affine sample cannot hold in state/input box: time_s=" << segment * p.T + tau
                            << " pair=" << row.pair_key << " maximum_h=" << -offset + maximum_linear;
                    return fail(ErrorCode::kInfeasible, message.str(), PredictionQpFailure::kAffineInfeasible);
                }
                if (slot >= p.capacity)
                    return fail(ErrorCode::kInvalidArgument, "HPIPM nonredundant sample row capacity exceeded");
                const int at = (segment > 0 ? p.capacity : 0) + probe * p.capacity + slot++;
                s.contacts[at].key = row.pair_key;
                s.contacts[at].probe = row.pair_key.empty() ? -1 : probe + 1;
                s.contacts[at].normal = row.grad;
                if (p.config.hpipm_reference_row_hint)
                {
                    s.contacts[at].reference_h = h;
                    for (int j = 0; j < p.n; ++j)
                        s.contacts[at].reference_h += row.grad[j] *
                            (p.stages[segment + 1].reference_position[j] - geometry[sample].anchor[j]);
                }
                s.used_rows.push_back(at);
                ++installed_rows;
                s.lower[at] = offset / length;
                s.upper[at] = 1;
                for (int j = 0; j < p.n; ++j)
                {
                    s.D(at, j) = row.grad[j] * p.scale[j] * tau * tau * tau / 6 / length;
                    s.upper[at] += std::abs(s.D(at, j)) * p.input_upper[j];
                    if (segment > 0)
                        for (int derivative = 0; derivative < 3; ++derivative)
                        {
                            const double c = row.grad[j] *
                                             (derivative == 0   ? 1
                                              : derivative == 1 ? tau
                                                                : tau * tau / 2) /
                                             length;
                            const int col = derivative * p.n + j;
                            s.C(at, col) = c;
                            s.upper[at] += c * (c >= 0 ? s.accepted_upper[col] : s.accepted_lower[col]);
                        }
                }
            }
        }
        for (int k = 0; k <= p.N; ++k)
        {
            auto& s = p.stages[k];
            if (!s.C.allFinite() || !s.D.allFinite() || !s.lower.allFinite() || !s.upper.allFinite())
                return fail(ErrorCode::kModelError, "nonfinite HPIPM sample geometry");
        }
        // Inspect the costs actually assembled, including PSF's documented
        // position-only fallback and the hard feasibility projection.
        bool positive_cost = true;
        for (const auto& stage : p.stages)
        {
            if (stage.Q.rows()) positive_cost &= (stage.Q.diagonal().array() > 0).all();
            if (stage.R.rows()) positive_cost &= (stage.R.diagonal().array() > 0).all();
            // Q/R are diagonal and S contains only same-axis acceleration
            // cross terms. Test their full-space Schur complements; positive
            // diagonals alone no longer establish positive definiteness.
            if (stage.Q.rows() && stage.R.rows())
                for (int j = 0; j < p.n; ++j)
                {
                    const int a = 2 * p.n + j;
                    if (!(stage.Q(a, a) > 0)) positive_cost = false;
                    else
                    {
                        const double schur = stage.R(j, j) -
                                             stage.S(j, a) * stage.S(j, a) / stage.Q(a, a);
                        positive_cost &= std::isfinite(schur) && schur > 0;
                    }
                }
        }
        if (p.config.hpipm_riccati_algorithm == 1 && !positive_cost)
            return fail(ErrorCode::kInvalidArgument,
                        "square-root HPIPM requires positive definite active stage Hessians");
        int riccati = p.config.hpipm_riccati_algorithm == 0 ? 0 : (positive_cost ? 1 : 0);
        const bool reduced_rows = !projection_only && !feasibility_only && p.cbf.enabled &&
                                  (p.config.hpipm_constraint_generation || p.config.hpipm_optimality_screening);
        bool full_rows = true;
        // The full-row scan also protects capped primal recovery without row
        // screening, and cold restoration. Keep its inventory independent of
        // whether an initial working-set reduction is requested.
        for (auto& stage : p.stages)
        {
            stage.all_rows = stage.used_rows;
            std::fill(stage.selected_rows.begin(), stage.selected_rows.end(), 1);
        }
        if(!projection_only && !feasibility_only && p.config.hpipm_seed_repair_iterations>0)
            p.repairSeed(begin,track ? p.track_optimality : p.regulate_optimality);
        if (reduced_rows)
        {
            const auto selection_begin = std::chrono::steady_clock::now();
            for (auto& stage : p.stages)
            {
                std::fill(stage.selected_rows.begin(), stage.selected_rows.end(), 0);
            }
            p.seedTrajectory();
            auto& model = track ? p.track_optimality : p.regulate_optimality;
            const bool lqr_hint = p.config.hpipm_lqr_row_hint && p.lqrHint(model);
            bool certified = p.config.hpipm_optimality_screening && model.valid && p.feasibleSeed();
            double radius_squared = 0;
            if (certified)
            {
                const auto optimality_begin = std::chrono::steady_clock::now();
                radius_squared = p.optimalityCenters(model);
                certified = std::isfinite(radius_squared) && radius_squared >= 0;
                if (certified) ++native_diagnostics.optimality_feasible_seeds;
                native_diagnostics.optimality_ms +=
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - optimality_begin)
                        .count();
            }
            for (int k = 0; k <= p.N; ++k)
            {
                auto& stage = p.stages[k];
                stage.used_rows.clear();
                for (int row : stage.all_rows)
                {
                    const double h = (p.rowValue(k, row, p.seed_states) - stage.lower[row]) * length;
                    double center_h = h;
                    double lqr_h = h;
                    const bool knot = k > 0 && row < p.capacity;
                    const int probe = (row - (k > 0 ? p.capacity : 0)) / p.capacity;
                    const int sample = knot ? k - 1 : p.N + k * (p.cbf.prediction.segment_samples - 1) + probe;
                    if (lqr_hint)
                        for (int j = 0; j < p.n; ++j)
                            lqr_h += stage.contacts[row].normal[j] *
                                     (p.lqr_positions[sample][j] - p.seed_positions[sample][j]);
                    bool remove = false;
                    if (certified)
                    {
                        double variance = 0;
                        for (int j = 0; j < p.n; ++j)
                        {
                            const double g = stage.contacts[row].normal[j];
                            center_h += g * (p.optimality_centers[sample][j] - p.seed_positions[sample][j]);
                            variance += g * g * model.axes[j].variance[sample];
                        }
                        const double radius = std::sqrt(std::max(0.0, radius_squared * variance));
                        // Engineering rounding allowance; a scan of all full
                        // affine rows protects acceptance even if this bound
                        // is uninformative at floating-point precision.
                        const double guard = 1e-8 * (1 + std::abs(center_h) + radius);
                        remove = std::isfinite(center_h + radius) &&
                                 center_h - radius >= p.cbf.prediction.tolerance_m + guard;
                        if (remove) ++native_diagnostics.optimality_rows_removed;
                    }
                    if (!remove && (!p.config.hpipm_constraint_generation || h <= p.config.hpipm_constraint_margin_m ||
                                    (lqr_hint && lqr_h <= p.config.hpipm_constraint_margin_m) ||
                                    (certified && center_h <= p.config.hpipm_constraint_margin_m) ||
                                    (p.config.hpipm_reference_row_hint &&
                                     (!std::isfinite(stage.contacts[row].reference_h) ||
                                      stage.contacts[row].reference_h <= p.config.hpipm_constraint_margin_m))))
                    {
                        stage.used_rows.push_back(row);
                        stage.selected_rows[row] = 1;
                    }
                }
                full_rows &= stage.used_rows.size() == stage.all_rows.size();
            }
            native_diagnostics.constraint_selection_ms +=
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - selection_begin).count();
        }
        int status = 0, iters = 0, total_iters = 0, refinements = 0;
        double eq = 0, ineq = 0, stat = 0, comp = 0, max_u = 0, max_u0 = 0;
        int outside = 0;
        bool force_cold = false;
        bool primal_modified = false;
        auto assembly_begin = begin;
        const auto installFullRows = [&]()
        {
            for (auto& stage : p.stages)
            {
                stage.used_rows = stage.all_rows;
                for (int row : stage.all_rows) stage.selected_rows[row] = 1;
            }
            full_rows = true;
            ++native_diagnostics.constraint_full_fallbacks;
        };
        for (;;)
        {
            bool feasible_capped = false;
            primal_modified = false;
            if (!projection_only)
            {
                if (p.cbf.prediction.wall_budget_s > 0 &&
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() >
                        p.cbf.prediction.wall_budget_s)
                    return fail(ErrorCode::kTimeout, "HPIPM constraint generation deadline");
                int allocation_algorithm = 0;
                d_ocp_qp_ipm_arg_set_ric_alg(&allocation_algorithm, &p.arg);
                bool changed = false;
                native_diagnostics.row_slots = 0;
                for (int k = 0; k <= p.N; ++k)
                {
                    const int ng = p.cbf.prediction.compact_qp ? static_cast<int>(p.stages[k].used_rows.size())
                                                               : static_cast<int>(p.stages[k].lower.size());
                    changed |= p.dim.ng[k] != ng;
                    d_ocp_qp_dim_set_ng(k, ng, &p.dim);
                    native_diagnostics.row_slots += ng;
                }
                if (changed)
                {
                    // The maximum-shape arenas were allocated at configure time. Shape
                    // changes recreate only C views; no vectors grow on this path.
                    if (d_ocp_qp_memsize(&p.dim) > p.qp_memory.size() ||
                        d_ocp_qp_sol_memsize(&p.dim) > p.solution_memory.size() ||
                        d_ocp_qp_ipm_ws_memsize(&p.dim, &p.arg) > p.workspace_memory.size())
                        return fail(ErrorCode::kModelError, "compact HPIPM shape exceeds preallocated arenas");
                    d_ocp_qp_create(&p.dim, &p.qp, p.qp_memory.data());
                    d_ocp_qp_set_all_zero(&p.qp);
                    d_ocp_qp_sol_create(&p.dim, &p.solution, p.solution_memory.data());
                    d_ocp_qp_ipm_ws_create(&p.dim, &p.arg, &p.workspace, p.workspace_memory.data());
                    ++native_diagnostics.dimension_updates;
                    if (p.condensed_N < p.N) p.createCondensed(false);
                    for (int k = 0; k <= p.N; ++k)
                    {
                        if (k < p.N)
                        {
                            if (k > 0) d_ocp_qp_set_A(k, p.scaled_A.data(), &p.qp);
                            d_ocp_qp_set_B(k, p.scaled_B.data(), &p.qp);
                            d_ocp_qp_set_idxbu(k, p.idx_u.data(), &p.qp);
                            d_ocp_qp_set_lbu(k, p.input_lower.data(), &p.qp);
                            d_ocp_qp_set_ubu(k, p.input_upper.data(), &p.qp);
                        }
                        if (k > 0) d_ocp_qp_set_idxbx(k, p.idx_x.data(), &p.qp);
                    }
                }
                p.scratch.setZero();
                d_ocp_qp_set_b(0, p.scratch.data(), &p.qp);
                for (int k = 0; k <= p.N; ++k)
                {
                    auto& s = p.stages[k];
                    if (k > 0)
                    {
                        s.scaled_Q.noalias() = p.state_scale.asDiagonal() * s.Q * p.state_scale.asDiagonal();
                        s.scaled_q = s.q.cwiseProduct(p.state_scale);
                        s.scaled_lower = s.state_lower.cwiseQuotient(p.state_scale);
                        s.scaled_upper = s.state_upper.cwiseQuotient(p.state_scale);
                        d_ocp_qp_set_Q(k, s.scaled_Q.data(), &p.qp);
                        d_ocp_qp_set_q(k, s.scaled_q.data(), &p.qp);
                        d_ocp_qp_set_lbx(k, s.scaled_lower.data(), &p.qp);
                        d_ocp_qp_set_ubx(k, s.scaled_upper.data(), &p.qp);
                    }
                    if (k < p.N)
                    {
                        d_ocp_qp_set_R(k, s.R.data(), &p.qp);
                        d_ocp_qp_set_r(k, s.r.data(), &p.qp);
                        if (k > 0)
                        {
                            s.scaled_S.noalias() = s.S * p.state_scale.asDiagonal();
                            d_ocp_qp_set_S(k, s.scaled_S.data(), &p.qp);
                        }
                    }
                    const int ng = p.dim.ng[k];
                    if (!ng) continue;
                    if (p.cbf.prediction.compact_qp)
                    {
                        for (int i = 0; i < ng; ++i)
                        {
                            const int row = s.used_rows[i];
                            s.packed_lower[i] = s.lower[row];
                            s.packed_upper[i] = s.upper[row];
                            for (int col = 0; col < s.C.cols(); ++col)
                                s.packed_c[col * ng + i] = s.C(row, col) * p.state_scale[col];
                            for (int col = 0; col < s.D.cols(); ++col) s.packed_d[col * ng + i] = s.D(row, col);
                        }
                        if (k > 0) d_ocp_qp_set_C(k, s.packed_c.data(), &p.qp);
                        if (k < p.N) d_ocp_qp_set_D(k, s.packed_d.data(), &p.qp);
                        d_ocp_qp_set_lg(k, s.packed_lower.data(), &p.qp);
                        d_ocp_qp_set_ug(k, s.packed_upper.data(), &p.qp);
                    }
                    else
                    {
                        if (k > 0)
                        {
                            s.scaled_C.noalias() = s.C * p.state_scale.asDiagonal();
                            d_ocp_qp_set_C(k, s.scaled_C.data(), &p.qp);
                        }
                        if (k < p.N) d_ocp_qp_set_D(k, s.D.data(), &p.qp);
                        d_ocp_qp_set_lg(k, s.lower.data(), &p.qp);
                        d_ocp_qp_set_ug(k, s.upper.data(), &p.qp);
                    }
                }
                p.state = p.initial;
                for (int k = 0; k < p.N; ++k)
                {
                    d_ocp_qp_sol_set_u(k, p.inputs[k].data(), &p.solution);
                    p.scratch.noalias() = p.A * p.state + p.B * p.inputs[k];
                    p.state = p.scratch;
                    p.scratch = p.state - p.free_states[k + 1];
                    p.scratch.array() /= p.state_scale.array();
                    d_ocp_qp_sol_set_x(k + 1, p.scratch.data(), &p.solution);
                }
                int warm = feasibility_only || force_cold || !p.config.solver_warm_start ? 0 : 1;
                const bool same_epoch = p.prediction_epoch > 0 && p.dual_epoch == p.prediction_epoch &&
                    (p.initial-p.last_initial).cwiseAbs().maxCoeff() <= 1e-12;
                const bool reuse_duals = warm && refinements == 0 && p.config.hpipm_dual_warm_start && p.dual_valid &&
                    (!p.config.hpipm_scp_hot_start || same_epoch);
                // Initialize t from the new primal margins, rather than carrying old
                // interior distances across a changed affine plane or trust box.
                const int matches = reuse_duals ? p.initializeDuals(true) : 0;
                if (reuse_duals && matches > 0)
                    warm = p.config.hpipm_scp_hot_start
                        ? (same_epoch && std::isfinite(p.hot_seed_violation) &&
                           p.hot_seed_violation <= p.config.hpipm_scp_hot_start_max_violation ? 3 : 1)
                        : (p.config.hpipm_hot_start ? (p.hot_seed_feasible ? 3 : 1) : 2);
                native_diagnostics.dual_matches += matches;
                native_diagnostics.riccati_algorithm = riccati;
                native_diagnostics.condensed_horizon = p.condensed_N;
                native_diagnostics.warm_start_level = warm;
                native_diagnostics.warm_start_seed_violation = reuse_duals ? p.hot_seed_violation : 0;
                d_ocp_qp* active_qp = &p.qp;
                d_ocp_qp_sol* active_solution = &p.solution;
                d_ocp_qp_ipm_ws* active_workspace = &p.workspace;
                const auto assembled = std::chrono::steady_clock::now();
                native_diagnostics.assembly_ms +=
                    std::chrono::duration<double, std::milli>(assembled - assembly_begin).count();
                assembly_recorded = true;
                if (p.condensed_N < p.N)
                {
                    d_part_cond_qp_cond(&p.qp, &p.condensed_qp, &p.cond_arg, &p.cond_workspace);
                    p.condenseGuess(warm >= 2);
                    active_qp = &p.condensed_qp;
                    active_solution = &p.condensed_solution;
                    active_workspace = &p.condensed_workspace;
                    native_diagnostics.condensing_ms +=
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - assembled).count();
                }
                d_ocp_qp_ipm_arg_set_ric_alg(&riccati, &p.arg);
                const auto run_native = [&](int limit, int initialization)
                {
                    d_ocp_qp_ipm_arg_set_iter_max(&limit, &p.arg);
                    d_ocp_qp_ipm_arg_set_warm_start(&initialization, &p.arg);
                    const auto ipm_begin = std::chrono::steady_clock::now();
                    ++native_diagnostics.ipm_calls;
                    d_ocp_qp_ipm_solve(active_qp, active_solution, &p.arg, active_workspace);
                    native_diagnostics.ipm_ms +=
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-ipm_begin).count();
                    d_ocp_qp_ipm_get_status(active_workspace, &status);
                    d_ocp_qp_ipm_get_iter(active_workspace, &iters);
                    native_diagnostics.ipm_iterations += static_cast<std::uint64_t>(std::max(0,iters));
                    total_iters += iters;
                    d_ocp_qp_ipm_get_max_res_eq(active_workspace, &eq);
                    d_ocp_qp_ipm_get_max_res_ineq(active_workspace, &ineq);
                    d_ocp_qp_ipm_get_max_res_stat(active_workspace, &stat);
                    d_ocp_qp_ipm_get_max_res_comp(active_workspace, &comp);
                    int original_limit = p.config.max_solver_iterations;
                    d_ocp_qp_ipm_arg_set_iter_max(&original_limit, &p.arg);
                };
                const int checkpoint = feasibility_only ? 0 : p.config.hpipm_primal_check_after;
                run_native(checkpoint > 0 ? checkpoint : p.config.max_solver_iterations, warm);
                int consumed_iterations=iters;
                while (checkpoint > 0 && status == MAX_ITER && consumed_iterations<p.config.max_solver_iterations &&
                       std::isfinite(eq + ineq + stat + comp))
                {
                    const auto probe_begin = std::chrono::steady_clock::now();
                    ++native_diagnostics.primal_checks;
                    bool no_descent = false;
                    const bool feasible = p.probeNativePrimal(no_descent);
                    if (no_descent) ++native_diagnostics.primal_descent_rejections;
                    native_diagnostics.primal_check_ms +=
                        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-probe_begin).count();
                    if (p.cbf.prediction.wall_budget_s > 0 &&
                        std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count() >=
                            p.cbf.prediction.wall_budget_s)
                        return fail(ErrorCode::kTimeout,"HPIPM primal checkpoint deadline");
                    if (feasible) { ++native_diagnostics.primal_early_stops; break; }
                    else
                    {
                        // Exact same QP and native solution vectors: identity
                        // and dimensions did not change between these calls.
                        const int remaining = p.config.max_solver_iterations - consumed_iterations;
                        if (remaining <= 0)
                            return fail(ErrorCode::kModelError,"HPIPM checkpoint iteration accounting");
                        ++native_diagnostics.primal_continuations;
                        native_diagnostics.warm_start_level = 3;
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
                        // Level 3 normally clips lam/t to STARTUP minima. A
                        // continuation of this exact QP must preserve every
                        // already-positive iterate, including smaller entries.
                        const double previous_lam_min = p.arg.lam0_min;
                        const double previous_t_min = p.arg.t0_min;
                        for (int k = 0; k <= p.N; ++k)
                            for (int j = 0; j < 2*(p.dim.nb[k]+p.dim.ng[k]+p.dim.ns[k]); ++j)
                            {
                                if (p.qp.d_mask[k].pa[j] == 0) continue;
                                const double lam = p.solution.lam[k].pa[j], t = p.solution.t[k].pa[j];
                                if (!std::isfinite(lam) || !std::isfinite(t) || lam <= 0 || t <= 0)
                                    return fail(ErrorCode::kSolverFailed,"invalid HPIPM continuation interior",
                                                PredictionQpFailure::kNumerical);
                                native_diagnostics.primal_preserved_small_interior +=
                                    static_cast<std::uint64_t>(lam < previous_lam_min) +
                                    static_cast<std::uint64_t>(t < previous_t_min);
                            }
                        double zero = 0;
                        d_ocp_qp_ipm_arg_set_lam0_min(&zero, &p.arg);
                        d_ocp_qp_ipm_arg_set_t0_min(&zero, &p.arg);
                        const int chunk=p.config.hpipm_primal_check_interval>0 ?
                            std::min(remaining,p.config.hpipm_primal_check_interval) : remaining;
                        run_native(chunk, 3);
                        double restore_lam_min = previous_lam_min, restore_t_min = previous_t_min;
                        d_ocp_qp_ipm_arg_set_lam0_min(&restore_lam_min, &p.arg);
                        d_ocp_qp_ipm_arg_set_t0_min(&restore_t_min, &p.arg);
                        if(iters==0 && status==MAX_ITER)
                            return fail(ErrorCode::kModelError,"HPIPM continuation made no iteration progress");
                        consumed_iterations+=iters;
#else
                        return fail(ErrorCode::kInvalidArgument,"HPIPM continuation requires modern initialization");
#endif
                    }
                }
                // HPIPM res_d includes t, the interior-point inequality slack.
                // It is not a direct test of the commanded input trajectory.
                // All capped proposals, including a successful checkpoint,
                // repeat the full canonical acceptance below before execution.
                feasible_capped = p.cbf.prediction.accept_primal_feasible_qp && status == MAX_ITER &&
                    std::isfinite(eq + ineq + stat + comp);
                if ((status != 0 && !feasible_capped) || !std::isfinite(eq + ineq + stat + comp))
                {
                    if (reduced_rows && !full_rows)
                    {
                        installFullRows();
                        force_cold = true;
                        assembly_begin = std::chrono::steady_clock::now();
                        continue;
                    }
                    std::ostringstream message;
                    message << "HPIPM status=" << status << " iterations=" << iters << std::scientific
                            << " stationarity=" << stat << " equality=" << eq << " inequality=" << ineq
                            << " complementarity=" << comp;
                    return fail(ErrorCode::kSolverFailed, message.str(),
                                status == MAX_ITER   ? PredictionQpFailure::kIterationLimit
                                : status == MIN_STEP ? PredictionQpFailure::kMinimumStep
                                                     : PredictionQpFailure::kNumerical);
                }
                if (p.condensed_N < p.N)
                {
                    const auto expansion_begin = std::chrono::steady_clock::now();
    #ifdef MICROI_MPC_HPIPM_EXPAND_FIVE_ARGS
                    d_part_cond_qp_expand_sol(&p.qp, &p.condensed_solution, &p.solution, &p.cond_arg, &p.cond_workspace);
    #else
                    d_part_cond_qp_expand_sol(&p.qp, &p.condensed_qp, &p.condensed_solution, &p.solution, &p.cond_arg,
                                              &p.cond_workspace);
    #endif
                    native_diagnostics.expansion_ms +=
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - expansion_begin)
                            .count();
                }
                max_u = max_u0 = 0;
                outside = 0;
                p.raw_states[0] = p.initial;
                for (int k = 0; k < p.N; ++k)
                {
                    d_ocp_qp_sol_get_u(k, &p.solution, p.inputs[k].data());
                    d_ocp_qp_sol_get_x(k + 1, &p.solution, p.raw_states[k + 1].data());
                    p.raw_states[k + 1].array() *= p.state_scale.array();
                    p.raw_states[k + 1] += p.free_states[k + 1];
                    if (!p.inputs[k].allFinite() || !p.raw_states[k + 1].allFinite())
                        return fail(ErrorCode::kSolverFailed, "nonfinite HPIPM primal variables",
                                    PredictionQpFailure::kNumerical);
                    p.scratch.noalias() = p.A * p.raw_states[k] + p.B * p.inputs[k];
                    if (!feasible_capped && (p.scratch - p.raw_states[k + 1]).cwiseAbs().maxCoeff() > 1e-7)
                        return fail(ErrorCode::kSolverFailed, "HPIPM dynamics defect",
                                    PredictionQpFailure::kOutputValidation);
                    max_u = std::max(max_u, p.inputs[k].cwiseAbs().maxCoeff());
                    if (k == 0) max_u0 = max_u;
                    outside += static_cast<int>((p.inputs[k].array().abs() > 1).count());
                    p.inputs[k] = p.inputs[k].cwiseMax(p.input_lower).cwiseMin(p.input_upper);
                }
            }
            if (projection_only || reduced_rows || feasible_capped)
            {
                const bool repair_working_set = !projection_only && reduced_rows &&
                    !full_rows && p.cbf.prediction.accept_primal_feasible_qp &&
                    p.config.hpipm_primal_polish_iterations > 0;
                if (projection_only || ((feasible_capped || repair_working_set) &&
                                        p.config.hpipm_primal_polish_iterations > 0))
                {
                    const auto polish_begin = std::chrono::steady_clock::now();
                    const auto projections_before = native_diagnostics.primal_polish_projections;
                    const bool capped_metric = p.config.hpipm_capped_hessian_repair &&
                                               feasible_capped && !feasibility_only && !projection_only;
                    p.polishPrimal(std::min(p.config.solver_eps_abs,1e-9)/p.state_scale.maxCoeff(), begin,
                        projection_only ? p.cbf.prediction.correction_projection_iterations : p.config.hpipm_primal_polish_iterations,
                        (repair_working_set || capped_metric) ? &(track ? p.track_optimality : p.regulate_optimality) : nullptr);
                    primal_modified = native_diagnostics.primal_polish_projections > projections_before;
                    if (!projection_only) native_diagnostics.primal_polish_ms +=
                        std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-polish_begin).count();
                }
                // A converged working-set QP can omit a binding original row.
                // Bounded full-row projection may supply a feasible proposal,
                // never an optimality certificate for the original problem.
                // If it damages a state/selected row, restore the native
                // primal and continue with the complete unchanged hard QP.
                const auto retry_full_after_repair = [&]()
                {
                    for (int k=0;k<p.N;++k)
                    {
                        d_ocp_qp_sol_get_u(k,&p.solution,p.inputs[k].data());
                        p.inputs[k]=p.inputs[k].cwiseMax(p.input_lower).cwiseMin(p.input_upper);
                    }
                    installFullRows();
                    assembly_begin=std::chrono::steady_clock::now();
                };
                const auto scan_begin = std::chrono::steady_clock::now();
                p.seed_states[0] = p.initial;
                for (int k = 0; k < p.N; ++k)
                    p.seed_states[k + 1].noalias() = p.A * p.seed_states[k] + p.B * p.inputs[k];
                bool violated = false, selected_violation = false;
                const double allowance = std::min(p.config.solver_eps_abs, 1e-9) / p.state_scale.maxCoeff();
                if (projection_only || feasible_capped || primal_modified)
                {
                    double bound_violation[3]{}, physical_violation[3]{};
                    for (int k = 1; k <= p.N; ++k)
                        for (int j = 0; j < p.nx; ++j)
                        {
                            const double value = p.seed_states[k][j]-p.free_states[k][j];
                            if (!std::isfinite(value))
                                return fail(ErrorCode::kSolverFailed, "nonfinite HPIPM recovered state",
                                            PredictionQpFailure::kNumerical);
                            const int derivative = j/p.n, axis = j%p.n;
                            bound_violation[derivative] = std::max({bound_violation[derivative],
                                p.stages[k].accepted_lower[j]-value, value-p.stages[k].accepted_upper[j]});
                            const double lo = derivative == 0 ? p.limits.position_min[axis] :
                                derivative == 1 ? -p.limits.velocity_max[axis] : -p.limits.acceleration_max[axis];
                            const double hi = derivative == 0 ? p.limits.position_max[axis] :
                                derivative == 1 ? p.limits.velocity_max[axis] : p.limits.acceleration_max[axis];
                            physical_violation[derivative] = std::max({physical_violation[derivative],
                                lo-p.seed_states[k][j], p.seed_states[k][j]-hi});
                        }
                    if (*std::max_element(bound_violation,bound_violation+3) > allowance)
                    {
                        if (repair_working_set && primal_modified)
                        {
                            retry_full_after_repair();
                            continue;
                        }
                        std::ostringstream reason;
                        reason << std::scientific << "HPIPM recovered state-bound residual"
                               << " tightened_qva=[" << bound_violation[0] << ',' << bound_violation[1] << ','
                               << bound_violation[2] << "] physical_knot_qva=[" << physical_violation[0] << ','
                               << physical_violation[1] << ',' << physical_violation[2] << ']';
                        return fail(ErrorCode::kSolverFailed,reason.str(),PredictionQpFailure::kIterationLimit);
                    }
                }
                for (int k = 0; k <= p.N; ++k)
                {
                    for (int row : p.stages[k].all_rows)
                    {
                        auto& stage = p.stages[k];
                        const double value = p.rowValue(k, row, p.seed_states);
                        if (!std::isfinite(value))
                            return fail(ErrorCode::kSolverFailed, "nonfinite HPIPM full affine scan",
                                        PredictionQpFailure::kOutputValidation);
                        if (value >= stage.lower[row] - allowance && value <= stage.upper[row] + allowance) continue;
                        violated = true;
                        selected_violation |= stage.selected_rows[row] != 0;
                        stage.selected_rows[row] = 1;
                    }
                }
                native_diagnostics.constraint_scan_ms +=
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - scan_begin).count();
                if (violated)
                {
                    if (full_rows || selected_violation)
                    {
                        if (repair_working_set && primal_modified)
                        {
                            retry_full_after_repair();
                            continue;
                        }
                        return fail(ErrorCode::kSolverFailed, "HPIPM full affine scan residual",
                                    feasible_capped ? PredictionQpFailure::kIterationLimit
                                                    : PredictionQpFailure::kOutputValidation);
                    }
                    if (!p.config.hpipm_constraint_generation ||
                        refinements >= p.config.hpipm_constraint_max_refinements)
                        installFullRows();
                    else
                    {
                        full_rows = true;
                        for (auto& stage : p.stages)
                        {
                            stage.used_rows.clear();
                            for (int row : stage.all_rows)
                                if (stage.selected_rows[row]) stage.used_rows.push_back(row);
                            full_rows &= stage.used_rows.size() == stage.all_rows.size();
                        }
                        ++refinements;
                        ++native_diagnostics.constraint_refinements;
                    }
                    assembly_begin = std::chrono::steady_clock::now();
                    continue;
                }
            }
            break;
        }
        auto out = p.rollout(reference, start);
        if (projection_only)
            for (int k = 0; k < p.N; ++k)
            {
                max_u = std::max(max_u,p.inputs[k].cwiseAbs().maxCoeff());
                if (k == 0) max_u0 = max_u;
            }
        if (p.cbf.prediction.terminal_rest)
            for (int j = 0; j < p.n; ++j)
                if (std::abs(out.predicted_velocities.back()[j]) > 1e-7 ||
                    std::abs(out.predicted_accelerations.back()[j]) > 1e-7)
                    return fail(ErrorCode::kSolverFailed, "HPIPM terminal rest residual",
                                PredictionQpFailure::kOutputValidation);
        JointPosition q{}, v{}, a{};
        for (int j = 0; j < p.n; ++j)
        {
            q[j] = p.initial[j];
            v[j] = p.initial[p.n + j];
            a[j] = p.initial[2 * p.n + j];
        }
        for (int k = 0; k < p.N; ++k)
        {
            const auto check = safety::checkCubicSegment(p.limits, q, v, a, out.predicted_jerks[k], p.T);
            if (!check.valid)
                return fail(ErrorCode::kSolverFailed, "HPIPM segment " + std::to_string(k + 1) + ": " + check.message(),
                            PredictionQpFailure::kOutputValidation);
            q = out.predicted_knots[k];
            v = out.predicted_velocities[k];
            a = out.predicted_accelerations[k];
            if (p.cbf.enabled)
                for (const auto& row : geometry[k].rows)
                {
                    if (!row.active) continue;
                    double h = row.h;
                    for (int j = 0; j < p.n; ++j) h += row.grad[j] * (q[j] - geometry[k].anchor[j]);
                    if (!std::isfinite(h) || h < p.config.hpipm_geometry_backoff_m - p.cbf.prediction.tolerance_m)
                        return fail(ErrorCode::kSolverFailed, "HPIPM projected hard geometry residual",
                                    PredictionQpFailure::kOutputValidation);
                    out.min_predicted_h = std::min(out.min_predicted_h, h);
                }
        }
        for (size_t sample = p.N; sample < geometry.size(); ++sample)
        {
            const size_t segment = (sample - p.N) / (p.cbf.prediction.segment_samples - 1);
            const double tau =
                p.T * ((sample - p.N) % (p.cbf.prediction.segment_samples - 1) + 1) / p.cbf.prediction.segment_samples;
            for (const auto& row : geometry[sample].rows)
            {
                if (!row.active) continue;
                double h = row.h;
                for (int j = 0; j < p.n; ++j)
                {
                    const double q0 = segment == 0 ? p.initial[j] : out.predicted_knots[segment - 1][j];
                    const double v0 = segment == 0 ? p.initial[p.n + j] : out.predicted_velocities[segment - 1][j];
                    const double a0 =
                        segment == 0 ? p.initial[2 * p.n + j] : out.predicted_accelerations[segment - 1][j];
                    const double q =
                        q0 + v0 * tau + a0 * tau * tau / 2 + out.predicted_jerks[segment][j] * tau * tau * tau / 6;
                    h += row.grad[j] * (q - geometry[sample].anchor[j]);
                }
                if (!std::isfinite(h) || h < p.config.hpipm_geometry_backoff_m - p.cbf.prediction.tolerance_m)
                    return fail(ErrorCode::kSolverFailed, "HPIPM projected sample geometry residual",
                                PredictionQpFailure::kOutputValidation);
                out.min_predicted_h = std::min(out.min_predicted_h, h);
            }
        }
        if (!projection_only)
        {
            if (p.config.hpipm_dual_warm_start && !feasibility_only && !primal_modified) p.saveDuals();
            else p.dual_valid = false;
            p.previous = p.inputs;
            p.last_initial = p.initial;
            p.have_plan = true;
        }
        out.solver_success = true;
        out.solver_converged = !projection_only && status == 0 && !primal_modified;
        out.projected_geometry_correction = projection_only;
        out.active_cbf_rows = reduced_rows && !primal_modified ? native_diagnostics.row_slots : installed_rows;
        out.solver_status = projection_only ? -2 : status;
        out.solver_iterations = total_iters;
        out.solver_primal_residual = std::max(eq, ineq) * p.state_scale.maxCoeff();
        out.max_w_tilde = max_u;
        out.max_w0_tilde = max_u0;
        out.n_w_outside = outside;
        out.solve_time_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        return Result<MpcOutput>::success(std::move(out));
    }
}  // namespace microi_mpc::mpc
