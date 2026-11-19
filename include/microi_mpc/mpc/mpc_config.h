/*
 * microi_mpc - MPC configuration
 */

#pragma once

#include <cstddef>

#include "microi_mpc/constants.h"
#include "microi_mpc/types.h"

namespace microi_mpc::mpc
{

    /// What the reference window means to the QP.
    enum class ReferenceMode
    {
        /// Rest setpoint (SGR, 0.2.0): the window is a static target and the
        /// terminal cost drives (v_N, a_N) to zero.
        kRegulate = 0,
        /// Predictive Safety Filter (PSF): the window is a timed state
        /// sequence with q / v / a / j feedforward. The terminal cost tracks
        /// the nominal state instead of forcing rest. When the reference
        /// buffer holds no state sequence the QP falls back to the Regulate
        /// interpretation; the runtime guarantees this does not happen while
        /// PSF is the configured mode.
        kPSF = 1
    };

    /// Which solver solves the window QP. All four are compiled in.
    /// PIQP is the product default (proximal IPM, native range rows, no cone
    /// doubling); Clarabel is the high-accuracy one-shot IPM; OSQP remains
    /// for warm-started comparison runs -- see docs/qp_solver_backends.md.
    enum class QpBackend
    {
        kOsqp = 0,
        kClarabel,
        /// Proximal IPM with native range rows (no cone row doubling).
        kPiqp,
        /// Native x=[q,v,a], u=jerk OCP-QP, with hard geometric rows.
        kHpipm
    };

    /// Configuration for position-level MPC.
    struct MpcConfig
    {
        /// Prediction horizon in control steps.
        int horizon = constants::kDefaultMpcHorizon;

        /// Control period in seconds.
        double dt = constants::kAgilebotSegmentPeriodSeconds;

        /// QP solver backend. PIQP is the default; Clarabel is the
        /// high-accuracy IPM alternative, OSQP the warm-started ADMM one.
        QpBackend qp_backend = QpBackend::kPiqp;

        /// Native HPIPM Riccati selection: -1 selects from the assembled stage
        /// Hessians, 0 forces classical, 1 requests square-root (requires PD).
        int hpipm_riccati_algorithm = -1;

        /// Move a fraction [0,1) of each next-knot acceleration cost to its
        /// preceding stage via exact dynamics. The objective on feasible
        /// trajectories is unchanged; positive tracking weights can then
        /// support square-root Riccati without adding a jerk penalty.
        /// Experimental; zero preserves the original stage costs.
        double hpipm_acceleration_cost_shift = 0;

        /// Native partial-condensing horizon; 0 or horizon keeps the full chain.
        /// Condensing preserves every original bound and geometric inequality.
        int hpipm_condensed_horizon = 0;

        /// Initial complementarity product; zero keeps the backend default.
        /// Changes initialization only, never the residual stopping tolerances.
        double hpipm_mu0 = 0;
        /// -1 keeps the existing mode; 0 couples and 1 separates primal/dual
        /// step lengths. Experimental, with all acceptance checks retained.
        int hpipm_split_step = -1;
        /// Optional checkpoint before the native IPM iteration cap. A complete
        /// analytic/all-affine feasible, cost-nonincreasing jerk proposal can stop here; otherwise
        /// native level-3 continuation consumes the remaining original cap.
        /// Requires modern HPIPM, prediction recovery and no partial condensing.
        /// All tolerances, objective and executable gates stay unchanged.
        /// Cold restoration keeps its original solve. Zero disables.
        int hpipm_primal_check_after = 0;
        /// Repeat checkpoints after this many additional native iterations.
        /// Zero keeps the original single-checkpoint continuation. The total
        /// native iteration cap per QP is unchanged; requires a checkpoint.
        int hpipm_primal_check_interval = 0;
        /// Opt-in SPEED factorization/refinement preset instead of BALANCE
        /// for collision QPs. Explicit iteration/residual/Riccati settings
        /// still apply; all physical and nonlinear output gates remain.
        bool hpipm_speed_mode = false;
        /// Experimental hot initialization for a second QP in the same
        /// prediction cycle, including small affine primal violations.
        /// Requires modern HPIPM and identity-matched dual warm starts.
        /// Cross-cycle solves keep standard initialization. Default off.
        bool hpipm_scp_hot_start = false;
        /// Maximum normalized seed violation eligible for same-cycle level 3
        /// initialization. Initialization only; hard acceptance is unchanged.
        double hpipm_scp_hot_start_max_violation = 1e-3;
        /// Opt-in bounded half-space projections of iteration-limited jerk
        /// proposals and converged reduced-QP proposals missing original rows.
        /// Working-set repair uses the objective Hessian metric when available.
        /// Requires primal-feasible recovery; every original hard row and
        /// physical/nonlinear gate remains mandatory. Zero disables.
        int hpipm_primal_polish_iterations = 0;
        /// Opt-in contiguous-column evaluation during bounded primal repair.
        /// Complete scalar affine/physical scans still decide acceptance.
        bool hpipm_column_repair_scan = false;
        /// Use the original objective Hessian metric also for ordinary capped
        /// tracking QPs. Cold restoration and geometry projection retain
        /// their own metrics; singular/blocked directions fall back. Default
        /// off; requires bounded primal repair and complete hard-row checks.
        bool hpipm_capped_hessian_repair = false;
        /// Reuse fixed three-state Riccati curvature for the unconstrained
        /// row hint and H^-1 repair directions. Dense factors remain available
        /// as a numerical fallback; every hard-row/physical gate is unchanged.
        bool hpipm_riccati_metric = false;
        /// Bounded repair of an infeasible current QP warm seed before native
        /// initialization. A repaired seed is used only after complete target
        /// row and analytic checks; it also supplies the checkpoint objective
        /// bound. Requires a checkpoint and bounded primal recovery. Zero off.
        int hpipm_seed_repair_iterations = 0;
        /// Additional affine clearance inset in meters (0..1 mm). Experimental:
        /// may reduce nonlinear relinearizations, but can make the QP infeasible.
        /// Original geometry values, physical clearances and complete nonlinear
        /// acceptance remain unchanged. Zero preserves the original QP rows.
        double hpipm_geometry_backoff_m = 0;
        /// Fraction of the existing q/v/a inset available as numerical
        /// acceptance tolerance (0..1, default 0). Physical limits, jerk,
        /// trust regions and geometry gates remain unchanged. Requires
        /// explicit capped-primal recovery; QP target bounds stay tightened.
        double hpipm_inset_tolerance_fraction = 0;

        /// Experimental identity-matched inequality multiplier initialization.
        /// Contact order alone never identifies a multiplier. Default off.
        bool hpipm_dual_warm_start = false;

        /// Opt-in level 3 initialization (requires HPIPM lam0_min/t0_min API).
        /// Requires identity-matched dual reuse; unsupported builds reject it.
        bool hpipm_hot_start = false;

        /// Positive diagonal state-coordinate change x = S*x_hat. Physical
        /// rows, objective and acceptance tolerances retain their meanings.
        bool hpipm_state_scaling = false;

        /// Remove affine geometry rows proved redundant over an outward
        /// dynamics-reachable interval intersected with the state/trust boxes.
        bool hpipm_reachable_screening = false;

        /// Start with near-active affine rows, scan every original row after
        /// each solve and add violations. Requires compact prediction QPs.
        /// Restoration always uses the full hard problem. Default off.
        bool hpipm_constraint_generation = false;
        /// Also retain rows threatened at the existing reference knot position.
        /// Interior rows use their segment's reference endpoint as a hint only.
        /// Requires constraint generation; all original rows remain checked.
        bool hpipm_reference_row_hint = false;
        /// Add rows threatened by the input-clipped unconstrained quadratic
        /// minimizer. Selection hint only; all physical rows remain checked.
        bool hpipm_lqr_row_hint = false;
        double hpipm_constraint_margin_m = 0.005;
        /// Number of violation-addition passes before the final full solve.
        int hpipm_constraint_max_refinements = 1;

        /// Screen affine rows over an optimality ellipsoid only when the
        /// current seed is feasible. All original rows are still checked.
        /// Requires compact prediction QPs. Default off.
        bool hpipm_optimality_screening = false;

        /// Weight on joint position tracking error.
        double weight_tracking = 100.0;

        /// Weight on command velocity regularization.
        double weight_velocity = 0.0;

        /// Weight on acceleration regularization.
        ///
        /// The 16 ms x 16 sweep found no repeatable benefit from adding velocity
        /// or acceleration regularization in [0, 2]; jerk regularization is the
        /// effective smoothness term, so both derivative-state weights default
        /// to zero.
        double weight_acceleration = 0.0;

        /// Weight on jerk regularization.
        ///
        /// Jerk is the tightest box by far -- j * dt^3 is 3.84 urad per step at
        /// 4 ms, against 8 mrad for velocity -- and without a cost term the
        /// optimum simply rides it: on the C12A cell the command's jerk sits at
        /// 100% of the limit even while tracking a reference MIR planned at 0.12
        /// speed, whose own jerk is 0.17% of it. A solution pinned to a boundary
        /// changes active set under the smallest perturbation, which is the other
        /// half of why the closed loop used to depend on where ADMM stopped.
        ///
        /// Scaled like weight_acceleration: that term penalizes a * dt, this one
        /// penalizes j * dt. Since jerk is now the QP decision variable, this
        /// term is assembled directly on its diagonal; raise it when the
        /// window solution rides the jerk box and changes sign visibly.
        ///
        /// On the 16 ms x 16 cabinet configuration, raising this from 0.5 to 1.0 cut
        /// large cross-window jerk jumps from 6 to 2 and sign flips from 9 to 1
        /// while keeping slack below 0.5 mm. 2.0 was slightly smoother but made
        /// the run about 60% longer. Box-riding behaviour needs an explicit 0.
        double weight_jerk = 1.0;

        /// Terminal ||v_N||^2.
        double weight_terminal_velocity = 10.0;

        /// Terminal ||a_N||^2, scaled like weight_acceleration (penalizes a·dt).
        double weight_terminal_acceleration = 1.0;

        /// Terminal tracking weight multiplier.
        double terminal_weight_factor = 5.0;

        /// Reference semantics. Defaults to Regulate so existing callers keep
        /// the rest-setpoint behavior unchanged.
        ReferenceMode reference_mode = ReferenceMode::kRegulate;

        /// Track-mode deviation weights, scaled like their Regulate
        /// counterparts so they live in the same units as weight_tracking:
        ///   (v_k - v_ref,k) * T, (a_k - a_ref,k) * T^2, (j_k - j_ref,k) * T^3.
        /// Position deviation always uses weight_tracking (with the terminal
        /// factor at k = N). The Regulate weight_velocity /
        /// weight_acceleration / weight_jerk fields are ignored in Track, and
        /// the terminal (v_N, a_N) -> 0 penalties are not applied: the
        /// nominal carries its own terminal state.
        double weight_track_velocity = 5.0;
        double weight_track_acceleration = 1.0;
        double weight_track_jerk = 0.1;

        /// ADMM iteration cap, reported through MpcOutput::solver_converged when
        /// hit. The selected 16 ms configuration measured ~3.3 ms mean and ~6.5 ms peak.
        ///
        /// The cap is only safe because `solver_scaling` is off. On the synthetic
        /// wall the cap looked free, but on the C12A scene with equilibration on
        /// it was not: the same motion that keeps 15.4 mm of clearance at 16000
        /// iterations penetrated 51.2 mm at 200, because an iterate stopped short
        /// of convergence does not respect the CBF rows. Raising the cap is not
        /// the fix -- 16000 iterations cost 173 ms -- conditioning is. Treat a
        /// rising unconverged count as a conditioning regression, not as a reason
        /// to spend more iterations.
        int max_solver_iterations = 200;

        /// Enable OSQP's solution polishing. The cabinet default leaves it off:
        /// the 16 ms sweep showed no smoothness benefit and avoids an extra
        /// factorization on the playback path.
        bool polish = false;

        /// Solver termination tolerances.
        ///
        /// `solver_eps_abs` is the active tolerance for the default Clarabel
        /// backend (mapped to tol_gap_abs / tol_gap_rel / tol_feas) and OSQP's
        /// absolute tolerance when OSQP is selected. The eps sweep in
        /// tools/benchmark_solver_eps.py found 1e-6 costs ~0.5 ms over 1e-4 on
        /// Clarabel and tightens the returned kinematic rows; 1e-8 changed
        /// nothing measurable.
        ///
        /// `solver_eps_rel` is OSQP-only (Clarabel has no relative term), so a
        /// selected OSQP keeps its practical stopping point near 1e-4. Both
        /// values enter the QP kinematic inset through max(eps_abs, eps_rel),
        /// so the acceptance allowance on the default Clarabel path stays at
        /// the 1e-4 scale.
        ///
        /// The tolerances must stay well inside the tightest constraint box,
        /// which is jerk: the box on one window is
        /// jerk * dt^3, while a tolerance of eps in the nondimensionalized
        /// variables is eps * v_max * dt of command. So the box shrinks as
        /// dt^3 and the allowance only as dt, and their ratio moves fast:
        ///
        ///   dt      jerk box    eps = 1e-3    ratio
        ///   8 ms    30.7 urad    16.0 urad     0.52
        ///   4 ms     3.8 urad     8.0 urad     2.08
        ///   1 ms     0.06 urad    2.0 urad    33.3
        ///
        /// At 4 ms OSQP's own default therefore lets the returned command miss
        /// its jerk row by more than the whole allowance. The estimator then
        /// reports an acceleration outside a_max, and at that point the velocity
        /// and jerk boxes are disjoint intervals -- being at v_max with a > 0 is
        /// not jerk-recoverable -- so SafetyLimiter has to give one of them up
        /// and the error feeds back through this QP's own first-window bounds,
        /// which carry v0 from the history. That runaway is what
        /// made the C12A closed loop depend on where ADMM stopped: at 1e-3 the
        /// clearance over iteration caps 200 / 400 / 1000 was
        /// +9.9 / -19.0 / -150.5 mm; at 1e-6 it is +10.1 / +10.2 / +10.5 mm and
        /// the goal error is 7.6 mrad in all three. Cost at the default cap:
        /// mean solve 0.77 -> 1.26 ms, peak unchanged at 2.3 ms.
        ///
        /// 1e-6 is 3% of the jerk box at 4 ms and still inside it at 1 ms. If dt
        /// or the jerk limits change, re-check the ratio above before trusting
        /// any clearance measurement.
        ///
        /// The 16 ms x 16 ADMM sweep used eps_abs = eps_rel = 1e-4: with
        /// weight_jerk=1 and linear slack weight 1e3 it reduced capped windows
        /// to 4.1% while preserving the wire boxes and 0.425 mm peak slack.
        /// That value lives on as `solver_eps_rel` for OSQP; do not raise the
        /// default abs tolerance back to 1e-4 for Clarabel.
        double solver_eps_abs = 1e-6;
        double solver_eps_rel = 1e-4;

        /// Clarabel wall-clock limit per solve [s]. 0 disables it (Clarabel's
        /// own default is infinite). A timed-out solve returns failure, never a
        /// capped candidate, so the cabinet path should set this to a fraction
        /// of RealtimeLoopConfig::segment_wall_budget_s once the per-window
        /// Clarabel cost is measured (6d: ~7 ms per arm QP, 12d: ~16 ms).
        double clarabel_time_limit_s = 0.0;

        /// Passed to mpc::SolverOptions. For OSQP, keep warm start enabled:
        /// cold starts produced fewer jerk jumps on the park-to-load case,
        /// but degraded the deep-reach case under the iteration limit
        /// (goal error 10.8 → 635 mrad, clearance +13.0 → +2.1 mm).
        /// Every returned candidate still requires independent acceptance.
        bool solver_warm_start = true;
        int solver_scaling = 0;
        double solver_rho = 0.1;
        bool solver_adaptive_rho = true;
    };

    /// Experimental tangent cost on the SGR QP: keep the original rest-reachable
    /// setpoint as the tracking target, and add a bounded convex secondary term
    /// that prefers a small tangent displacement inside the active barrier rows'
    /// common nullspace:
    ///
    ///   J = J_SGR + (beta/2) sum_k || P_G (q_k - q_0) - d_perp,k ||^2
    ///
    /// where G stacks the enforced CBF gradients, P_G = I - G' (G G')^+ G and
    /// d_perp,k = k * d_perp is a bounded local tangent step whose direction
    /// comes from (preferred_position - q0) projected through P_G. The SGR
    /// target is never rewritten: arrival, the barrier rows and the slack
    /// threshold stay untouched, and the preference is a PSD quadratic, so
    /// the QP stays convex.
    ///
    /// Experimental and off by default; see docs/sgr_nullspace_escape.md.
    /// Enabling it couples joints in the Hessian (dense 6x6 blocks), which the
    /// solver must factorize on top of the plain problem -- re-measure the
    /// 16 ms budget before use.
    struct NullspaceCostConfig
    {
        bool enabled = false;
        /// beta in the term above. Scales the whole tangent preference against
        /// the tracking cost (weight_tracking = 100 is the reference scale).
        double gain = 0.0;
        /// Per-window bound on the tangent target ||d_perp|| [rad]. The
        /// preference is clipped to this radius. Increasing gain strengthens
        /// its cost weight without increasing the tangent target bound.
        double tangent_step_rad = 0.0;
        /// Direction source for the tangent preference. Must stay inside the
        /// position box; only its P_G-projected direction is used.
        JointPosition preferred_position_rad{};
        /// The term fades out linearly as the setpoint approaches the goal
        /// (max |q_s - q0| falls below this band [rad]): near arrival the
        /// preference must yield to the tracking target.
        double yield_band_rad = 0.05;
    };

}  // namespace microi_mpc::mpc
