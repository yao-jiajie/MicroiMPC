/*
 * microi_mpc - Tracking-layer CBF tuning
 */

#pragma once

namespace microi_mpc::cbf
{

    /// Safety constraint enforcement policy across the MPC prediction horizon.
    enum class CbfSafetyPolicy
    {
        /// Soft CBF across all prediction knots (slacks xi_b >= 0 with quadratic+linear penalties).
        /// Standard smoothed avoidance.
        kSoftRelaxed = 0,

        /// Step-1 Exact Safety: the linearized safety row at knot k=1 has no
        /// slack and uses geometric clearance without the brake margin; later
        /// safety and decay rows stay soft and retain the brake margin when
        /// enabled. This is not a continuous-time
        /// geometry or recursive-feasibility guarantee.
        kStep1ExactHard = 1,

        /// Enforce strictly hard CBF across all prediction knots (slack xi == 0 everywhere).
        /// Note: Can trigger primal infeasibility on non-convex or fast-approach scenarios.
        kFullHorizonHard = 2,
    };

    /// Shapes the CBF rows the tracking MPC enforces.
    ///
    /// The safe distance itself is NOT here: CollisionQuery already reports
    /// h = signed_distance minus the pair air gap, so keeping a second copy
    /// would double-count it. Environment uses CollisionQuery::Config::
    /// safe_distance_m; self-collision always deducts 1 mm.
    struct CbfConfig
    {
        /// Off by default: MPCSolver must solve the
        /// plain Regulate QP, with no slack variable and no reserved row.
        bool enabled = false;

        /// Safety enforcement policy: soft across horizon, exact hard on step 1, or global hard.
        CbfSafetyPolicy safety_policy = CbfSafetyPolicy::kSoftRelaxed;

        /// Enforce the predicted-knot clearance inequalities. Disabling parks
        /// their bounds without changing the reserved QP sparsity.
        bool enable_safety_rows = true;

        /// Enforce the first-window discrete decay inequality independently
        /// of the predicted safety rows. Both switches default to on.
        bool enable_decay_rows = true;

        /// Experimental: enforce decay between every adjacent prediction knot
        /// using the window-start (h, grad) anchor, independent of safety SCP.
        bool decay_full_horizon = false;

        /// Discrete decay rate: h(q_{k+1}) >= (1 - gamma) h(q_k). Roughly
        /// gamma ~ beta * dt for a continuous-time rate beta, so 0.05 at 8 ms is
        /// a 160 ms time constant. Only the k = 0 row is enforced.
        double decay_gamma = 0.05;

        /// Extra clearance the predicted-safety rows ask for at k = 1 [m].
        double margin_epsilon_m = 0.0;

        /// Growth of that margin per prediction step [m], a cheap stand-in for a
        /// Lipschitz bound on how fast grad h stops being valid away from q0.
        double margin_growth_per_step_m = 0.0005;

        /// End-to-end delay charged against the approach speed in the brake
        /// margin [s]. Default 0: do not invent a delay before it is measured.
        /// After a feedback run, write RealtimeLoopResult::servo_delay_s here.
        double brake_delay_s = 0.0;

        /// Quadratic / linear slack penalties. The quadratic term must dominate
        /// the tracking weight by orders of magnitude so slack is a last resort;
        /// the linear term is what makes slack exactly 0 when feasible.
        double slack_weight_quadratic = 1.0e6;
        /// On the 16 ms x 16 recipe, 1e3 reduced capped solves from about 51%
        /// to 4.1% while peak slack stayed below the 1 mm hold threshold.
        double slack_weight_linear = 1.0e3;

        /// Compatibility helper: true if safety_policy is kFullHorizonHard.
        [[nodiscard]] bool isFullHorizonHard() const noexcept
        {
            return safety_policy == CbfSafetyPolicy::kFullHorizonHard;
        }

        /// Compatibility helper: true if knot 1 has exact hard enforcement.
        [[nodiscard]] bool isStep1ExactHard() const noexcept
        {
            return safety_policy == CbfSafetyPolicy::kStep1ExactHard;
        }

        /// Prediction steps that get a safety row, counted from k = 1.
        /// 0 means the whole horizon.
        int constrained_steps = 0;

        /// Enforce a safety row every `constrained_step_stride` steps instead of
        /// every step; the last constrained step is always included. Step k needs
        /// 6k coefficients, so the nonzero count grows quadratically in the
        /// horizon and this is the main cost lever.
        ///
        /// Stride 4 is the default: the 16 ms x 16 sweep found no smoothness
        /// gain at stride 1 or 2, and 4 cuts solve time. Do not go coarser
        /// without re-checking: on the synthetic wall in
        /// tools/probe_cbf_wall.cpp, a stride that left only the first and
        /// last step let the command through by 24 mm.
        int constrained_step_stride = 4;

        /// SCP re-linearization passes per window. 1 (default) keeps the
        /// 0.3.0 behavior: one MORA query at the window start, one (h, grad)
        /// used for every constrained knot. >1 re-queries geometry at the
        /// predicted constrained knots after a solve, re-anchors those rows
        /// (CbfRow::step_*) and solves again, up to this many passes. An
        /// accuracy/cost experiment, not an on-by-default knob.
        int scp_iterations = 1;

        /// Re-anchor every `scp_stride`-th constrained step (counted over
        /// MPCSolver::constrainedSteps(), like constrained_step_stride
        /// counts knots). The last constrained step is always re-anchored.
        /// 1 re-anchors every constrained knot; 5 on a 5-knot horizon
        /// re-anchors only the first and last. Skipped steps keep the q0
        /// anchor, so the query count scales with 1/scp_stride.
        int scp_stride = 1;

        /// Soft-min row aggregation [m]. >0 replaces the per-link rows
        /// with one log-sum-exp row per link:
        /// h = -eps ln sum exp(-h_i/eps), grad = sum w_i grad_i with
        /// w_i ~ exp(-h_i/eps). h <= min_i h_i, so the barrier sees a
        /// slightly smaller clearance (conservative by up to
        /// eps * ln K) while the weights move continuously as the
        /// closest pair changes -- the QP no longer switches active
        /// rows. 0 keeps the raw rows (soft-min disabled). The
        /// opposing-rows stall signal is computed on the raw rows
        /// before aggregation.
        double soft_min_temperature_m = 0.0;

        /// Rows reserved in the QP. Fixes the sparsity structure, so it cannot
        /// change after MPCSolver is constructed. Extra geometry rows beyond
        /// this are dropped by the builder, closest-first.
        int max_rows = 12;

        /// Skip the brake margin. Only useful to isolate its effect in tests.
        bool enable_brake_margin = true;

        /// Include non-decision-variable motion in the relative clearance
        /// derivative, braking margin, safety rows, decay rows and diagnostics.
        /// Unified multi-arm rows keep both arms in grad^T*v and are unaffected.
        bool enable_external_motion = true;

        /// Length the CBF rows are measured in. The rows carry physical units,
        /// so without this the solver tolerance is a physical allowance: at
        /// eps_abs = 1e-3
        /// on rows written in metres, OSQP may stop with the barrier crossed by
        /// a millimetre, which is a fifth of a typical d_safe. Dividing the row
        /// through by 10 mm turns that into 10 um and puts the row's bounds in
        /// the same O(1) range as the kinematic rows.
        ///
        /// It also happens to be where the solver does least work: sweeping it
        /// on the C12A scene, the solves that spent the whole 200-iteration
        /// budget went 439 / 1062 at 1 m down to 59 / 1062 at 10 mm, and back
        /// up to 480 at 1 mm. The two criteria -- tolerance meaning something
        /// safe, and the QP being easy -- land on the same value.
        double barrier_length_scale_m = 0.01;
    };

}  // namespace microi_mpc::cbf
