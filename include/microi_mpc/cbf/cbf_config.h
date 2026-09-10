/*
 * microi_mpc - Tracking-layer CBF tuning
 */

#pragma once

namespace microi_mpc::cbf
{

    /// Shapes the CBF rows the tracking MPC enforces.
    ///
    /// The safe distance itself is NOT here: CollisionQuery already reports
    /// h = signed_distance minus the pair air gap, so keeping a second copy
    /// would double-count it. Environment uses CollisionQuery::Config::
    /// safe_distance_m; self-collision always deducts 1 mm.
    struct CbfConfig
    {
        /// Off by default: a default-constructed PositionMpc must solve the
        /// plain Regulate QP, with no slack variable and no reserved row.
        bool enabled = false;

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

        /// Prediction steps that get a safety row, counted from k = 1.
        /// 0 means the whole horizon.
        int constrained_steps = 0;

        /// Enforce a safety row every `constrained_step_stride` steps instead of
        /// every step; the last constrained step is always included. Step k needs
        /// 6k coefficients, so the nonzero count grows quadratically in the
        /// horizon and this is the main cost lever.
        ///
        /// Stride 2 remains the default. The 16 ms x 16 sweep found no
        /// smoothness gain at stride 1 or 4; 1 increased solve time and 4 only
        /// saved time. Do not go coarser than 4 without re-checking: on
        /// the synthetic wall in tools/probe_cbf_wall.cpp, a stride that
        /// left only the first and last step let the command through by
        /// 24 mm.
        int constrained_step_stride = 2;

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
        /// change after PositionMpc is constructed. Extra geometry rows beyond
        /// this are dropped by the builder, closest-first.
        int max_rows = 12;

        /// Skip the brake margin. Only useful to isolate its effect in tests.
        bool enable_brake_margin = true;

        /// Length the CBF rows are measured in, when MpcConfig::
        /// nondimensionalize is on. The rows carry physical units, so without
        /// this the solver tolerance is a physical allowance: at eps_abs = 1e-3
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
