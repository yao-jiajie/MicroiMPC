/* microi_mpc - CBF row configuration */
#pragma once
#include <algorithm>
#include <cmath>

namespace microi_mpc::cbf
{
    /// Selection within a row family's candidate knots. First is always k=1.
    enum class KnotSelection
    {
        kNone,
        kFirst,
        kAll,
        kAfterFirst
    };

    [[nodiscard]] constexpr bool selectsKnot(KnotSelection selection, int knot) noexcept
    {
        return selection == KnotSelection::kAll || (selection == KnotSelection::kFirst && knot == 1) ||
               (selection == KnotSelection::kAfterFirst && knot > 1);
    }

    [[nodiscard]] constexpr bool validSelection(KnotSelection selection) noexcept
    {
        return selection == KnotSelection::kNone || selection == KnotSelection::kFirst ||
               selection == KnotSelection::kAfterFirst || selection == KnotSelection::kAll;
    }

    struct RowSlackConfig
    {
        double weight_quadratic = 1.0e6;
        double weight_linear = 1.0e3;
    };

    struct RowMarginConfig
    {
        /// Knots that use the frozen initial-state braking distance. No delay term.
        /// Safety and Decay independently select the same shared brake-aware anchor.
        KnotSelection brake_margin_knots = KnotSelection::kAll;
    };

    struct SafetyMarginConfig : RowMarginConfig
    {
        SafetyMarginConfig() { brake_margin_knots = KnotSelection::kAfterFirst; }
        double epsilon_m = 0.0;
        double growth_per_step_m = 0.0005;
    };

    struct SafetyRowsConfig
    {
        /// All uses the constrained_steps / constrained_step_stride candidate set.
        KnotSelection knots = KnotSelection::kAll;
        KnotSelection hard_knots = KnotSelection::kFirst;
        /// Experimental frozen-normal acceleration-based stopping envelope.
        /// Uses a chord upper bound over the reachable velocity interval, not a jerk-safe certificate.
        KnotSelection stoppable_knots = KnotSelection::kNone;
        SafetyMarginConfig margin;
    };

    struct DecayRowsConfig
    {
        /// All constrains every adjacent prediction pair k-1 -> k, k=1,...,N.
        KnotSelection knots = KnotSelection::kFirst;
        KnotSelection hard_knots = KnotSelection::kNone;
        double gamma = 0.05;
        RowMarginConfig margin;
    };

    /// Bounded sequential QP with hard geometric clearance at every knot.
    /// This is a separate policy from the legacy Safety/Decay row families.
    struct PredictionGeometryConfig
    {
        bool enabled = false;
        int max_iterations = 3;
        double trust_region_rad = 0.1;
        double minimum_trust_region_rad = 1e-4;
        double step_tolerance_rad = 1e-4;
        /// Physical tolerance for the geometric hard constraints [m].
        double tolerance_m = 1e-5;
        /// Optional decrease of the environment air gap at the horizon end [m].
        /// The entire first control interval keeps the configured air gap;
        /// later times interpolate linearly. Self clearance is unchanged.
        /// Zero preserves the constant-clearance policy. This is a physical
        /// threshold change, not slack or an enlarged numerical tolerance.
        double environment_clearance_reduction_m = 0.0;
        /// Number of leading control intervals retaining the full air gap.
        int environment_clearance_full_steps = 1;
        [[nodiscard]] double environmentClearanceReductionAt(double time_s, double period_s, int horizon) const noexcept
        {
            const double full_until = environment_clearance_full_steps * period_s;
            if (horizon <= environment_clearance_full_steps || time_s <= full_until ||
                environment_clearance_reduction_m == 0) return 0;
            const double fraction = std::clamp((time_s - full_until) /
                                               ((horizon - environment_clearance_full_steps) * period_s), 0.0, 1.0);
            return environment_clearance_reduction_m * fraction;
        }
        /// 0 disables the internal deadline (offline use). Includes the
        /// cycle's reference generation, geometry, QPs and validation.
        double wall_budget_s = 0.0;
        /// Divide every predicted cubic into this many geometry intervals.
        /// Discrete probes do not prove continuous-time collision freedom.
        int segment_samples = 4;
        /// Opt-in RTI-style termination after the first merit-approved,
        /// geometry-valid candidate. Does not imply nonlinear convergence.
        bool early_accept = false;
        /// Opt-in native HPIPM dimension compaction after affine redundancy
        /// checks. Retains every nonredundant row and preallocates maximum memory.
        bool compact_qp = false;
        /// One cold hard-QP restoration after a classified recoverable failure.
        /// No slack is introduced; every restored candidate is fully validated.
        bool feasibility_recovery = false;
        double restoration_trust_region_rad = 0.3;
        /// Opt-in bounded half-step trials of the first QP direction, from
        /// the fully queried initial seed. Each trial retains all affine rows,
        /// analytic bounds and complete nonlinear candidate checks.
        int backtracking_steps = 0;
        /// Opt-in bounded jerk projection after relinearizing a rejected
        /// candidate, before another full QP. Requires max_iterations >= 2.
        /// Every original hard row and full nonlinear acceptance remains.
        int correction_projection_iterations = 0;
        /// Opt-in nonlinear restoration after ordinary SCP has exhausted its
        /// attempts without a geometry-valid candidate. Uses the projection
        /// budget above; subsequent cycles for this target may project a
        /// rejected proposal before another QP. Zero retains the legacy path.
        int nonlinear_restoration_steps = 0;
        /// Optional bounded merit increase for a fully checked projected
        /// candidate that halves the initial raw geometric violation. This
        /// changes performance acceptance only, never physical hard limits or
        /// clearance tolerance. Range [0, 0.1]; zero keeps strict descent.
        double restoration_cost_increase_fraction = 0.0;
        /// Opt-in absolute tracking-cost allowance, only for a geometry/box
        /// feasible candidate with step <= step_tolerance_rad. Zero preserves
        /// the existing merit rule; does not alter any physical tolerance.
        double near_stationary_cost_tolerance = 0.0;
        /// Experimental one-QP policy: if optimization fails or its proposal
        /// is rejected, reuse this cycle's initial prediction only after full
        /// nonlinear geometry, inset bounds, analytic segment and affine checks.
        /// Requires max_iterations=1. This is suboptimal plan reuse, not a
        /// stopping trajectory, terminal invariant set or feasibility proof.
        bool reuse_feasible_seed = false;
        /// Experimental terminal v_N=a_N=0 equalities for static prediction.
        /// The physical horizon and every interior clearance row stay intact.
        /// This adds hard terminal conditions; it is not an invariant-set proof.
        bool terminal_rest = false;
        /// Permit iteration-limited native QP controls only after repropagation
        /// passes every original state/trust bound and affine row at the
        /// ordinary primal threshold, plus all existing physical/output checks.
        /// Native slack residuals and nonconvergence remain explicit. Default off.
        bool accept_primal_feasible_qp = false;
        /// Opt-in one-shot affine repair of the last K seed segments using a
        /// preallocated short native QP. The prefix remains unchanged and the
        /// complete composed prediction must pass fresh nonlinear geometry.
        /// Requires reuse_feasible_seed; zero disables this experiment.
        int seed_tail_steps = 0;
    };

    struct CbfConfig
    {
        bool enabled = false;

        PredictionGeometryConfig prediction;

        SafetyRowsConfig safety;
        DecayRowsConfig decay;
        /// One slack per contact, shared by all of its soft Safety/Decay rows.
        RowSlackConfig slack;

        /// Last safety candidate knot; 0 uses the entire horizon.
        int constrained_steps = 0;
        int constrained_step_stride = 4;
        int scp_iterations = 1;
        int scp_stride = 1;
        double soft_min_temperature_m = 0.0;
        int max_rows = 12;
        bool enable_external_motion = true;
        double barrier_length_scale_m = 0.01;
    };

    [[nodiscard]] inline bool validRows(const CbfConfig& c)
    {
        const auto subset = [](KnotSelection child, KnotSelection parent)
        { return child == KnotSelection::kNone || parent == KnotSelection::kAll || child == parent; };
        const auto costValid = [](const RowSlackConfig& cost)
        {
            return std::isfinite(cost.weight_quadratic) && cost.weight_quadratic > 0.0 &&
                   std::isfinite(cost.weight_linear) && cost.weight_linear >= 0.0;
        };
        return costValid(c.slack) && std::isfinite(c.decay.gamma) && c.decay.gamma > 0.0 && c.decay.gamma <= 1.0 &&
               std::isfinite(c.safety.margin.epsilon_m) && std::isfinite(c.safety.margin.growth_per_step_m) &&
               c.safety.margin.growth_per_step_m >= 0.0 && validSelection(c.safety.knots) &&
               validSelection(c.safety.hard_knots) && validSelection(c.safety.stoppable_knots) &&
               validSelection(c.decay.knots) && validSelection(c.decay.hard_knots) &&
               validSelection(c.safety.margin.brake_margin_knots) &&
               validSelection(c.decay.margin.brake_margin_knots) && subset(c.safety.hard_knots, c.safety.knots) &&
               subset(c.safety.stoppable_knots, c.safety.knots) && subset(c.decay.hard_knots, c.decay.knots);
    }
}  // namespace microi_mpc::cbf
