/* microi_mpc - CBF row configuration */
#pragma once
#include <cmath>

namespace microi_mpc::cbf
{
    enum class CbfSafetyPolicy
    {
        kSoftRelaxed,
        kStep1ExactHard,
        kFullHorizonHard
    };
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
        RowSlackConfig slack;
    };

    struct DecayRowsConfig
    {
        /// All constrains every adjacent prediction pair k-1 -> k, k=1,...,N.
        KnotSelection knots = KnotSelection::kFirst;
        KnotSelection hard_knots = KnotSelection::kNone;
        double gamma = 0.05;
        RowMarginConfig margin;
        RowSlackConfig slack;
    };

    struct CbfConfig
    {
        bool enabled = false;
        /// Legacy migration inputs; new callers configure safety/decay below.
        /// Avoid mixing legacy overrides with the nested configuration.
        CbfSafetyPolicy safety_policy = CbfSafetyPolicy::kSoftRelaxed;
        bool enable_safety_rows = true;
        bool enable_decay_rows = true;
        bool decay_full_horizon = false;
        double decay_gamma = 0.05;
        double margin_epsilon_m = 0.0;
        double margin_growth_per_step_m = 0.0005;
        double slack_weight_quadratic = 1.0e6;
        double slack_weight_linear = 1.0e3;
        bool enable_brake_margin = true;  // compatibility with the pre-refactor API
        bool enable_stoppable_rows = false;
        SafetyRowsConfig safety;
        DecayRowsConfig decay;
        /// Last safety candidate knot; 0 uses the entire horizon.
        int constrained_steps = 0;
        int constrained_step_stride = 4;
        int scp_iterations = 1;
        int scp_stride = 1;
        double soft_min_temperature_m = 0.0;
        int max_rows = 12;
        bool enable_external_motion = true;
        double barrier_length_scale_m = 0.01;

        [[nodiscard]] bool isFullHorizonHard() const noexcept
        {
            return safety_policy == CbfSafetyPolicy::kFullHorizonHard;
        }
        [[nodiscard]] bool isStep1ExactHard() const noexcept
        {
            return safety_policy == CbfSafetyPolicy::kStep1ExactHard;
        }
    };

    /// Transitional adapter for existing callers. New code uses the nested row configs.
    [[nodiscard]] inline CbfConfig normalizeRows(CbfConfig c)
    {
        if (!c.enable_safety_rows)
        {
            c.safety.knots = KnotSelection::kNone;
            c.safety.hard_knots = KnotSelection::kNone;
            c.safety.stoppable_knots = KnotSelection::kNone;
        }
        if (!c.enable_decay_rows)
        {
            c.decay.knots = KnotSelection::kNone;
            c.decay.hard_knots = KnotSelection::kNone;
        }
        if (c.decay_full_horizon && c.enable_decay_rows) c.decay.knots = KnotSelection::kAll;
        if (c.decay_gamma != 0.05) c.decay.gamma = c.decay_gamma;
        if (c.margin_epsilon_m != 0.0) c.safety.margin.epsilon_m = c.margin_epsilon_m;
        if (c.margin_growth_per_step_m != 0.0005) c.safety.margin.growth_per_step_m = c.margin_growth_per_step_m;
        if (!c.enable_brake_margin)
        {
            c.safety.margin.brake_margin_knots = KnotSelection::kNone;
            c.decay.margin.brake_margin_knots = KnotSelection::kNone;
        }
        if (c.enable_stoppable_rows)
        {
            c.safety.stoppable_knots = KnotSelection::kAll;
            c.safety.margin.brake_margin_knots = KnotSelection::kNone;
            c.decay.margin.brake_margin_knots = KnotSelection::kNone;
        }
        if (c.isStep1ExactHard() && c.safety.knots != KnotSelection::kNone)
        {
            c.safety.hard_knots = KnotSelection::kFirst;
            if (c.enable_brake_margin && !c.enable_stoppable_rows)
                c.safety.margin.brake_margin_knots = KnotSelection::kAfterFirst;
        }
        if (c.isFullHorizonHard())
        {
            c.safety.hard_knots = c.safety.knots;
            c.decay.hard_knots = c.decay.knots;
            c.safety.margin.brake_margin_knots = KnotSelection::kNone;
        }
        if (c.slack_weight_quadratic != 1.0e6)
            c.safety.slack.weight_quadratic = c.decay.slack.weight_quadratic = c.slack_weight_quadratic;
        if (c.slack_weight_linear != 1.0e3)
            c.safety.slack.weight_linear = c.decay.slack.weight_linear = c.slack_weight_linear;
        return c;
    }

    [[nodiscard]] inline bool validRows(const CbfConfig& c)
    {
        const auto subset = [](KnotSelection child, KnotSelection parent)
        { return child == KnotSelection::kNone || parent == KnotSelection::kAll || child == parent; };
        const auto costValid = [](const RowSlackConfig& cost)
        {
            return std::isfinite(cost.weight_quadratic) && cost.weight_quadratic > 0.0 &&
                   std::isfinite(cost.weight_linear) && cost.weight_linear >= 0.0;
        };
        return costValid(c.safety.slack) && costValid(c.decay.slack) && std::isfinite(c.decay.gamma) &&
               c.decay.gamma > 0.0 && c.decay.gamma <= 1.0 && std::isfinite(c.safety.margin.epsilon_m) &&
               std::isfinite(c.safety.margin.growth_per_step_m) && c.safety.margin.growth_per_step_m >= 0.0 &&
               validSelection(c.safety.knots) && validSelection(c.safety.hard_knots) &&
               validSelection(c.safety.stoppable_knots) && validSelection(c.decay.knots) &&
               validSelection(c.decay.hard_knots) && validSelection(c.safety.margin.brake_margin_knots) &&
               validSelection(c.decay.margin.brake_margin_knots) && subset(c.safety.hard_knots, c.safety.knots) &&
               subset(c.safety.stoppable_knots, c.safety.knots) && subset(c.decay.hard_knots, c.decay.knots);
    }
}  // namespace microi_mpc::cbf
