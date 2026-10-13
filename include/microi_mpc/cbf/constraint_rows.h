/* microi_mpc - fixed-layout row family rules */
#pragma once

#include "microi_mpc/cbf/cbf_config.h"

namespace microi_mpc::cbf
{
    enum class RowKind
    {
        kSafety,
        kDecay
    };

    /// Describes one physical QP row; no per-contact heap objects are required.
    struct ConstraintRowInfo
    {
        RowKind kind = RowKind::kSafety;
        int contact = 0;
        int knot = 1;
        int slack_column = -1;
        double scale = 1.0;
    };

    class ConstraintRows
    {
       public:
        virtual ~ConstraintRows() = default;
        [[nodiscard]] virtual bool activeAt(int knot) const noexcept = 0;
        [[nodiscard]] virtual bool hardAt(int knot) const noexcept = 0;
    };

    class SafetyRows final : public ConstraintRows
    {
       public:
        explicit SafetyRows(SafetyRowsConfig config) : config_(config) {}
        [[nodiscard]] bool activeAt(int knot) const noexcept override { return selectsKnot(config_.knots, knot); }
        [[nodiscard]] bool hardAt(int knot) const noexcept override
        {
            return activeAt(knot) && selectsKnot(config_.hard_knots, knot);
        }
        [[nodiscard]] bool stoppableAt(int knot) const noexcept
        {
            return activeAt(knot) && selectsKnot(config_.stoppable_knots, knot);
        }
        [[nodiscard]] bool brakeMarginAt(int knot) const noexcept
        {
            return selectsKnot(config_.margin.brake_margin_knots, knot);
        }

       private:
        SafetyRowsConfig config_;
    };

    class DecayRows final : public ConstraintRows
    {
       public:
        explicit DecayRows(DecayRowsConfig config) : config_(config) {}
        [[nodiscard]] bool brakeMarginAt(int knot) const noexcept
        {
            return selectsKnot(config_.margin.brake_margin_knots, knot);
        }
        [[nodiscard]] bool activeAt(int knot) const noexcept override { return selectsKnot(config_.knots, knot); }
        [[nodiscard]] bool hardAt(int knot) const noexcept override
        {
            return activeAt(knot) && selectsKnot(config_.hard_knots, knot);
        }

       private:
        DecayRowsConfig config_;
    };
}  // namespace microi_mpc::cbf
