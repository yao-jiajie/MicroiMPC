#pragma once
#include <cmath>
#include <stdexcept>

namespace microi_mpc::experiment
{
    // Offline experiment only. Each newly constructed HPIPM instance captures
    // these physical coefficients; no public configuration layout is changed.
    struct AbsoluteDerivativeCost
    {
        double velocity = 0;
        double acceleration = 0;
        bool enabled() const noexcept { return velocity != 0 || acceleration != 0; }
    };
    AbsoluteDerivativeCost exchangeAbsoluteDerivativeCost(AbsoluteDerivativeCost);
    AbsoluteDerivativeCost currentAbsoluteDerivativeCost() noexcept;

    class AbsoluteDerivativeCostScope
    {
        AbsoluteDerivativeCost previous_;
    public:
        explicit AbsoluteDerivativeCostScope(AbsoluteDerivativeCost value)
            : previous_(exchangeAbsoluteDerivativeCost(value)) {}
        ~AbsoluteDerivativeCostScope() { exchangeAbsoluteDerivativeCost(previous_); }
        AbsoluteDerivativeCostScope(const AbsoluteDerivativeCostScope&) = delete;
        AbsoluteDerivativeCostScope& operator=(const AbsoluteDerivativeCostScope&) = delete;
    };
}
