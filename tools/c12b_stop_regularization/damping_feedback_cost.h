#pragma once
#include <cmath>
#include <stdexcept>

namespace microi_mpc::experiment
{
    // Independent offline experiment. Residual uses each segment's initial
    // physical v/a and its constant jerk: j + k_a*a + k_v*v.
    struct DampingFeedbackCost
    {
        double weight = 0;
        double acceleration_gain = 20;  // 1/s
        double velocity_gain = 100;     // 1/s^2
        bool enabled() const noexcept { return weight > 0; }
    };
    DampingFeedbackCost currentDampingFeedbackCost() noexcept;
    DampingFeedbackCost exchangeDampingFeedbackCost(DampingFeedbackCost);
    class DampingFeedbackCostScope
    {
        DampingFeedbackCost previous_;
    public:
        explicit DampingFeedbackCostScope(DampingFeedbackCost value)
            : previous_(exchangeDampingFeedbackCost(value)) {}
        ~DampingFeedbackCostScope() { exchangeDampingFeedbackCost(previous_); }
        DampingFeedbackCostScope(const DampingFeedbackCostScope&) = delete;
        DampingFeedbackCostScope& operator=(const DampingFeedbackCostScope&) = delete;
    };
}
