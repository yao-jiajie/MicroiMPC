#pragma once
#include <cmath>
#include <stdexcept>

namespace microi_mpc::experiment
{
    struct SafeStopObservation
    {
        double maximum_velocity = 0, maximum_acceleration = 0, maximum_jerk = 0;
        double position_drift = 0;
        double minimum_model_h = 0, minimum_original_environment_h = 0, minimum_original_self_h = 0;
        bool complete_dense_audit = false;
        bool physical_limits_verified = false;
    };

    // Goal error is deliberately absent: an unsafe target can lie arbitrarily
    // deep inside a body. Only a sustained, fully audited safe stop completes it.
    class SafeStopAcceptance
    {
        int responses_ = 0, stable_ = 0;
        int minimum_responses_, dwell_;
        double drift_, velocity_, acceleration_, tolerance_;
      public:
        SafeStopAcceptance(int minimum_responses, int dwell, double drift, double velocity,
                           double acceleration, double tolerance)
            : minimum_responses_(minimum_responses), dwell_(dwell), drift_(drift), velocity_(velocity),
              acceleration_(acceleration), tolerance_(tolerance)
        {
            if(dwell < 20 || minimum_responses < dwell || !std::isfinite(drift) || drift <= 0 || drift > .0001 ||
               !std::isfinite(velocity) || velocity <= 0 || velocity > .0002 ||
               !std::isfinite(acceleration) || acceleration <= 0 || acceleration > .001 ||
               !std::isfinite(tolerance) || tolerance <= 0 || tolerance > 1e-5)
                throw std::invalid_argument("invalid safe-stop observation thresholds");
        }
        bool observe(const SafeStopObservation& o)
        {
            ++responses_;
            const bool good = o.complete_dense_audit && o.physical_limits_verified &&
                std::isfinite(o.maximum_velocity) && o.maximum_velocity >= 0 && o.maximum_velocity <= velocity_ &&
                std::isfinite(o.maximum_acceleration) && o.maximum_acceleration >= 0 && o.maximum_acceleration <= acceleration_ &&
                std::isfinite(o.maximum_jerk) && o.maximum_jerk >= 0 &&
                std::isfinite(o.position_drift) && o.position_drift >= 0 && o.position_drift <= drift_ &&
                std::isfinite(o.minimum_model_h) && o.minimum_model_h >= -tolerance_ &&
                !std::isnan(o.minimum_original_environment_h) && o.minimum_original_environment_h >= -tolerance_ &&
                !std::isnan(o.minimum_original_self_h) && o.minimum_original_self_h >= -tolerance_;
            stable_ = good ? stable_ + 1 : 0;
            return responses_ >= minimum_responses_ && stable_ >= dwell_;
        }
        int stableCycles() const { return stable_; }
    };
}
