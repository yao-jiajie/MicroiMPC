#include "microi_mpc/estimation/delay_estimate.h"

#include <algorithm>
#include <cmath>

#include "microi_mpc/constants.h"

namespace microi_mpc::estimation
{

    namespace
    {
        /// Correlation grid step [s]. Feedback timestamps are milliseconds, so
        /// a millisecond grid is the finest lag the data can resolve.
        constexpr double kDelayGridSeconds = 0.001;

        /// Linear interpolation of `history` (ascending time) at time_s; clamps
        /// to the ends. Positions are all six axes.
        JointPosition sampleAt(const std::vector<TimedPosition>& history, double time_s, std::size_t dof) noexcept
        {
            JointPosition out{};
            if (history.empty())
            {
                return out;
            }
            if (time_s <= history.front().time_s)
            {
                return history.front().q;
            }
            if (time_s >= history.back().time_s)
            {
                return history.back().q;
            }
            const auto upper = std::lower_bound(history.begin(), history.end(), time_s,
                                                [](const TimedPosition& s, double t) { return s.time_s < t; });
            if (upper == history.begin())
            {
                return history.front().q;
            }
            const TimedPosition& hi = *upper;
            const TimedPosition& lo = *(upper - 1);
            const double span = hi.time_s - lo.time_s;
            if (span <= 0.0)
            {
                return lo.q;
            }
            const double w = (time_s - lo.time_s) / span;
            for (size_t j = 0; j < dof; ++j)
            {
                out[j] = lo.q[j] + w * (hi.q[j] - lo.q[j]);
            }
            return out;
        }
    }  // namespace

    std::optional<DelayEstimate> estimateDelaySamples(const std::vector<TimedPosition>& command,
                                                      const std::vector<TimedPosition>& servo, std::size_t dof,
                                                      double max_delay_s) noexcept
    {
        if (command.size() < 4 || servo.size() < 4 || dof == 0 || !(max_delay_s > 0.0) || !std::isfinite(max_delay_s))
        {
            return std::nullopt;
        }
        // For a candidate lag τ there is overlap iff some servo time t has
        // t - τ inside the command window, i.e. τ ∈ [t - cmd.back, t - cmd.front]
        // for some t ∈ [servo.front, servo.back].
        const double t_lo = servo.front().time_s - command.back().time_s;
        const double t_hi = servo.back().time_s - command.front().time_s;
        // Only lags whose overlapping window is non-empty are candidates.
        const double lo = std::max(-max_delay_s, t_lo);
        const double hi = std::min(max_delay_s, t_hi);
        const int steps = static_cast<int>(std::ceil((hi - lo) / kDelayGridSeconds));
        if (steps < 1)
        {
            return std::nullopt;
        }

        DelayEstimate best;
        for (int s = 0; s <= steps; ++s)
        {
            const double delay = lo + static_cast<double>(s) * kDelayGridSeconds;
            double sum_sq = 0.0;
            std::int64_t n = 0;
            for (const auto& sv : servo)
            {
                const JointPosition c = sampleAt(command, sv.time_s - delay, dof);
                for (size_t j = 0; j < dof; ++j)
                {
                    const double d = sv.q[j] - c[j];
                    sum_sq += d * d;
                }
                n += static_cast<std::int64_t>(dof);
            }
            const double rms = std::sqrt(sum_sq / static_cast<double>(n));
            if (rms < best.rms_rad)
            {
                best.rms_rad = rms;
                best.delay_s = delay;
            }
        }
        return best;
    }

}  // namespace microi_mpc::estimation
