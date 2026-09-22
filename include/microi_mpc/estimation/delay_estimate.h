/*
 * microi_mpc - command → servo delay estimate
 *
 * The controller timestamps servo feedback on the same wire time base as the
 * sent trajectory (time_from_start). Cross-correlating the two histories over
 * a candidate lag window therefore yields the end-to-end delay without any
 * external clock: find the lag that minimizes the mean squared joint error
 * between the servo samples and the interpolated command samples.
 */

#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "microi_mpc/types.h"

namespace microi_mpc::estimation
{

    /// One sample on a shared time base: time [s] and position [rad]. Command
    /// and servo must use the same base (the wire time_from_start axis).
    struct TimedPosition
    {
        double time_s = 0.0;
        JointPosition q{};
    };

    struct DelayEstimate
    {
        /// How much the servo lags the command [s]. Positive: servo trails the
        /// command, the normal case. Negative: feedback is ahead (clock skew).
        double delay_s = 0.0;
        /// RMS joint error [rad] of the best fit over the overlapping window.
        /// Small (sub-mrad) means the two histories really are shifted copies;
        /// a large value means the fit is meaningless (no motion, noise).
        double rms_rad = std::numeric_limits<double>::infinity();
    };

    /// Brute-force cross-correlation over delay candidates on a 1 ms grid in
    /// [-max_delay_s, +max_delay_s]. Command samples are linearly interpolated
    /// at (servo_time - candidate). Returns nullopt when either history is too
    /// short (< 4 samples) or the servo window is empty.
    [[nodiscard]] std::optional<DelayEstimate> estimateDelaySamples(const std::vector<TimedPosition>& command,
                                                                    const std::vector<TimedPosition>& servo,
                                                                    std::size_t dof, double max_delay_s = 0.2) noexcept;

}  // namespace microi_mpc::estimation
