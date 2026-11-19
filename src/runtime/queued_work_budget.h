#pragma once

#include <algorithm>
#include <cmath>

namespace microi_mpc::detail
{
    // Same maximum positive timestamp skew admitted by FeedbackSession.
    constexpr double kFeedbackClockGuardSeconds = .005;
    // Engineering reserve for admission/encoding; not a network latency bound.
    constexpr double kQueuedSendReserveSeconds = .003;

    inline double queuedWorkBudget(double nominal, double cap, double elapsed, double headroom)
    {
        if (cap == 0) return nominal;
        if (!std::isfinite(elapsed) || !std::isfinite(headroom)) return 0;
        return std::min(cap, elapsed + headroom - kQueuedSendReserveSeconds);
    }
}
