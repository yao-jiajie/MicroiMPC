#include <gtest/gtest.h>

#include <cmath>

#include "microi_mpc/estimation/delay_estimate.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::estimation::DelayEstimate;
using microi_mpc::estimation::estimateDelaySamples;
using microi_mpc::estimation::TimedPosition;

namespace
{
    /// 1 ms ramp on joint 0 over [0, 1] s at 10 deg/s; others at rest.
    std::vector<TimedPosition> rampCommand(double dt_s = 0.001)
    {
        std::vector<TimedPosition> out;
        for (double t = 0.0; t <= 1.0; t += dt_s)
        {
            TimedPosition s;
            s.time_s = t;
            s.q[0] = 0.1745329 * t;  // 10 deg/s
            out.push_back(s);
        }
        return out;
    }

    /// Command delayed by `delay_s`, sampled at `dt_s`, optionally noisy.
    std::vector<TimedPosition> shiftedServo(const std::vector<TimedPosition>& command, double delay_s,
                                            double dt_s = 0.001, double noise = 0.0)
    {
        std::vector<TimedPosition> out;
        for (const auto& c : command)
        {
            TimedPosition s;
            s.time_s = c.time_s + delay_s;
            s.q = c.q;
            if (noise > 0.0)
            {
                s.q[0] += noise * 0.5;  // deterministic bias, worst case for rms
            }
            out.push_back(s);
        }
        (void)dt_s;
        return out;
    }
}  // namespace

TEST(DelayEstimate, RecoversTheKnownLag)
{
    const auto cmd = rampCommand();
    const auto servo = shiftedServo(cmd, 0.030);
    const auto est = estimateDelaySamples(cmd, servo, microi_mpc::robot_model::kC12aAxes);
    ASSERT_TRUE(est.has_value());
    EXPECT_NEAR(est->delay_s, 0.030, 0.0015);
    EXPECT_LT(est->rms_rad, 1e-6);
}

TEST(DelayEstimate, RejectsEmptyOrShortHistories)
{
    EXPECT_FALSE(estimateDelaySamples({}, {}, microi_mpc::robot_model::kC12aAxes).has_value());
    const auto short_history = rampCommand();
    const std::vector<TimedPosition> tiny(3, short_history.front());
    EXPECT_FALSE(estimateDelaySamples(short_history, tiny, microi_mpc::robot_model::kC12aAxes).has_value());
}

TEST(DelayEstimate, BestFitStaysInsideTheSearchWindow)
{
    const auto cmd = rampCommand();
    // A 300 ms lag with a 200 ms search window must clamp to ~200 ms, not
    // report a lag the search never examined.
    const auto servo = shiftedServo(cmd, 0.300);
    const auto est = estimateDelaySamples(cmd, servo, microi_mpc::robot_model::kC12aAxes, 0.200);
    ASSERT_TRUE(est.has_value());
    EXPECT_NEAR(est->delay_s, 0.200, 0.002);
}
