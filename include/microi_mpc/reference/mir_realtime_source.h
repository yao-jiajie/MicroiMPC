/*
 * microi_mpc - MIR realtime signal tracking (slow thread)
 *
 * The one-shot MirNominalSource plans to a fixed goal. A moving target (a ball
 * from perception, a hand-over point on a conveyor, a partner arm's flange)
 * needs the other MIR half: MicroiRuckig's realtime signal tracker
 * (RealtimeSignalTracker). It observes the target state, predicts one control
 * cycle ahead and answers with a jerk-limited trajectory that follows it, so
 * the reference keeps MIR's feasibility guarantee while the target moves.
 *
 * MirRealtimeSource wraps that cycle: feed the observed target (q, v, a) and
 * the follower's actual command state, get the next sampled NominalWindow back
 * and submit it through the usual latest-only mailbox. The fast layer (PSF +
 * CBF filtering) does not change.
 *
 * Not RT-safe: MIR allocates and solves. Call it on the slow thread and plan
 * from the last command state the fast layer actually sent.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// Slow-thread producer of moving windows from a live target observation.
    class MirRealtimeSource
    {
       public:
        struct Config
        {
            /// Sampling period [s]; normally the control period.
            double dt = constants::kAgilebotSegmentPeriodSeconds;
            /// Uniform time dilation in (0, 1]; scales the vel / acc / jerk
            /// boxes by s, s^2, s^3 exactly like MirPlanOptions::speed_scale.
            double speed_scale = constants::kDefaultReferenceSpeedScale;
            /// Samples kept per window, counted from t = 0. 0 keeps all.
            /// The window only has to cover the gap until the next submission.
            std::size_t max_frames = 32;
            /// MIR tracking-module prediction horizon, in control cycles (>= 1).
            /// Library default is 1.
            int look_ahead_cycles = 1;
            /// Prediction scale in [0, 1]; zero is direct Ruckig behavior.
            double reactiveness = 1.0;
            /// Fixed-budget search over a shared prediction time instead of the
            /// single constant-acceleration prediction.
            bool optimized = false;
        };

        explicit MirRealtimeSource(robot_model::JointLimit limit);
        MirRealtimeSource(robot_model::JointLimit limit, Config config);
        ~MirRealtimeSource();

        MirRealtimeSource(const MirRealtimeSource&) = delete;
        MirRealtimeSource& operator=(const MirRealtimeSource&) = delete;

        /// One tracking cycle. `(position, velocity, acceleration)` is the last
        /// command state the fast layer sent; the target triple is the observed
        /// signal. Returns the next window, sampled on the dt grid with MIR's
        /// own q / v / a / j.
        [[nodiscard]] Result<NominalWindow> trackTo(const JointPosition& target_position,
                                                    const JointPosition& target_velocity,
                                                    const JointPosition& target_acceleration,
                                                    const JointPosition& position, const JointPosition& velocity,
                                                    const JointPosition& acceleration, std::uint64_t sequence);

        /// Drop MIR's warm-start state, e.g. after a target jump.
        void reset();

        [[nodiscard]] const Config& config() const noexcept { return config_; }
        void setLimit(const robot_model::JointLimit& limit) noexcept { limit_ = limit; }

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
        robot_model::JointLimit limit_;
        Config config_;
    };

}  // namespace microi_mpc::reference
