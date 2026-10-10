/*
 * microi_mpc - MIR realtime signal tracking
 *
 * The one-shot MirNominalSource plans to a fixed goal. A moving target (a ball
 * from perception, a hand-over point on a conveyor, a partner arm's flange)
 * needs the other MIR half: MicroiRuckig's realtime signal tracker
 * (RealtimeSignalTracker). It observes the target state, predicts over a
 * seconds-based horizon and returns a jerk-limited trajectory that follows it, so
 * the reference keeps MIR's feasibility guarantee while the target moves.
 *
 * MirRealtimeSource wraps that cycle: feed the observed target (q, v, a) and
 * the follower's actual command state, get the next sampled NominalWindow back
 * for synchronous target tracking or an external-window producer.
 *
 * MIR allocates and solves; synchronous use is charged to the control-cycle
 * work budget. Plan from the last committed analytic command state.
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
    enum class MirTrackingMode
    {
        kDirect,
        kPredictiveFast,
        kPredictiveOptimized,
        kPredictive
    };

    /// Producer of moving windows from a live target observation.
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
            /// Positive prediction step count N; returns N+1 analytic states
            /// at t=0,...,N*dt, with MIR's terminal continuation past arrival.
            int horizon = constants::kDefaultMpcHorizon;
            /// MIR strategy; Optimized searches a shared prediction time.
            MirTrackingMode mode = MirTrackingMode::kPredictiveOptimized;
            /// Desired target prediction horizon [s], independent of dt and N.
            double look_ahead_time = 0.1;
            /// Adapt preview to kinematic reachability. Direct always disables it.
            bool adaptive_horizon = true;
            /// Maximum P2P candidates in Optimized mode (positive).
            int max_iterations = 8;
        };

        struct Diagnostics
        {
            bool valid = false;
            double control_time_step_s = 0.0;
            double prediction_time_s = 0.0;
            double segment_duration_s = 0.0;
            JointPosition predicted_position{};
        };

        /// Last successful cycle; invalidated on reset or a failed trackTo.
        [[nodiscard]] const Diagnostics& diagnostics() const noexcept { return diagnostics_; }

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
        Diagnostics diagnostics_;
    };

}  // namespace microi_mpc::reference
