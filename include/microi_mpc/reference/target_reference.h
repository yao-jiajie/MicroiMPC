#pragma once

#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

#include "microi_mpc/reference/mir_realtime_source.h"

namespace microi_mpc::reference
{
    enum class ReferenceStrategy
    {
        kRegulate,
        kMir,
        kExternalWindow
    };
    enum class MirTrackingMode
    {
        kDirect,
        kPredictiveFast,
        kPredictiveOptimized
    };

    struct TargetUpdate
    {
        JointPosition position{};
        JointPosition velocity{};
        JointPosition acceleration{};
        /// 0 requests an automatically assigned sequence / receive timestamp.
        std::uint64_t sequence = 0;
        double observation_time_s = 0.0;
    };

    struct MirTrackingConfig
    {
        MirTrackingMode mode = MirTrackingMode::kDirect;
        double speed_scale = 1.0;
        std::size_t window_frames = 32;
        /// MIR tracking-module prediction horizon, in control cycles.
        /// Library default is 1; callers leave this unset.
        int look_ahead_cycles = 1;
    };

    struct CommandSnapshot
    {
        JointPosition position{}, velocity{}, acceleration{};
        std::uint64_t sequence = 0;
        double time_s = 0.0;
    };

    struct TargetReference
    {
        std::shared_ptr<const NominalWindow> window;
        std::uint64_t target_sequence = 0;
        std::uint64_t seed_command_sequence = 0;
        double seed_command_time_s = 0.0;
    };

    /// Owns the latest target and (for MIR) the reference worker. No MORA or QP
    /// object is shared with this thread. configure/reset require a stopped loop.
    class TargetReferenceGenerator
    {
       public:
        TargetReferenceGenerator(robot_model::JointLimit limit, double dt, std::optional<MirTrackingConfig> mir);
        ~TargetReferenceGenerator();
        Result<void> update(TargetUpdate target);
        std::optional<TargetUpdate> target() const;
        /// Drop MIR's warm-start state, e.g. after the command was reset.
        void resetSource();
        void request(const CommandSnapshot& command);
        /// Offline / startup may wait; the send loop only polls.
        Result<TargetReference> reference(const CommandSnapshot& command, bool wait);

       private:
        void run();
        robot_model::JointLimit limit_;
        double dt_;
        std::optional<MirTrackingConfig> mir_;
        mutable std::mutex mutex_;
        std::condition_variable cv_;
        bool stop_ = false;
        bool requested_ = false;
        bool has_command_ = false;
        bool reset_source_ = false;
        std::optional<TargetUpdate> target_;
        CommandSnapshot command_;
        Result<TargetReference> result_ = Result<TargetReference>::success({});
        std::uint64_t finished_target_ = 0;
        std::uint64_t finished_command_ = 0;
        std::uint64_t requested_target_ = 0;
        std::uint64_t requested_command_ = 0;
        std::thread worker_;
    };
}  // namespace microi_mpc::reference
