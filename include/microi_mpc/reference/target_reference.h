#pragma once

#include <mutex>
#include <optional>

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

    /// Latest target is thread-safe; MIR generation/reset belong to the control
    /// thread. Each reference uses one target snapshot and the committed command.
    class TargetReferenceGenerator
    {
       public:
        TargetReferenceGenerator(robot_model::JointLimit limit, double dt, std::optional<MirTrackingConfig> mir,
                                 std::size_t horizon);
        Result<void> update(TargetUpdate target);
        std::optional<TargetUpdate> target() const;
        /// Drop MIR's warm-start state, e.g. after the command was reset.
        void resetSource();
        Result<TargetReference> reference(const CommandSnapshot& command, const TargetUpdate& target);

       private:
        robot_model::JointLimit limit_;
        double dt_;
        std::optional<MirTrackingConfig> mir_;
        mutable std::mutex mutex_;
        std::optional<TargetUpdate> target_;
        std::unique_ptr<MirRealtimeSource> source_;
        std::uint64_t window_sequence_ = 0;
    };
}  // namespace microi_mpc::reference
