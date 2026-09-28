#include "microi_mpc/reference/target_reference.h"

#include <cmath>

namespace microi_mpc::reference
{
    TargetReferenceGenerator::TargetReferenceGenerator(robot_model::JointLimit limit, double dt,
                                                       std::optional<MirTrackingConfig> mir, std::size_t horizon)
        : limit_(std::move(limit)), dt_(dt), mir_(mir)
    {
        if (mir_)
        {
            MirRealtimeSource::Config config;
            config.dt = dt_;
            config.speed_scale = mir_->speed_scale;
            config.horizon = static_cast<int>(horizon);
            config.look_ahead_cycles = mir_->look_ahead_cycles;
            config.reactiveness = mir_->mode == MirTrackingMode::kDirect ? 0.0 : 1.0;
            config.optimized = mir_->mode == MirTrackingMode::kPredictiveOptimized;
            source_ = std::make_unique<MirRealtimeSource>(limit_, config);
        }
    }

    Result<void> TargetReferenceGenerator::update(TargetUpdate target)
    {
        for (size_t j = 0; j < limit_.dof; ++j)
        {
            if (!std::isfinite(target.position[j]) || !std::isfinite(target.velocity[j]) ||
                !std::isfinite(target.acceleration[j]) || target.position[j] < limit_.position_min[j] ||
                target.position[j] > limit_.position_max[j] || std::abs(target.velocity[j]) > limit_.velocity_max[j] ||
                std::abs(target.acceleration[j]) > limit_.acceleration_max[j])
                return Result<void>::failure(ErrorCode::kInvalidArgument, "target outside joint-state limits");
        }
        if (!std::isfinite(target.observation_time_s) || target.observation_time_s < 0.0)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid target observation time");
        std::lock_guard<std::mutex> lock(mutex_);
        if (target.sequence == 0) target.sequence = target_ ? target_->sequence + 1 : 1;
        if (target.observation_time_s == 0.0) target.observation_time_s = steadyNowSeconds();
        if (target_ &&
            (target.sequence <= target_->sequence || target.observation_time_s < target_->observation_time_s))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "target sequence/time regression");
        target_ = target;
        return Result<void>::success();
    }

    std::optional<TargetUpdate> TargetReferenceGenerator::target() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return target_;
    }

    void TargetReferenceGenerator::resetSource()
    {
        if (source_) source_->reset();
    }

    Result<TargetReference> TargetReferenceGenerator::reference(const CommandSnapshot& command,
                                                                const TargetUpdate& target)
    {
        if (!source_) return Result<TargetReference>::success({});
        auto window = source_->trackTo(target.position, target.velocity, target.acceleration, command.position,
                                       command.velocity, command.acceleration, ++window_sequence_);
        if (!window) return Result<TargetReference>::failure(window.code, window.message);
        const auto checked = ReferenceValidator{}.validateWindow(window.value, limit_);
        if (!checked.ok()) return Result<TargetReference>::failure(ErrorCode::kInvalidArgument, checked.message);
        window.value.source_time_s = steadyNowSeconds();
        const auto diagnostics = source_->diagnostics();
        return Result<TargetReference>::success({std::make_shared<const NominalWindow>(std::move(window.value)),
                                                 target.sequence, command.sequence, diagnostics});
    }
}  // namespace microi_mpc::reference
