#include "microi_mpc/reference/target_reference.h"

#include <cmath>

namespace microi_mpc::reference
{
    TargetReferenceGenerator::TargetReferenceGenerator(robot_model::JointLimit limit, double dt,
                                                       std::optional<MirTrackingConfig> mir)
        : limit_(std::move(limit)), dt_(dt), mir_(mir)
    {
        if (mir_) worker_ = std::thread(&TargetReferenceGenerator::run, this);
    }

    TargetReferenceGenerator::~TargetReferenceGenerator()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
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
        requested_ = has_command_;
        cv_.notify_all();
        return Result<void>::success();
    }

    std::optional<TargetUpdate> TargetReferenceGenerator::target() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return target_;
    }

    void TargetReferenceGenerator::resetSource()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        reset_source_ = true;
        cv_.notify_all();
    }

    void TargetReferenceGenerator::request(const CommandSnapshot& command)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto target_sequence = target_ ? target_->sequence : 0;
        if (has_command_ && command.sequence == requested_command_ && target_sequence == requested_target_) return;
        command_ = command;
        has_command_ = true;
        requested_command_ = command.sequence;
        requested_target_ = target_sequence;
        requested_ = true;
        cv_.notify_all();
    }

    Result<TargetReference> TargetReferenceGenerator::reference(const CommandSnapshot& command, bool wait)
    {
        if (!mir_) return Result<TargetReference>::success({});
        std::unique_lock<std::mutex> lock(mutex_);
        if (!target_) return Result<TargetReference>::success({});
        if (wait)
        {
            if (!has_command_ || command.sequence != requested_command_ || target_->sequence != requested_target_)
            {
                command_ = command;
                has_command_ = true;
                requested_command_ = command.sequence;
                requested_target_ = target_->sequence;
                requested_ = true;
            }
            cv_.notify_all();
            cv_.wait(
                lock, [&]
                { return stop_ || (finished_target_ == target_->sequence && finished_command_ == command.sequence); });
        }
        // A result for an obsolete target must never be installed.
        if (finished_target_ != target_->sequence) return Result<TargetReference>::success({});
        if (result_ && result_.value.seed_command_sequence > command.sequence)
            return Result<TargetReference>::success({});
        return result_;
    }

    void TargetReferenceGenerator::run()
    {
        std::unique_ptr<MirRealtimeSource> source;
        std::uint64_t window_sequence = 0;
        for (;;)
        {
            TargetUpdate target;
            CommandSnapshot command;
            bool reset_source = false;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [&] { return stop_ || ((requested_ || reset_source_) && target_.has_value()); });
                if (stop_) return;
                reset_source = reset_source_;
                reset_source_ = false;
                if (!reset_source)
                {
                    target = *target_;
                    command = command_;
                    requested_ = false;
                }
                else
                {
                    target = *target_;
                }
            }
            if (reset_source)
            {
                if (source) source->reset();
                continue;
            }
            Result<TargetReference> generated;
            try
            {
                if (!source)
                {
                    MirRealtimeSource::Config config;
                    config.dt = dt_;
                    config.speed_scale = mir_->speed_scale;
                    config.max_frames = mir_->window_frames;
                    config.look_ahead_cycles = mir_->look_ahead_cycles;
                    config.reactiveness = mir_->mode == MirTrackingMode::kDirect ? 0.0 : 1.0;
                    config.optimized = mir_->mode == MirTrackingMode::kPredictiveOptimized;
                    source = std::make_unique<MirRealtimeSource>(limit_, config);
                }
                auto window = source->trackTo(target.position, target.velocity, target.acceleration, command.position,
                                              command.velocity, command.acceleration, ++window_sequence);
                if (!window)
                    generated = Result<TargetReference>::failure(window.code, window.message);
                else
                {
                    const auto checked = ReferenceValidator{}.validateWindow(window.value, limit_);
                    if (!checked.ok())
                        generated = Result<TargetReference>::failure(ErrorCode::kInvalidArgument, checked.message);
                    else
                    {
                        window.value.source_time_s = steadyNowSeconds();
                        generated = Result<TargetReference>::success(
                            {std::make_shared<const NominalWindow>(std::move(window.value)), target.sequence,
                             command.sequence, command.time_s});
                    }
                }
            }
            catch (const std::exception& e)
            {
                generated = Result<TargetReference>::failure(ErrorCode::kSolverFailed, e.what());
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (target_ && target_->sequence == target.sequence)
                {
                    result_ = std::move(generated);
                    finished_target_ = target.sequence;
                    finished_command_ = command.sequence;
                }
            }
            cv_.notify_all();
        }
    }
}  // namespace microi_mpc::reference
