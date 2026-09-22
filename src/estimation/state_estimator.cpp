#include "microi_mpc/estimation/state_estimator.h"

namespace microi_mpc::estimation
{

    namespace
    {
        constexpr size_t kHistorySize = 4;

        /// One backward difference: (curr - prev) / dt.
        JointPosition backwardVelocity(const JointPosition &prev, const JointPosition &curr, double dt) noexcept
        {
            JointPosition out{};
            for (size_t i = 0; i < out.size(); ++i)
            {
                out[i] = (curr[i] - prev[i]) / dt;
            }
            return out;
        }
    }  // namespace

    StateEstimator::StateEstimator(double control_period_seconds) : dt_(control_period_seconds) {}

    void StateEstimator::reset(const JointPosition &initial_command_rad)
    {
        command_history_.clear();
        command_history_.push_back(initial_command_rad);
    }

    void StateEstimator::pushCommand(const JointPosition &command_rad)
    {
        command_history_.push_back(command_rad);
        while (command_history_.size() > kHistorySize)
        {
            command_history_.pop_front();
        }
    }

    void StateEstimator::setCommandState(const JointPosition &position, const JointPosition &velocity,
                                         const JointPosition &acceleration)
    {
        // Invert the backward differences the getters use: v = (q2 - q1) / dt
        // and a = ((q2 - q1) - (q1 - q0)) / dt^2.
        JointPosition q1{};
        JointPosition q0{};
        for (size_t i = 0; i < position.size(); ++i)
        {
            q1[i] = position[i] - velocity[i] * dt_;
            q0[i] = q1[i] - (velocity[i] - acceleration[i] * dt_) * dt_;
        }
        command_history_.clear();
        command_history_.push_back(q0);
        command_history_.push_back(q1);
        command_history_.push_back(position);
    }

    void StateEstimator::pushServoObservation(const JointPosition &servo_rad, uint32_t time_stamp_ms)
    {
        servo_position_ = servo_rad;
        servo_history_.push_back({time_stamp_ms, servo_rad});
        while (servo_history_.size() > kMaxServoHistory)
        {
            servo_history_.pop_front();
        }
    }

    JointPosition StateEstimator::commandPosition() const
    {
        if (command_history_.empty())
        {
            return JointPosition{};
        }
        return command_history_.back();
    }

    JointPosition StateEstimator::servoPosition() const { return servo_position_; }

    JointPosition StateEstimator::commandVelocity() const
    {
        if (command_history_.size() < 2)
        {
            return JointPosition{};
        }
        return backwardVelocity(command_history_[command_history_.size() - 2], command_history_.back(), dt_);
    }

    JointPosition StateEstimator::commandAcceleration() const
    {
        if (command_history_.size() < 3)
        {
            return JointPosition{};
        }
        const auto &p0 = command_history_[command_history_.size() - 3];
        const auto &p1 = command_history_[command_history_.size() - 2];
        const auto &p2 = command_history_.back();
        const JointPosition v0 = backwardVelocity(p0, p1, dt_);
        const JointPosition v1 = backwardVelocity(p1, p2, dt_);
        JointPosition out{};
        for (size_t i = 0; i < out.size(); ++i)
        {
            out[i] = (v1[i] - v0[i]) / dt_;
        }
        return out;
    }

    bool StateEstimator::hasHistory() const noexcept { return command_history_.size() >= 2; }

}  // namespace microi_mpc::estimation
