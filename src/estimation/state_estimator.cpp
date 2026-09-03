#include "microi_mpc/estimation/state_estimator.h"

namespace microi_mpc::estimation
{

    namespace
    {
        constexpr size_t kHistorySize = 4;
    }

    StateEstimator::StateEstimator(double control_period_seconds) : dt_(control_period_seconds) {}

    void StateEstimator::reset(const JointPosition &initial_command_rad)
    {
        command_history_.clear();
        command_history_.push_back(initial_command_rad);
        has_servo_ = false;
    }

    void StateEstimator::pushCommand(const JointPosition &command_rad)
    {
        command_history_.push_back(command_rad);
        while (command_history_.size() > kHistorySize)
        {
            command_history_.pop_front();
        }
    }

    void StateEstimator::setCommandState(const JointPosition &position_rad, const JointPosition &velocity_rad_s,
                                         const JointPosition &acceleration_rad_s2)
    {
        // Invert the backward differences the getters use: v = (q2 - q1) / dt
        // and a = ((q2 - q1) - (q1 - q0)) / dt^2.
        JointPosition q1{};
        JointPosition q0{};
        for (size_t i = 0; i < position_rad.size(); ++i)
        {
            q1[i] = position_rad[i] - velocity_rad_s[i] * dt_;
            q0[i] = q1[i] - (velocity_rad_s[i] - acceleration_rad_s2[i] * dt_) * dt_;
        }
        command_history_.clear();
        command_history_.push_back(q0);
        command_history_.push_back(q1);
        command_history_.push_back(position_rad);
    }

    void StateEstimator::pushServoObservation(const JointPosition &servo_rad, uint32_t time_stamp_ms)
    {
        servo_position_ = servo_rad;
        servo_time_stamp_ms_ = time_stamp_ms;
        has_servo_ = true;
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
        JointPosition out{};
        if (command_history_.size() < 2)
        {
            return out;
        }
        const auto &prev = command_history_[command_history_.size() - 2];
        const auto &curr = command_history_.back();
        for (size_t i = 0; i < out.size(); ++i)
        {
            out[i] = (curr[i] - prev[i]) / dt_;
        }
        return out;
    }

    JointPosition StateEstimator::commandAcceleration() const
    {
        JointPosition out{};
        if (command_history_.size() < 3)
        {
            return out;
        }
        const auto &p0 = command_history_[command_history_.size() - 3];
        const auto &p1 = command_history_[command_history_.size() - 2];
        const auto &p2 = command_history_.back();
        for (size_t i = 0; i < out.size(); ++i)
        {
            const double v0 = (p1[i] - p0[i]) / dt_;
            const double v1 = (p2[i] - p1[i]) / dt_;
            out[i] = (v1 - v0) / dt_;
        }
        return out;
    }

    bool StateEstimator::hasHistory() const noexcept { return command_history_.size() >= 2; }

}  // namespace microi_mpc::estimation
