#include "microi_mpc/estimation/servo_feedback.h"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace microi_mpc::estimation
{
    CommandState commandAt(const AnalyticCommandSegment& s, double t)
    {
        CommandState out;
        for (std::size_t j = 0; j < constants::kMaxAxes; ++j)
        {
            out.q[j] = s.q[j] + t * s.v[j] + t * t * s.a[j] / 2 + t * t * t * s.jerk[j] / 6;
            out.v[j] = s.v[j] + t * s.a[j] + t * t * s.jerk[j] / 2;
            out.a[j] = s.a[j] + t * s.jerk[j];
        }
        return out;
    }

    double servoCubic(double z, double q, double v, double a, double jerk, double t, double tau)
    {
        if (t == 0) return z;
        const double decay = std::exp(-t / tau), one = -std::expm1(-t / tau);
        const double m1 = t - tau * one;
        const double m2 = t * t / 2 - tau * t + tau * tau * one;
        const double m3 = t * t * t / 6 - tau * t * t / 2 + tau * tau * t - tau * tau * tau * one;
        // Preserve an exact stationary equilibrium and avoid adding two large
        // absolute joint positions when only their small difference evolves.
        return q + decay * (z - q) + m1 * v + m2 * a + m3 * jerk;
    }

    AnalyticCommandHistory::AnalyticCommandHistory(std::size_t dof, double keep) : dof_(dof), keep_s_(keep)
    {
        if (dof == 0 || dof > constants::kMaxAxes || !std::isfinite(keep) || keep <= 0)
            throw std::invalid_argument("invalid feedback command history");
    }
    double AnalyticCommandHistory::tailTime() const noexcept
    {
        return segments_.empty() ? 0 : segments_.back().begin_s + segments_.back().duration_s;
    }

    Result<void> AnalyticCommandHistory::append(const AnalyticCommandSegment& s)
    {
        if (!std::isfinite(s.begin_s) || !std::isfinite(s.duration_s) || s.begin_s < 0 || s.duration_s <= 0)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid command segment time");
        for (std::size_t j = 0; j < dof_; ++j)
            if (!std::isfinite(s.q[j]) || !std::isfinite(s.v[j]) || !std::isfinite(s.a[j]) || !std::isfinite(s.jerk[j]))
                return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite command history");
        if (!segments_.empty())
        {
            auto previous = commandAt(segments_.back(), segments_.back().duration_s);
            if (std::abs(tailTime() - s.begin_s) > 1e-9 || jointMaxAbsDiff(previous.q, s.q) > 1e-8 ||
                jointMaxAbsDiff(previous.v, s.v) > 1e-8 || jointMaxAbsDiff(previous.a, s.a) > 1e-8)
                return Result<void>::failure(ErrorCode::kInvalidArgument, "discontinuous command history");
        }
        segments_.push_back(s);
        while (segments_.size() > 1 && segments_.front().begin_s + segments_.front().duration_s < tailTime() - keep_s_)
            segments_.pop_front();
        return Result<void>::success();
    }
    Result<CommandState> AnalyticCommandHistory::at(double t) const
    {
        if (!std::isfinite(t) || segments_.empty() || t < segments_.front().begin_s - 1e-9 || t > tailTime() + 1e-9)
            return Result<CommandState>::failure(ErrorCode::kSessionNotReady,
                                                 "feedback time outside confirmed command history");
        for (const auto& s : segments_)
            if (t <= s.begin_s + s.duration_s + 1e-10)
                return Result<CommandState>::success(commandAt(s, std::clamp(t - s.begin_s, 0.0, s.duration_s)));
        return Result<CommandState>::failure(ErrorCode::kSessionNotReady, "command history gap");
    }
    Result<JointPosition> AnalyticCommandHistory::predict(JointPosition z, double begin, double end, double tau) const
    {
        if (!std::isfinite(tau) || tau <= 0 || end < begin || !at(begin) || !at(end))
            return Result<JointPosition>::failure(ErrorCode::kSessionNotReady, "missing servo prediction prefix");
        double cursor = begin;
        for (const auto& s : segments_)
        {
            const double finish = std::min(end, s.begin_s + s.duration_s);
            if (finish <= cursor + 1e-12) continue;
            if (s.begin_s > cursor + 1e-9)
                return Result<JointPosition>::failure(ErrorCode::kSessionNotReady, "servo prefix gap");
            auto c = commandAt(s, std::max(0.0, cursor - s.begin_s));
            for (std::size_t j = 0; j < dof_; ++j)
                z[j] = servoCubic(z[j], c.q[j], c.v[j], c.a[j], s.jerk[j], finish - cursor, tau);
            cursor = finish;
            if (cursor >= end - 1e-12) break;
        }
        return Result<JointPosition>::success(z);
    }

    ServoFeedbackObserver::ServoFeedbackObserver(ServoFeedbackConfig c, std::size_t dof, const JointPosition& initial)
        : config_(std::move(c)), dof_(dof), internal_(initial)
    {
        if (dof == 0 || dof > constants::kMaxAxes || !std::isfinite(config_.time_constant_s) ||
            config_.time_constant_s <= 0 || !std::isfinite(config_.position_noise_rad) ||
            config_.position_noise_rad <= 0 || !std::isfinite(config_.velocity_noise_rad_s) ||
            config_.velocity_noise_rad_s <= 0 || !std::isfinite(config_.bias_walk_rad_sqrt_s) ||
            config_.bias_walk_rad_sqrt_s < 0)
            throw std::invalid_argument("invalid servo observer configuration");
        for (auto& p : covariance_)
        {
            p.setZero();
            p(0, 0) = 1e-6;
            p(1, 1) = 1e-4;
        }
    }
    Result<void> ServoFeedbackObserver::update(const transport::JointFeedback& sample,
                                               const AnalyticCommandHistory& history)
    {
        const double t = transport::trajTimeToSeconds(sample.time_stamp);
        if (!std::isfinite(t) || t < time_s_ || (updates_ && t <= time_s_))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "nonmonotonic servo timestamp");
        auto c = history.at(t);
        if (!c) return Result<void>::failure(c.code, c.message);
        auto predicted = history.predict(internal_, time_s_, t, config_.time_constant_s);
        if (!predicted) return Result<void>::failure(predicted.code, predicted.message);
        auto next_internal = predicted.value, next_bias = bias_;
        auto next_covariance = covariance_;
        const double dt = t - time_s_, decay = std::exp(-dt / config_.time_constant_s);
        for (std::size_t j = 0; j < dof_; ++j)
        {
            if (!std::isfinite(sample.position[j]) || (sample.has_velocity && !std::isfinite(sample.velocity[j])))
                return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite servo sample");
            if (std::abs(sample.position[j] - next_internal[j] - bias_[j]) > config_.maximum_innovation_rad)
                return Result<void>::failure(ErrorCode::kLimitViolation, "servo innovation exceeds model domain");
            Eigen::Matrix2d f = Eigen::Matrix2d::Identity();
            f(0, 0) = decay;
            auto& p = next_covariance[j];
            p = (f * p * f.transpose()).eval();
            p(0, 0) += 1e-8 * dt;
            p(1, 1) += config_.bias_walk_rad_sqrt_s * config_.bias_walk_rad_sqrt_s * dt;
            Eigen::Vector2d state(next_internal[j], bias_[j]);
            auto correct = [&](Eigen::Vector2d h, double residual, double variance)
            {
                Eigen::Vector2d gain = p * h / (h.dot(p * h) + variance);
                state += gain * residual;
                Eigen::Matrix2d m = Eigen::Matrix2d::Identity() - gain * h.transpose();
                p = (m * p * m.transpose() + variance * gain * gain.transpose()).eval();
            };
            correct(Eigen::Vector2d(1, 1), sample.position[j] - state.sum(),
                    config_.position_noise_rad * config_.position_noise_rad);
            if (sample.has_velocity)
                correct(Eigen::Vector2d(-1 / config_.time_constant_s, 0),
                        sample.velocity[j] - (c.value.q[j] - state[0]) / config_.time_constant_s,
                        config_.velocity_noise_rad_s * config_.velocity_noise_rad_s);
            if (!state.allFinite() || std::abs(state[1]) > config_.maximum_bias_rad)
                return Result<void>::failure(ErrorCode::kLimitViolation, "servo bias exceeds model domain");
            next_internal[j] = state[0];
            next_bias[j] = state[1];
        }
        internal_ = next_internal;
        bias_ = next_bias;
        covariance_ = next_covariance;
        time_s_ = t;
        ++updates_;
        return Result<void>::success();
    }
    Result<ServoPredictionState> ServoFeedbackObserver::atTail(const AnalyticCommandHistory& history, double age) const
    {
        if (!updates_ || !std::isfinite(age) || age < 0 || age > config_.maximum_age_s)
            return Result<ServoPredictionState>::failure(ErrorCode::kSessionNotReady,
                                                         "servo feedback missing or stale");
        auto predicted = history.predict(internal_, time_s_, history.tailTime(), config_.time_constant_s);
        auto c = history.at(history.tailTime());
        if (!predicted || !c)
            return Result<ServoPredictionState>::failure(ErrorCode::kSessionNotReady, "servo prefix unavailable");
        ServoPredictionState out;
        out.internal_position = predicted.value;
        out.bias = bias_;
        out.measurement_time_s = time_s_;
        out.tail_time_s = history.tailTime();
        out.age_s = age;
        out.version = updates_;
        out.valid = true;
        if (out.tail_time_s - time_s_ > .5)
            return Result<ServoPredictionState>::failure(ErrorCode::kSessionNotReady,
                                                         "feedback prefix exceeds bounded prediction range");
        out.fixed_prefix.reserve(502);
        out.fixed_prefix_velocity.reserve(502);
        auto prefix_z = internal_;
        double cursor = time_s_;
        while (true)
        {
            auto pose = prefix_z;
            for (std::size_t j = 0; j < dof_; ++j) pose[j] += bias_[j];
            out.fixed_prefix.push_back(pose);
            auto command = history.at(cursor);
            if (!command) return Result<ServoPredictionState>::failure(command.code, command.message);
            JointPosition velocity{};
            for (std::size_t j = 0; j < dof_; ++j)
                velocity[j] = (command.value.q[j] - prefix_z[j]) / config_.time_constant_s;
            out.fixed_prefix_velocity.push_back(velocity);
            if (cursor >= out.tail_time_s - 1e-10) break;
            const double next = std::min(out.tail_time_s, cursor + .001);
            auto propagated = history.predict(prefix_z, cursor, next, config_.time_constant_s);
            if (!propagated) return Result<ServoPredictionState>::failure(propagated.code, propagated.message);
            prefix_z = propagated.value;
            cursor = next;
        }
        for (std::size_t j = 0; j < dof_; ++j)
        {
            out.position[j] = predicted.value[j] + bias_[j];
            out.velocity[j] = (c.value.q[j] - predicted.value[j]) / config_.time_constant_s;
        }
        return Result<ServoPredictionState>::success(out);
    }
}  // namespace microi_mpc::estimation
