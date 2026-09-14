#include "microi_mpc/reference/stoppable_backup.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/regulate_setpoint.h"

namespace microi_mpc::reference
{

    namespace
    {

        constexpr size_t kAxes = constants::kNumArmAxes;

        bool usable(const robot_model::JointLimit& limit, size_t j) noexcept
        {
            return limit.jerk_max[j] > 0.0 && std::isfinite(limit.jerk_max[j]) && limit.acceleration_max[j] > 0.0 &&
                   std::isfinite(limit.acceleration_max[j]) && limit.position_min[j] < limit.position_max[j];
        }

        /// Target of "ramp the current acceleration out, then stop": the
        /// displacement of a phase at constant jerk that drives a to zero,
        /// followed by the jerk-limited stop from the velocity it leaves.
        double stopTarget(double q, double v, double a, double a_max, double j_max) noexcept
        {
            if (!(j_max > 0.0) || !std::isfinite(j_max) || !(a_max > 0.0))
            {
                return q;
            }
            const double t_ramp = std::abs(a) / j_max;
            const double sgn = (a >= 0.0) ? 1.0 : -1.0;
            const double v_after_ramp = v + 0.5 * sgn * a * a / j_max;
            const double d_ramp = v * t_ramp + sgn * a * a / (3.0 * j_max);
            return q + d_ramp + restStopDistance(v_after_ramp, a_max, j_max);
        }

    }  // namespace

    BackupPlan StoppableBackup::plan(const JointPosition& position, const JointPosition& velocity,
                                     const JointPosition& acceleration, const robot_model::JointLimit& limit) const
    {
        BackupPlan plan;
        if (!(config_.dt > 0.0) || !std::isfinite(config_.dt))
        {
            plan.message = "backup dt must be positive and finite";
            return plan;
        }
        if (!(config_.speed_scale > 0.0) || !(config_.speed_scale <= 1.0) || !std::isfinite(config_.speed_scale))
        {
            plan.message = "backup speed_scale must lie in (0, 1]";
            return plan;
        }

        JointPosition stop = position;
        for (size_t j = 0; j < kAxes; ++j)
        {
            if (!std::isfinite(position[j]) || !std::isfinite(velocity[j]) || !std::isfinite(acceleration[j]))
            {
                plan.message = "backup start state is not finite at joint " + std::to_string(j + 1);
                return plan;
            }
            if (position[j] < limit.position_min[j] || position[j] > limit.position_max[j])
            {
                plan.message = "backup start position is outside the box at joint " + std::to_string(j + 1);
                return plan;
            }
            if (!usable(limit, j))
            {
                stop[j] = position[j];
                continue;
            }
            // The start velocity / acceleration may sit a solver tolerance
            // outside its box; clamp that in instead of rejecting a state the
            // QP just committed.
            double v_start = velocity[j];
            double a_start = acceleration[j];
            if (limit.velocity_max[j] > 0.0)
            {
                const double vmax = limit.velocity_max[j];
                if (std::abs(v_start) > vmax * (1.0 + config_.start_box_tolerance))
                {
                    plan.message = "backup start velocity is outside the box at joint " + std::to_string(j + 1);
                    return plan;
                }
                v_start = std::clamp(v_start, -vmax, vmax);
            }
            if (limit.acceleration_max[j] > 0.0)
            {
                const double amax = limit.acceleration_max[j];
                if (std::abs(a_start) > amax * (1.0 + config_.start_box_tolerance))
                {
                    plan.message = "backup start acceleration is outside the box at joint " + std::to_string(j + 1);
                    return plan;
                }
                a_start = std::clamp(a_start, -amax, amax);
            }
            const double target =
                stopTarget(position[j], v_start, a_start, limit.acceleration_max[j], limit.jerk_max[j]);
            stop[j] = std::clamp(target, limit.position_min[j], limit.position_max[j]);
        }

        MirPlanOptions options;
        options.dt = config_.dt;
        options.speed_scale = config_.speed_scale;
        options.hold_seconds = 0.0;
        options.start_velocity = velocity;
        options.start_acceleration = acceleration;

        auto frames = mirPlanStates({position, stop}, limit, options);
        if (!frames)
        {
            plan.message = "MIR brake plan failed: " + frames.message;
            return plan;
        }

        plan.samples.reserve(frames.value.size());
        for (const auto& frame : frames.value)
        {
            NominalState sample;
            sample.position = frame.position;
            sample.velocity = frame.velocity;
            sample.acceleration = frame.acceleration;
            sample.jerk = frame.jerk;
            sample.time_s = frame.time_s;
            plan.samples.push_back(sample);
        }
        if (!plan.samples.empty())
        {
            plan.duration_s = plan.samples.back().time_s - plan.samples.front().time_s;
        }
        return validate(plan.samples, limit);
    }

    BackupPlan StoppableBackup::validate(const std::vector<NominalState>& samples,
                                         const robot_model::JointLimit& limit) const
    {
        BackupPlan plan;
        plan.samples = samples;
        if (samples.empty())
        {
            plan.message = "rollout has no samples";
            return plan;
        }
        if (!(config_.dt > 0.0) || !std::isfinite(config_.dt))
        {
            plan.message = "backup dt must be positive and finite";
            return plan;
        }
        plan.duration_s = samples.back().time_s - samples.front().time_s;
        if (!std::isfinite(plan.duration_s) || plan.duration_s < 0.0 || plan.duration_s > config_.max_duration_s)
        {
            plan.message = "rollout duration " + std::to_string(plan.duration_s) + " s exceeds the backup cap";
            return plan;
        }

        for (size_t i = 0; i < samples.size(); ++i)
        {
            const auto& sample = samples[i];
            for (size_t j = 0; j < kAxes; ++j)
            {
                if (!std::isfinite(sample.position[j]) || !std::isfinite(sample.velocity[j]) ||
                    !std::isfinite(sample.acceleration[j]) || !std::isfinite(sample.jerk[j]))
                {
                    plan.message = "non-finite rollout at sample " + std::to_string(i);
                    return plan;
                }
                if (sample.position[j] < limit.position_min[j] || sample.position[j] > limit.position_max[j])
                {
                    plan.message = "rollout leaves the position box at sample " + std::to_string(i);
                    return plan;
                }
                if (limit.velocity_max[j] > 0.0)
                {
                    plan.max_velocity_ratio =
                        std::max(plan.max_velocity_ratio, std::abs(sample.velocity[j]) / limit.velocity_max[j]);
                }
                if (limit.acceleration_max[j] > 0.0)
                {
                    plan.max_acceleration_ratio = std::max(
                        plan.max_acceleration_ratio, std::abs(sample.acceleration[j]) / limit.acceleration_max[j]);
                }
                if (limit.jerk_max[j] > 0.0)
                {
                    plan.max_jerk_ratio = std::max(plan.max_jerk_ratio, std::abs(sample.jerk[j]) / limit.jerk_max[j]);
                }
            }
            if (i > 0)
            {
                const double previous = samples[i - 1].time_s;
                if (i + 1 == samples.size())
                {
                    // Continuous sampling keeps the exact segment end, which
                    // may sit between grid points.
                    if (sample.time_s < previous || sample.time_s > previous + config_.dt * (1.0 + 1e-6))
                    {
                        plan.message = "rollout sample times do not follow the dt grid at sample " +
                                       std::to_string(i);
                        return plan;
                    }
                }
                else
                {
                    const double expected = samples.front().time_s + static_cast<double>(i) * config_.dt;
                    if (std::abs(sample.time_s - expected) > 1e-9 + 1e-6 * config_.dt)
                    {
                        plan.message = "rollout sample times do not follow the dt grid at sample " +
                                       std::to_string(i);
                        return plan;
                    }
                }
            }
        }

        const double tolerance = config_.rest_tolerance * (1.0 + config_.max_duration_s);
        for (size_t j = 0; j < kAxes; ++j)
        {
            if (std::abs(samples.back().velocity[j]) > tolerance ||
                std::abs(samples.back().acceleration[j]) > tolerance)
            {
                plan.message = "rollout does not end at rest (joint " + std::to_string(j + 1) + ")";
                return plan;
            }
        }
        if (plan.max_velocity_ratio > 1.0 + 1e-6 || plan.max_acceleration_ratio > 1.0 + 1e-6 ||
            plan.max_jerk_ratio > 1.0 + 1e-6)
        {
            plan.message = "rollout exceeds the kinematic boxes";
            return plan;
        }

        plan.valid = true;
        plan.message.clear();
        return plan;
    }

}  // namespace microi_mpc::reference
