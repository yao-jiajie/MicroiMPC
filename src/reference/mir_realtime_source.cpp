#include "microi_mpc/reference/mir_realtime_source.h"

#include <microi_ruckig/logger.h>
#include <microi_ruckig/microi_ruckig.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace microi_mpc::reference
{

    namespace
    {

        /// Same one-shot logger quieting as mir_p2p.cpp: MIR prints an init
        /// banner per planner otherwise, and the realtime source may be the
        /// first MIR user in the process. Honour an explicit
        /// MICROI_RUCKIG_LOG_LEVEL and do it once.
        void quietMirLoggerOnce()
        {
            static std::once_flag once;
            std::call_once(once,
                           []
                           {
                               if (std::getenv("MICROI_RUCKIG_LOG_LEVEL") == nullptr)
                               {
                                   microi_ruckig::Logger::getInstance().setLevel(microi_ruckig::LogLevel::WARN);
                               }
                           });
        }

        /// First n axes of a JointPosition, optionally scaled.
        Eigen::VectorXd toVec(const JointPosition& values, double scale, size_t n)
        {
            Eigen::VectorXd v(static_cast<Eigen::Index>(n));
            for (size_t j = 0; j < n; ++j)
            {
                v[static_cast<Eigen::Index>(j)] = values[j] * scale;
            }
            return v;
        }

        /// Limit entries must define a usable box on every axis.
        Result<void> validateLimit(const robot_model::JointLimit& limit)
        {
            for (size_t j = 0; j < limit.dof; ++j)
            {
                const double v = limit.velocity_max[j];
                const double a = limit.acceleration_max[j];
                const double jk = limit.jerk_max[j];
                if (!(v > 0.0) || !std::isfinite(v) || !(a > 0.0) || !std::isfinite(a) || !(jk > 0.0) ||
                    !std::isfinite(jk))
                {
                    return Result<void>::failure(
                        ErrorCode::kInvalidArgument,
                        "axis " + std::to_string(j) + " needs finite positive velocity, acceleration and jerk limits");
                }
                if (!(limit.position_min[j] < limit.position_max[j]))
                {
                    return Result<void>::failure(ErrorCode::kInvalidArgument,
                                                 "axis " + std::to_string(j) + " has an empty position box");
                }
            }
            return Result<void>::success();
        }

        /// A live command state can sit a solver tolerance outside the scaled
        /// box; project it in rather than failing the tracking cycle.
        void clampStateToBox(Eigen::VectorXd& velocity, Eigen::VectorXd& acceleration,
                             const robot_model::JointLimit& limit, double speed_scale)
        {
            for (size_t j = 0; j < limit.dof; ++j)
            {
                const auto ax = static_cast<Eigen::Index>(j);
                const double vmax = limit.velocity_max[j] * speed_scale;
                const double amax = limit.acceleration_max[j] * speed_scale * speed_scale;
                velocity[ax] = std::clamp(velocity[ax], -vmax, vmax);
                acceleration[ax] = std::clamp(acceleration[ax], -amax, amax);
            }
        }

        microi_ruckig::SamplingResult sampleTrajectory(microi_ruckig::MicroiRuckig& planner, double dt,
                                                       microi_ruckig::RuckigTrajectory trajectory)
        {
            std::vector<microi_ruckig::RuckigTrajectory> segments;
            segments.push_back(std::move(trajectory));
            return planner.sampleTrajectorySegments(dt, segments, microi_ruckig::SamplingMode::Continuous);
        }

        JointPosition toJoint(const Eigen::MatrixXd& values, Eigen::Index column, size_t n)
        {
            JointPosition q{};
            for (size_t j = 0; j < n; ++j)
            {
                q[j] = values(static_cast<Eigen::Index>(j), column);
            }
            return q;
        }

        /// Some MIR builds leave the jerk matrix empty when nothing asks for
        /// it; a missing derivative is reported as zero rather than read out
        /// of bounds.
        JointPosition toJointOrZero(const Eigen::MatrixXd& values, Eigen::Index column, size_t n)
        {
            if (values.rows() < static_cast<Eigen::Index>(n) || column >= values.cols())
            {
                return JointPosition{};
            }
            return toJoint(values, column, n);
        }

    }  // namespace

    struct MirRealtimeSource::Impl
    {
        microi_ruckig::MicroiRuckig planner;

        Impl(const robot_model::JointLimit& limit, const MirRealtimeSource::Config& config)
            : planner(toVec(limit.position_min, 1.0, limit.dof), toVec(limit.position_max, 1.0, limit.dof),
                      toVec(limit.velocity_max, config.speed_scale, limit.dof),
                      toVec(limit.acceleration_max, config.speed_scale * config.speed_scale, limit.dof),
                      toVec(limit.jerk_max, config.speed_scale * config.speed_scale * config.speed_scale, limit.dof),
                      makePlannerConfig(limit, config))
        {
        }

        static microi_ruckig::PlannerConfig makePlannerConfig(const robot_model::JointLimit&,
                                                             const MirRealtimeSource::Config& config)
        {
            microi_ruckig::PlannerConfig planner_config;
            planner_config.sampling_time_step = config.dt;
            planner_config.realtime.mode = config.optimized ? microi_ruckig::RealtimeTrackingMode::Optimized
                                                           : microi_ruckig::RealtimeTrackingMode::Fast;
            planner_config.realtime.reactiveness = config.reactiveness;
            planner_config.realtime.look_ahead_cycles = std::max(1, config.look_ahead_cycles);
            return planner_config;
        }
    };

    MirRealtimeSource::MirRealtimeSource(robot_model::JointLimit limit)
        : MirRealtimeSource(std::move(limit), Config{})
    {
    }

    MirRealtimeSource::MirRealtimeSource(robot_model::JointLimit limit, Config config)
        : limit_(std::move(limit)), config_(config)
    {
        // MIR needs a positive sampling step at construction time; catching it
        // here gives one clear message instead of MIR's internal error.
        if (!(config_.dt > 0.0) || !std::isfinite(config_.dt))
        {
            throw std::invalid_argument("MirRealtimeSource dt must be positive and finite");
        }
        quietMirLoggerOnce();
        impl_ = std::make_unique<Impl>(limit_, config_);
    }

    MirRealtimeSource::~MirRealtimeSource() = default;

    void MirRealtimeSource::reset()
    {
        impl_->planner.resetRealtimeTracking();
    }

    Result<NominalWindow> MirRealtimeSource::trackTo(const JointPosition& target_position,
                                                     const JointPosition& target_velocity,
                                                     const JointPosition& target_acceleration,
                                                     const JointPosition& position, const JointPosition& velocity,
                                                     const JointPosition& acceleration, std::uint64_t sequence)
    {
        using Out = Result<NominalWindow>;
        if (!(config_.dt > 0.0) || !std::isfinite(config_.dt))
        {
            return Out::failure(ErrorCode::kInvalidArgument, "MirRealtimeSource dt must be positive and finite");
        }
        if (!(config_.speed_scale > 0.0) || !(config_.speed_scale <= 1.0) || !std::isfinite(config_.speed_scale))
        {
            return Out::failure(ErrorCode::kInvalidArgument,
                                "MirRealtimeSource speed_scale must lie in (0, 1]");
        }
        if (auto valid = validateLimit(limit_); !valid)
        {
            return Out::failure(valid.code, std::move(valid.message));
        }

        const size_t n = limit_.dof;
        Eigen::VectorXd target_v = toVec(target_velocity, 1.0, n);
        Eigen::VectorXd target_a = toVec(target_acceleration, 1.0, n);
        Eigen::VectorXd current_v = toVec(velocity, 1.0, n);
        Eigen::VectorXd current_a = toVec(acceleration, 1.0, n);
        clampStateToBox(target_v, target_a, limit_, config_.speed_scale);
        clampStateToBox(current_v, current_a, limit_, config_.speed_scale);

        for (size_t j = 0; j < n; ++j)
        {
            if (!std::isfinite(target_position[j]) || !std::isfinite(position[j]))
            {
                return Out::failure(ErrorCode::kInvalidArgument,
                                    "MirRealtimeSource state must be finite at joint " + std::to_string(j + 1));
            }
        }

        try
        {
            microi_ruckig::RealtimeGoal goal;
            goal.target = microi_ruckig::WaypointState(toVec(target_position, 1.0, n), target_v, target_a);

            microi_ruckig::RealtimeUpdateRequest request;
            request.current = microi_ruckig::WaypointState(toVec(position, 1.0, n), current_v, current_a);

            impl_->planner.setRealtimeGoal(goal);
            auto update = impl_->planner.update(request);
            if (!update.ok())
            {
                return Out::failure(ErrorCode::kSolverFailed,
                                    "MIR realtime update failed (status " +
                                        std::to_string(static_cast<int>(update.status)) + ")");
            }

            auto sampled = sampleTrajectory(impl_->planner, config_.dt, std::move(update.trajectory));
            const auto columns = static_cast<size_t>(sampled.positions.cols());
            if (columns == 0)
            {
                return Out::failure(ErrorCode::kSolverFailed, "MIR realtime update returned no samples");
            }
            const size_t keep = (config_.max_frames > 0) ? std::min(columns, config_.max_frames) : columns;

            NominalWindow window;
            window.dt = config_.dt;
            window.sequence = sequence;
            // Left at zero: the mailbox stamps its own monotonic clock so age
            // has one basis.
            window.source_time_s = 0.0;
            window.samples.reserve(keep);
            for (size_t k = 0; k < keep; ++k)
            {
                const auto col = static_cast<Eigen::Index>(k);
                NominalState state;
                state.time_s = (k < sampled.times.size()) ? sampled.times[k] : static_cast<double>(k) * config_.dt;
                state.position = toJoint(sampled.positions, col, n);
                state.velocity = toJointOrZero(sampled.velocities, col, n);
                state.acceleration = toJointOrZero(sampled.accelerations, col, n);
                state.jerk = toJointOrZero(sampled.jerks, col, n);
                window.samples.push_back(state);
            }
            return Out::success(std::move(window));
        }
        catch (const std::exception& e)
        {
            return Out::failure(ErrorCode::kSolverFailed, std::string("MIR realtime tracking failed: ") + e.what());
        }
    }

}  // namespace microi_mpc::reference
