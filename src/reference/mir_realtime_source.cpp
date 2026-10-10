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

        /// Limit the desired target derivatives to the nominal speed box.
        /// The committed command seed is never projected.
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
            planner_config.control_time_step = config.dt;
            switch (config.mode)
            {
                case MirTrackingMode::kDirect:
                case MirTrackingMode::kPredictiveFast:
                    planner_config.realtime.mode = microi_ruckig::RealtimeTrackingMode::Fast;
                    break;
                case MirTrackingMode::kPredictiveOptimized:
                    planner_config.realtime.mode = microi_ruckig::RealtimeTrackingMode::Optimized;
                    break;
                case MirTrackingMode::kPredictive:
                    planner_config.realtime.mode = microi_ruckig::RealtimeTrackingMode::Predictive;
                    break;
                default:
                    throw std::invalid_argument("invalid MIR tracking mode");
            }
            const bool direct = config.mode == MirTrackingMode::kDirect;
            planner_config.realtime.look_ahead_time = direct ? 0.0 : config.look_ahead_time;
            planner_config.realtime.adaptive_horizon = !direct && config.adaptive_horizon;
            planner_config.realtime.max_iterations = config.max_iterations;
            return planner_config;
        }
    };

    MirRealtimeSource::MirRealtimeSource(robot_model::JointLimit limit) : MirRealtimeSource(std::move(limit), Config{})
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
        if (config_.horizon <= 0)
        {
            throw std::invalid_argument("MirRealtimeSource horizon must be positive");
        }
        if (!std::isfinite(config_.look_ahead_time) || config_.look_ahead_time < 0.0)
        {
            throw std::invalid_argument("MirRealtimeSource look_ahead_time must be finite and non-negative");
        }
        if (config_.max_iterations <= 0)
        {
            throw std::invalid_argument("MirRealtimeSource max_iterations must be positive");
        }
        quietMirLoggerOnce();
        impl_ = std::make_unique<Impl>(limit_, config_);
    }

    MirRealtimeSource::~MirRealtimeSource() = default;

    void MirRealtimeSource::reset()
    {
        impl_->planner.resetRealtimeTracking();
        diagnostics_ = {};
    }

    Result<NominalWindow> MirRealtimeSource::trackTo(const JointPosition& target_position,
                                                     const JointPosition& target_velocity,
                                                     const JointPosition& target_acceleration,
                                                     const JointPosition& position, const JointPosition& velocity,
                                                     const JointPosition& acceleration, std::uint64_t sequence)
    {
        using Out = Result<NominalWindow>;
        diagnostics_ = {};
        if (!(config_.dt > 0.0) || !std::isfinite(config_.dt))
        {
            return Out::failure(ErrorCode::kInvalidArgument, "MirRealtimeSource dt must be positive and finite");
        }
        if (!(config_.speed_scale > 0.0) || !(config_.speed_scale <= 1.0) || !std::isfinite(config_.speed_scale))
        {
            return Out::failure(ErrorCode::kInvalidArgument, "MirRealtimeSource speed_scale must lie in (0, 1]");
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

        for (size_t j = 0; j < n; ++j)
        {
            if (!std::isfinite(target_position[j]) || !std::isfinite(position[j]))
            {
                return Out::failure(ErrorCode::kInvalidArgument,
                                    "MirRealtimeSource state must be finite at joint " + std::to_string(j + 1));
            }
        }

        // Ruckig's synchronization step returns ErrorSynchronizationCalculation
        // (P2PStatus::RuckigError) for a zero-displacement input whose seed
        // velocity and acceleration are round-off sized but nonzero -- exactly
        // the state a QP leaves on an axis resting at its target. Snap the
        // *seed* to exact rest at the target: the committed command is
        // untouched and the nominal correction is orders of magnitude below any
        // physical threshold. The guard only fires when seed and target are the
        // same point and both are at rest.
        constexpr double kSeedRestEps = 1e-9;
        Eigen::VectorXd seed_position = toVec(position, 1.0, n);
        Eigen::VectorXd seed_v = current_v;
        Eigen::VectorXd seed_a = current_a;
        bool seed_at_target_at_rest = true;
        for (size_t j = 0; j < n && seed_at_target_at_rest; ++j)
        {
            seed_at_target_at_rest =
                std::abs(position[j] - target_position[j]) <= kSeedRestEps && std::abs(velocity[j]) <= kSeedRestEps &&
                std::abs(acceleration[j]) <= kSeedRestEps && std::abs(target_velocity[j]) <= kSeedRestEps &&
                std::abs(target_acceleration[j]) <= kSeedRestEps;
        }
        if (seed_at_target_at_rest)
        {
            seed_position = toVec(target_position, 1.0, n);
            seed_v.setZero();
            seed_a.setZero();
        }

        try
        {
            microi_ruckig::RealtimeGoal goal;
            goal.target = microi_ruckig::WaypointState(toVec(target_position, 1.0, n), target_v, target_a);

            microi_ruckig::RealtimeUpdateRequest request;
            request.current = microi_ruckig::WaypointState(seed_position, seed_v, seed_a);

            impl_->planner.setRealtimeGoal(goal);
            auto update = impl_->planner.update(request);
            if (!update.ok())
            {
                return Out::failure(
                    ErrorCode::kSolverFailed,
                    "MIR realtime update failed (status " + std::to_string(static_cast<int>(update.status)) + ")");
            }

            NominalWindow window;
            window.dt = config_.dt;
            window.sequence = sequence;
            const auto samples = static_cast<size_t>(config_.horizon) + 1;
            window.samples.reserve(samples);
            std::vector<double> q(n), v(n), a(n), j(n);
            size_t section = 0;
            for (size_t k = 0; k < samples; ++k)
            {
                NominalState state;
                state.time_s = static_cast<double>(k) * config_.dt;
                update.trajectory.at_time(state.time_s, q, v, a, j, section);
                for (size_t axis = 0; axis < n; ++axis)
                {
                    state.position[axis] = q[axis];
                    state.velocity[axis] = v[axis];
                    state.acceleration[axis] = a[axis];
                    state.jerk[axis] = j[axis];
                }
                window.samples.push_back(state);
            }
            diagnostics_.valid = true;
            diagnostics_.control_time_step_s = config_.dt;
            diagnostics_.prediction_time_s = update.selected_prediction_time;
            diagnostics_.segment_duration_s = update.segment_duration;
            for (size_t axis = 0; axis < n; ++axis)
                diagnostics_.predicted_position[axis] = update.predicted_target.position[axis];
            return Out::success(std::move(window));
        }
        catch (const std::exception& e)
        {
            return Out::failure(ErrorCode::kSolverFailed, std::string("MIR realtime tracking failed: ") + e.what());
        }
    }

}  // namespace microi_mpc::reference
