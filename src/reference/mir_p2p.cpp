#include "microi_mpc/reference/mir_p2p.h"

#include <microi_ruckig/logger.h>
#include <microi_ruckig/microi_ruckig.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <string>

namespace microi_mpc::reference
{

    namespace
    {
        constexpr size_t kAxes = constants::kNumArmAxes;
        constexpr auto kAxesIndex = static_cast<Eigen::Index>(kAxes);

        /// MIR's logger defaults to INFO and prints an init banner for every
        /// planner it constructs. This is the only place that constructs one,
        /// and the cabinet path constructs one per TrajectorySegment, so at the
        /// 16 ms segment that banner is ~62 lines a second on stdout and in the
        /// daily log file -- enough to matter next to the send loop's own trace.
        /// WARN keeps the failures and drops the rest.
        ///
        /// Skipped when MICROI_RUCKIG_LOG_LEVEL is set: Logger's constructor
        /// has already honoured it, and there is no getter to read the level
        /// back, so the environment variable is the only way to tell a caller's
        /// explicit choice from the library default. Done once, at first plan,
        /// rather than at static-init time, so merely linking microi_mpc
        /// does not reconfigure a host application's logger.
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

        /// First kAxes entries of a JointPosition, optionally scaled.
        Eigen::VectorXd toVec(const JointPosition& values, double scale)
        {
            Eigen::VectorXd v(kAxesIndex);
            for (size_t j = 0; j < kAxes; ++j)
            {
                v[static_cast<Eigen::Index>(j)] = values[j] * scale;
            }
            return v;
        }

        JointPosition toJoint(const Eigen::MatrixXd& positions, Eigen::Index column)
        {
            JointPosition q{};
            for (size_t j = 0; j < kAxes; ++j)
            {
                q[j] = positions(static_cast<Eigen::Index>(j), column);
            }
            return q;
        }

        /// Some MIR builds leave the jerk matrix empty when nothing asks for
        /// it; a missing derivative is reported as zero rather than read out
        /// of bounds.
        JointPosition toJointOrZero(const Eigen::MatrixXd& values, Eigen::Index column)
        {
            if (values.rows() < kAxesIndex || column >= values.cols())
            {
                return JointPosition{};
            }
            return toJoint(values, column);
        }

        /// The limits MIR is handed must define a usable box on every axis, or
        /// the planner either rejects the problem or returns a degenerate
        /// profile that the tracking layer cannot follow.
        Result<void> validateLimit(const robot_model::JointLimit& limit)
        {
            for (size_t j = 0; j < kAxes; ++j)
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

        Result<void> validateOptions(const std::vector<JointPosition>& waypoints, const MirPlanOptions& options)
        {
            if (waypoints.size() < 2)
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument, "mirPlan needs at least two waypoints (got " +
                                                                              std::to_string(waypoints.size()) + ")");
            }
            if (!(options.dt > 0.0) || !std::isfinite(options.dt))
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "dt must be positive and finite (got " + std::to_string(options.dt) + ")");
            }
            if (!(options.speed_scale > 0.0) || !(options.speed_scale <= 1.0))
            {
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    "speed_scale must lie in (0, 1] (got " + std::to_string(options.speed_scale) + ")");
            }
            if (!(options.hold_seconds >= 0.0) || !std::isfinite(options.hold_seconds))
            {
                return Result<void>::failure(
                    ErrorCode::kInvalidArgument,
                    "hold_seconds must be non-negative (got " + std::to_string(options.hold_seconds) + ")");
            }
            for (size_t j = 0; j < kAxes; ++j)
            {
                if (!std::isfinite(options.start_velocity[j]) || !std::isfinite(options.start_acceleration[j]))
                {
                    return Result<void>::failure(
                        ErrorCode::kInvalidArgument,
                        "start velocity and acceleration must be finite (axis " + std::to_string(j + 1) + ")");
                }
                if (!std::isfinite(options.goal_velocity[j]) || !std::isfinite(options.goal_acceleration[j]))
                {
                    return Result<void>::failure(
                        ErrorCode::kInvalidArgument,
                        "goal velocity and acceleration must be finite (axis " + std::to_string(j + 1) + ")");
                }
            }
            // The dwell repeats the last waypoint at rest, so dwelling on a
            // moving goal would put a velocity step at the splice.
            if (options.hold_seconds > 0.0)
            {
                for (size_t j = 0; j < kAxes; ++j)
                {
                    if (options.goal_velocity[j] != 0.0 || options.goal_acceleration[j] != 0.0)
                    {
                        return Result<void>::failure(ErrorCode::kInvalidArgument, "hold_seconds needs a goal at rest");
                    }
                }
            }
            return Result<void>::success();
        }

        /// MIR rejects a boundary state that sits outside the (possibly scaled)
        /// box. A receding plan can arrive there when the last command used
        /// more of the unscaled limits than this plan is allowed, so the state
        /// is projected in rather than failing the step.
        void clampStateToBox(Eigen::VectorXd& velocity, Eigen::VectorXd& acceleration,
                             const robot_model::JointLimit& limit, double speed_scale)
        {
            for (size_t j = 0; j < kAxes; ++j)
            {
                const auto ax = static_cast<Eigen::Index>(j);
                const double vmax = limit.velocity_max[j] * speed_scale;
                const double amax = limit.acceleration_max[j] * speed_scale * speed_scale;
                velocity[ax] = std::clamp(velocity[ax], -vmax, vmax);
                acceleration[ax] = std::clamp(acceleration[ax], -amax, amax);
            }
        }

        /// q / v / a stay exactly as written. Intermediate waypoints are rest;
        /// the two endpoints take the caller's states. MIR would retune both
        /// velocity and acceleration by default, so all three optimize flags
        /// are cleared and MIR stays a pure interpolator.
        microi_ruckig::WaypointPath makePath(const std::vector<JointPosition>& waypoints_rad,
                                             const Eigen::VectorXd& start_velocity,
                                             const Eigen::VectorXd& start_acceleration,
                                             const Eigen::VectorXd& goal_velocity,
                                             const Eigen::VectorXd& goal_acceleration)
        {
            const Eigen::VectorXd rest = Eigen::VectorXd::Zero(kAxesIndex);
            const size_t last = waypoints_rad.size() - 1;
            microi_ruckig::WaypointPath path;
            path.waypoints.reserve(waypoints_rad.size());
            for (size_t i = 0; i < waypoints_rad.size(); ++i)
            {
                const Eigen::VectorXd* velocity = &rest;
                const Eigen::VectorXd* acceleration = &rest;
                if (i == 0)
                {
                    velocity = &start_velocity;
                    acceleration = &start_acceleration;
                }
                else if (i == last)
                {
                    velocity = &goal_velocity;
                    acceleration = &goal_acceleration;
                }
                microi_ruckig::WaypointState waypoint(toVec(waypoints_rad[i], 1.0), *velocity, *acceleration);
                waypoint.optimize_position = false;
                waypoint.optimize_velocity = false;
                waypoint.optimize_acceleration = false;
                path.waypoints.push_back(std::move(waypoint));
            }
            return path;
        }

        /// Plan and sample once, keeping MIR's own derivatives. Truncation by
        /// max_frames happens here; the hold is a caller-level concern.
        Result<std::vector<MirFrame>> planFrames(const std::vector<JointPosition>& waypoints_rad,
                                                 const robot_model::JointLimit& limit, const MirPlanOptions& options)
        {
            using Out = Result<std::vector<MirFrame>>;

            if (auto valid = validateOptions(waypoints_rad, options); !valid)
            {
                return Out::failure(valid.code, std::move(valid.message));
            }
            if (auto valid = validateLimit(limit); !valid)
            {
                return Out::failure(valid.code, std::move(valid.message));
            }
            if (!std::isfinite(options.minimum_duration_s))
            {
                return Out::failure(ErrorCode::kInvalidArgument, "minimum_duration_s must be finite (got " +
                                                                     std::to_string(options.minimum_duration_s) + ")");
            }
            if (options.minimum_duration_s > 0.0 && waypoints_rad.size() > 2)
            {
                return Out::failure(ErrorCode::kInvalidArgument,
                                    "minimum_duration_s only applies to two-waypoint plans (got " +
                                        std::to_string(waypoints_rad.size()) + " waypoints)");
            }

            const double s = options.speed_scale;
            std::vector<MirFrame> frames;

            try
            {
                quietMirLoggerOnce();

                microi_ruckig::PlannerConfig config;
                config.sampling_time_step = options.dt;
                if (options.minimum_duration_s > 0.0)
                {
                    config.minimum_duration = options.minimum_duration_s;
                }
                microi_ruckig::MicroiRuckig planner(toVec(limit.position_min, 1.0), toVec(limit.position_max, 1.0),
                                                    toVec(limit.velocity_max, s), toVec(limit.acceleration_max, s * s),
                                                    toVec(limit.jerk_max, s * s * s), config);

                Eigen::VectorXd start_velocity = toVec(options.start_velocity, 1.0);
                Eigen::VectorXd start_acceleration = toVec(options.start_acceleration, 1.0);
                clampStateToBox(start_velocity, start_acceleration, limit, s);

                Eigen::VectorXd goal_velocity = toVec(options.goal_velocity, 1.0);
                Eigen::VectorXd goal_acceleration = toVec(options.goal_acceleration, 1.0);
                clampStateToBox(goal_velocity, goal_acceleration, limit, s);

                const auto path =
                    makePath(waypoints_rad, start_velocity, start_acceleration, goal_velocity, goal_acceleration);
                const auto segments = planner.plan(path);
                const auto sampled = planner.sampleTrajectorySegments(options.dt, segments);

                const auto sampled_cols = static_cast<size_t>(sampled.positions.cols());
                const size_t keep =
                    (options.max_frames > 0) ? std::min(sampled_cols, options.max_frames) : sampled_cols;
                frames.reserve(keep);
                for (size_t k = 0; k < keep; ++k)
                {
                    const auto col = static_cast<Eigen::Index>(k);
                    MirFrame frame;
                    frame.time_s = (k < sampled.times.size()) ? sampled.times[k] : static_cast<double>(k) * options.dt;
                    frame.position_rad = toJoint(sampled.positions, col);
                    frame.velocity_rad_s = toJointOrZero(sampled.velocities, col);
                    frame.acceleration_rad_s2 = toJointOrZero(sampled.accelerations, col);
                    frame.jerk_rad_s3 = toJointOrZero(sampled.jerks, col);
                    frames.push_back(frame);
                }
            }
            catch (const std::exception& e)
            {
                return Out::failure(ErrorCode::kSolverFailed, std::string("MIR planning failed: ") + e.what());
            }
            return Out::success(std::move(frames));
        }
    }  // namespace

    Result<std::vector<MirFrame>> mirPlanStates(const std::vector<JointPosition>& waypoints_rad,
                                                const robot_model::JointLimit& limit, const MirPlanOptions& options)
    {
        using Out = Result<std::vector<MirFrame>>;

        auto planned = planFrames(waypoints_rad, limit, options);
        if (!planned)
        {
            return planned;
        }
        auto frames = std::move(planned.value);

        // A truncated window is a preview, not a finished profile: appending
        // the goal would put a step at the splice.
        bool reached_end = !frames.empty();
        for (size_t j = 0; reached_end && j < kAxes; ++j)
        {
            reached_end = std::abs(frames.back().position_rad[j] - waypoints_rad.back()[j]) <= 1e-9;
        }
        if (reached_end)
        {
            const auto hold = static_cast<size_t>(std::lround(options.hold_seconds / options.dt));
            double t = frames.back().time_s;
            for (size_t k = 0; k < hold; ++k)
            {
                MirFrame frame;
                t += options.dt;
                frame.time_s = t;
                frame.position_rad = waypoints_rad.back();
                frames.push_back(frame);
            }
        }
        if (frames.empty())
        {
            MirFrame frame;
            frame.position_rad = waypoints_rad.back();
            frames.push_back(frame);
        }
        return Out::success(std::move(frames));
    }

    Result<std::vector<JointPosition>> mirPlan(const std::vector<JointPosition>& waypoints_rad,
                                               const robot_model::JointLimit& limit, const MirPlanOptions& options)
    {
        using Out = Result<std::vector<JointPosition>>;

        auto planned = planFrames(waypoints_rad, limit, options);
        if (!planned)
        {
            return Out::failure(planned.code, std::move(planned.message));
        }

        std::vector<JointPosition> traj;
        traj.reserve(planned.value.size() + static_cast<size_t>(std::lround(options.hold_seconds / options.dt)));
        for (const auto& frame : planned.value)
        {
            traj.push_back(frame.position_rad);
        }

        // A truncated window is a preview, not a finished profile: appending
        // the goal would put a step at the splice. Hold only when the sample
        // actually reached the last waypoint.
        bool reached_end = !traj.empty();
        for (size_t j = 0; reached_end && j < kAxes; ++j)
        {
            reached_end = std::abs(traj.back()[j] - waypoints_rad.back()[j]) <= 1e-9;
        }
        if (reached_end)
        {
            traj.insert(traj.end(), static_cast<size_t>(std::lround(options.hold_seconds / options.dt)),
                        waypoints_rad.back());
        }
        if (traj.empty())
        {
            // Zero displacement with no dwell asked for. One frame still beats an
            // empty reference, which a tracker reads as "no reference at all".
            traj.push_back(waypoints_rad.back());
        }
        return Out::success(std::move(traj));
    }

}  // namespace microi_mpc::reference
