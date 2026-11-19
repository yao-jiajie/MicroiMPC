#include "microi_mpc/robot_model/robot_model_adapter.h"

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

#include <cmath>
#include <stdexcept>

namespace microi_mpc::robot_model
{

    RobotModelAdapter::RobotModelAdapter() : joint_limit_(getJbtC12aDefaultLimits()) {}

    RobotModelAdapter::~RobotModelAdapter() = default;

    namespace
    {
        std::shared_ptr<mora::SpecialRobot> makeSpecialRobot(const std::string &urdf_file)
        {
            return std::make_shared<mora::SpecialRobot>(urdf_file, mora::CollisionModelType::kMixGroup, 0u, false,
                                                        false);
        }

        JointLimit loadedLimits(const std::vector<std::shared_ptr<mora::SpecialRobot>> &robots)
        {
            JointLimit limit{};
            limit.dof = 0;
            for (const auto &robot : robots)
            {
                const auto count = robot->GetDOF();
                if (count == 0 || limit.dof + count > constants::kMaxAxes)
                    throw std::invalid_argument("loaded robot exceeds joint storage capacity");
                const auto &position = robot->GetJointLimits();
                const auto velocity = robot->GetJointMaxVelocity();
                const auto acceleration = robot->GetJointMaxAcceleration();
                const auto jerk = robot->GetJointMaxJerk();
                if (position.first.size() < static_cast<Eigen::Index>(count) ||
                    position.second.size() < static_cast<Eigen::Index>(count) ||
                    velocity.size() < static_cast<Eigen::Index>(count) ||
                    acceleration.size() < static_cast<Eigen::Index>(count) ||
                    jerk.size() < static_cast<Eigen::Index>(count))
                    throw std::invalid_argument("loaded URDF has incomplete joint limits");
                for (std::size_t axis = 0; axis < count; ++axis)
                {
                    const auto index = static_cast<Eigen::Index>(axis);
                    const double lower = position.first[index], upper = position.second[index];
                    const double v = velocity[index], a = acceleration[index], j = jerk[index];
                    if (!std::isfinite(lower) || !std::isfinite(upper) || lower >= upper ||
                        !std::isfinite(v) || v <= 0 || !std::isfinite(a) || a <= 0 ||
                        !std::isfinite(j) || j <= 0)
                        throw std::invalid_argument("loaded URDF requires finite ordered q bounds and positive v/a/j");
                    const auto output = limit.dof + axis;
                    limit.position_min[output] = lower;
                    limit.position_max[output] = upper;
                    limit.velocity_max[output] = v;
                    limit.acceleration_max[output] = a;
                    limit.jerk_max[output] = j;
                }
                limit.dof += count;
            }
            return limit;
        }
    }  // namespace

    Result<void> RobotModelAdapter::loadFromUrdf(const std::string &urdf_file)
    {
        try
        {
            std::vector<std::shared_ptr<mora::SpecialRobot>> robots{makeSpecialRobot(urdf_file)};
            const auto model_dof = robots.front()->GetDOF();
            if (model_dof == 0 || model_dof > constants::kMaxAxes)
                throw std::invalid_argument("loaded robot exceeds joint storage capacity");
            const bool keep_limits = joint_limits_explicit_ && joint_limit_.dof == model_dof;
            const auto limits = keep_limits ? joint_limit_ : loadedLimits(robots);
            mora_robots_ = std::move(robots);
            model_dof_ = model_dof;
            joint_limit_ = limits;
            joint_limits_explicit_ = keep_limits;
            return Result<void>::success();
        }
        catch (const std::exception &e)
        {
            return Result<void>::failure(ErrorCode::kModelError, e.what());
        }
    }

    Result<void> RobotModelAdapter::loadDualFromUrdf(const std::string &urdf_file_a, const std::string &urdf_file_b)
    {
        try
        {
            auto robot_a = makeSpecialRobot(urdf_file_a);
            auto robot_b = makeSpecialRobot(urdf_file_b);
            const size_t dof_a = robot_a->GetDOF();
            const size_t dof_b = robot_b->GetDOF();
            if (dof_a + dof_b > constants::kMaxAxes)
            {
                return Result<void>::failure(ErrorCode::kInvalidArgument,
                                             "dual-arm model needs " + std::to_string(dof_a + dof_b) +
                                                 " axes, kMaxAxes is " + std::to_string(constants::kMaxAxes));
            }
            std::vector<std::shared_ptr<mora::SpecialRobot>> robots{robot_a, robot_b};
            const auto model_dof = dof_a + dof_b;
            const bool keep_limits = joint_limits_explicit_ && joint_limit_.dof == model_dof;
            const auto limits = keep_limits ? joint_limit_ : loadedLimits(robots);
            mora_robots_ = std::move(robots);
            model_dof_ = model_dof;
            joint_limit_ = limits;
            joint_limits_explicit_ = keep_limits;
            return Result<void>::success();
        }
        catch (const std::exception &e)
        {
            return Result<void>::failure(ErrorCode::kModelError, e.what());
        }
    }

    bool RobotModelAdapter::hasMoraModel() const noexcept { return !mora_robots_.empty() && mora_robots_.front(); }

    JointPosition RobotModelAdapter::commandToModel(const JointPosition &command_rad) const
    {
        if (mora_robots_.empty())
        {
            return command_rad;
        }
        // SpecialRobot TP helpers historically take "TP" radians; for C12A
        // command == model when the URDF defines no coupling. A unified
        // dual-arm vector converts each arm's block independently.
        JointPosition out{};
        size_t offset = 0;
        for (const auto &robot : mora_robots_)
        {
            const size_t arm_dof = robot->GetDOF();
            mora::JointArray tp_rad(static_cast<Eigen::Index>(arm_dof));
            for (size_t i = 0; i < arm_dof; ++i)
            {
                tp_rad[static_cast<Eigen::Index>(i)] = command_rad[offset + i];
            }
            const mora::JointArray real_rad = robot->ConvertTPToRealJoints(tp_rad);
            for (size_t i = 0; i < arm_dof && offset + i < out.size(); ++i)
            {
                out[offset + i] = real_rad[static_cast<Eigen::Index>(i)];
            }
            offset += arm_dof;
        }
        return out;
    }

    JointPosition RobotModelAdapter::modelToCommand(const JointPosition &model_rad) const
    {
        if (mora_robots_.empty())
        {
            return model_rad;
        }
        JointPosition out{};
        size_t offset = 0;
        for (const auto &robot : mora_robots_)
        {
            const size_t arm_dof = robot->GetDOF();
            mora::JointArray real(static_cast<Eigen::Index>(arm_dof));
            for (size_t i = 0; i < arm_dof; ++i)
            {
                real[static_cast<Eigen::Index>(i)] = model_rad[offset + i];
            }
            const mora::JointArray tp_rad = robot->ConvertRealToTPJoints(real);
            for (size_t i = 0; i < arm_dof && offset + i < out.size(); ++i)
            {
                out[offset + i] = tp_rad[static_cast<Eigen::Index>(i)];
            }
            offset += arm_dof;
        }
        return out;
    }

}  // namespace microi_mpc::robot_model
