#include "microi_mpc/robot_model/robot_model_adapter.h"

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

namespace microi_mpc::robot_model
{

    RobotModelAdapter::RobotModelAdapter() : joint_limit_(getJbtC12aDefaultLimits()) {}

    RobotModelAdapter::~RobotModelAdapter() = default;

    namespace
    {
        std::shared_ptr<mora::SpecialRobot> makeSpecialRobot(const std::string &urdf_file)
        {
            return std::make_shared<mora::SpecialRobot>(urdf_file, mora::CollisionModelType::kConvexHull, 0u, false,
                                                        false);
        }
    }  // namespace

    Result<void> RobotModelAdapter::loadFromUrdf(const std::string &urdf_file)
    {
        try
        {
            mora_robots_.clear();
            mora_robots_.push_back(makeSpecialRobot(urdf_file));
            model_dof_ = mora_robots_.front()->GetDOF();
            if (joint_limit_.dof != model_dof_)
            {
                joint_limit_ = getJbtC12aDefaultLimits();
            }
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
            mora_robots_.clear();
            mora_robots_.push_back(robot_a);
            mora_robots_.push_back(robot_b);
            model_dof_ = dof_a + dof_b;
            // Keep a caller-provided limit (mixed pair) when it already
            // matches the loaded dof; otherwise install the matching default
            // box, so a stale single-arm limit cannot survive a dual load.
            if (joint_limit_.dof != model_dof_)
            {
                joint_limit_ = getJbtC12aDualDefaultLimits();
                joint_limit_.dof = model_dof_;
            }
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
