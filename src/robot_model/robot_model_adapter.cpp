#include "microi_mpc/robot_model/robot_model_adapter.h"

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

namespace microi_mpc::robot_model
{

    RobotModelAdapter::RobotModelAdapter() : joint_limit_(getJbtC12aDefaultLimits()) {}

    RobotModelAdapter::~RobotModelAdapter() = default;

    Result<void> RobotModelAdapter::loadFromUrdf(const std::string &urdf_file)
    {
        try
        {
            mora_robot_ = std::make_shared<mora::SpecialRobot>(urdf_file, mora::CollisionModelType::kConvexHull, 0u,
                                                               false, false);
            return Result<void>::success();
        }
        catch (const std::exception &e)
        {
            return Result<void>::failure(ErrorCode::kModelError, e.what());
        }
    }

    bool RobotModelAdapter::hasMoraModel() const noexcept { return mora_robot_ != nullptr; }

    JointPosition RobotModelAdapter::commandToModel(const JointPosition &command_rad) const
    {
        if (mora_robot_)
        {
            // SpecialRobot TP helpers historically take "TP" radians; for C12A
            // command == model when the URDF defines no coupling.
            mora::JointArray tp_rad(constants::kNumArmAxes);
            for (size_t i = 0; i < constants::kNumArmAxes; ++i)
            {
                tp_rad[static_cast<Eigen::Index>(i)] = command_rad[i];
            }
            const mora::JointArray real_rad = mora_robot_->ConvertTPToRealJoints(tp_rad);
            JointPosition out{};
            for (size_t i = 0; i < constants::kNumArmAxes; ++i)
            {
                out[i] = real_rad[static_cast<Eigen::Index>(i)];
            }
            return out;
        }
        return command_rad;
    }

    JointPosition RobotModelAdapter::modelToCommand(const JointPosition &model_rad) const
    {
        if (mora_robot_)
        {
            mora::JointArray real(constants::kNumArmAxes);
            for (size_t i = 0; i < constants::kNumArmAxes; ++i)
            {
                real[static_cast<Eigen::Index>(i)] = model_rad[i];
            }
            const mora::JointArray tp_rad = mora_robot_->ConvertRealToTPJoints(real);
            JointPosition out{};
            for (size_t i = 0; i < constants::kNumArmAxes; ++i)
            {
                out[i] = tp_rad[static_cast<Eigen::Index>(i)];
            }
            return out;
        }
        return model_rad;
    }

}  // namespace microi_mpc::robot_model
