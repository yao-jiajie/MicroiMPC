/*
 * microi_mpc - Robot model adapter (MORA integration)
 */

#pragma once

#include <mora/common/types.h>
#include <mora/robot/special_robot.h>

#include <memory>
#include <string>

#include "microi_mpc/error.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::robot_model
{

    /// Adapter between command joint radians and MORA model radians.
    ///
    /// Library joints are always SI radians. Once a URDF is loaded, conversion
    /// uses mora::SpecialRobot (including any coupling defined by the URDF);
    /// before that command space equals model joint space (identity).
    class RobotModelAdapter
    {
       public:
        RobotModelAdapter();
        ~RobotModelAdapter();

        RobotModelAdapter(const RobotModelAdapter &) = delete;
        RobotModelAdapter &operator=(const RobotModelAdapter &) = delete;

        /// Initialize from URDF file.
        [[nodiscard]] Result<void> loadFromUrdf(const std::string &urdf_file);

        /// Whether a MORA-backed model has been loaded.
        [[nodiscard]] bool hasMoraModel() const noexcept;

        /// Convert command joint radians to model joint radians.
        [[nodiscard]] JointPosition commandToModel(const JointPosition &command_rad) const;

        /// Convert model joint radians to command joint radians.
        [[nodiscard]] JointPosition modelToCommand(const JointPosition &model_rad) const;

        /// Get configured joint limits (command space, rad).
        [[nodiscard]] const JointLimit &jointLimit() const noexcept { return joint_limit_; }

        /// Override joint limits.
        void setJointLimit(const JointLimit &limit) noexcept { joint_limit_ = limit; }

        /// Access underlying MORA robot if loaded.
        [[nodiscard]] std::shared_ptr<mora::SpecialRobot> moraRobot() const noexcept { return mora_robot_; }

       private:
        JointLimit joint_limit_{};
        std::shared_ptr<mora::SpecialRobot> mora_robot_;
    };

}  // namespace microi_mpc::robot_model
