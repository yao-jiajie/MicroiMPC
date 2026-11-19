/*
 * microi_mpc - Robot model adapter (MORA integration)
 */

#pragma once

#include <mora/common/types.h>
#include <mora/robot/special_robot.h>

#include <memory>
#include <string>
#include <vector>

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

        /// Initialize from URDF. Import its q/v/a/j limits unless a caller
        /// explicitly supplied limits with the same number of axes.
        [[nodiscard]] Result<void> loadFromUrdf(const std::string &urdf_file);

        /// Initialize a unified two-arm system: both URDFs are loaded and the
        /// command/model vectors concatenate arm A then arm B (12 axes). A
        /// caller-provided joint limit is kept when its dimension matches;
        /// otherwise each loaded arm contributes its own URDF limits.
        [[nodiscard]] Result<void> loadDualFromUrdf(const std::string &urdf_file_a, const std::string &urdf_file_b);

        /// Model command axes: 6 for one arm, 12 for the unified pair.
        [[nodiscard]] std::size_t dof() const noexcept { return model_dof_; }

        /// Whether the model is the unified two-arm system.
        [[nodiscard]] bool isDualArm() const noexcept { return mora_robots_.size() > 1; }

        /// Whether a MORA-backed model has been loaded.
        [[nodiscard]] bool hasMoraModel() const noexcept;

        /// Convert command joint radians to model joint radians.
        [[nodiscard]] JointPosition commandToModel(const JointPosition &command_rad) const;

        /// Convert model joint radians to command joint radians.
        [[nodiscard]] JointPosition modelToCommand(const JointPosition &model_rad) const;

        /// Get configured joint limits (command space, rad).
        [[nodiscard]] const JointLimit &jointLimit() const noexcept { return joint_limit_; }

        /// Explicit override, retained across loads with matching dimensions.
        void setJointLimit(const JointLimit &limit) noexcept
        {
            joint_limit_ = limit;
            joint_limits_explicit_ = true;
        }

        /// Access underlying MORA robot if loaded (the first arm in dual mode).
        [[nodiscard]] std::shared_ptr<mora::SpecialRobot> moraRobot() const noexcept
        {
            return mora_robots_.empty() ? nullptr : mora_robots_.front();
        }

        /// Access arm `index` of the loaded model (0 in single-arm mode).
        [[nodiscard]] std::shared_ptr<mora::SpecialRobot> moraRobot(std::size_t index) const noexcept
        {
            return index < mora_robots_.size() ? mora_robots_[index] : nullptr;
        }

        /// Number of loaded arms (1 single, 2 dual).
        [[nodiscard]] std::size_t armCount() const noexcept { return mora_robots_.size(); }

       private:
        JointLimit joint_limit_{};
        bool joint_limits_explicit_ = false;
        /// All loaded arms in command-block order; dual mode has two 6-axis
        /// entries and model_dof_ 12.
        std::vector<std::shared_ptr<mora::SpecialRobot>> mora_robots_;
        std::size_t model_dof_ = 0;
    };

}  // namespace microi_mpc::robot_model
