/*
 * microi_mpc - JBT (Agilebot GBT) C12A joint limits
 *
 * Values copied from Agilebot_GBT_C12A/robot_link.urdf (rad / rad/sⁿ)
 * and must be validated on the target controller before production use.
 */

#pragma once

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/joint_limit.h"

namespace microi_mpc::robot_model
{

    /// JBT C12A has six axes. This is a property of this robot model, not a
    /// library-wide default.
    inline constexpr std::size_t kC12aAxes = 6;

    /// Parked pose outside the machine (the easy `direct_p2p_cbf` start) [rad].
    inline constexpr double kDefaultC12aPark[kC12aAxes] = {2.28517646, 1.42961299,  -2.49365042,
                                                           1.09394666, -0.15733236, -1.56964306};
    /// Load pose inside the machine (the current planning goal) [rad].
    inline constexpr double kDefaultC12aLoadGoal[kC12aAxes] = {1.56411421,  0.93841741, -1.41958045,
                                                               -0.04423401, 1.55078545, -0.02808721};

    /// Returns default limits for JBT / Agilebot GBT C12A (SI: rad).
    [[nodiscard]] JointLimit getJbtC12aDefaultLimits() noexcept;

    /// Two C12A arms in one 12-axis command vector (left block, right block).
    [[nodiscard]] JointLimit getJbtC12aDualDefaultLimits() noexcept;

}  // namespace microi_mpc::robot_model
