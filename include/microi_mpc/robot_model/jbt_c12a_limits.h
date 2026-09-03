/*
 * microi_mpc - JBT (Agilebot GBT) C12A joint limits
 *
 * Values copied from Agilebot_GBT_C12A/robot_link.urdf (rad / rad/sⁿ)
 * and must be validated on the target controller before production use.
 */

#pragma once

#include "microi_mpc/robot_model/joint_limit.h"

namespace microi_mpc::robot_model
{

    /// Returns default limits for JBT / Agilebot GBT C12A (SI: rad).
    [[nodiscard]] JointLimit getJbtC12aDefaultLimits() noexcept;

}  // namespace microi_mpc::robot_model
