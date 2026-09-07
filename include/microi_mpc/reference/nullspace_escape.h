/*
 * microi_mpc - Experimental SGR nullspace goal bias
 *
 * The 6-axis detour-bias experiment behind docs/sgr_nullspace_escape.md §6:
 * the closest CBF row's gradient projects (preferred - goal) through
 * I - gg'/(g'g) and the goal is displaced by `gain` inside that nullspace.
 * Off by default; experiments.md §19 shows no safety benefit on the
 * park-to-load head-on case, so reachability stays with the RRT slow layer.
 */

#pragma once

#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    struct NullspaceEscapeConfig
    {
        /// Experimental and off by default. On the six-axis C12A this is a
        /// local detour bias, not task-nullspace redundancy resolution.
        bool enabled = false;
        double gain = 0.0;
        JointPosition preferred_position_rad{};
    };

    struct NullspaceBiasResult
    {
        JointPosition guided_goal_rad{};
        JointPosition bias_rad{};
        double bias_norm_rad = 0.0;
        double gradient_dot_bias_m = 0.0;
        bool applied = false;
    };

    /// Project (preferred - goal) through I - gg'/(g'g), then scale the
    /// complete projected vector back uniformly if needed to remain in the
    /// joint box. Uniform scaling preserves g' bias = 0.
    [[nodiscard]] NullspaceBiasResult applyNullspaceGoalBias(const JointPosition& goal_rad,
                                                             const JointPosition& preferred_position_rad,
                                                             const cbf::CbfRow& row,
                                                             const robot_model::JointLimit& limit,
                                                             double gain) noexcept;

}  // namespace microi_mpc::reference