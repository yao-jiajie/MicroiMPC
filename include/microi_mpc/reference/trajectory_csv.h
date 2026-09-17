/*
 * microi_mpc - cabinet-style (q, v, a, j) CSV
 *
 * Layout matches the Agilebot file-player dump (archive/USA_L5_1_1ms.csv):
 * time_s, then joint1..6 pos, vel, acc, jerk. Units are library SI (rad).
 * Row i carries the jerk of the interval that starts at row i, which is
 * what MIR already stores on MirFrame.
 */

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "microi_mpc/error.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/robot_model/joint_limit.h"

namespace microi_mpc::reference
{

    /// Header line of writeTrajectoryCsv(), including no trailing newline.
    inline constexpr const char *kTrajectoryCsvHeader =
        "time_s,joint1_pos,joint2_pos,joint3_pos,joint4_pos,joint5_pos,joint6_pos,"
        "joint1_vel,joint2_vel,joint3_vel,joint4_vel,joint5_vel,joint6_vel,"
        "joint1_acc,joint2_acc,joint3_acc,joint4_acc,joint5_acc,joint6_acc,"
        "joint1_jerk,joint2_jerk,joint3_jerk,joint4_jerk,joint5_jerk,joint6_jerk";

    /// Write frames as a USA_L5-style CSV. Parent directories are created.
    /// Empty path or an empty frame list is kInvalidArgument. `dof` selects how
    /// many axes of each block are written (6 single arm, 12 unified dual arm).
    [[nodiscard]] Result<void> writeTrajectoryCsv(const std::string &path, const std::vector<MirFrame> &frames,
                                                  std::size_t dof = constants::kNumArmAxes);

    /// mirPlanStates() then writeTrajectoryCsv(). Set options.dt to
    /// kAgilebotSamplePeriodSeconds (1 ms) to match USA_L5_1_1ms.csv.
    [[nodiscard]] Result<void> mirPlanCsv(const std::string &path, const std::vector<JointPosition> &waypoints_rad,
                                          const robot_model::JointLimit &limit, const MirPlanOptions &options = {});

}  // namespace microi_mpc::reference
