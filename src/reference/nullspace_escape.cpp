#include "microi_mpc/reference/nullspace_escape.h"

#include <algorithm>
#include <cmath>

#include "microi_mpc/constants.h"

namespace microi_mpc::reference
{

    NullspaceBiasResult applyNullspaceGoalBias(const JointPosition& goal_rad,
                                                const JointPosition& preferred_position_rad,
                                                const cbf::CbfRow& row,
                                                const robot_model::JointLimit& limit, double gain) noexcept
    {
        NullspaceBiasResult out;
        out.guided_goal_rad = goal_rad;
        if (!row.active || !(gain > 0.0) || !std::isfinite(gain))
        {
            return out;
        }

        double grad_norm_sq = 0.0;
        double grad_dot_delta = 0.0;
        for (size_t joint = 0; joint < constants::kNumArmAxes; ++joint)
        {
            const double delta = preferred_position_rad[joint] - goal_rad[joint];
            grad_norm_sq += row.grad[joint] * row.grad[joint];
            grad_dot_delta += row.grad[joint] * delta;
        }
        if (grad_norm_sq <= 1e-18)
        {
            return out;
        }

        const double clamped_gain = std::min(gain, 1.0);
        double box_scale = 1.0;
        for (size_t joint = 0; joint < constants::kNumArmAxes; ++joint)
        {
            const double delta = preferred_position_rad[joint] - goal_rad[joint];
            out.bias_rad[joint] = clamped_gain * (delta - row.grad[joint] * grad_dot_delta / grad_norm_sq);
            if (out.bias_rad[joint] > 0.0)
            {
                box_scale = std::min(box_scale,
                                     (limit.position_max[joint] - goal_rad[joint]) / out.bias_rad[joint]);
            }
            else if (out.bias_rad[joint] < 0.0)
            {
                box_scale = std::min(box_scale,
                                     (limit.position_min[joint] - goal_rad[joint]) / out.bias_rad[joint]);
            }
        }
        box_scale = std::clamp(box_scale, 0.0, 1.0);

        double norm_sq = 0.0;
        for (size_t joint = 0; joint < constants::kNumArmAxes; ++joint)
        {
            out.bias_rad[joint] *= box_scale;
            out.guided_goal_rad[joint] += out.bias_rad[joint];
            norm_sq += out.bias_rad[joint] * out.bias_rad[joint];
            out.gradient_dot_bias_m += row.grad[joint] * out.bias_rad[joint];
        }
        out.bias_norm_rad = std::sqrt(norm_sq);
        out.applied = out.bias_norm_rad > 0.0;
        return out;
    }

}  // namespace microi_mpc::reference