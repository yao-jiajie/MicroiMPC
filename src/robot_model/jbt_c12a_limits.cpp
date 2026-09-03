#include "microi_mpc/robot_model/jbt_c12a_limits.h"

namespace microi_mpc::robot_model
{

    JointLimit getJbtC12aDefaultLimits() noexcept
    {
        JointLimit limit{};

        // From Agilebot_GBT_C12A/robot_link.urdf <limit> (already SI: rad / rad/sⁿ).
        const double pos_min[] = {-6.28, -1.48, -2.8, -1.48, -6.28, -6.28, 0.0, 0.0, 0.0};
        const double pos_max[] = {6.28, 4.62, 2.8, 4.62, 6.28, 6.28, 0.0, 0.0, 0.0};
        const double vel[] = {2.0, 2.0, 2.6, 3.14, 3.14, 3.14, 0.0, 0.0, 0.0};
        const double acc[] = {6.0, 6.0, 8.0, 10.0, 10.0, 10.0, 0.0, 0.0, 0.0};
        const double jerk[] = {60.0, 60.0, 80.0, 100.0, 100.0, 100.0, 0.0, 0.0, 0.0};

        for (size_t i = 0; i < limit.position_min.size(); ++i)
        {
            limit.position_min[i] = pos_min[i];
            limit.position_max[i] = pos_max[i];
            limit.velocity_max[i] = vel[i];
            limit.acceleration_max[i] = acc[i];
            limit.jerk_max[i] = jerk[i];
        }

        return limit;
    }

}  // namespace microi_mpc::robot_model
