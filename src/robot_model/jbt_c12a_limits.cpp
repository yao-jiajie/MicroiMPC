#include "microi_mpc/robot_model/jbt_c12a_limits.h"

#include <algorithm>
#include <iterator>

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

        std::copy(std::begin(pos_min), std::end(pos_min), limit.position_min.begin());
        std::copy(std::begin(pos_max), std::end(pos_max), limit.position_max.begin());
        std::copy(std::begin(vel), std::end(vel), limit.velocity_max.begin());
        std::copy(std::begin(acc), std::end(acc), limit.acceleration_max.begin());
        std::copy(std::begin(jerk), std::end(jerk), limit.jerk_max.begin());

        return limit;
    }

}  // namespace microi_mpc::robot_model
