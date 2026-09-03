#include "microi_mpc/robot_model/joint_limit.h"

#include <cmath>
#include <cstdio>

#include "microi_mpc/constants.h"

namespace microi_mpc::robot_model
{

    int firstOutsideAxis(const JointLimit& limit, const JointPosition& q) noexcept
    {
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            if (!std::isfinite(q[j]) || q[j] < limit.position_min[j] || q[j] > limit.position_max[j])
            {
                return static_cast<int>(j);
            }
        }
        return -1;
    }

    std::string positionBoxMessage(const char* what, const JointLimit& limit, const JointPosition& q)
    {
        const int axis = firstOutsideAxis(limit, q);
        if (axis < 0)
        {
            return what;
        }
        char buf[192];
        std::snprintf(buf, sizeof(buf), "%s: joint %d value %g rad outside [%g, %g]", what, axis + 1, q[axis],
                      limit.position_min[axis], limit.position_max[axis]);
        return buf;
    }

}  // namespace microi_mpc::robot_model
