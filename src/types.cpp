#include "microi_mpc/types.h"

namespace microi_mpc
{

    JointPosition degToRad(const JointPosition &deg) noexcept
    {
        JointPosition out{};
        for (size_t i = 0; i < deg.size(); ++i)
        {
            out[i] = deg2rad(deg[i]);
        }
        return out;
    }

    JointPosition radToDeg(const JointPosition &rad) noexcept
    {
        JointPosition out{};
        for (size_t i = 0; i < rad.size(); ++i)
        {
            out[i] = rad2deg(rad[i]);
        }
        return out;
    }

}  // namespace microi_mpc
