#include "microi_mpc/types.h"

#include <algorithm>
#include <cmath>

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

    double jointMaxAbsDiff(const JointPosition &a, const JointPosition &b) noexcept
    {
        double worst = 0.0;
        // The whole fixed-size vector: unused padding slots are zero in every
        // command vector, so a 12-axis model is covered without a dof argument.
        for (size_t i = 0; i < a.size(); ++i)
        {
            worst = std::max(worst, std::abs(a[i] - b[i]));
        }
        return worst;
    }

    double jointMaxAbsValue(const JointPosition &x) noexcept
    {
        double worst = 0.0;
        for (size_t i = 0; i < x.size(); ++i)
        {
            worst = std::max(worst, std::abs(x[i]));
        }
        return worst;
    }

}  // namespace microi_mpc
