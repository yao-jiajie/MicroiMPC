#pragma once
#include <array>

namespace microi_mpc::mpc::detail
{
    // Factorized pose rows share four state coefficients across all joints.
    // Keep the native column-major layout and original multiplication order.
    inline void packFeedbackPoseRow(int axes, int rows, int row, const double* gradient,
        const std::array<double,4>& state, double input, const double* native_scale,
        const double* jerk_limit, double scale, double* c, double* d)
    {
        for(int j=0;j<axes;++j)
        {
            const double g=gradient[j];
            if(c) for(int block=0;block<4;++block)
            {
                const int column=block*axes+j;
                c[column*rows+row]=(g*state[block])*native_scale[column]*scale;
            }
            if(d) d[j*rows+row]=(g*(input*jerk_limit[j]))*scale;
        }
    }
}
