#include "microi_mpc/cbf/cbf_row.h"

#include <cmath>

namespace microi_mpc::cbf
{

    bool hasOpposingActiveRows(const std::vector<CbfRow>& rows, double cos_threshold) noexcept
    {
        for (size_t a = 0; a < rows.size(); ++a)
        {
            const CbfRow& ra = rows[a];
            if (!ra.active)
            {
                continue;
            }
            double na_sq = 0.0;
            for (double g : ra.grad)
            {
                na_sq += g * g;
            }
            if (na_sq <= 0.0)
            {
                continue;
            }
            const double inv_na = 1.0 / std::sqrt(na_sq);
            for (size_t b = a + 1; b < rows.size(); ++b)
            {
                const CbfRow& rb = rows[b];
                if (!rb.active)
                {
                    continue;
                }
                double nb_sq = 0.0;
                double dot = 0.0;
                for (size_t j = 0; j < constants::kNumArmAxes; ++j)
                {
                    dot += ra.grad[j] * rb.grad[j];
                    nb_sq += rb.grad[j] * rb.grad[j];
                }
                if (nb_sq <= 0.0)
                {
                    continue;
                }
                if (dot * inv_na / std::sqrt(nb_sq) < -cos_threshold)
                {
                    return true;
                }
            }
        }
        return false;
    }

}  // namespace microi_mpc::cbf
