#include "microi_mpc/cbf/cbf_row.h"

#include <cmath>

namespace microi_mpc::cbf
{

    double gradientNormSq(const CbfRow& row) noexcept
    {
        double sq = 0.0;
        for (double g : row.grad)
        {
            sq += g * g;
        }
        return sq;
    }

    bool rowsOppose(const CbfRow& a, const CbfRow& b, double cos_threshold) noexcept
    {
        const double na_sq = gradientNormSq(a);
        const double nb_sq = gradientNormSq(b);
        if (!(na_sq > 0.0) || !(nb_sq > 0.0))
        {
            return false;
        }
        double dot = 0.0;
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            dot += a.grad[j] * b.grad[j];
        }
        return dot < -cos_threshold * std::sqrt(na_sq * nb_sq);
    }

    bool hasOpposingActiveRows(const std::vector<CbfRow>& rows, double cos_threshold) noexcept
    {
        for (size_t a = 0; a < rows.size(); ++a)
        {
            if (!rows[a].active)
            {
                continue;
            }
            for (size_t b = a + 1; b < rows.size(); ++b)
            {
                if (rows[b].active && rowsOppose(rows[a], rows[b], cos_threshold))
                {
                    return true;
                }
            }
        }
        return false;
    }

}  // namespace microi_mpc::cbf
