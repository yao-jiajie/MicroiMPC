#pragma once
#include <shua/core.h>
#include <array>
#include <vector>

namespace microi_mpc::experiment
{
    /// Private extension of the pinned SHUA CPU kernel. Every group retains
    /// its own reduction/seed; all groups share one current-pose tree refit.
    void shuaQueryGroups(void* context, const std::vector<float>& centers,
                         std::vector<shua_result_v1>& results,
                         std::vector<std::array<int, 3>>& seeds, bool minimum_kernel = false, bool paired_bounds = false);
    /// Full sphere-only minimum; serial context, current centers, no contacts.
    void shuaQueryMinimum(void* context, const std::vector<float>& centers, shua_result_v1& result, bool paired_bounds = false);
}
