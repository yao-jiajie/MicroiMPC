#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "bspline.h"
namespace method05::experiment
{
    // A lower affine plane in world coordinates. Every possible FP64 support
    // coefficient is audited, including a one-index halo for reciprocal indexing.
    struct AffineFieldBounds
    {
        using Patch = std::array<float, 4>;
        std::vector<Patch> patches;
        std::size_t blocks_x = 0, blocks_y = 0;
        double guard = 0;
        Point inner_lower{}, inner_upper{};
        std::uint64_t checked_coefficients = 0, constant_patches = 0;
    };
    AffineFieldBounds buildAffineFieldBounds(const double* tiled, std::size_t tiles_x, std::size_t tiles_y,
                                             const unsigned char* cap_tiles, const Box&, double cap, double guard,
                                             double spacing);
}  // namespace method05::experiment
