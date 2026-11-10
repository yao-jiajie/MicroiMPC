#include "affine_field_bounds.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
namespace method05::experiment
{
    AffineFieldBounds buildAffineFieldBounds(const double* tiled, std::size_t tx, std::size_t ty,
                                             const unsigned char* capped, const Box& bounds, double cap, double guard,
                                             double spacing)
    {
        AffineFieldBounds out;
        if (!tiled || !tx || !ty || !std::isfinite(cap) || !std::isfinite(guard) || guard < 0)
            throw std::invalid_argument("invalid affine field input");
        std::size_t shape[3];
        for (int d = 0; d < 3; ++d)
        {
            const auto n = std::int64_t(bounds.upper[d]) - bounds.lower[d];
            if (n < 4 || n > 2000000) throw std::invalid_argument("invalid affine field domain");
            shape[d] = n;
        }
        constexpr std::size_t stride = 8;
        const std::size_t bx = (shape[0] - 3 + stride - 1) / stride, by = (shape[1] - 3 + stride - 1) / stride,
                          bz = (shape[2] - 3 + stride - 1) / stride;
        if (bx * by * bz > std::size_t{1} << 30)
            throw std::invalid_argument("affine patch inventory exceeds SIMD index range");
        if (!std::isfinite(spacing) || spacing <= 0 || !std::isfinite(1 / spacing))
            throw std::invalid_argument("invalid affine field spacing");
        for (int axis = 0; axis < 3; ++axis)
        {
            if (std::abs(double(bounds.lower[axis])) > 1e6 || std::abs(double(bounds.upper[axis])) > 1e6)
                throw std::invalid_argument("affine field coordinate range exceeds declared bound");
            const double lo = (double(bounds.lower[axis]) + 1.5) * spacing,
                         hi = (double(bounds.upper[axis]) - 1.5) * spacing;
            const double pad = 64 * std::numeric_limits<double>::epsilon() * (1 + std::max(std::abs(lo), std::abs(hi)));
            out.inner_lower[axis] = lo + pad;
            out.inner_upper[axis] = hi - pad;
        }
        constexpr double center = 5;
        out.blocks_x = bx;
        out.blocks_y = by;
        out.guard = 1e-9 + 8 * guard;
        out.patches.resize(bx * by * bz);
        std::atomic<std::size_t> next{0};
        std::atomic<std::uint64_t> checked{0}, constant{0};
        std::atomic<bool> failed{false};
        const auto get = [&](std::size_t x, std::size_t y, std::size_t z)
        { return tiled[512 * ((x >> 3) + tx * ((y >> 3) + ty * (z >> 3))) + (x & 7) + 8 * ((y & 7) + 8 * (z & 7))]; };
        std::vector<std::thread> workers;
        for (int worker = 0; worker < 8; ++worker)
            workers.emplace_back(
                [&]
                {
                    std::uint64_t reads = 0, caps = 0;
                    for (std::size_t batch;
                         (batch = next.fetch_add(32, std::memory_order_relaxed)) < out.patches.size();)
                        for (std::size_t i = batch; i < std::min(batch + 32, out.patches.size()); ++i)
                        {
                            const std::size_t x = i % bx, y = i / bx % by, z = i / (bx * by),
                                              base[3]{stride * x, stride * y, stride * z};
                            std::size_t width[3];
                            for (int d = 0; d < 3; ++d)
                                width[d] = std::min<std::size_t>(stride + 2, shape[d] - 1 - base[d]);
                            int start[3], last[3];
                            for (int d = 0; d < 3; ++d)
                            {
                                start[d] = base[d] > 0 ? -1 : 0;
                                last[d] = std::min<int>(int(width[d]) + 1, int(shape[d] - 1 - base[d]));
                            }
                            bool uniform = capped;
                            if (capped)
                                for (std::size_t c = (std::int64_t(base[2]) + start[2]) / 8;
                                     c <= (base[2] + last[2]) / 8; ++c)
                                    for (std::size_t b = (std::int64_t(base[1]) + start[1]) / 8;
                                         b <= (base[1] + last[1]) / 8; ++b)
                                        for (std::size_t a = (std::int64_t(base[0]) + start[0]) / 8;
                                             a <= (base[0] + last[0]) / 8; ++a)
                                            uniform &= capped[a + tx * (b + ty * c)];
                            auto& patch = out.patches[i];
                            if (uniform)
                            {
                                patch = {std::nextafter(float(cap), -std::numeric_limits<float>::infinity()), 0, 0, 0};
                                ++caps;
                                continue;
                            }
                            const double origin = get(base[0], base[1], base[2]);
                            double slopes[3];
                            slopes[0] = (get(base[0] + width[0], base[1], base[2]) - origin) / width[0];
                            slopes[1] = (get(base[0], base[1] + width[1], base[2]) - origin) / width[1];
                            slopes[2] = (get(base[0], base[1], base[2] + width[2]) - origin) / width[2];
                            double intercept = origin;
                            for (int d = 0; d < 3; ++d) patch[d + 1] = float(slopes[d]);
                            intercept += center * (double(patch[1]) + double(patch[2]) + double(patch[3]));
                            for (int d = 0; d < 3; ++d)
                            {
                                patch[d + 1] = float(double(patch[d + 1]) / spacing);
                                intercept -= double(patch[d + 1]) *
                                             (double(bounds.lower[d]) + double(base[d]) + center + .5) * spacing;
                            }
                            patch[0] = float(intercept);
                            double residual = INFINITY;
                            for (int c = start[2]; c <= last[2]; ++c)
                                for (int b = start[1]; b <= last[1]; ++b)
                                    for (int a = start[0]; a <= last[0]; ++a)
                                    {
                                        const double coefficient = get(base[0] + a, base[1] + b, base[2] + c);
                                        const double xyz[3]{
                                            (double(bounds.lower[0]) + double(base[0]) + a + .5) * spacing,
                                            (double(bounds.lower[1]) + double(base[1]) + b + .5) * spacing,
                                            (double(bounds.lower[2]) + double(base[2]) + c + .5) * spacing};
                                        const double plane = ((double(patch[0]) + double(patch[1]) * xyz[0]) +
                                                              double(patch[2]) * xyz[1]) +
                                                             double(patch[3]) * xyz[2];
                                        residual = std::min(residual, coefficient - plane);
                                        ++reads;
                                        if (!std::isfinite(coefficient) || !std::isfinite(plane)) failed = true;
                                    }
                            patch[0] = std::nextafter(float(double(patch[0]) + residual - out.guard),
                                                      -std::numeric_limits<float>::infinity());
                            for (float p : patch)
                                if (!std::isfinite(p)) failed = true;
                        }
                    checked += reads;
                    constant += caps;
                });
        for (auto& worker : workers) worker.join();
        if (failed) throw std::runtime_error("nonfinite affine field enclosure");
        out.checked_coefficients = checked;
        out.constant_patches = constant;
        return out;
    }
}  // namespace method05::experiment
