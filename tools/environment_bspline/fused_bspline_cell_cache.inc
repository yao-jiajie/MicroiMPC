// Included in the pinned kernel's private namespace. Domain validation remains
// upstream. Only immutable, unrounded support coefficients are memoized.
experiment::CellSupportCache* prepare_cell_support_cache(std::uint64_t field)
{
    auto* request = experiment::detail::active_request;
    if (!request || !request->workspace || !request->workspace->cell_supports) return nullptr;
    auto* cache = request->workspace->cell_supports;
    const auto* tiled = tiled_controls();
    cache->bind(field, tiled ? tiled->data : nullptr, tiled ? tiled->cap_tiles : nullptr,
                tiled ? tiled->blocks_x : 0, tiled ? tiled->blocks_y : 0);
    return cache;
}

Stencil fresh_cell_support(const double* data, const Box& bounds, std::size_t nx, std::size_t ny,
                           double cap, const Key& key)
{
#ifdef METHOD05_AVX2
    if (const auto* tiled = tiled_controls(); tiled && Field::simd_available())
        return tiled_stencil(*tiled, bounds, key, cap);
#endif
    Stencil result; result.first = key;
    for (unsigned z = 0; z < 4; ++z) for (unsigned y = 0; y < 4; ++y) for (unsigned x = 0; x < 4; ++x)
    {
        const auto slot = x * 16 + y * 4 + z;
        const auto ix = std::size_t(key[0] - bounds.lower[0]) + x;
        const auto iy = std::size_t(key[1] - bounds.lower[1]) + y;
        const auto iz = std::size_t(key[2] - bounds.lower[2]) + z;
        const auto* tiled = tiled_controls();
        const double value = tiled ? tiled_control(*tiled, tiled_index(*tiled, ix, iy, iz)) : data[ix + nx * (iy + ny * iz)];
        if (!std::isfinite(value) || value > cap) throw std::runtime_error("Invalid cached B-spline coefficient");
        result.deficits[slot] = value - cap;
        if (result.deficits[slot] != 0) result.active |= std::uint64_t{1} << slot;
    }
    return result;
}

void cached_cell_supports(const double* data, const Box& bounds, std::size_t nx, std::size_t ny,
                          double cap, const Key* keys, PackedStencil& packed, experiment::CellSupportCache& cache)
{
    // Copy before another lane can evict the same direct-mapped slot.
    Stencil supports[4];
    for (unsigned lane = 0; lane < 4; ++lane)
    {
        if (const auto* hit = cache.find(keys[lane])) supports[lane] = *hit;
        else
        {
            supports[lane] = fresh_cell_support(data, bounds, nx, ny, cap, keys[lane]);
            cache.store(supports[lane]);
        }
        packed.active[lane] = supports[lane].active;
    }
    for (unsigned slot = 0; slot < 64; ++slot)
        for (unsigned lane = 0; lane < 4; ++lane) packed.deficits[slot][lane] = supports[lane].deficits[slot];
}
