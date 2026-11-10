// Whole-array AVX2 pass: hoist immutable field metadata and avoid materializing
// per-point keys and the intermediate prefetch/index arrays. Exact field keys
// remain deferred to candidate evaluation. Halo coefficients cover +/-1 index.
template <class Locate>
__attribute__((target("avx2,no-fma"))) void direct_affine_bounds(const Field& field, const std::vector<Point>& points,
                                                                 const std::vector<double>& radii, PrunedCache& cache,
                                                                 experiment::FusedWorkspace& work, Locate locate)
{
    const auto& a = *work.affine;
    const auto& box = field.bounds();
    const auto inverse = _mm256_set1_pd(1 / field.policy().h),
               guard = _mm256_set1_pd(a.guard + field.policy().correction);
    const auto sx = _mm_set1_epi32(a.blocks_x), sy = _mm_set1_epi32(a.blocks_y);
    __m256d origin[3], lo[3], hi[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        origin[axis] = _mm256_set1_pd(double(box.lower[axis]) + 1.5);
        lo[axis] = _mm256_set1_pd(a.inner_lower[axis]);
        hi[axis] = _mm256_set1_pd(a.inner_upper[axis]);
    }
    const auto count = points.size();
    for (std::size_t i = 0; i < count; i += 4)
    {
        const auto lanes = std::min<std::size_t>(4, count - i);
        std::size_t at[4];
        for (int lane = 0; lane < 4; ++lane) at[lane] = i + std::min<std::size_t>(lane, lanes - 1);
        const __m256d p[3]{_mm256_setr_pd(points[at[0]][0], points[at[1]][0], points[at[2]][0], points[at[3]][0]),
                           _mm256_setr_pd(points[at[0]][1], points[at[1]][1], points[at[2]][1], points[at[3]][1]),
                           _mm256_setr_pd(points[at[0]][2], points[at[1]][2], points[at[2]][2], points[at[3]][2])};
        auto covered = _mm256_castsi256_pd(_mm256_set1_epi64x(-1));
        for (int axis = 0; axis < 3; ++axis)
            covered = _mm256_and_pd(covered, _mm256_and_pd(_mm256_cmp_pd(p[axis], lo[axis], _CMP_GE_OQ),
                                                           _mm256_cmp_pd(p[axis], hi[axis], _CMP_LE_OQ)));
        __m128i block[3];
        if (_mm256_movemask_pd(covered) == 15)
            for (int axis = 0; axis < 3; ++axis)
                block[axis] = _mm_srli_epi32(
                    _mm256_cvttpd_epi32(_mm256_sub_pd(_mm256_mul_pd(p[axis], inverse), origin[axis])), 3);
        else
        {
            std::int32_t b[3][4];
            for (int lane = 0; lane < 4; ++lane)
            {
                const auto key = locate(points[at[lane]]);
                for (int axis = 0; axis < 3; ++axis) b[axis][lane] = (key[axis] - box.lower[axis]) >> 3;
            }
            for (int axis = 0; axis < 3; ++axis)
                block[axis] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(b[axis]));
        }
        const auto linear =
            _mm_add_epi32(block[0], _mm_mullo_epi32(sx, _mm_add_epi32(block[1], _mm_mullo_epi32(sy, block[2]))));
        std::int32_t index[4];
        _mm_storeu_si128(reinterpret_cast<__m128i*>(index), linear);
        __m128 c0 = _mm_loadu_ps(a.patches[index[0]].data()), c1 = _mm_loadu_ps(a.patches[index[1]].data()),
               c2 = _mm_loadu_ps(a.patches[index[2]].data()), c3 = _mm_loadu_ps(a.patches[index[3]].data());
        _MM_TRANSPOSE4_PS(c0, c1, c2, c3);
        auto value = _mm256_cvtps_pd(c0);
        value = _mm256_add_pd(value, _mm256_mul_pd(_mm256_cvtps_pd(c1), p[0]));
        value = _mm256_add_pd(value, _mm256_mul_pd(_mm256_cvtps_pd(c2), p[1]));
        value = _mm256_add_pd(value, _mm256_mul_pd(_mm256_cvtps_pd(c3), p[2]));
        value = _mm256_sub_pd(value, guard);
        value = _mm256_sub_pd(value, _mm256_setr_pd(radii[at[0]], radii[at[1]], radii[at[2]], radii[at[3]]));
        double out[4];
        _mm256_storeu_pd(out, four_downward(value, cache.statistics.coarse_rounding_fallbacks));
        for (std::size_t lane = 0; lane < lanes; ++lane) cache.lower[at[lane]] = out[lane];
    }
    cache.statistics.coarse_simd_points += count;
}
