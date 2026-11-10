// Issue multiple independent coarse coefficient reads ahead of consumption.
// The locations, outward rounding and all-support domain checks match the
// pinned four_bounds implementation. No reciprocal/precision approximation.
__attribute__((target("avx2,no-fma")))
void four_locations(const Point* points,const Policy& p,const Box& box,
                    std::size_t nx,std::size_t ny,bool compact,Key* keys,std::size_t* indices)
{
    __m256d u[3],floor[3],first[3];
    auto range=_mm256_castsi256_pd(_mm256_set1_epi64x(-1));
    for(unsigned axis=0;axis<3;++axis) {
        const auto point=_mm256_setr_pd(points[0][axis],points[1][axis],points[2][axis],points[3][axis]);
        u[axis]=_mm256_sub_pd(_mm256_div_pd(point,_mm256_set1_pd(p.h)),_mm256_set1_pd(.5));
        range=_mm256_and_pd(range,_mm256_and_pd(
            _mm256_cmp_pd(u[axis],_mm256_set1_pd(-double(std::int64_t{1}<<30)+4),_CMP_GE_OQ),
            _mm256_cmp_pd(u[axis],_mm256_set1_pd(double(std::int64_t{1}<<30)-4),_CMP_LE_OQ)));
    }
    if(_mm256_movemask_pd(range)!=15)throw std::out_of_range("Invalid B-spline query coordinates");
    auto covered=_mm256_castsi256_pd(_mm256_set1_epi64x(-1));
    for(unsigned axis=0;axis<3;++axis) {
        floor[axis]=_mm256_floor_pd(u[axis]);first[axis]=_mm256_sub_pd(floor[axis],_mm256_set1_pd(1));
        covered=_mm256_and_pd(covered,_mm256_and_pd(
            _mm256_cmp_pd(first[axis],_mm256_set1_pd(double(box.lower[axis])),_CMP_GE_OQ),
            _mm256_cmp_pd(_mm256_add_pd(first[axis],_mm256_set1_pd(3)),_mm256_set1_pd(double(box.upper[axis])),_CMP_LT_OQ)));
    }
    if(_mm256_movemask_pd(covered)!=15)throw std::out_of_range("B-spline query exceeds published controls");
    __m128i q[3];std::int32_t nearest[3][4];
    for(unsigned axis=0;axis<3;++axis)
    {
        const auto high=_mm256_cmp_pd(_mm256_sub_pd(u[axis],floor[axis]),_mm256_set1_pd(.5),_CMP_GE_OQ);
        q[axis]=_mm256_cvttpd_epi32(_mm256_add_pd(floor[axis],_mm256_and_pd(high,_mm256_set1_pd(1))));
        if(keys)
        {
            std::int32_t first_keys[4];_mm_storeu_si128(reinterpret_cast<__m128i*>(first_keys),_mm256_cvttpd_epi32(first[axis]));
            for(unsigned lane=0;lane<4;++lane)keys[lane][axis]=first_keys[lane];
        }
    }
    if(const auto* t=tiled_controls()) tiled_indices(*t,q,box,indices);
    else if(compact)
    {
        for(unsigned axis=0;axis<3;++axis)q[axis]=_mm_sub_epi32(q[axis],_mm_set1_epi32(std::int32_t(box.lower[axis])));
        const auto yz=_mm_add_epi32(q[1],_mm_mullo_epi32(q[2],_mm_set1_epi32(std::int32_t(ny))));
        const auto linear=_mm_add_epi32(q[0],_mm_mullo_epi32(yz,_mm_set1_epi32(std::int32_t(nx))));
        std::int32_t index[4];_mm_storeu_si128(reinterpret_cast<__m128i*>(index),linear);
        for(unsigned lane=0;lane<4;++lane)indices[lane]=index[lane];
    }
    else
    {
        for(unsigned axis=0;axis<3;++axis)_mm_storeu_si128(reinterpret_cast<__m128i*>(nearest[axis]),q[axis]);
        for(unsigned lane=0;lane<4;++lane)indices[lane]=std::size_t(nearest[0][lane]-box.lower[0])+nx*(
            std::size_t(nearest[1][lane]-box.lower[1])+ny*std::size_t(nearest[2][lane]-box.lower[2]));
    }
}
__attribute__((target("avx2,no-fma")))
void four_coarse_values(const double* data,const std::size_t* indices,const double* offsets,const double* radii,
                        const Policy& p,const ControlBounds& bound,double* lower,QueryStats& statistics)
{
    const auto* t=tiled_controls();
    double controls[4];for(unsigned lane=0;lane<4;++lane)
        controls[lane]=t ? tiled_control(*t,indices[lane]) : data[indices[lane]];
    auto offset=_mm256_loadu_pd(offsets);
    const auto finite=_mm256_cmp_pd(_mm256_andnot_pd(_mm256_set1_pd(-0.),offset),
        _mm256_set1_pd(std::numeric_limits<double>::max()),_CMP_LE_OQ);
    offset=_mm256_and_pd(offset,finite);
    _mm256_storeu_pd(lower,four_downward(_mm256_sub_pd(_mm256_loadu_pd(controls),offset),statistics.coarse_rounding_fallbacks));
    const auto valid=unsigned(_mm256_movemask_pd(finite));
    if(valid!=15)for(unsigned lane=0;lane<4;++lane)if(!(valid&(1U<<lane)))
    {
        lower[lane]=reference_lower(p,bound,controls[lane],radii[lane]);++statistics.coarse_reference_fallbacks;
    }
}
