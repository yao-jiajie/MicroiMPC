#pragma once
#include "bspline.h"
#include <mora/common/types.h>
#include <immintrin.h>
#include <array>
#include <algorithm>
#include <vector>

namespace microi_mpc::experiment
{
    struct SphereCenters
    {
        std::array<std::array<std::vector<double>,3>,7> local;
        void add(int link,const Eigen::Vector3d& p)
        {
            for(int a=0;a<3;++a) local[link][a].push_back(p[a]);
        }
        // The original double matrix-vector expression is evaluated in four
        // independent lanes, without contraction or reciprocal approximation.
        // Every sphere is transformed and checked against the field domain.
        __attribute__((target("avx2,no-fma")))
        bool evaluate(const std::array<mora::SE3,7>& poses,
                      const std::array<std::vector<std::int64_t>,7>& ids,
                      std::vector<Eigen::Vector3d>& world,std::vector<method05::Point>& points,
                      std::array<std::vector<method05::Point>,7>& groups,
                      const method05::Point& lower,const method05::Point& upper,bool group_output=true) const
        {
            bool outside=false;
            for(int link=1;link<=6;++link)
                for(std::size_t i=0;i<ids[link].size();i+=4)
                {
                    const std::size_t lanes=std::min<std::size_t>(4,ids[link].size()-i);
                    __m256d p[3];
                    for(int a=0;a<3;++a)
                    {
                        const auto* v=local[link][a].data()+i;
                        p[a]=lanes==4 ? _mm256_loadu_pd(v) : _mm256_setr_pd(v[0],v[std::min<std::size_t>(1,lanes-1)],
                            v[std::min<std::size_t>(2,lanes-1)],v[std::min<std::size_t>(3,lanes-1)]);
                    }
                    alignas(32) double result[3][4];
                    for(int a=0;a<3;++a)
                    {
                        const auto& matrix=poses[link].matrix();
                        auto value=_mm256_mul_pd(_mm256_set1_pd(matrix(a,0)),p[0]);
                        value=_mm256_add_pd(value,_mm256_mul_pd(_mm256_set1_pd(matrix(a,1)),p[1]));
                        value=_mm256_add_pd(value,_mm256_mul_pd(_mm256_set1_pd(matrix(a,2)),p[2]));
                        value=_mm256_add_pd(value,_mm256_set1_pd(matrix(a,3)));
                        const auto valid=_mm256_and_pd(_mm256_cmp_pd(value,_mm256_set1_pd(lower[a]),_CMP_GE_OQ),
                                                       _mm256_cmp_pd(value,_mm256_set1_pd(upper[a]),_CMP_LE_OQ));
                        outside |= _mm256_movemask_pd(valid)!=15;
                        _mm256_store_pd(result[a],value);
                    }
                    for(std::size_t lane=0;lane<lanes;++lane)
                    {
                        const auto id=ids[link][i+lane];
                        for(int a=0;a<3;++a) world[id][a]=result[a][lane];
                        points[id]={result[0][lane],result[1][lane],result[2][lane]};
                        if(group_output) groups[link][i+lane]=points[id];
                    }
                }
            return outside;
        }
    };
}
