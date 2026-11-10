struct VectorWeights { __m256d w[4],d[4]; };
template<bool Derivatives>
__attribute__((target("avx2,no-fma")))
VectorWeights vector_weights(__m256d coordinates,double h)
{
    const auto one=_mm256_set1_pd(1),two=_mm256_set1_pd(2),three=_mm256_set1_pd(3),six=_mm256_set1_pd(6);
    const auto u=_mm256_sub_pd(_mm256_div_pd(coordinates,_mm256_set1_pd(h)),_mm256_set1_pd(.5));
    const auto t=_mm256_sub_pd(u,_mm256_floor_pd(u)),s=_mm256_sub_pd(one,t);
    const auto t3=_mm256_mul_pd(three,t),tt3=_mm256_mul_pd(t3,t),ttt3=_mm256_mul_pd(tt3,t);
    VectorWeights a;
    a.w[0]=_mm256_div_pd(_mm256_mul_pd(_mm256_mul_pd(s,s),s),six);
    a.w[1]=_mm256_div_pd(_mm256_add_pd(_mm256_sub_pd(ttt3,_mm256_mul_pd(_mm256_mul_pd(six,t),t)),_mm256_set1_pd(4)),six);
    const auto negative3=_mm256_mul_pd(_mm256_mul_pd(_mm256_mul_pd(_mm256_set1_pd(-3),t),t),t);
    a.w[2]=_mm256_div_pd(_mm256_add_pd(_mm256_add_pd(_mm256_add_pd(negative3,tt3),t3),one),six);
    a.w[3]=_mm256_div_pd(_mm256_mul_pd(_mm256_mul_pd(t,t),t),six);
    if constexpr(Derivatives)
    {
        a.d[0]=_mm256_div_pd(_mm256_mul_pd(_mm256_sub_pd(_mm256_setzero_pd(),s),s),two);
        a.d[1]=_mm256_sub_pd(_mm256_mul_pd(_mm256_mul_pd(_mm256_set1_pd(1.5),t),t),_mm256_mul_pd(two,t));
        a.d[2]=_mm256_add_pd(_mm256_add_pd(_mm256_mul_pd(_mm256_mul_pd(_mm256_set1_pd(-1.5),t),t),t),_mm256_set1_pd(.5));
        a.d[3]=_mm256_div_pd(_mm256_mul_pd(t,t),two);
    }
    return a;
}
__attribute__((target("avx2,no-fma")))
void packed_vector_weights(const Policy& p,const Point* points,__m256d (*w)[4])
{
    for(int d=0;d<3;++d)
    {
        const auto a=vector_weights<false>(_mm256_setr_pd(points[0][d],points[1][d],points[2][d],points[3][d]),p.h);
        for(int k=0;k<4;++k)w[d][k]=a.w[k];
    }
}
