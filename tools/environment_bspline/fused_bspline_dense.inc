__attribute__((target("avx2,no-fma")))
void dense_packed_values(const Policy& p,const Point* points,const PackedStencil& s,double* out)
{
    __m256d w[3][4];
    if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->vector_weights)packed_vector_weights(p,points,w);
    else {Weights a[4][3];for(int lane=0;lane<4;++lane)for(int axis=0;axis<3;++axis)a[lane][axis]=weights(points[lane][axis],p.h);
        for(int axis=0;axis<3;++axis)for(int i=0;i<4;++i)w[axis][i]=_mm256_set_pd(a[3][axis].w[i],a[2][axis].w[i],a[1][axis].w[i],a[0][axis].w[i]);}
    auto value=_mm256_set1_pd(p.cap-p.correction);
    for(int x=0;x<4;++x)for(int y=0;y<4;++y)for(int z=0;z<4;++z)
    {
        auto term=_mm256_load_pd(s.deficits[x*16+y*4+z]);
        term=_mm256_mul_pd(term,w[0][x]);term=_mm256_mul_pd(term,w[1][y]);term=_mm256_mul_pd(term,w[2][z]);
        value=_mm256_add_pd(value,term);
    }
    _mm256_storeu_pd(out,value);
}
