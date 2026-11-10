__attribute__((target("avx2,no-fma")))
Sample vector_gradient_sample(const Policy& p,const Point& point,const Stencil& s,bool value=true)
{
    Sample out;out.value=p.cap-p.correction;if(!s.active)return out;
    Weights a[3];
    if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->vector_weights)
    {
        const auto v=vector_weights<true>(_mm256_setr_pd(point[0],point[1],point[2],point[0]),p.h);
        for(int k=0;k<4;++k){double w[4],d[4];_mm256_storeu_pd(w,v.w[k]);_mm256_storeu_pd(d,v.d[k]);
            for(int axis=0;axis<3;++axis){a[axis].w[k]=w[axis];a[axis].d[k]=d[axis];}}
    }
    else for(int axis=0;axis<3;++axis)a[axis]=weights(point[axis],p.h);
    auto gradient=_mm256_setzero_pd();const auto h=_mm256_set1_pd(p.h);
    for(auto bits=s.active;bits;bits&=bits-1)
    {
        const auto slot=unsigned(__builtin_ctzll(bits));const unsigned x=slot/16,y=slot/4%4,z=slot%4;
        const double d=s.deficits[slot],wx=a[0].w[x],wy=a[1].w[y],wz=a[2].w[z];
        if(value)out.value+=((d*wx)*wy)*wz;
        auto term=_mm256_mul_pd(_mm256_set1_pd(d),_mm256_setr_pd(a[0].d[x],a[1].d[y],a[2].d[z],0));
        term=_mm256_mul_pd(term,_mm256_setr_pd(wy,wz,wx,0));
        term=_mm256_mul_pd(term,_mm256_setr_pd(wz,wx,wy,0));
        gradient=_mm256_add_pd(gradient,_mm256_div_pd(term,h));
    }
    double values[4];_mm256_storeu_pd(values,gradient);
    for(int d=0;d<3;++d)out.gradient[d]=values[d];
    if(!std::isfinite(out.value) || !std::all_of(out.gradient.begin(),out.gradient.end(),[](double x){return std::isfinite(x);}))
        throw std::overflow_error("Nonfinite vector B-spline sample");
    return out;
}
