const experiment::FusedWorkspace::TiledControls* tiled_controls()
{
    const auto* r=experiment::detail::active_request;
    return r && r->workspace ? r->workspace->tiled : nullptr;
}

double tiled_control(const experiment::FusedWorkspace::TiledControls& t,std::size_t index)
{
    if(t.cap_tiles && t.cap_tiles[index>>9])return experiment::detail::active_request->workspace->cap_value;
    return t.data[index];
}
std::size_t tiled_index(const experiment::FusedWorkspace::TiledControls& t,std::size_t x,std::size_t y,std::size_t z)
{
    return 512*((x>>3)+t.blocks_x*((y>>3)+t.blocks_y*(z>>3)))+(x&7)+8*((y&7)+8*(z&7));
}
bool uniform_cap_support(const experiment::FusedWorkspace::TiledControls& t,const Box& bounds,const Key& key)
{
    if(!t.cap_tiles)return false;
    const auto x=std::size_t(key[0]-bounds.lower[0]),y=std::size_t(key[1]-bounds.lower[1]),z=std::size_t(key[2]-bounds.lower[2]);
    const std::size_t xs[2]{x>>3,(x+3)>>3},ys[2]{y>>3,(y+3)>>3},zs[2]{z>>3,(z+3)>>3};
    for(unsigned a=0;a<(xs[0]==xs[1]?1:2);++a)for(unsigned b=0;b<(ys[0]==ys[1]?1:2);++b)for(unsigned c=0;c<(zs[0]==zs[1]?1:2);++c)
        if(!t.cap_tiles[xs[a]+t.blocks_x*(ys[b]+t.blocks_y*zs[c])])return false;
    return true;
}
double coarse_control(const double* original,const Key& nearest,const Box& bounds,std::size_t index)
{
    if(const auto* t=tiled_controls()) return tiled_control(*t,tiled_index(*t,nearest[0]-bounds.lower[0],nearest[1]-bounds.lower[1],nearest[2]-bounds.lower[2]));
    return original[index];
}
#ifdef METHOD05_AVX2
__attribute__((target("avx2,no-fma")))
void tiled_indices(const experiment::FusedWorkspace::TiledControls& t,const __m128i* q,const Box& bounds,std::size_t* indices)
{
    __m128i r[3];for(int a=0;a<3;++a)r[a]=_mm_sub_epi32(q[a],_mm_set1_epi32(std::int32_t(bounds.lower[a])));
    const auto block=_mm_add_epi32(_mm_srli_epi32(r[0],3),_mm_mullo_epi32(_mm_set1_epi32(t.blocks_x),
        _mm_add_epi32(_mm_srli_epi32(r[1],3),_mm_mullo_epi32(_mm_set1_epi32(t.blocks_y),_mm_srli_epi32(r[2],3)))));
    const auto mask=_mm_set1_epi32(7);
    const auto within=_mm_or_si128(_mm_and_si128(r[0],mask),_mm_or_si128(_mm_slli_epi32(_mm_and_si128(r[1],mask),3),
                                                                 _mm_slli_epi32(_mm_and_si128(r[2],mask),6)));
    std::int32_t out[4];_mm_storeu_si128(reinterpret_cast<__m128i*>(out),_mm_or_si128(_mm_slli_epi32(block,9),within));
    for(int i=0;i<4;++i) indices[i]=out[i];
}
__attribute__((target("avx2,no-fma")))
__m256d tiled_row(const experiment::FusedWorkspace::TiledControls& t,std::size_t x,std::size_t y,std::size_t z)
{
    const auto i=tiled_index(t,x,y,z);
    if((x&7)<=4) return _mm256_loadu_pd(t.data+i);
    if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->aligned_support_rows)
    {
        const auto offset=x&7,next=i+512-offset;
        if(offset==6)return _mm256_insertf128_pd(_mm256_castpd128_pd256(_mm_loadu_pd(t.data+i)),_mm_loadu_pd(t.data+next),1);
        const auto a=_mm256_loadu_pd(t.data+i-(offset-4)),b=_mm256_loadu_pd(t.data+next);
        if(offset==5)return _mm256_blend_pd(_mm256_permute4x64_pd(a,_MM_SHUFFLE(3,3,2,1)),_mm256_permute4x64_pd(b,0),8);
        return _mm256_blend_pd(_mm256_permute4x64_pd(b,_MM_SHUFFLE(2,1,0,0)),_mm256_permute4x64_pd(a,255),1);
    }
    double row[4];for(unsigned k=0;k<4;++k)row[k]=t.data[tiled_index(t,x+k,y,z)];
    return _mm256_loadu_pd(row);
}
__attribute__((target("avx2,no-fma")))
Stencil tiled_stencil(const experiment::FusedWorkspace::TiledControls& t,const Box& bounds,const Key& key,double cap)
{
    Stencil result; result.first=key;
    if(uniform_cap_support(t,bounds,key))return result;
    for(unsigned z=0;z<4;++z)for(unsigned y=0;y<4;++y)
    {
        double row[4];_mm256_storeu_pd(row,tiled_row(t,key[0]-bounds.lower[0],key[1]-bounds.lower[1]+y,key[2]-bounds.lower[2]+z));
        for(unsigned x=0;x<4;++x)
        {
            const auto slot=x*16+y*4+z;
            if(!std::isfinite(row[x])||row[x]>cap)throw std::runtime_error("Invalid tiled B-spline coefficient");
            result.deficits[slot]=row[x]-cap;
            if(result.deficits[slot]!=0)result.active|=std::uint64_t{1}<<slot;
        }
    }
    return result;
}

#endif
