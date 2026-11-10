// Included in the pinned query kernel's anonymous namespace. The coefficient
// values and subtraction order match pack_supports; only the FP64 layout
// conversion changes from scalar scatter stores to a four-sphere transpose.
#ifdef METHOD05_AVX2


__attribute__((target("avx2,no-fma")))
void transposed_supports(const double* data, const Box& bounds, std::size_t nx, std::size_t ny,
                         double cap, const Key* keys, PackedStencil& s)
{
    bool capped[4]{};
    if(const auto* t=tiled_controls();t && t->cap_tiles)for(int lane=0;lane<4;++lane)capped[lane]=uniform_cap_support(*t,bounds,keys[lane]);
    if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->prefetch_supports && tiled_controls())
    {
        const auto* t=tiled_controls();
        for(unsigned lane=0;lane<4;++lane)for(unsigned z=0;z<4;++z)for(unsigned y=0;y<4;++y)
        {
            if(capped[lane])continue;
            const auto x=std::size_t(keys[lane][0]-bounds.lower[0]);
            const auto at=tiled_index(*t,x,keys[lane][1]-bounds.lower[1]+y,keys[lane][2]-bounds.lower[2]+z);
            __builtin_prefetch(t->data+at,0,3);
            if((x&7)>4)__builtin_prefetch(t->data+at+512-(x&7),0,3);
        }
    }
    static constexpr auto spread = [] {
        std::array<std::uint64_t,16> table{};
        for(unsigned mask=0;mask<16;++mask)for(unsigned x=0;x<4;++x)
            table[mask]|=std::uint64_t((mask>>x)&1U)<<(16*x);
        return table;
    }();
    for (unsigned lane=0; lane<4; ++lane) s.active[lane] = 0;
    const auto cap4 = _mm256_set1_pd(cap);
    for (unsigned z=0; z<4; ++z)
        for (unsigned y=0; y<4; ++y)
        {
            __m256d row[4];
            for (unsigned lane=0; lane<4; ++lane)
            {
                if(capped[lane]){row[lane]=_mm256_setzero_pd();continue;}
                const auto& key = keys[lane];
                const auto offset = std::size_t(key[0]-bounds.lower[0]) + nx *
                    (std::size_t(key[1]-bounds.lower[1])+y + ny*(std::size_t(key[2]-bounds.lower[2])+z));
                const auto* t=tiled_controls();
                row[lane] = _mm256_sub_pd(t ? tiled_row(*t,key[0]-bounds.lower[0],key[1]-bounds.lower[1]+y,key[2]-bounds.lower[2]+z)
                                                           : _mm256_loadu_pd(data+offset), cap4);
                const unsigned active = unsigned(_mm256_movemask_pd(
                    _mm256_cmp_pd(row[lane], _mm256_setzero_pd(), _CMP_NEQ_OQ)));
                if(t) s.active[lane] |= spread[active] << (y*4+z);
                else for (unsigned x=0; x<4; ++x)
                    s.active[lane] |= std::uint64_t((active>>x)&1U) << (x*16+y*4+z);
            }
            const auto a = _mm256_unpacklo_pd(row[0],row[1]);
            const auto b = _mm256_unpackhi_pd(row[0],row[1]);
            const auto c = _mm256_unpacklo_pd(row[2],row[3]);
            const auto d = _mm256_unpackhi_pd(row[2],row[3]);
            const unsigned slot = y*4+z;
            _mm256_store_pd(s.deficits[slot], _mm256_permute2f128_pd(a,c,0x20));
            _mm256_store_pd(s.deficits[16+slot], _mm256_permute2f128_pd(b,d,0x20));
            _mm256_store_pd(s.deficits[32+slot], _mm256_permute2f128_pd(a,c,0x31));
            _mm256_store_pd(s.deficits[48+slot], _mm256_permute2f128_pd(b,d,0x31));
        }
}
#endif
