#!/usr/bin/env python3
"""Generate a local query extension; the pinned reference checkout is read-only."""
import hashlib
from pathlib import Path
import sys


def generate(source: Path, destination: Path) -> None:
    if hashlib.sha256(source.read_bytes()).hexdigest() != "a695c81f9aa4316c5f6d62916e16037ea43d6e1e5afed63d5b4d19bd1c654f7b":
        raise ValueError("B-spline query source changed; review the fused extension before rebuilding")
    code = source.read_text()
    anchor='using Clock = std::chrono::steady_clock;'
    if code.count(anchor)!=1:raise ValueError('unexpected kernel clock')
    code=code.replace(anchor,'''struct Clock {
  using time_point=std::chrono::steady_clock::time_point;
  static time_point now() {
    return experiment::detail::clock_enabled ? std::chrono::steady_clock::now() : time_point{};
  }
};''')
    anchor = '''struct PackedStencil {
  alignas(32) double deficits[64][4]{};
  std::uint64_t active[4]{};
};'''
    if code.count(anchor)!=1:
        raise ValueError("unexpected packed stencil source")
    code=code.replace(anchor, '''struct PackedStencil {
  alignas(32) double deficits[64][4];
  std::uint64_t active[4];
  PackedStencil() {
    const auto* r=experiment::detail::active_request;
    if(!(r && r->workspace && r->workspace->lazy_supports)) {
      for(auto& row:deficits)std::fill_n(row,4,0.);
      std::fill_n(active,4,0);
    }
    // Both pack_supports implementations overwrite all 256 coefficients and
    // all four masks before a packed stencil can be evaluated or unpacked.
  }
};''')
    anchor='Sample evaluate(const Policy& p,const Point& point,const Stencil& s,bool gradient) {'
    if code.count(anchor)!=1:raise ValueError('unexpected scalar sampler')
    code=code.replace(anchor,'#include "fused_bspline_weights.inc"\n#include "fused_bspline_gradient.inc"\n'+anchor+'''
  if(gradient)if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->vector_gradient)
    return vector_gradient_sample(p,point,s);
''')
    anchor='''    Weights a[4][3];for(int lane=0;lane<4;++lane)for(int axis=0;axis<3;++axis)a[lane][axis]=weights(points[lane][axis],p.h);
    __m256d w[3][4];for(int axis=0;axis<3;++axis)for(int i=0;i<4;++i)
      w[axis][i]=_mm256_set_pd(a[3][axis].w[i],a[2][axis].w[i],a[1][axis].w[i],a[0][axis].w[i]);'''
    if code.count(anchor)!=1:raise ValueError('unexpected packed basis setup')
    code=code.replace(anchor,'''    __m256d w[3][4];
    if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->vector_weights)
      packed_vector_weights(p,points,w);
    else {
      Weights a[4][3];for(int lane=0;lane<4;++lane)for(int axis=0;axis<3;++axis)a[lane][axis]=weights(points[lane][axis],p.h);
      for(int axis=0;axis<3;++axis)for(int i=0;i<4;++i)
        w[axis][i]=_mm256_set_pd(a[3][axis].w[i],a[2][axis].w[i],a[1][axis].w[i],a[0][axis].w[i]);
    }''')
    anchor='__attribute__((target("avx2,no-fma")))\nvoid packed_values(const Policy& p,const Point* points,const PackedStencil& s,double* out) {'
    if code.count(anchor)!=1:raise ValueError('unexpected packed evaluator')
    code=code.replace(anchor,'#include "fused_bspline_dense.inc"\n'+anchor+'''

  if(auto* r=experiment::detail::active_request; r && r->workspace && r->workspace->dense_evaluation &&
      (s.active[0]&s.active[1]&s.active[2]&s.active[3])==~std::uint64_t{0}) {
    dense_packed_values(p,points,s,out);return;
  }
''')
    code = code.replace('double elapsed(Clock::time_point t)', '#include "fused_bspline_tiled.inc"\ndouble elapsed(Clock::time_point t)')
    anchor = '  double controls[4];\n  if(compact) {'
    if code.count(anchor)!=1:
        raise ValueError("unexpected coarse control source")
    code = code.replace(anchor, '''  double controls[4];
  if(const auto* t=tiled_controls()) {
    std::size_t indices[4];tiled_indices(*t,q,box,indices);
    for(unsigned lane=0;lane<4;++lane)controls[lane]=t->data[indices[lane]];
  } else if(compact) {''')
    anchor = 'Stencil Field::stencil(const Key& key) const {'
    if code.count(anchor)!=1: raise ValueError("unexpected stencil source")
    code = code.replace(anchor, anchor+'''
  auto* cell_cache=prepare_cell_support_cache(identity_);
  if(cell_cache)if(const auto* hit=cell_cache->find(key))return *hit;
  const auto loaded = [&]() -> Stencil {
#ifdef METHOD05_AVX2
  if(const auto* t=tiled_controls()) {
    return tiled_stencil(*t,bounds_,key,policy_.cap);
  }
#endif
''')
    anchor='''  return result;
}
const ControlBounds& Field::query_bounds() const {'''
    if code.count(anchor)!=1: raise ValueError("unexpected stencil result boundary")
    code=code.replace(anchor,'''  return result;
  }();
  if(cell_cache)cell_cache->store(loaded);
  return loaded;
}
const ControlBounds& Field::query_bounds() const {''')
    # The two scalar coarse paths retain their validated nearest key/index.
    code=code.replace('field.data_[index]', 'coarse_control(field.data_,nearest,field.bounds_,index)')
    anchor = 'void vector_candidates(const std::vector<double>& lower,double upper,std::size_t seed,'
    if code.count(anchor) != 1:
        raise ValueError("unexpected vector candidate source")
    # The target attribute immediately before this include applies to the first
    # helper as well; vector_candidates retains its own explicit target.
    code = code.replace(anchor, '#include "fused_bspline_bounds.inc"\n#include "fused_bspline_direct_bounds.inc"\n__attribute__((target("avx2,no-fma")))\n' + anchor)
    code=code.replace('__attribute__((target("avx2,no-fma")))\n#include "fused_bspline_bounds.inc"',
                      '#include "fused_bspline_bounds.inc"')
    anchor='  std::size_t i=0;\n#ifdef METHOD05_AVX2\n  if(coarse_simd'
    if code.count(anchor)!=1:raise ValueError('unexpected affine entry')
    code=code.replace(anchor,'''#ifdef METHOD05_AVX2
  if(auto* request=experiment::detail::active_request;
      request && request->workspace && request->workspace->affine && Field::simd_available()) {
    auto& work=*request->workspace;
    if(!compact_selection)throw std::invalid_argument("affine bounds require compact keys");
    direct_affine_bounds(field,points,radii,cache,work,[&](const Point& p){return field.first(p);});
    const auto seed_start=Clock::now();std::size_t seed=0;
    if(request->count==0)for(std::size_t i=1;i<points.size();++i)
      if(cache.lower[i]<cache.lower[seed] || (cache.lower[i]==cache.lower[seed] && ids[i]<ids[seed]))seed=i;
    cache.statistics.seed_seconds+=elapsed(seed_start);cache.statistics.bound_seconds+=elapsed(t);
    cache.statistics.coarse_coefficient_reads+=4*points.size();
    return field.finish_minimum(points,radii,ids,cache,seed,value_simd,true);
  }
#endif
''' + anchor)
    anchor = '  if(coarse_simd && Field::simd_available())for(;i+4<=points.size();i+=4) {'
    if code.count(anchor) != 1:raise ValueError("unexpected coarse bound loop source")
    code = code.replace(anchor, '''  if(auto* r=experiment::detail::active_request;
      coarse_simd && Field::simd_available() && r && r->workspace && r->workspace->prefetch_bounds) {
    constexpr std::size_t block=32;std::size_t indices[block];
    for(;i+4<=points.size();) {
      const std::size_t count=std::min(block,(points.size()-i)/4*4);
      for(std::size_t k=0;k<count;k+=4) {
        four_locations(points.data()+i+k,field.policy_,field.bounds_,field.nx_,field.ny_,field.compact_index_,
            compact_selection?nullptr:cache.keys.data()+i+k,indices+k);
        const auto* tiled=tiled_controls();const auto* coefficients=tiled?tiled->data:field.data_;
        for(unsigned lane=0;lane<4;++lane)
          if(!(tiled && tiled->cap_tiles && tiled->cap_tiles[indices[k+lane]>>9]))__builtin_prefetch(coefficients+indices[k+lane],0,3);
      }
      for(std::size_t k=0;k<count;k+=4) {
        four_coarse_values(tiled_controls()?tiled_controls()->data:field.data_,indices+k,cache.offsets.data()+i+k,radii.data()+i+k,
            field.policy_,field.query_bounds_,cache.lower.data()+i+k,cache.statistics);
        cache.statistics.coarse_simd_points+=4;
      }
      i+=count;
    }
  }
''' + anchor)
    anchor = "void pack_supports(const double* data,const Box& bounds,std::size_t nx,std::size_t ny,\n    double cap,const Key* keys,PackedStencil& s,bool simd) {"
    if code.count(anchor) != 1:
        raise ValueError("unexpected packed support source")
    code = code.replace(anchor, '#include "fused_bspline_support.inc"\n#include "fused_bspline_cell_cache.inc"\n' + anchor + '''
  if(auto* request=experiment::detail::active_request;
      request && request->workspace && request->workspace->cell_supports) {
    cached_cell_supports(data,bounds,nx,ny,cap,keys,s,*request->workspace->cell_supports);
    return;
  }
#ifdef METHOD05_AVX2
  if (auto* request=experiment::detail::active_request;
      simd && request && request->workspace && request->workspace->vector_supports) {
    transposed_supports(data,bounds,nx,ny,cap,keys,s);
    return;
  }
#endif
''')
    anchor = "  const auto& field=*this;\n  auto key_for="
    if code.count(anchor) != 1:
        raise ValueError("unexpected B-spline finish-minimum source")
    code = code.replace(anchor, '''  const auto& field=*this;
  auto* temporal_request=experiment::detail::active_request;
  prepare_cell_support_cache(field.identity_);

  experiment::detail::TemporalQuery temporal(field,points,radii,cache,
      temporal_request ? temporal_request->workspace : nullptr);
  if(temporal_request && std::isfinite(temporal_request->validation_threshold)) {
    const double lower=*std::min_element(cache.lower.begin(),cache.lower.end());
    if(std::isfinite(lower) && lower>=temporal_request->validation_threshold) {
      ++temporal_request->workspace->validation_bound_certificates;
      // Sentinel witness: validation uses only this conservative lower bound.
      // No selected constraint row or exact-distance claim is constructed.
      return {lower,0,std::numeric_limits<std::size_t>::max(),-1,{},false};
    }
  }
#include "fused_bspline_finish.inc"
  auto key_for=''')
    anchor = "  cache.statistics.value_seconds+=elapsed(t);std::size_t evaluated=1;"
    if code.count(anchor) != 1:
        raise ValueError("unexpected seed value source")
    code = code.replace(anchor, anchor + "\n  temporal.record(seed,raw);")
    anchor = "  auto accept=[&](std::size_t i,double value) {"
    if code.count(anchor) != 1:
        raise ValueError("unexpected candidate value source")
    code = code.replace(anchor, anchor + "\n    temporal.record(i,value);")
    anchor = "  t=Clock::now();const auto sample=evaluate(field.policy_,points[winner],active,true);"
    if code.count(anchor) != 1:
        raise ValueError("unexpected B-spline gradient source")
    code = code.replace(anchor, """  if (auto* request=experiment::detail::active_request; request && !request->gradients)
  {
    return {best,raw,winner,ids[winner],{},active.active==0};
  }
""" + anchor)
    destination.write_text('#include "fused_bspline_query.h"\n#include <numeric>\n#include <optional>\n' + code)


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
