#!/usr/bin/env python3
"""Generate a local query extension; the pinned reference checkout is read-only."""
import hashlib
from pathlib import Path
import sys


def generate(source: Path, destination: Path) -> None:
    if hashlib.sha256(source.read_bytes()).hexdigest() != "a695c81f9aa4316c5f6d62916e16037ea43d6e1e5afed63d5b4d19bd1c654f7b":
        raise ValueError("B-spline query source changed; review the fused extension before rebuilding")
    code = source.read_text()
    anchor = "void pack_supports(const double* data,const Box& bounds,std::size_t nx,std::size_t ny,\n    double cap,const Key* keys,PackedStencil& s,bool simd) {"
    if code.count(anchor) != 1:
        raise ValueError("unexpected packed support source")
    code = code.replace(anchor, '#include "fused_bspline_support.inc"\n' + anchor + '''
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
  experiment::detail::TemporalQuery temporal(field,points,radii,cache,
      temporal_request ? temporal_request->workspace : nullptr);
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
    return {best,raw,winner,ids[winner],{},active.active==0};
""" + anchor)
    destination.write_text('#include "fused_bspline_query.h"\n#include <numeric>\n' + code)


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
