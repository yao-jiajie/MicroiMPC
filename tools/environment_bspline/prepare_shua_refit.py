#!/usr/bin/env python3
"""Preserve the pinned SHUA refit and select only its AoS-to-SoA load method."""
import hashlib
from pathlib import Path
import sys


def generate(source, destination):
    if hashlib.sha256(source.read_bytes()).hexdigest()!='d87118f7ee93fd4185cb9943cee7aa7ed9d4058c4a1115f71d228ffe9756f96b':
        raise ValueError('SHUA refit changed; review before using the local load extension')
    code=source.read_text()
    anchor='void refit(const Model &m, Scratch &s) {'
    if code.count(anchor)!=1:raise ValueError('unexpected SHUA refit entry')
    helpers='''template<bool Scalar> inline __m256 gatherCenters(const float* data,__m256i packed,const int* indices) {
  if constexpr(Scalar) return _mm256_setr_ps(data[indices[0]],data[indices[1]],data[indices[2]],data[indices[3]],
                                           data[indices[4]],data[indices[5]],data[indices[6]],data[indices[7]]);
  else return _mm256_i32gather_ps(data,packed,4);
}
template<bool ScalarGather>
void refitImpl(const Model &m, Scratch &s) {'''
    code=code.replace(anchor,helpers)
    for offset in ('',' + 1',' + 2'):
        before=f'_mm256_i32gather_ps(s.centers.data(){offset}, indices, 4)'
        after=f'gatherCenters<ScalarGather>(s.centers.data(){offset}, indices, m.gather_indices.data()+k)'
        if code.count(before)!=1:raise ValueError('unexpected SHUA gather expression')
        code=code.replace(before,after)
    anchor='double lower(const Box &a, const Box &b) {'
    if code.count(anchor)!=1:raise ValueError('unexpected SHUA bound entry')
    code=code.replace(anchor,'''void refit(const Model& m,Scratch& s) {
  if(scalar_refit_gather)refitImpl<true>(m,s);
  else refitImpl<false>(m,s);
}
'''+anchor)
    destination.write_text('#include "shua_refit_policy.h"\n'+code)


if __name__=='__main__':generate(Path(sys.argv[1]),Path(sys.argv[2]))
