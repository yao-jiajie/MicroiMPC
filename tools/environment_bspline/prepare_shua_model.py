#!/usr/bin/env python3
"""Add an opt-in startup sphere-AABB SAH partition to the pinned SHUA model."""
import hashlib
from pathlib import Path
import sys


def generate(source,destination):
    if hashlib.sha256(source.read_bytes()).hexdigest()!='027dd994fde3d71d786e454e2f467b24823ac0b5d663d5142726ef82a8494ad7':
        raise ValueError('SHUA model changed; review the independent hierarchy builder')
    code=source.read_text();anchor='  nodes.push_back({begin, end});'
    if code.count(anchor)!=1:raise ValueError('unexpected SHUA hierarchy source')
    code=code.replace(anchor,anchor+'''
  if(sphere_sah_bvh && end-begin>8) {
    const int mid=sahPartition(*this,begin,end);
    const int l=build(begin,mid),r=build(mid,end);
    nodes[n].left=l;nodes[n].right=r;
    return n;
  }
''')
    code=code.replace('#include "model/model.hpp"','#include "model/model.hpp"\n#include "shua_bvh_builder.h"')
    destination.write_text(code)


if __name__=='__main__':generate(Path(sys.argv[1]),Path(sys.argv[2]))
