#!/usr/bin/env python3
"""Bit-preserving offline 8x8x8 layout for the independent B-spline field."""
import argparse
import hashlib
import json
import os
from pathlib import Path


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(8*1024*1024),b''): digest.update(block)
    return digest.hexdigest()


def prepare(metadata, destination):
    import numpy as np
    meta=json.loads(metadata.read_text())
    if meta['dtype']!='float64' or not meta['complete'] or meta['interpolation_correction_m']!=0:
        raise ValueError('expected complete unshifted FP64 field')
    source=metadata.parent/meta['data_file']
    if sha(source)!=meta['data_sha256']: raise ValueError('source hash mismatch')
    xyz=np.asarray(meta['control_upper_exclusive'])-meta['control_lower']
    blocks=(xyz+7)//8
    destination.mkdir(parents=True,exist_ok=True)
    binary=destination/'controls.tiled8.float64.bin'
    original=np.memmap(source,dtype='<f8',mode='r',shape=tuple(xyz[::-1]))
    temporary=binary.with_suffix(binary.suffix+'.tmp')
    output=np.memmap(temporary,dtype='<f8',mode='w+',shape=(*blocks[::-1],8,8,8))
    checked=0
    for z in range(int(blocks[2])):
        slab=np.full((8,blocks[1]*8,blocks[0]*8),meta['cap_m'],dtype='<f8')
        count=min(8,int(xyz[2])-z*8)
        slab[:count,:xyz[1],:xyz[0]]=original[z*8:z*8+count]
        tiled=slab.reshape(8,blocks[1],8,blocks[0],8).transpose(1,3,0,2,4).copy()
        output[z]=tiled
        restored=np.asarray(output[z]).transpose(2,0,3,1,4).reshape(8,blocks[1]*8,blocks[0]*8)
        # uint64 comparison verifies signed zeros and every original bit too.
        if not np.array_equal(restored[:count,:xyz[1],:xyz[0]].view('<u8'),original[z*8:z*8+count].view('<u8')):
            raise ValueError('tiled control round trip mismatch')
        checked+=count*int(xyz[1])*int(xyz[0])
    output.flush()
    del output
    os.replace(temporary,binary)
    result={'schema':'microimpc-tiled-controls-v1','source_metadata':str(metadata.resolve()),
            'source_data_sha256':meta['data_sha256'],'source_metadata_sha256':sha(metadata),
            'control_lower':meta['control_lower'],'control_upper_exclusive':meta['control_upper_exclusive'],
            'tile_size':8,'blocks_xyz':list(map(int,blocks)),'data_file':binary.name,
            'data_sha256':sha(binary),'data_bytes':binary.stat().st_size,
            'verified_controls':checked,'bitwise_round_trip':True,
            'axis_order':'block_z,block_y,block_x,z,y,x; x contiguous',
            'scope':'storage permutation only; same coefficients, resolution, field and query domain'}
    (destination/'tiled_controls.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def verify(path, expected_source=None):
    m=json.loads(path.read_text())
    source=Path(m['source_metadata'])
    if expected_source is not None and source.resolve()!=expected_source.resolve():
        raise ValueError('tiled controls belong to another source')
    original=json.loads(source.read_text())
    if (m['schema']!='microimpc-tiled-controls-v1' or m['tile_size']!=8 or not m['bitwise_round_trip'] or
            m['source_metadata_sha256']!=sha(source) or m['source_data_sha256']!=original['data_sha256'] or
            m['control_lower']!=original['control_lower'] or m['control_upper_exclusive']!=original['control_upper_exclusive']):
        raise ValueError('tiled control identity mismatch')
    dims=[b-a for a,b in zip(m['control_lower'],m['control_upper_exclusive'])]
    blocks=[(v+7)//8 for v in dims]
    count=dims[0]*dims[1]*dims[2]
    binary=path.parent/m['data_file']
    size=blocks[0]*blocks[1]*blocks[2]*512*8
    if (m['blocks_xyz']!=blocks or m['verified_controls']!=count or size!=m['data_bytes'] or
            binary.stat().st_size!=size or sha(binary)!=m['data_sha256']):
        raise ValueError('tiled control payload/shape mismatch')
    return m


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('field_metadata',type=Path);p.add_argument('destination',type=Path)
    p.add_argument('--ensure',action='store_true',help='verify an existing cache or build a missing one')
    args=p.parse_args()
    path=args.destination/'tiled_controls.json'
    result=verify(path,args.field_metadata) if args.ensure and path.exists() else prepare(args.field_metadata,args.destination)
    print(json.dumps(result,indent=2))
