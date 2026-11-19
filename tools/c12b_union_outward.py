"""Numerical upper bounds for a complete ball against a union of convex sources.

For each spherical triangle and radial interval, its curved frustum is within
r_outer*(1-plane_distance) of the convex hull of its six endpoint vertices.
Distance to one convex source is convex and 1-Lipschitz. The minimum, over
sources, of the maximum endpoint distance plus this deviation bounds the
entire frustum. Adaptive angular/radial subdivision covers the whole ball,
including filled cavities. No Boolean mesh is trusted by this checker.
"""
from __future__ import annotations
import os
for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
import math
import igl
import numpy as np
import trimesh

GUARD = 1e-8


def convex_distances(points, refs):
    result=np.zeros((len(points),len(refs)))
    for j,ref in enumerate(refs.values()):
        planes=ref['planes']
        for start in range(0,len(points),4096):
            p=points[start:start+4096]
            outside=np.max(p@planes[:,:3].T+planes[:,3],axis=1)>0
            if np.any(outside):
                surface=ref['surface']
                sq,_,_=igl.point_mesh_squared_distance(p[outside],surface.vertices,surface.faces)
                result[start+np.flatnonzero(outside),j]=np.sqrt(np.maximum(sq,0))
    return result


def ball_outward_upper(center,radius,refs,limit=.010,maximum_cells=1_000_000):
    center=np.asarray(center,dtype=float)
    if (center.shape != (3,) or not np.isfinite(center).all() or not math.isfinite(radius)
            or radius<=0 or not math.isfinite(limit) or limit<=0 or not refs or maximum_cells<1):
        raise ValueError('invalid outward bound input')
    # A ball inside the offset of any single convex source needs no subdivision.
    for ref in refs.values():
        p=ref['planes'];depth=-float(np.max(p[:,:3]@center+p[:,3]))
        if depth>=0 and radius-depth+4*GUARD<=limit:
            return {'passed':True,'upper_m':max(0.,radius-depth)+4*GUARD,'cells':0,
                    'method':'single convex inscribed-ball bound','formal_interval_certificate':False}
    mesh=trimesh.creation.icosphere(subdivisions=0,radius=1.)
    triangles=mesh.vertices[mesh.faces]
    lo=np.zeros(len(triangles));hi=np.ones(len(triangles));depth=np.zeros(len(triangles),dtype=int)
    visited=0;worst=0.;max_depth=0
    while len(triangles):
        # Bounded chunks also bound distance-matrix memory for many convex pieces.
        tri,triangles=triangles[:512],triangles[512:]
        a,lo=lo[:512],lo[512:];b,hi=hi[:512],hi[512:];level,depth=depth[:512],depth[512:]
        visited+=len(tri)
        if visited>maximum_cells:
            raise ValueError('outward bound cell budget exhausted')
        local=np.concatenate((tri*a[:,None,None],tri*b[:,None,None]),axis=1)
        points=center+radius*local.reshape(-1,3)
        unique,inverse=np.unique(points,axis=0,return_inverse=True)
        distances=convex_distances(unique,refs)[inverse].reshape(len(tri),6,len(refs))
        actual=np.min(distances,axis=2)
        if np.max(actual)>limit+4*GUARD:
            row,vertex=np.unravel_index(np.argmax(actual),actual.shape)
            return {'passed':False,'witness_m':float(actual[row,vertex]),
                'point_m':(center+radius*local[row,vertex]).tolist(),'cells':visited,
                'method':'sampled ball point exceeds bound','formal_interval_certificate':False}
        normal=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
        normal/=np.linalg.norm(normal,axis=1)[:,None]
        plane=np.abs(np.einsum('ij,ij->i',normal,tri[:,0]))
        deviation=radius*b*np.maximum(0.,1-plane)
        upper=np.min(np.max(distances,axis=1),axis=1)+deviation+4*GUARD
        passed=upper<=limit
        if np.any(passed):worst=max(worst,float(upper[passed].max()))
        max_depth=max(max_depth,int(level.max()))
        failed=~passed
        t=tri[failed];aa=a[failed];bb=b[failed];levels=level[failed]
        if not len(t):continue
        if np.any(levels>=32):raise ValueError('outward bound subdivision limit')
        angular=np.max(np.linalg.norm(t-np.roll(t,1,axis=1),axis=2),axis=1)*bb
        radial=(bb-aa)>angular/2
        extra_t=[];extra_a=[];extra_b=[];extra_level=[]
        if np.any(radial):
            tr=t[radial];l=aa[radial];h=bb[radial];mid=(l+h)/2
            extra_t.extend([tr,tr]);extra_a.extend([l,mid]);extra_b.extend([mid,h]);extra_level.extend([levels[radial]+1]*2)
        if np.any(~radial):
            tr=t[~radial];mids=(tr+np.roll(tr,-1,axis=1))/2;mids/=np.linalg.norm(mids,axis=2)[:,:,None]
            children=[np.stack([tr[:,0],mids[:,0],mids[:,2]],axis=1),
                np.stack([tr[:,1],mids[:,1],mids[:,0]],axis=1),
                np.stack([tr[:,2],mids[:,2],mids[:,1]],axis=1),mids]
            extra_t.extend(children);extra_a.extend([aa[~radial]]*4);extra_b.extend([bb[~radial]]*4);extra_level.extend([levels[~radial]+1]*4)
        triangles=np.concatenate([*extra_t,triangles]);lo=np.concatenate([*extra_a,lo]);hi=np.concatenate([*extra_b,hi]);depth=np.concatenate([*extra_level,depth])
    return {'passed':True,'upper_m':worst,'cells':visited,'maximum_subdivision_level':max_depth,
        'method':'convex-distance bounds over complete adaptive curved frusta',
        'arithmetic_allowance_m':4*GUARD,'formal_interval_certificate':False}
