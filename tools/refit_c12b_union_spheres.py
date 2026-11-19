#!/usr/bin/env python3
"""Offline per-link C12B union-aware sphere selection, including the fixed base.

The Boolean union supplies radius proposals only. Export independently checks
complete source-volume coverage and complete-ball outward bounds against the
original declared convex pieces; no Boolean mesh enters runtime validation.
Run prepare/fit with the geometry project's Python and depth/export with the
distance project's Python. Export stages all checks before optional publication.
"""
from __future__ import annotations
import argparse
import copy
import os
from pathlib import Path
import sys
from types import SimpleNamespace

for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
import numpy as np
from build_c12a_sphere_budget import (
    candidates, ensure_witness_cover, integer_problem, select_cover, holdout_audit,
)
from build_c12a_sphere_precision import (
    ASD_DEFAULT, REPO, adaptive_cover, audit_precision, body_outward_budget,
    digest, independent_probes, read_json, references_for, source_clearance,
    transform, validate_precision, write_json, write_model,
)
from preview_c12a_sphere_model import preview


def prepare(model, cache, grid_cache):
    import manifold3d as md
    import trimesh
    sys.path.insert(0, str(ASD_DEFAULT))
    from ball_decompose.solver import _load_native
    from methods.method_01_spheres.runner import runtime_info, source_info
    native = _load_native()
    identity = {'model': model, 'tool_sha256': digest(Path(__file__)),
        'asd': {'runtime': runtime_info(), 'source': source_info()}}
    request = cache/'request.json'
    if request.exists() and read_json(request) != identity:
        raise ValueError('preparation identity changed; use a new cache')
    write_json(request, identity)
    for body in model['bodies']:
        name = body['id']
        refs = references_for(body)
        args = SimpleNamespace(cache=cache, grid_cache=grid_cache,
            grid_spacing=.002, maximum=body_outward_budget(model['precision_cover'], name))
        blocks = []
        union = None
        for piece in body['pieces']:
            ref = refs[piece['path']]
            block, _, _ = candidates(piece, ref, args, native, stride=3)
            blocks.append(block)
            hull = trimesh.convex.convex_hull(ref['vertices'])
            part = md.Manifold(md.Mesh64(np.asarray(hull.vertices, dtype=np.float64),
                np.asarray(hull.faces, dtype=np.uint32)))
            if part.status() != md.Error.NoError:
                raise ValueError('union proposal mesh construction failed')
            union = part if union is None else union+part
        # Complete incumbent remains available; no unchecked candidate replaces it.
        original = np.array([[*s['center_m'],s['radius_m']] for s in body['spheres']])
        balls = np.vstack(blocks)
        probes = np.vstack([independent_probes(ref) for ref in refs.values()])
        balls, _ = ensure_witness_cover(probes, balls, [None]*len(balls), body['pieces'], refs, args, native)
        initial_count = len(balls)
        mesh = union.to_mesh64()
        np.savez(cache/f'pool-{name}.npz', balls=np.vstack([balls,original]), initial_count=initial_count,
            original_count=len(original))
        np.savez(cache/f'union-{name}.npz', vertices=mesh.vert_properties, faces=mesh.tri_verts)
        print('PREPARED', name, flush=True)


def measure_depth(model, cache):
    import igl
    for body in model['bodies']:
        name=body['id']
        path=cache/f'pool-{name}.npz'
        data=dict(np.load(path))
        mesh=np.load(cache/f'union-{name}.npz')
        squared,_,_=igl.point_mesh_squared_distance(data['balls'][:,:3],mesh['vertices'],mesh['faces'])
        cap=body_outward_budget(model['precision_cover'],name)
        data['balls'][:,3]=np.maximum(data['balls'][:,3],np.sqrt(np.maximum(squared,0))+cap-.0001)
        np.savez(path,**data)
        print('RADIUS PROPOSALS',name,flush=True)


def fit(body, cache, seconds, threads):
    sys.path.insert(0,str(ASD_DEFAULT))
    from ball_decompose.solver import _load_native
    native=_load_native()
    name=body['id']; data=dict(np.load(cache/f'pool-{name}.npz')); balls=data['balls']
    refs=references_for(body)
    points=np.vstack([independent_probes(ref) for ref in refs.values()])
    initial=list(range(int(data['initial_count']),len(balls)))
    chosen,selection=select_cover(balls,points,native,seconds,threads,rounds=16,initial=initial)
    pool=set(selection['pool_candidate_indices'])|set(chosen)
    best=None
    history=[]
    for cycle in range(3):
        for iteration in range(16):
            witnesses=[]; checks=[]
            for ref in refs.values():
                check,_=adaptive_cover(ref['vertices'],ref,balls[chosen],witnesses=witnesses,
                    maximum_witnesses=len(witnesses)+32768,witness_margin=.00005)
                checks.append(check)
            print('VOLUME',name,cycle,iteration,len(chosen),len(witnesses),flush=True)
            if all(check['passed'] for check in checks):
                break
            w=np.array(witnesses)
            _,indices=np.unique(np.rint(w/.00005).astype(np.int64),axis=0,return_index=True)
            points=np.vstack([points,w[indices]])
            ci,r2,pi=integer_problem(balls,points)
            chosen=sorted(set(chosen)|set(native.repair_cover(ci,r2,pi,chosen)))
            pool.update(chosen)
        else:
            raise ValueError('bounded source-volume repair did not converge')
        history.append({'cycle':cycle,'sphere_count':len(chosen),'volume_checks':checks})
        if best is None or len(chosen)<len(best):
            best=list(chosen)
            np.savez(cache/f'union-fit-{name}.npz',balls=balls,chosen=best)
        if cycle==2:
            break
        ci,r2,pi=integer_problem(balls,points)
        proposal=list(native.polish_cover(ci,r2,pi,sorted(pool),chosen,seconds,'cpsat',threads))
        if len(proposal)>=len(chosen):
            break
        chosen=proposal
    write_json(cache/f'fit-{name}.json',{'body':name,'candidate_count':len(balls),
        'sphere_count':len(best),'master':selection,'history':history,
        'global_minimum_proved':False})


def provenance(center, body, refs):
    for piece in body['pieces']:
        grid=piece['asd_candidate_grid']; matrix=np.array(piece['T_body_mesh'])
        local=(center-matrix[:3,3])@matrix[:3,:3]
        step=grid['candidate_spacing_m']/grid['stride']
        lattice=np.rint((local-grid['grid_origin_m'])/step).astype(int)
        if np.any(lattice<0) or np.max(np.abs(local-(grid['grid_origin_m']+lattice*step)))>1e-12:
            continue
        if source_clearance(center[None,:],refs[piece['path']])[0]<-1e-12:
            continue
        return piece['path'],lattice.tolist()
    raise ValueError('selected center is outside every declared ASD source lattice')


def export(model, source, fits, output, publish):
    from shutil import copyfile
    source_hash=digest(source)
    result=copy.deepcopy(model)
    rows=[]; input_hashes={}; count=0
    for i,body in enumerate(result['bodies']):
        path=fits/f"union-fit-{body['id']}.npz"
        input_hashes[path.name]=digest(path)
        data=np.load(path); balls=data['balls']; indices=data['chosen']
        if (indices.ndim!=1 or indices.dtype.kind not in 'iu' or len(indices)!=len(set(indices.tolist()))
                or np.any(indices<0) or np.any(indices>=len(balls)) or not np.isfinite(balls).all()):
            raise ValueError('invalid selected sphere indices')
        before=len(body['spheres'])
        if len(indices)<before:
            refs=references_for(body)
            selected=[]
            for index in indices:
                center=balls[index,:3]; radius=float(balls[index,3])
                piece,lattice=provenance(center,body,refs)
                selected.append({'id':count,'center_m':center.tolist(),'radius_m':radius,
                    'raw_radius_m':radius-.0001,'source_piece':piece,'source_ball_index':int(index),
                    'asd_center_index':lattice,'asd_grid_stride':1})
                count+=1
            body['spheres']=selected
            body['radius_policy']='per_link_convex_union'
            for piece in body['pieces']:
                piece['asd_ball_count']=len(balls);piece['asd_optimal']=False
                piece['asd_count_bounds']=[1,len(selected)]
        else:
            for sphere in body['spheres']:
                sphere['id']=count;count+=1
        rows.append({'body':body['id'],'candidate_count':len(balls),'input_count':before,
            'sphere_count':len(body['spheres']),'independent_link_fit':True})
    result['sphere_count']=count
    result['coverage']['basis']='full source-volume boxes and complete-ball outward convex-union bounds'
    result['selection']={'bodies':rows,'input_sphere_count':model['sphere_count'],'output_sphere_count':count}
    result['generation']={'method':'ASD centers; per-link union radius proposals; independently bounded complete balls',
        'source_model_sha256':source_hash,'tool_sha256':digest(Path(__file__)),
        'outward_checker_sha256':digest(REPO/'tools/c12b_union_outward.py'),
        'validation_tool_sha256':digest(REPO/'tools/build_c12a_sphere_precision.py'),
        'fit_input_sha256':input_hashes,'base_retained':True,'global_minimum_proved':False,
        'maximum_outward_m':.010,'per_link_geometry_only':True,
        'boolean_mesh_used_for_proposals_only':True}
    if output.exists():
        raise ValueError('choose a new checked-export directory')
    write_model(result,output)
    validation=validate_precision(output/'model.json')
    write_json(output/'validation.json',validation)
    geometry=audit_precision(output/'model.json')
    write_json(output/'geometry_error.json',geometry)
    write_json(output/'holdout.json',{'model_sha256':digest(output/'model.json'),**holdout_audit(result)})
    write_json(output/'selection.json',{'model_sha256':digest(output/'model.json'),**result['selection']})
    preview(output/'model.json',output/'preview.html')
    if digest(source)!=source_hash or any(digest(fits/name)!=value for name,value in input_hashes.items()):
        raise ValueError('source or selected candidates changed during validation')
    table='\n'.join(f"| {r['body']} | {r['sphere_count']} | 10 |" for r in rows)
    (output/'README.md').write_text(
        '# C12B 本体球模型\n\n'
        f'当前 **{count} 球**，包含底座和六个运动连杆，裸法兰无工具。各连杆独立选球，参照其原始声明凸部件的并集。\n\n'
        '| 连杆 | 球数 | 最大外凸预算 / mm |\n| --- | ---: | ---: |\n'+table+'\n\n'
        f"完整体积覆盖检查访问 {validation['visited_boxes']:,} 个空间盒；内凹数值上界为 0 mm。"
        f"最大外凸数值上界 {validation['maximum_outward_upper_m']*1000:.6f} mm，复核覆盖整个球体，而非仅球面采样。\n\n"
        '布尔并集只提供半径提案；验收直接使用原始凸部件。所有坐标、源文件、球心网格及 JSON/CSV/URDF 一致性均复核。'
        '这是浮点数值检查，未作区间算术认证；有限候选未证明全局最少球数。\n\n'
        '误差相对于声明的 C12B 网页凸代理，厂家实体几何等价性仍未验证。\n\n'
        '- [模型](model.json)、[球 URDF](c12b_spheres.urdf)、[预览](preview.html)。\n'
        '- [完整检查](validation.json)、[误差报告](geometry_error.json)、[独立探针](holdout.json)。\n'
        '- [适配与复现](../../../docs/c12b_hardware_adaptation.md)。\n')
    if publish:
        # Publish only model artifacts; diagnostic poses or temporary logs stay in the cache.
        names=['spheres.csv','c12b_spheres.urdf','validation.json','geometry_error.json',
            'holdout.json','selection.json','preview.html','README.md','model.json']
        for name in names:
            copyfile(output/name,source.parent/name)
    print('PUBLISHED' if publish else 'CHECKED',count,'spheres; max outward mm',
        validation['maximum_outward_upper_m']*1000,flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase',choices=('prepare','depth','fit','export'),required=True)
    parser.add_argument('--model',type=Path,default=REPO/'assets/sphere_models/c12b_proxy_10mm/model.json')
    parser.add_argument('--cache',type=Path,required=True)
    parser.add_argument('--grid-cache',type=Path,default=REPO/'build-deps/c12b-hardware/spheres/grids_2mm')
    parser.add_argument('--body')
    parser.add_argument('--seconds',type=float,default=45.)
    parser.add_argument('--threads',type=int,choices=(1,2,4),default=4)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--publish',action='store_true')
    args=parser.parse_args();model=read_json(args.model)
    if (model['robot']!='Agilebot_GBT_C12B' or [b['id'] for b in model['bodies']]!=['base_link',*[f'link{i}' for i in range(1,7)]]
            or any(body_outward_budget(model['precision_cover'],b['id'])!=.010 for b in model['bodies'])):
        parser.error('all seven C12B bodies with 10 mm per-link budgets are required')
    args.cache.mkdir(parents=True,exist_ok=True)
    if args.phase=='prepare':prepare(model,args.cache,args.grid_cache)
    elif args.phase=='depth':measure_depth(model,args.cache)
    elif args.phase=='fit':
        if args.seconds<=0 or not np.isfinite(args.seconds):parser.error('positive finite solver seconds required')
        for body in model['bodies']:
            if args.body is None or body['id']==args.body:fit(body,args.cache,args.seconds,args.threads)
    else:
        if args.output is None:parser.error('export requires a new --output directory')
        export(model,args.model,args.cache,args.output,args.publish)


if __name__=='__main__':
    main()
