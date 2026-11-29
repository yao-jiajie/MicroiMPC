#!/usr/bin/env python3
"""Offline-only spatial/orientation redesign of the ten unsafe joint goals.

The original 17 goals and the +25 ... -50 mm whole-arm distance schedule are
retained. Random sampling supplies bounded joint-space candidates, not a motion
planner. Fresh MORA/field queries calibrate and validate each final endpoint.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import entry

# Frame convention inherited from audit_target_sequence: world X left/right,
# Y front/back, Z down/up. Desired TCP positions are for endpoint diversity.
SLOTS=[
 ('left_upper_front',[-.50,.76,.80],lambda p:p[0]<-.38 and p[1]<.90 and p[2]>.68),
 ('right_lower_back',[.02,1.04,.22],lambda p:p[0]>-.10 and p[1]>.95 and p[2]<.34),
 ('left_back',[-.50,1.08,.43],lambda p:p[0]<-.38 and p[1]>1. and .30<p[2]<.65),
 ('right_upper_front',[.04,.80,.76],lambda p:p[0]>-.10 and p[1]<.91 and p[2]>.65),
 ('left_lower_front',[-.51,.63,.18],lambda p:p[0]<-.38 and p[1]<.90 and p[2]<.28),
 ('right_upper_back',[.02,1.08,.85],lambda p:p[0]>-.10 and p[1]>.95 and p[2]>.70),
 ('left_front',[-.50,.67,.45],lambda p:p[0]<-.38 and p[1]<.80 and .30<p[2]<.65),
 ('right_lower_front',[.03,.68,.20],lambda p:p[0]>-.10 and p[1]<.85 and p[2]<.30),
 ('left_upper_back',[-.50,1.04,.80],lambda p:p[0]<-.38 and p[1]>.95 and p[2]>.70),
 ('right_front',[.04,.67,.50],lambda p:p[0]>-.10 and p[1]<.80 and .30<p[2]<.65),
]

def rotation_angle(a,b):
    cosine=(np.trace(np.array(a).T@np.array(b))-1)/2
    return math.acos(float(np.clip(cosine,-1,1)))

def usable(t):
    return (not t['error'] and not t.get('model_error') and t.get('model_h_m') is not None
            and t.get('original_environment_distance_m') is not None
            and (t.get('original_self_h_m') is None or t['original_self_h_m']>=0))

def layout_sector(i,p):
    # A goal can lie on the inner side of a frame face. Side labels describe
    # TCP placement, not which robot link supplies the nearest collision.
    if i==1:return p[0]>-.15 and p[1]>.99 and p[2]<.30
    if i==3:return p[0]>-.20 and p[1]<.975 and p[2]>.62
    if i==8:return p[0]<-.38 and p[1]>.95 and p[2]>.65
    return SLOTS[i][2](p)

def validate_layout(task):
    targets=task['targets'][17:]
    assert len(targets)==10
    poses=[t['world_tcp_m'] for t in targets];rotations=[t['world_rotation'] for t in targets]
    assert all(t['layout_sector']==SLOTS[i][0] and layout_sector(i,t['world_tcp_m']) for i,t in enumerate(targets))
    assert min(math.dist(a,b) for i,a in enumerate(poses) for b in poses[:i])>=.10
    for r in rotations:
        r=np.array(r);assert r.shape==(3,3) and np.isfinite(r).all()
        assert np.max(np.abs(r.T@r-np.eye(3)))<1e-10 and abs(np.linalg.det(r)-1)<1e-10
    angles=[math.degrees(rotation_angle(a,b)) for a,b in zip(rotations,rotations[1:])]
    assert min(angles)>=35
    span=np.max(poses,axis=0)-np.min(poses,axis=0)
    assert (span>np.array([.50,.40,.50])).all()
    return {'adjacent_danger_orientation_deg':angles,'tcp_span_m':span.tolist()}

def measure(output,targets,label):
    request=json.loads((output/'seed_request.json').read_text())
    request['targets']=targets
    rp=output/(label+'_request.json');rp.write_text(json.dumps(request,indent=2)+'\n')
    result=output/(label+'.json')
    with (output/(label+'.log')).open('w') as log:
        subprocess.run([str(output/'native/inspect_layout'),str(rp),str(result)],cwd=ROOT,
            env=entry.comm.runtime_environment(),stdout=log,stderr=subprocess.STDOUT,check=True)
    data=json.loads(result.read_text());assert not data['robot_transport_opened']
    return data['targets']

def ensure_inspector(output):
    source=ROOT/'tools/c12b_dangerous_layout';native=output/'native'
    inputs={p.name:entry.comm.sha(p) for p in source.iterdir() if p.is_file()}
    inputs['product_identity']=entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    stamp=output/'inspector_identity.json';binary=native/'inspect_layout'
    if stamp.exists() and binary.exists():
        saved=json.loads(stamp.read_text())
        if saved['inputs']==inputs and saved['binary_sha256']==entry.comm.sha(binary):return
    with (output/'inspector_build.log').open('w') as log:
        for command in (
            ['cmake','-S',str(source),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
             f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
             f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
             f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],
            ['cmake','--build',str(native),'-j2']):
            subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh')]+command,cwd=ROOT,
                stdout=log,stderr=subprocess.STDOUT,check=True)
    stamp.write_text(json.dumps({'inputs':inputs,'binary_sha256':entry.comm.sha(binary)},indent=2)+'\n')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,default=ROOT/'build-deps/c12b-dangerous-layout')
    p.add_argument('--reuse-candidates',action='store_true')
    p.add_argument('--reuse-calibration',action='store_true')
    a=p.parse_args();out=a.output_dir.resolve();out.mkdir(parents=True,exist_ok=True)
    ensure_inspector(out)
    old=entry.load_task();base=old['targets'][:17]
    request=json.loads((ROOT/'build-deps/c12b-qp20-combo-latency/full_combo/request.json').read_text())
    request.update(query_workers=1,query_realtime_priority=0,cpu_residency=False,targets=base)
    request.pop('query_affinity_cpus',None)
    (out/'seed_request.json').write_text(json.dumps(request,indent=2)+'\n')
    seeds=measure(out,base,'seeds')
    if not a.reuse_candidates:
        rng=np.random.default_rng(20261124);candidates=[]
        for k,s in enumerate(base):
            for i in range(160):
                q=np.array(s['position'])+rng.normal(size=6)*[.22,.24,.27,.65,.65,.8]
                candidates.append({'name':f's{k:02d}_{i:03d}','position':q.tolist()})
        candidates=measure(out,candidates,'candidates')
    else:candidates=json.loads((out/'candidates.json').read_text())['targets']
    distances=old['depth_schedule']['requested_distances_m'];brackets=[]
    for i,(_,desired,sector) in enumerate(SLOTS):
        pool=[t for t in candidates if usable(t) and sector(t['world_tcp_m'])
              and t['original_environment_distance_m']<distances[i]-.002]
        pool.sort(key=lambda t:math.dist(t['world_tcp_m'],desired))
        for t in pool[:24]:
            seed=base[int(t['name'][1:3])]['position']
            brackets.append({'slot':i,'id':t['name'],'low':0.,'high':1.,'seed':seed,'end':t['position']})
        if not pool:raise ValueError('no candidates for '+SLOTS[i][0])
    for iteration in range(0 if a.reuse_calibration else 22):
        targets=[]
        for b in brackets:
            mid=(b['low']+b['high'])/2
            targets.append({'name':b['id'],'position':((1-mid)*np.array(b['seed'])+mid*np.array(b['end'])).tolist()})
        measured=measure(out,targets,f'calibration_{iteration:02d}')
        for b,t in zip(brackets,measured):
            if t.get('original_environment_distance_m') is None:raise ValueError(t)
            if t['original_environment_distance_m']>=distances[b['slot']]:b['low']=(b['low']+b['high'])/2
            else:b['high']=(b['low']+b['high'])/2
        print('calibration',iteration+1,'of 22;',len(brackets),'brackets',flush=True)
    targets=[{'name':b['id'],'position':((1-b['low'])*np.array(b['seed'])+b['low']*np.array(b['end'])).tolist()} for b in brackets]
    final=(json.loads((out/'calibrated_candidates.json').read_text())['targets'] if a.reuse_calibration
           else measure(out,targets,'calibrated_candidates'))
    assert len(final)==len(brackets)
    selection=[];previous=seeds[-1]
    for i,(sector,desired,inside) in enumerate(SLOTS):
        pool=[t for b,t in zip(brackets,final) if b['slot']==i and usable(t) and layout_sector(i,t['world_tcp_m'])
            and 0<=t['original_environment_distance_m']-distances[i]<=1e-6 and t['model_h_m']<-1e-5
            and rotation_angle(previous['world_rotation'],t['world_rotation'])>=math.radians(35)
            and all(math.dist(t['world_tcp_m'],s['world_tcp_m'])>=.10 for s in selection)]
        if not pool:raise ValueError('no calibrated diverse candidate for '+sector)
        pool.sort(key=lambda t:math.dist(t['world_tcp_m'],desired))
        selected=copy.deepcopy(pool[0]);selected['sector']=sector;selection.append(selected);previous=selected
    # Equivalent rotations stay within the actual absolute joint bounds. Avoid
    # unnecessary full wrist turns between goals; verify FK and geometry again.
    limits=json.loads((ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json').read_text())['limits']
    previous=base[-1]['position']
    for t in selection:
        for j,q in enumerate(t['position']):
            turns=[q+2*math.pi*k for k in range(-2,3) if limits['position_min'][j]<=q+2*math.pi*k<=limits['position_max'][j]]
            t['position'][j]=min(turns,key=lambda x:abs(x-previous[j]))
        previous=t['position']
    refreshed=measure(out,selection,'selected_nearest_turns')
    for i,(old_pose,fresh) in enumerate(zip(selection,refreshed)):
        assert usable(fresh) and layout_sector(i,fresh['world_tcp_m'])
        assert math.dist(old_pose['world_tcp_m'],fresh['world_tcp_m'])<1e-9
        assert rotation_angle(old_pose['world_rotation'],fresh['world_rotation'])<1e-6
        fresh['sector']=old_pose['sector']
    selection=refreshed
    # Enter the redesigned sequence from the actual last ordinary posture.
    # MORA supplies its nearby elbow branch; the first flange roll then changes
    # by 0.6 rad. Recalibrate whole-arm distance after both posture changes.
    first=selection[0]
    ik=measure(out,[{'name':'first_pose_branch','position':base[-1]['position'],
        'ik_world_position':first['world_tcp_m'],'ik_world_rotation':first['world_rotation']}],'first_pose_branch')[0]
    assert usable(ik)
    q=ik['position'];q[5]=base[-1]['position'][5]+.6
    refined=measure(out,[{'name':'first_refined','position':q,'calibration':{'axis':0,'distance_m':distances[0],
        'low_rad':q[0],'high_rad':q[0]+.04}}],'first_refined')[0]
    assert usable(refined) and layout_sector(0,refined['world_tcp_m'])
    refined['sector']=first['sector'];selection[0]=refined
    assert rotation_angle(seeds[-1]['world_rotation'],refined['world_rotation'])>=math.radians(35)
    assert all(rotation_angle(a['world_rotation'],b['world_rotation'])>=math.radians(35) for a,b in zip(selection,selection[1:]))
    task=copy.deepcopy(old)
    for i,t in enumerate(selection):
        task['targets'][17+i]={'name':f'danger_{18+i}_{t["sector"]}','position':t['position'],
            'acceptance_mode':'safe_stop','danger_kind':'inside_original_proxy' if distances[i]<0 else 'inside_clearance',
            'requested_original_environment_distance_m':distances[i],
            'declared_original_environment_distance_m':t['original_environment_distance_m'],
            'declared_model_h_m':t['model_h_m'],'layout_sector':t['sector'],
            'world_tcp_m':t['world_tcp_m'],'world_rotation':t['world_rotation']}
    task['description']='Offline-only: unchanged original 17, then ten spatially alternating unsafe goals with diverse TCP orientation; sustained safe-stop acceptance.'
    task['layout']={'schema':'microimpc.c12b-dangerous-layout.v1','frame':'robot-base world X left/right, Y front/back, Z down/up',
        'first_pose_branch':'MORA full-pose IK seeded from goal 17, flange roll +0.6 rad, original distance recalibrated',
        'minimum_adjacent_orientation_deg':35,'minimum_pairwise_tcp_distance_m':.10,'random_seed':20261124,
        'minimum_tcp_xyz_m':np.min([t['world_tcp_m'] for t in selection],axis=0).tolist(),
        'maximum_tcp_xyz_m':np.max([t['world_tcp_m'] for t in selection],axis=0).tolist(),
        'adjacent_orientation_deg':[math.degrees(rotation_angle(a['world_rotation'],b['world_rotation'])) for a,b in zip([seeds[-1]]+selection,selection)]}
    entry.validate_depth_schedule(task)
    validate_layout(task)
    (out/'targets.json').write_text(json.dumps(task,ensure_ascii=False,indent=2)+'\n')
    (out/'selection.json').write_text(json.dumps(selection,indent=2)+'\n')
    print(json.dumps(task['layout'],indent=2),flush=True)

if __name__=='__main__':main()
