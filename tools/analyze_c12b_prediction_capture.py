#!/usr/bin/env python3
"""Inspect accepted MPC forecasts; no optimization or hardware access."""
import argparse
import json
from pathlib import Path
import numpy as np

def read(path):return json.loads(Path(path).read_text())

def analyze(case):
    result=read(case/'result.json');meta=result['prediction_capture'];shape=tuple(meta['shape'])
    path=case/meta['data_file'];assert meta['dtype']=='<f8' and shape==(result['cycles'],32,4,6)
    assert path.stat().st_size==np.prod(shape)*8
    p=np.memmap(path,dtype='<f8',mode='r',shape=shape)
    assert np.isfinite(p).all()
    trace=result['trace'];request=read(case/'request.json')
    for row,step in zip(p,trace):
        assert np.max(np.abs(row[0]-np.array([step[k] for k in ['q','v','a','jerk']])))<1e-12
    q,v,a=p[:,:,0,:],p[:,:,1,:],p[:,:,2,:]
    # Tail: last eight knots = 128 ms. No actual-pose trend enters these features.
    tail=q[:,-8:,:]
    features={
        'endpoint_velocity':np.max(np.abs(v[:,-1,:]),axis=1),
        'endpoint_acceleration':np.max(np.abs(a[:,-1,:]),axis=1),
        'tail_velocity':np.max(np.abs(v[:,-8:,:]),axis=(1,2)),
        'tail_acceleration':np.max(np.abs(a[:,-8:,:]),axis=(1,2)),
        'tail_span':np.max(np.ptp(tail,axis=1),axis=1),
        'tail_path_length':np.sum(np.linalg.norm(np.diff(tail,axis=1),axis=2),axis=1),
        'horizon_displacement':np.max(np.abs(q[:,-1,:]-q[:,0,:]),axis=1),
    }
    goal=np.array([request['targets'][s['target_index']]['position'] for s in trace])
    features['endpoint_error']=np.linalg.norm(q[:,-1,:]-goal,axis=1)
    features['tail_goal_gain']=np.linalg.norm(tail[:,0,:]-goal,axis=1)-features['endpoint_error']
    features['endpoint_change_8']=np.full(len(trace),np.nan)
    for i in range(8,len(trace)):
        if trace[i]['target_index']==trace[i-8]['target_index']:
            features['endpoint_change_8'][i]=np.max(np.abs(q[i,-1,:]-q[i-8,-1,:]))
    feature_path=case/'prediction_features.npz';np.savez_compressed(feature_path,**features)
    groups=[]
    for index in sorted({s['target_index'] for s in trace}):
        ids=np.array([i for i,s in enumerate(trace) if s['target_index']==index])
        last=ids[-1];samples=[]
        for offset in sorted(set([0,len(ids)//4,len(ids)//2,max(0,len(ids)-201),len(ids)-1])):
            i=int(ids[offset]);samples.append({'cycle_in_target':offset,'seq':trace[i]['seq'],
                'stable_cycles':trace[i]['stable_cycles'],
                **{k:float(value[i]) if np.isfinite(value[i]) else None for k,value in features.items()}})
        groups.append({'target':index+1,'cycles':len(ids),'accepted':bool(trace[last]['target_accepted']),
            'last_200_ranges':{k:[float(np.nanmin(value[ids[-200:]])),float(np.nanmax(value[ids[-200:]]))]
                for k,value in features.items()},'samples':samples})
    report={'passed':True,'capture_alignment_verified':True,'scope':'forecast features; no new stopping/safety certificate',
        'simulation_passed':result['passed'],'failure':result['failure'],'cycles':result['cycles'],
        'damping_cost':result['tail_damping_cost'],'targets':groups}
    (case/'prediction_analysis.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,ensure_ascii=False))
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);a=p.parse_args();analyze(a.case)
