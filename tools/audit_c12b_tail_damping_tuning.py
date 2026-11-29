#!/usr/bin/env python3
"""Independently audit offline tail damping commands; never opens sockets."""
import argparse
from collections import deque
import csv
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from audit_command_limits import audit_command_limits
from run_c12b_tail_damping_tuning import CASE,sha,read,write

def audit(case):
    r=read(case/'result.json');s=read(case/'session.json');request=read(case/'request.json')
    assert s['transport']=='recording' and s['offline_tail_tuning']
    assert not any(k in s for k in ['controller_ip','tcp_port','rpc_port'])
    assert not r['tcp_connection_attempted'] and not r['tcp_opened']
    assert request==read(CASE/'request.json')
    assert r['tail_damping_cost']==s['tail_damping_cost'] and r['initial_state']==s['initial_state']
    expected_cap=s.get('qp_iteration_cap',20)
    assert expected_cap in (12,16,20)
    assert r['horizon']==32 and r['native_qp_cap']==expected_cap and r['control_period_s']==.016
    if 'qp_iteration_cap' in s:
        trial=r['qp_iteration_trial']
        assert trial['effective_safe_cap']==trial['effective_danger_cap']==expected_cap
        assert trial['sealed_request_cap']==request['max_solver_iterations']==20
        assert trial['safe_checkpoint']==8 and trial['safe_check_interval']==4 and trial['danger_checkpoint']==0
    assert r['motion_limit_scales']=={'velocity':.5,'acceleration':1,'jerk':1}
    l=read(CASE/'hardware_profile.json')['limits']
    limits={'dof':6,'q_min':l['position_min'],'q_max':l['position_max'],
        'v_max':[.5*x for x in l['velocity_max']],'a_max':l['acceleration_max'],'jerk_max':l['jerk_max']}
    physical=audit_command_limits(dict(trace=r['trace'],cycles=r['cycles'],initial_state=r['initial_state'],
        joint_limits=limits,control_period_s=.016)) if r['cycles'] else {'passed':True,'cycles':0}
    first_index=s.get('initial_target_index',17);assert first_index in [0,17]
    initial=r['initial_state'];old=None;history=deque(maxlen=200);stable=0;accepted=[]
    sample_count=0
    with (case/'command_1ms.csv').open() as f:
        rows=iter(csv.DictReader(f))
        for i,t in enumerate(r['trace']):
            index=t['target_index'];assert first_index<=index<=26 and t['seq']==i+2
            assert t['prediction_h']>=-1e-5
            assert t['work_ms']<=(2000 if s.get('algorithm_only',False) else 32)
            if index!=old:
                assert index==(first_index if old is None else old+1)
                old=index;history.clear();stable=0
            history.append(t['q'])
            drift=max(abs(q[j]-t['q'][j]) for q in history for j in range(6))
            assert abs(drift-t['drift'])<2e-12
            vmax=amax=0
            for ms in range(1,17):
                row=next(rows);dt=ms*.001;assert int(row['target_index'])==index
                assert abs(float(row['time_s'])-((i+2)*16+ms-1)*.001)<1e-9
                for j in range(6):
                    q,v,a,u=initial['q'][j],initial['v'][j],initial['a'][j],t['jerk'][j]
                    values=(q+v*dt+a*dt*dt/2+u*dt**3/6,v+a*dt+u*dt*dt/2,a+u*dt,u)
                    for k,x in zip(['q','v','a','j'],values):assert abs(float(row[f'{k}{j+1}'])-x)<2e-10
                    vmax=max(vmax,abs(values[1]));amax=max(amax,abs(values[2]))
                sample_count+=1
            if index>=17:
                rest=vmax<=.0002 and amax<=.001 and drift<=.0001
            else:
                goal=request['targets'][index]['position']
                rest=max(abs(t['q'][j]-goal[j]) for j in range(6))<=.0001 and \
                    max(abs(v) for v in t['v'])<=.0002 and max(abs(a) for a in t['a'])<=.001
            stable=stable+1 if rest else 0
            assert t['stable_cycles']==stable
            if t['target_accepted']:
                assert stable>=(200 if index>=17 else 5);accepted.append(index)
            initial=t
        assert next(rows,None) is None
    assert accepted==list(range(first_index,first_index+len(accepted)))
    complete=accepted==list(range(first_index,s['target_count']))
    assert bool(r['passed'])==bool(complete and not r['failure'])
    return {'audit_passed':True,'simulation_passed':r['passed'],
        'realtime_validation_passed':bool(r['passed'] and not s.get('algorithm_only',False)),'cycles':r['cycles'],
        'accepted_targets':len(accepted),'ct_s':r['cycles']*.016,'physical_limits':physical,
        'samples_1ms':sample_count,'request_identical_to_hardware':True,
        'effective_qp_cap':expected_cap,'qp_cap_session_override':expected_cap!=20,'network_opened':False,
        'geometry_scope':'runtime complete 4N sphere/field and SHUA; no new original convex audit',
        'failure':r['failure'],'result_sha256':sha(case/'result.json')}

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);a=p.parse_args()
    r=audit(a.case);write(a.case/'audit.json',r);print(json.dumps(r,ensure_ascii=False))
