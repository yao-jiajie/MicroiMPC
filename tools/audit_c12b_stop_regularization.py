#!/usr/bin/env python3
"""Audit isolated direct-target v/a-only cost experiments, including failures."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution


def read(p):return json.loads(p.read_text())
def reference(p):return {'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)}


def audit_case(path,maximum_cycles=1000):
    result,request=read(path/'result.json'),read(path/'request.json')
    task=entry.load_task();target=request['targets'][0];trace=result['trace'];profile=result['absolute_regularization']
    expected=next(t for t in task['targets'] if t['name']==target['name'])
    assert target==expected and target['name'] in ('danger_25','danger_27')
    assert request['start']==task['targets'][16]['position']
    assert request['unsafe_goal_policy']=='direct' and request['robot_transport']=='disabled'
    assert not result['robot_transport_opened'] and not result['stop_updates']
    assert request['original_geometry_policy']=='deferred' and result['original_geometry_queries_during_online']==0
    assert not any(k in request for k in ('controller_ip','tcp_port','diagnostic_start_state'))
    assert profile=={'velocity':request['absolute_velocity_weight'],'acceleration':request['absolute_acceleration_weight'],
                     'position':0,'jerk':0,'reference_compensation':False}
    assert request['maximum_cycles_per_target']==maximum_cycles and request['segment_samples']==16
    assert request['minimum_response_cycles']==30 and request['safe_stop_dwell_cycles']==20
    assert request['safe_stop_drift_rad']==.0001 and request['settle_velocity_rad_s']==.0002
    assert request['settle_acceleration_rad_s2']==.001
    c=result['configuration']
    assert c['horizon']==32 and c['prediction_horizon_s']==.512 and c['control_period_s']==.016
    assert c['motion_limit_scales']=={'velocity':.5,'acceleration':1,'jerk':1}
    assert c['environment_clearance_m']==.030 and c['self_clearance_m']==.001
    assert len(result['segments'])==1 and len(trace)==result['cycles']
    segment=result['segments'][0]
    assert segment['goal']==segment['execution_goal_rad']==target['position']
    assert not segment['nearest_safe_stop']['enabled']
    original=result['original_geometry_audit']
    assert original['passed'] and original['complete'] and original['after_online']
    assert original['command_samples']==len(trace)*16 and original['parking_samples']==0
    assert result['passed']==(result['online_passed'] and original['passed'])
    assert result['online_passed']==segment['accepted']
    assert abs(result['endpoint_geometry'][0]['original_environment_h_m']+.030-
               target['declared_original_environment_distance_m'])<1e-9
    limits=read(ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json')['limits']
    physical={'dof':6,'q_min':limits['position_min'],'q_max':limits['position_max'],
              'v_max':[.5*v for v in limits['velocity_max']],'a_max':limits['acceleration_max'],'jerk_max':limits['jerk_max']}
    verified=audit_command_limits(dict(result,initial_state=segment['initial_state'],control_period_s=.016,joint_limits=physical)) if trace else None
    for t in trace:
        assert t['physical_limits_verified'] and t['executed_minimum_model_h_m']>=-1e-5
        assert t['execution_goal_rad']==target['position'] and t['execution_goal_unchanged']
        cost=t['cost_audit'];keys=('position_tracking','velocity_tracking','acceleration_tracking','jerk_tracking','absolute_velocity','absolute_acceleration')
        assert all(cost[k]>=0 for k in keys)
        assert abs(sum(cost[k] for k in keys)-cost['native_objective'])<=1e-8*max(1,cost['native_objective'])
        assert cost['mir_seed_error']<=1e-9 and cost['mir_peak_velocity']>0
        if profile['velocity']==0:assert cost['absolute_velocity']==0
        if profile['acceleration']==0:assert cost['absolute_acceleration']==0
    if segment['accepted']:
        assert len(trace)>=30 and segment['settled_cycles']>=20
        for t in trace[-20:]:
            assert t['executed_maximum_velocity_rad_s']<=.0002
            assert t['executed_maximum_acceleration_rad_s2']<=.001 and t['position_drift_rad']<=.0001
    else:assert result['failure']
    with (path/'actual_1ms.csv').open() as f:actual=list(csv.DictReader(f))
    with (path/'original_command_audit.csv').open() as f:original_rows=list(csv.DictReader(f))
    assert len(actual)==len(original_rows)==len(trace)*16
    for i,(row,geometry) in enumerate(zip(actual,original_rows)):
        k,ms=divmod(i,16);initial=segment['initial_state'] if k==0 else trace[k-1];tau=(ms+1)*.001
        assert abs(float(row['time_s'])-(i+1)*.001)<1e-10
        assert row['time_s']==geometry['time_s'] and row['target_index']==geometry['target_index']=='0'
        for key in ('environment_h_m','self_h_m'):
            if geometry[key]!='':assert float(geometry[key])>=-1e-5
        for j in range(6):
            q,v,a,u=initial['q'][j],initial['v'][j],initial['a'][j],trace[k]['jerk'][j]
            expected={'q':q+v*tau+a*tau*tau/2+u*tau**3/6,'v':v+a*tau+u*tau*tau/2,'a':a+u*tau,'j':u}
            for key,value in expected.items():assert abs(float(row[f'{key}{j+1}'])-value)<2e-10
    tail=trace[-20:];initial=segment['initial_state']['q'];end=segment['final_state']['q'];goal=target['position']
    direction=[g-q for g,q in zip(goal,initial)];delta=[q-p for q,p in zip(end,initial)]
    return {'case':str(path.relative_to(ROOT)),'audit_passed':True,'passed':result['passed'],'cycles':len(trace),
        'failure':result.get('failure',''),'weights':profile,'physical_limits':verified,
        'last20_max_velocity_rad_s':max((t['executed_maximum_velocity_rad_s'] for t in tail),default=None),
        'last20_max_acceleration_rad_s2':max((t['executed_maximum_acceleration_rad_s2'] for t in tail),default=None),
        'last20_max_drift_rad':max((t['position_drift_rad'] for t in tail),default=None),
        'joint_goal_progress_projection':sum(a*b for a,b in zip(direction,delta))/sum(a*a for a in direction),
        'final_max_joint_displacement_rad':max(map(abs,delta)),'final_goal_error_rad_diagnostic':segment['goal_error_rad'],
        'minimum_model_h_m':result['dense_audit']['minimum_model_h_m'],
        'original_geometry_audit':original,'full_online_ms':timing_distribution([t['full_online_ms'] for t in result['cycle_attempts']]),
        'maximum_mir_seed_error':max((t['cost_audit']['mir_seed_error'] for t in trace),default=None),
        'qp_converged_cycles':sum(t['cost_audit']['solver_converged'] for t in trace),
        'files':[reference(path/n) for n in ('request.json','result.json','actual_1ms.csv','original_command_audit.csv','original_parking_audit.csv')]}


def normalize_request(request,case):
    if isinstance(request,dict):return {k:normalize_request(v,case) for k,v in request.items() if k not in ('absolute_velocity_weight','absolute_acceleration_weight')}
    if isinstance(request,list):return [normalize_request(v,case) for v in request]
    return request.replace(str(case),'CASE') if isinstance(request,str) else request


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();experiment=args.experiment.resolve();suite=read(experiment/'summary.json');identity=read(experiment/'identity.json')
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    for item in identity['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    assert 'Five dense/OCP cost comparisons' in (experiment/'cost_checks.log').read_text()
    cases=[audit_case(ROOT/t['case']) for t in suite['trials']]
    baseline={}
    for c in cases:
        p=ROOT/c['case'];request=read(p/'request.json');name=request['targets'][0]['name']
        if c['weights']['velocity']==c['weights']['acceleration']==0:
            baseline[name]=p
            historical=ROOT/'build-deps/c12b-dangerous-goals/isolated_depths50'/name/'result.json'
            old,new=read(historical),read(p/'result.json')
            assert old['cycles']==new['cycles']==1000 and not new['passed']
            assert all(a[k]==b[k] for a,b in zip(old['trace'],new['trace']) for k in ('q','v','a','jerk'))
            c['historical_q_v_a_jerk_equal']=True;c['historical_baseline']=reference(historical)
    assert set(baseline)=={'danger_25','danger_27'}
    levels={name:set() for name in baseline}
    for c in cases:
        p=ROOT/c['case'];r=read(p/'request.json');name=r['targets'][0]['name'];original=baseline[name]
        assert normalize_request(r,p)==normalize_request(read(original/'request.json'),original)
        levels[name].add((c['weights']['velocity'],c['weights']['acceleration']))
    assert levels['danger_25']==levels['danger_27'] and len(levels['danger_25'])>=3
    verification=None
    if (experiment/'verification.json').exists():
        verification=read(experiment/'verification.json')
        assert verification['passed'] and verification['case_results']=={
            c['case']:entry.comm.sha(ROOT/c['case']/'result.json') for c in cases}
        for item in verification['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    report={'schema':'microimpc.c12b-absolute-derivative-regularization-validation.v1','date':'2026-11-23','audit_passed':True,
        'scope':'isolated direct targets; only absolute v/a stage costs added; no compensation, position, jerk, target reselection or physical-threshold changes',
        'identity':identity,'cases':cases,'frozen_product_verified_unchanged':True,'verification':verification,
        'files':[reference(experiment/n) for n in ('summary.json','identity.json','cost_checks.log','loaded_libraries.txt')]+
                [reference(Path(__file__))]}
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:c[k] for k in ('case','passed','cycles','last20_max_velocity_rad_s','last20_max_acceleration_rad_s2','last20_max_drift_rad','joint_goal_progress_projection')} for c in cases],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
