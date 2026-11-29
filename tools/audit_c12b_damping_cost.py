#!/usr/bin/env python3
"""Audit isolated jerk-feedback damping cost, physical motion and original geometry."""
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
    dwell=request['safe_stop_dwell_cycles'];assert dwell in (20,200)
    assert request['minimum_response_cycles']==(30 if dwell==20 else 200)
    assert request['safe_stop_drift_rad']==.0001 and request['settle_velocity_rad_s']==.0002
    assert request['settle_acceleration_rad_s2']==.001
    assert result['damping_feedback_cost']==dict(request['damping_feedback_cost'],state_sample='segment_start',extra_time_scaling=False)
    assert profile['velocity']==profile['acceleration']==0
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
        cost=t['cost_audit'];keys=('position_tracking','velocity_tracking','acceleration_tracking','jerk_tracking','absolute_velocity','absolute_acceleration','damping_feedback')
        assert all(cost[k]>=0 for k in keys)
        assert abs(sum(cost[k] for k in keys)-cost['native_objective'])<=1e-8*max(1,cost['native_objective'])
        d=request['damping_feedback_cost'];m=t['damping_moments'];ka=d['acceleration_gain'];kv=d['velocity_gain']
        reconstructed=d['weight']*(m['jj']+ka*ka*m['aa']+kv*kv*m['vv']+2*ka*m['ja']+2*kv*m['jv']+2*ka*kv*m['av'])
        assert abs(reconstructed-cost['damping_feedback'])<=1e-8*max(1.,abs(reconstructed))
        assert cost['mir_seed_error']<=1e-9 and cost['mir_peak_velocity']>0
        if profile['velocity']==0:assert cost['absolute_velocity']==0
        if profile['acceleration']==0:assert cost['absolute_acceleration']==0
    if segment['accepted']:
        assert len(trace)>=request['minimum_response_cycles'] and segment['settled_cycles']>=dwell
        for t in trace[-dwell:]:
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
        'failure':result.get('failure',''),'weights':profile,'damping_feedback_cost':request['damping_feedback_cost'],'physical_limits':verified,
        'required_dwell_cycles':dwell,
        'dwell_max_velocity_rad_s':max((t['executed_maximum_velocity_rad_s'] for t in trace[-dwell:]),default=None),
        'dwell_max_acceleration_rad_s2':max((t['executed_maximum_acceleration_rad_s2'] for t in trace[-dwell:]),default=None),
        'dwell_max_drift_rad':max((t['position_drift_rad'] for t in trace[-dwell:]),default=None),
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



def audit(experiment):
    experiment=Path(experiment).resolve();suite=read(experiment/'summary.json');identity=read(experiment/'identity.json')
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    for item in identity['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    for path,digest in suite.get('additional_runners',{}).items():assert entry.comm.sha(ROOT/path)==digest
    assert '21 dense/OCP cross-cost comparisons' in (experiment/'cost_checks.log').read_text()
    cases=[];baselines={}
    for trial in suite['trials']:
        path=ROOT/trial['case'];request=read(path/'request.json');result=read(path/'result.json')
        assert entry.comm.sha(path/'result.json')==trial['result_sha256']
        assert request['max_solver_iterations']==12
        assert request['damping_feedback_cost']=={k:trial['cost'][k] for k in ('weight','acceleration_gain','velocity_gain')}
        case=audit_case(path,maximum_cycles=request['maximum_cycles_per_target']);cases.append(case)
        if request['damping_feedback_cost']['weight']==0:
            name=request['targets'][0]['name'];baselines[name]=path
            old_path=ROOT/'build-deps/c12b-dangerous-goals/isolated_depths50'/name/'result.json';old=read(old_path)
            assert result['cycles']==request['maximum_cycles_per_target'] and not result['passed']
            assert all(a[k]==b[k] for a,b in zip(result['trace'],old['trace']) for k in ('q','v','a','jerk'))
            case['historical_command_prefix_equal']=True;case['historical_baseline']=reference(old_path)
    assert set(baselines)=={'danger_25','danger_27'}
    def normalized(x,directory):
        if isinstance(x,dict):return {k:normalized(v,directory) for k,v in x.items() if k not in (
            'damping_feedback_cost','maximum_cycles_per_target','minimum_response_cycles','safe_stop_dwell_cycles')}
        if isinstance(x,list):return [normalized(v,directory) for v in x]
        return x.replace(str(directory),'CASE') if isinstance(x,str) else x
    for case in cases:
        path=ROOT/case['case'];r=read(path/'request.json');base=baselines[r['targets'][0]['name']]
        assert normalized(r,path)==normalized(read(base/'request.json'),base)
    for trial in suite['trials']:
        if 'short_case' not in trial:continue
        a,b=read(ROOT/trial['case']/'result.json'),read(ROOT/trial['short_case']/'result.json')
        assert len(a['trace'])>=len(b['trace'])
        assert all(x[k]==y[k] for x,y in zip(a['trace'],b['trace']) for k in ('q','v','a','jerk'))
        next(c for c in cases if c['case']==trial['case'])['short_command_prefix_equal_cycles']=len(b['trace'])
    verification=None
    if (experiment/'verification.json').exists():
        verification=read(experiment/'verification.json')
        assert verification['passed'] and verification['case_results']=={
            c['case']:entry.comm.sha(ROOT/c['case']/'result.json') for c in cases}
        for item in verification['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    return {'schema':'microimpc.c12b-damping-feedback-cost-validation.v1','date':'2026-11-23','audit_passed':True,
        'scope':'original dangerous goal and per-cycle MIR preserved; only lambda*||j+k_a*a+k_v*v||^2 added at segment start; no hardware',
        'frozen_product_verified_unchanged':True,'identity':identity,'cases':cases,'verification':verification,
        'files':[reference(experiment/'summary.json'),reference(experiment/'identity.json'),reference(experiment/'cost_checks.log'),reference(Path(__file__))]}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();report=audit(args.experiment);args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:c[k] for k in ('case','damping_feedback_cost','passed','cycles','last20_max_velocity_rad_s','last20_max_acceleration_rad_s2','last20_max_drift_rad')} for c in report['cases']],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
