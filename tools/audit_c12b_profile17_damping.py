#!/usr/bin/env python3
"""Audit exact saved 17-target acceleration settings with independent unsafe-target acceptance."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import statistics
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution


def read(p):return json.loads(p.read_text())
def reference(p):return {'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)}


def audit_case(path,maximum_cycles=450):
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
    assert request['maximum_cycles_per_target']==maximum_cycles and request['segment_samples']==4
    dwell=request['safe_stop_dwell_cycles'];assert dwell in (20,200)
    assert request['minimum_response_cycles']==(30 if dwell==20 else 200)
    assert request['safe_stop_drift_rad']==.0001 and request['settle_velocity_rad_s']==.0002
    assert request['settle_acceleration_rad_s2']==.001
    assert result['damping_feedback_cost']==dict(request['damping_feedback_cost'],state_sample='segment_start',extra_time_scaling=False)
    assert profile['velocity']==profile['acceleration']==0
    assert result['query_realtime']['enabled'] and result['query_realtime']['effective_before_restore']
    assert result['query_realtime']['requested_priority']==1 and result['query_realtime']['restore_errors']==0
    assert len(result['query_realtime']['before_restore'])==7
    assert all((t['policy'] & ~0x40000000)==2 and t['priority']==1 for t in result['query_realtime']['before_restore'])
    residency=result['cpu_residency']
    assert residency['enabled'] and residency['threads_joined'] and not residency['expired']
    assert len(residency['workers'])==7 and all(t['timing_valid'] for t in residency['workers'])
    assert request['offline_period_s']==.016 and request['runtime_profile']=='openloop_low_latency'
    assert request['max_solver_iterations']==8 and request['near_stationary_cost_tolerance']==.0001
    assert request.get('hpipm_inset_tolerance_fraction',0)==0
    assert not request.get('batch_execution_geometry',False) and not request.get('reuse_execution_clearance',False)
    assert result['effective_profile17']=={'horizon':32,'segment_samples':4,'max_solver_iterations':8,
        'near_stationary_cost_tolerance':.0001,'hpipm_inset_tolerance_fraction':0.}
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
        assert t['completion_from_release_ms']==t['release_lateness_ms']+t['full_online_ms']
        assert t['release_deadline_missed']==(t['completion_from_release_ms']>16)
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
    for f in identity['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256']
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    canonical=read(experiment/'profile17_request.json')
    assert entry.comm.sha(experiment/'profile17_request.json')==suite['source_profile_sha256']
    cases=[]
    for t in suite['trials']:
        case=ROOT/t['case'];request=read(case/'request.json')
        assert entry.comm.sha(case/'result.json')==t['result_sha256']
        for k,v in canonical.items():
            if k not in ('start','targets','output_json'):assert request[k]==v,(k,request.get(k),v)
        c=audit_case(case);r=read(case/'result.json')
        c['release_completion_ms']=timing_distribution([x['completion_from_release_ms'] for x in r['trace']])
        c['maximum_mir_mpc_ms']=max(x['elapsed_ms'] for x in r['trace'])
        c['mean_additional_residency_cores']=r['cpu_residency']['mean_additional_cores']
        c['query_realtime_verified']=True
        cases.append(c)
    repeated=[]
    positive=[]
    for d in ('danger_25','danger_27'):
        group=[read(ROOT/t['case']/'result.json') for t in suite['trials']
               if t['weight']>0 and read(ROOT/t['case']/'request.json')['targets'][0]['name']==d]
        positive.extend(group)
        for other in group[1:]:
            first=group[0]
            assert first['cycles']==other['cycles'] and first.get('failure')==other.get('failure')
            assert all(a[k]==b[k] for a,b in zip(first['trace'],other['trace']) for k in ('q','v','a','jerk'))
        if len(group)>1:repeated.append({'target':d,'repetitions':len(group),'cycles':group[0]['cycles'],
            'q_v_a_jerk_exactly_equal':True,'failure_exactly_equal':True})
    work=[x['full_online_ms'] for data in positive for x in data['cycle_attempts']]
    mpc=[x['elapsed_ms'] for data in positive for x in data['trace']]+[
        data['failed_attempt']['elapsed_ms'] for data in positive if 'failed_attempt' in data]
    verification=None
    if (experiment/'verification.json').exists():
        verification=read(experiment/'verification.json')
        assert verification['passed'] and verification['case_results']=={
            t['case']:entry.comm.sha(ROOT/t['case']/'result.json') for t in suite['trials']}
        for f in verification['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256']
    return {'schema':'microimpc.c12b-profile17-damping-validation.v1','date':'2026-11-23','audit_passed':True,
        'scope':'exact saved 17-target acceleration options, 4N prediction geometry, original dangerous goals and 1 ms executed-model/original audits; no transport',
        'profile_source':suite['source_profile'],'profile_sha256':suite['source_profile_sha256'],'profile_snapshot':canonical,
        'identity':identity,'cases':cases,'frozen_product_verified_unchanged':True,'verification':verification,
        'repeat_command_checks':repeated,'damping_pool':{'attempts':len(work),
            'committed_cycles':sum(data['cycles'] for data in positive),'mean_full_online_ms':statistics.mean(work),
            'maximum_full_online_ms':max(work),'over16_count':sum(t>16 for t in work),
            'maximum_mir_mpc_ms':max(mpc),'mean_mir_mpc_ms':statistics.mean(mpc)},
        'files':[reference(experiment/'summary.json'),reference(Path(__file__))]}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();r=audit(args.experiment);args.output.write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:c[k] for k in ('case','passed','cycles','dwell_max_velocity_rad_s','dwell_max_acceleration_rad_s2','full_online_ms','release_completion_ms')} for c in r['cases']],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
