#!/usr/bin/env python3
"""Audit single-variable merit allowance trials without relaxing physical or geometry gates."""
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


def audit_case(path,maximum_cycles=450,cost_allowance=.0002):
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
    assert request['max_solver_iterations']==8 and request['near_stationary_cost_tolerance']==cost_allowance
    assert request.get('hpipm_inset_tolerance_fraction',0)==0
    assert not request.get('batch_execution_geometry',False) and not request.get('reuse_execution_clearance',False)
    assert result['effective_profile17']=={'horizon':32,'segment_samples':4,'max_solver_iterations':8,
        'near_stationary_cost_tolerance':cost_allowance,'hpipm_inset_tolerance_fraction':0.}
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
        'required_dwell_cycles':dwell,'cost_allowance':cost_allowance,
        'maximum_consecutive_qualifying_cycles':max((t['settled_cycles'] for t in trace),default=0),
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
    for path,digest in suite.get('additional_runners',{}).items():assert entry.comm.sha(ROOT/path)==digest
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    canonical=read(experiment/'profile17_request.json')
    assert entry.comm.sha(experiment/'profile17_request.json')==suite['source_profile_sha256']
    cases=[];by_case={}
    for t in suite['trials']:
        path=ROOT/t['case'];request=read(path/'request.json');result=read(path/'result.json')
        assert entry.comm.sha(path/'result.json')==t['result_sha256']
        allowance=t['cost_allowance'];assert allowance in (.0001,.0002,.0005,.001)
        assert request['near_stationary_cost_tolerance']==allowance
        assert request['damping_feedback_cost']=={'weight':.0001,'acceleration_gain':20.,'velocity_gain':100.}
        for k,v in canonical.items():
            if k not in ('start','targets','output_json','near_stationary_cost_tolerance','maximum_cycles_per_target'):
                assert request[k]==v,(k,request.get(k),v)
        dwell=t['dwell'];assert dwell in (20,200) and request['safe_stop_dwell_cycles']==dwell
        maximum=450 if dwell==20 else 1000
        assert request['maximum_cycles_per_target']==maximum
        item=audit_case(path,maximum_cycles=maximum,cost_allowance=allowance)
        item['release_completion_ms']=timing_distribution([x['completion_from_release_ms'] for x in result['trace']])
        item['maximum_mir_mpc_ms']=max([x['elapsed_ms'] for x in result['trace']]+[
            result['failed_attempt']['elapsed_ms']] if 'failed_attempt' in result else [x['elapsed_ms'] for x in result['trace']])
        item['maximum_work_attempts']=len(result['cycle_attempts'])
        cases.append(item);by_case[path.name]=(request,result,item)
    original=by_case['original_allowance_danger_27'][1]
    historical_path=ROOT/'build-deps/c12b-damping-profile17/r1_damping_danger_27/result.json'
    historical=read(historical_path)
    assert not original['passed'] and original['cycles']==historical['cycles']==78
    assert original['failure']==historical['failure']
    assert all(a[k]==b[k] for a,b in zip(original['trace'],historical['trace']) for k in ('q','v','a','jerk'))
    by_case['original_allowance_danger_27'][2]['historical_commands_and_rejection_exactly_equal']=True
    by_case['original_allowance_danger_27'][2]['historical_result']=reference(historical_path)
    selected=suite['selected_cost_allowance'];assert selected in (None,.0002,.0005,.001)
    comparisons=[]
    for allowance in sorted({q['near_stationary_cost_tolerance'] for q,_,_ in by_case.values()}):
        for name in ('danger_25','danger_27'):
            group=[(q,r,i) for q,r,i in by_case.values() if q['targets'][0]['name']==name and
                q['near_stationary_cost_tolerance']==allowance]
            shorts=[(q,r,i) for q,r,i in group if q['safe_stop_dwell_cycles']==20 and r['passed']]
            if allowance==selected:
                assert len(shorts)>=2 and any(q['safe_stop_dwell_cycles']==200 and r['passed'] for q,r,_ in group)
            if not shorts:continue
            short=shorts[0]
            for request,result,item in group:
                if item['case']==short[2]['case']:continue
                assert len(result['trace'])>=len(short[1]['trace'])
                assert all(a[k]==b[k] for a,b in zip(result['trace'],short[1]['trace']) for k in ('q','v','a','jerk'))
                item['short_command_prefix_exactly_equal_cycles']=len(short[1]['trace'])
                comparisons.append({'case':item['case'],'short_case':short[2]['case'],
                    'exact_q_v_a_jerk_prefix_cycles':len(short[1]['trace']),'passed':result['passed']})
            if name=='danger_27':
                prefix=0
                for a,b in zip(original['trace'],short[1]['trace']):
                    if any(a[k]!=b[k] for k in ('q','v','a','jerk')):break
                    prefix+=1
                short[2]['original_rejected_run_prefix_exactly_equal_cycles']=prefix
                short[2]['first_changed_cycle_zero_based']=prefix
    verification=None
    if (experiment/'verification.json').exists():
        verification=read(experiment/'verification.json')
        assert verification['passed'] and verification['case_results']=={
            t['case']:entry.comm.sha(ROOT/t['case']/'result.json') for t in suite['trials']}
        for f in verification['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256']
    accepted=[(q,r,i) for q,r,i in by_case.values() if q['near_stationary_cost_tolerance']==selected]
    short_runs=[(q,r,i) for q,r,i in accepted if q['safe_stop_dwell_cycles']==20]
    def pool(runs):
        rows=[x for _,r,_ in runs for x in r['cycle_attempts']]
        return timing_distribution([x['full_online_ms'] for x in rows]) if rows else None
    relaxed_deep=[]
    deep_long=[(q,r,i) for q,r,i in by_case.values() if q['targets'][0]['name']=='danger_27' and
        q['safe_stop_dwell_cycles']==200 and q['near_stationary_cost_tolerance']>=.0002]
    for q,r,item in deep_long[1:]:
        first=deep_long[0]
        identical=len(r['trace'])==len(first[1]['trace']) and all(a[k]==b[k] for a,b in zip(r['trace'],first[1]['trace'])
            for k in ('q','v','a','jerk'))
        relaxed_deep.append({'case':item['case'],'reference_case':first[2]['case'],
            'q_v_a_jerk_exactly_equal':identical,'compared_cycles':min(len(r['trace']),len(first[1]['trace']))})
    initial_allowance=suite.get('short_window_first_passing_cost_allowance',selected)
    first_passing_short=[(q,r,i) for q,r,i in by_case.values() if q['near_stationary_cost_tolerance']==initial_allowance and
        q['safe_stop_dwell_cycles']==20]
    return {'schema':'microimpc.c12b-merit-allowance-validation.v1','date':'2026-11-23','audit_passed':True,
        'scope':'single-variable performance-cost allowance; original 17-goal acceleration profile, dangerous goals, MIR, damping and all hard physical/clearance gates retained; no hardware',
        'selected_cost_allowance':selected,'original_cost_allowance':.0001,'identity':identity,'cases':cases,
        'repeat_and_long_observation_prefix_checks':comparisons,
        'relaxed_deep_long_run_comparisons':relaxed_deep,
        'first_short_window_passing_cost_allowance':initial_allowance,
        'first_passing_short_full_online_ms':pool(first_passing_short),
        'selected_short_full_online_ms':pool(short_runs),'selected_all_full_online_ms':pool(accepted),
        'frozen_product_verified_unchanged':True,'verification':verification,
        'files':[reference(experiment/'summary.json'),reference(Path(__file__))]}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();r=audit(args.experiment);args.output.write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:c[k] for k in ('case','passed','cycles','cost_allowance','required_dwell_cycles',
        'dwell_max_velocity_rad_s','dwell_max_acceleration_rad_s2','dwell_max_drift_rad','full_online_ms')} for c in r['cases']],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
