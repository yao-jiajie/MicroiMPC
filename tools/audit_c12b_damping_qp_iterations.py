#!/usr/bin/env python3
"""Audit the QP 8/12/20 comparison with fixed damping, cost allowance and hard gates."""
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


def audit_case(path,maximum_cycles=1000,cost_allowance=.0002,qp_cap=8):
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
    assert request['max_solver_iterations']==qp_cap and request['near_stationary_cost_tolerance']==cost_allowance
    assert request.get('hpipm_inset_tolerance_fraction',0)==0
    assert not request.get('batch_execution_geometry',False) and not request.get('reuse_execution_clearance',False)
    assert result['effective_profile17']=={'horizon':32,'segment_samples':4,'max_solver_iterations':qp_cap,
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
        'required_dwell_cycles':dwell,'cost_allowance':cost_allowance,'qp_cap':qp_cap,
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




def inspect_solver(trace,initial):
    import collections
    residuals=[];prior=initial
    for t in trace:
        qp=t['qp_result']
        assert qp['solver_converged']==t['cost_audit']['solver_converged']
        assert isinstance(qp['solver_iterations'],int) and qp['solver_iterations']>=0
        if qp['solver_converged']:assert qp['solver_status']==0 and not qp['projected_geometry_correction']
        residuals.append(max(abs(t['jerk'][j]+20*prior['a'][j]+100*prior['v'][j]) for j in range(6)))
        prior=t
    tail=trace[-200:]
    return {'native_status_counts':dict(collections.Counter(str(t['qp_result']['solver_status']) for t in trace)),
        'converged_cycles':sum(t['qp_result']['solver_converged'] for t in trace),
        'last200_native_status_counts':dict(collections.Counter(str(t['qp_result']['solver_status']) for t in tail)),
        'last200_converged_cycles':sum(t['qp_result']['solver_converged'] for t in tail),
        'maximum_native_iterations_per_accepted_plan':max(t['qp_result']['solver_iterations'] for t in trace),
        'mean_native_iterations_per_accepted_plan':statistics.mean(t['qp_result']['solver_iterations'] for t in trace),
        'last200_maximum_first_segment_feedback_residual_rad_s3':max(residuals[-200:]),
        'last200_mean_first_segment_feedback_residual_rad_s3':statistics.mean(residuals[-200:]),
        'status_scope':'last accepted QP status; iteration count may include working-set refinements; convergence flag additionally requires no primal projection'}


def audit(experiment):
    experiment=Path(experiment).resolve();suite=read(experiment/'summary.json');identity=read(experiment/'identity.json')
    for f in identity['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256']
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    canonical=read(experiment/'profile17_request.json')
    assert entry.comm.sha(experiment/'profile17_request.json')==suite['source_profile_sha256']
    assert suite['comparison_variable']=='max_solver_iterations' and suite['fixed_cost_allowance']==.0002 and suite['fixed_dwell_cycles']==200
    cases=[];primary={}
    for trial in suite['trials']:
        case=ROOT/trial['case'];request=read(case/'request.json');result=read(case/'result.json');cap=trial['qp_cap']
        assert cap in (8,12,20) and request['max_solver_iterations']==cap
        assert entry.comm.sha(case/'result.json')==trial['result_sha256']
        assert request['near_stationary_cost_tolerance']==.0002
        assert request['damping_feedback_cost']=={'weight':.0001,'acceleration_gain':20.,'velocity_gain':100.}
        assert request['safe_stop_dwell_cycles']==request['minimum_response_cycles']==200
        assert request['maximum_cycles_per_target']==1000
        for k,v in canonical.items():
            if k not in ('start','targets','output_json','max_solver_iterations','near_stationary_cost_tolerance','maximum_cycles_per_target'):
                assert request[k]==v,(k,request.get(k),v)
        item=audit_case(case,qp_cap=cap)
        item['solver']=inspect_solver(result['trace'],result['segments'][0]['initial_state'])
        item['release_completion_ms']=timing_distribution([t['completion_from_release_ms'] for t in result['trace']])
        item['mir_mpc_ms']=timing_distribution([t['elapsed_ms'] for t in result['trace']]+[
            result['failed_attempt']['elapsed_ms']] if 'failed_attempt' in result else [t['elapsed_ms'] for t in result['trace']])
        cases.append(item)
        name=request['targets'][0]['name'];key=(name,cap)
        if case.name.startswith('repeat_'):
            assert key in primary
            original=read(ROOT/primary[key]['case']/'result.json')
            assert original['cycles']==result['cycles'] and original['passed']==result['passed']
            assert original.get('failure')==result.get('failure')
            assert all(a[k]==b[k] for a,b in zip(original['trace'],result['trace']) for k in ('q','v','a','jerk'))
            item['repeat_command_and_result_exactly_equal']=True
        else:primary[key]=item
    assert set(primary)=={(n,c) for n in ('danger_25','danger_27') for c in (8,12,20)}
    expected_repeats={f'repeat_qp{cap}_{name}' for (name,cap),item in primary.items() if cap>8 and item['passed']}
    actual_repeats={Path(t['case']).name for t in suite['trials'] if Path(t['case']).name.startswith('repeat_')}
    assert actual_repeats==expected_repeats
    for name in ('danger_25','danger_27'):
        item=primary[(name,8)];result=read(ROOT/item['case']/'result.json')
        previous_path=ROOT/'build-deps/c12b-damping-merit-allowance'/('hold200_'+name)/'result.json';previous=read(previous_path)
        assert result['cycles']==previous['cycles'] and result['passed']==previous['passed']
        assert all(a[k]==b[k] for a,b in zip(result['trace'],previous['trace']) for k in ('q','v','a','jerk'))
        item['historical_qp8_command_and_result_exactly_equal']=True;item['historical_result']=reference(previous_path)
    # Direct normalized request comparison also rejects unexpected extra knobs.
    def normalized(value,directory):
        if isinstance(value,dict):return {k:normalized(v,directory) for k,v in value.items() if k!='max_solver_iterations'}
        if isinstance(value,list):return [normalized(v,directory) for v in value]
        return value.replace(str(directory),'CASE') if isinstance(value,str) else value
    for trial in suite['trials']:
        path=ROOT/trial['case'];request=read(path/'request.json');name=request['targets'][0]['name']
        baseline=ROOT/primary[(name,8)]['case']
        assert normalized(request,path)==normalized(read(baseline/'request.json'),baseline)
    verification=None
    if (experiment/'verification.json').exists():
        verification=read(experiment/'verification.json')
        assert verification['passed'] and verification['case_results']=={
            t['case']:entry.comm.sha(ROOT/t['case']/'result.json') for t in suite['trials']}
        for f in verification['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256']
    pools={}
    for cap in (8,12,20):
        group=[c for c in cases if c['qp_cap']==cap]
        values=[read(ROOT/c['case']/'result.json') for c in group]
        pools[str(cap)]={'runs':len(group),'committed_cycles':sum(c['cycles'] for c in group),
            'all_long_observations_passed':all(c['passed'] for c in group),
            'full_online_ms':timing_distribution([t['full_online_ms'] for r in values for t in r['cycle_attempts']]),
            'mir_mpc_ms':timing_distribution([t['elapsed_ms'] for r in values for t in r['trace']]),
            'scope':'pool of the recorded workloads and repeats for this cap; target counts differ across caps, compare matching cases for gains'}
    return {'schema':'microimpc.c12b-damping-qp-iterations-validation.v1','date':'2026-11-23','audit_passed':True,
        'scope':'only QP cap 8/12/20 changes; original goals, per-cycle MIR, damping, 2e-4 performance allowance, 4N geometry, original hard gates, 200-cycle observation and RR1/residency remain fixed; no hardware',
        'identity':identity,'cases':cases,'frozen_product_verified_unchanged':True,'verification':verification,'pools_by_qp_cap':pools,
        'files':[reference(experiment/'summary.json'),reference(Path(__file__))]}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();report=audit(args.experiment);args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:c[k] for k in ('case','passed','cycles','qp_cap','dwell_max_velocity_rad_s','dwell_max_acceleration_rad_s2','dwell_max_drift_rad','full_online_ms','solver')} for c in report['cases']],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
