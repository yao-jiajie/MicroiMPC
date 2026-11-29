#!/usr/bin/env python3
"""Audit continuous 17+10 evidence, phase-local damping and physical cubics."""
import argparse
from collections import Counter
import csv
from itertools import zip_longest
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution


def read(path): return json.loads(path.read_text())
def ref(path): return {'path':str(path.relative_to(ROOT)), 'sha256':entry.comm.sha(path)}


def check_case(case):
    case = Path(case).resolve()
    request, result = read(case/'request.json'), read(case/'result.json')
    task = entry.load_task()
    count = len(request['targets'])
    assert count in (17,27) and request['targets']==task['targets'][:count] and request['start']==task['start']
    assert request['robot_transport']=='disabled' and not result['robot_transport_opened']
    assert not any(k in request for k in ('controller_ip','tcp_port','diagnostic_start_state','diagnostic_only'))
    assert request['unsafe_goal_policy']=='direct' and not result['stop_updates']
    assert request['safe_stop_dwell_cycles']==request['minimum_response_cycles']==200
    assert request['maximum_cycles_per_target']==1000
    dangerous_cap=request.get('dangerous_max_solver_iterations',20)
    assert type(dangerous_cap) is int and dangerous_cap in (20,40,80)
    dangerous_maximum=request.get('dangerous_maximum_cycles_per_target',1000)
    assert type(dangerous_maximum) is int and dangerous_maximum in (1000,2000)
    dense=request['segment_samples']==16
    safe_cap,safe_tolerance=(12,.001) if dense else (8,.0001)
    assert request['max_solver_iterations']==safe_cap and request['near_stationary_cost_tolerance']==safe_tolerance
    damping_weight=request['damping_feedback_cost']['weight']
    assert damping_weight in (.0001,.001,.01)
    assert request['damping_feedback_cost']=={'weight':damping_weight,'acceleration_gain':20.,'velocity_gain':100.}
    assert request['segment_samples'] in (4,16) and request['query_workers']==7
    assert request['safe_stop_drift_rad']==.0001 and request['settle_velocity_rad_s']==.0002
    assert request['settle_acceleration_rad_s2']==.001 and request['settle_position_rad']==.0001
    assert request['settle_cycles']==5
    if dense:
        assert request['correction_projection_iterations']==64 and request['nonlinear_restoration_steps']==4
        assert request['restoration_cost_increase_fraction']==.05 and request['hpipm_inset_tolerance_fraction']==.01
    assert request['offline_period_s']==.016 and request['runtime_profile']=='openloop_low_latency'
    assert request['original_geometry_policy']=='deferred' and result['original_geometry_queries_during_online']==0
    assert not request['batch_execution_geometry'] and not request['shadow_execution_geometry']
    config = result['configuration']
    assert config['horizon']==32 and config['prediction_horizon_s']==.512 and config['control_period_s']==.016
    assert config['environment_clearance_m']==.030 and config['self_clearance_m']==.001
    assert config['motion_limit_scales']=={'velocity':.5,'acceleration':1.,'jerk':1.}
    assert result['damping_feedback_cost']==dict(request['damping_feedback_cost'],state_sample='segment_start',
        extra_time_scaling=False,activation='dangerous goals only; zero on original 17')
    assert result['absolute_regularization']=={'velocity':0,'acceleration':0,'position':0,'jerk':0,'reference_compensation':False}
    assert result['query_realtime']['effective_before_restore'] and result['query_realtime']['restore_errors']==0
    assert result['query_realtime']['requested_priority']==1 and len(result['query_realtime']['before_restore'])==7
    assert all((t['policy'] & ~0x40000000)==2 and t['priority']==1 for t in result['query_realtime']['before_restore'])
    assert result['cpu_residency']['threads_joined'] and not result['cpu_residency']['expired']
    trace, segments = result['trace'], result['segments']
    assert result['cycles']==len(trace)>0 and 1<=len(segments)<=count
    assert result['online_passed']==(len(segments)==count and all(s['accepted'] for s in segments))
    original = result['original_geometry_audit']
    assert original['passed'] and original['complete'] and original['after_online']
    assert original['command_samples']==len(trace)*16 and original['parking_samples']==0
    assert result['passed']==(result['online_passed'] and original['passed'])
    if not result['online_passed']: assert result['failure'] and not segments[-1]['accepted']
    assert len(result['endpoint_geometry'])==count
    if count==27: entry.validate_depth_schedule(task,result['endpoint_geometry'][17:])
    limits = read(ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json')['limits']
    physical = {'dof':6,'q_min':limits['position_min'],'q_max':limits['position_max'],
        'v_max':[.5*v for v in limits['velocity_max']],'a_max':limits['acceleration_max'],'jerk_max':limits['jerk_max']}
    initial = {'q':task['start'],'v':[0]*6,'a':[0]*6}
    assert segments[0]['initial_state']==initial
    physical_audit = audit_command_limits(dict(result,initial_state=initial,control_period_s=.016,joint_limits=physical))
    stops=[]
    for i,s in enumerate(segments):
        assert s['index']==i and s['name']==task['targets'][i]['name']
        assert s['goal']==s['execution_goal_rad']==task['targets'][i]['position'] and not s['nearest_safe_stop']['enabled']
        if i:
            assert s['initial_state']==segments[i-1]['final_state']
            assert s['start_cycle']==segments[i-1]['end_cycle']
        rows = trace[s['start_cycle']:s['end_cycle']]
        assert rows and all(rows[-1][k]==s['final_state'][k] for k in ('q','v','a'))
        assert all(t['target_index']==i for t in rows)
        assert len(rows)<=(1000 if i<17 else dangerous_maximum)
        if 'dangerous_maximum_cycles_per_target' in request:
            assert config['dangerous_maximum_cycles_per_target']==dangerous_maximum
            assert s['maximum_cycles']==(1000 if i<17 else dangerous_maximum)
        policy = {'damping_weight':0. if i<17 else damping_weight,'max_solver_iterations':safe_cap if i<17 else dangerous_cap,
            'near_stationary_cost_tolerance':safe_tolerance if i<17 else .0002}
        assert s['effective_policy']==policy and all(t['effective_policy']==policy for t in rows)
        assert s['acceptance_mode']==('reach' if i<17 else 'safe_stop')
        if i>=17:
            endpoint=result['endpoint_geometry'][i]
            assert endpoint['model_h_m']<-1e-5 and endpoint['original_environment_h_m']<-1e-5
        if s['accepted']:
            if i<17:
                assert s['settled_cycles']>=5 and s['goal_error_rad']<=.0001
                for t in rows[-5:]:
                    assert t['goal_error_rad']<=.0001 and max(map(abs,t['v']))<=.0002
                    assert max(map(abs,t['a']))<=.001
            else:
                assert len(rows)>=200 and s['settled_cycles']>=200
                tail=rows[-200:]
                assert all(t['executed_maximum_velocity_rad_s']<=.0002 and
                    t['executed_maximum_acceleration_rad_s2']<=.001 and t['position_drift_rad']<=.0001 for t in tail)
                assert max(abs(t['q'][j]-tail[-1]['q'][j]) for t in tail for j in range(6))<=.0001
        for t in rows:
            assert t['execution_goal_rad']==s['goal'] and t['execution_goal_unchanged']
            assert t['physical_limits_verified'] and t['executed_minimum_model_h_m']>=-1e-5
            assert t['completion_from_release_ms']==t['full_online_ms']+t['release_lateness_ms']
            cost=t['cost_audit']; m=t['damping_moments']
            w=policy['damping_weight'];ka=20.;kv=100.
            expected=w*(m['jj']+ka*ka*m['aa']+kv*kv*m['vv']+2*ka*m['ja']+2*kv*m['jv']+2*ka*kv*m['av'])
            assert abs(cost['damping_feedback']-expected)<=1e-8*max(1,abs(expected))
            if i<17: assert cost['damping_feedback']==0
            keys=('position_tracking','velocity_tracking','acceleration_tracking','jerk_tracking','damping_feedback')
            assert cost['absolute_velocity']==cost['absolute_acceleration']==0 and cost['mir_seed_error']<=1e-9
            assert abs(sum(cost[k] for k in keys)-cost['native_objective'])<=1e-8*max(1,cost['native_objective'])
            q=t['qp_result']
            if q['solver_converged']: assert q['solver_status']==0 and not q['projected_geometry_correction']
        if i>=17:
            tail=rows[-200:]
            stops.append({'target':s['name'],'accepted':s['accepted'],'cycles':len(rows),
                'requested_original_distance_mm':1000*task['targets'][i]['requested_original_environment_distance_m'],
                'tail_max_velocity_rad_s':max(t['executed_maximum_velocity_rad_s'] for t in tail),
                'tail_max_acceleration_rad_s2':max(t['executed_maximum_acceleration_rad_s2'] for t in tail),
                'tail_max_drift_rad':max(t['position_drift_rad'] for t in tail),
                'tail_native_status_counts':dict(Counter(str(t['qp_result']['solver_status']) for t in tail)),
                'tail_native_converged_cycles':sum(t['qp_result']['solver_converged'] for t in tail),
                'maximum_native_iterations':max(t['qp_result']['solver_iterations'] for t in rows),
                'goal_error_rad_diagnostic':s['goal_error_rad'],'final_model_h_mm':1000*rows[-1]['geometry']['model_h_m']})
    transitions=result['phase_transitions']
    assert len(transitions)==(1 if len(segments)>17 else 0)
    if transitions:
        transition=transitions[0]
        assert transition['target_index']==17 and transition['global_cycle']==segments[17]['start_cycle']
        assert transition['before']==transition['after']==segments[17]['initial_state']==segments[16]['final_state']
        assert transition['analytic_state_preserved'] and transition['included_in_first_cycle_work']
        assert transition['damping_weight']==damping_weight and transition['max_solver_iterations']==dangerous_cap
    samples=0
    with (case/'actual_1ms.csv').open() as a,(case/'original_command_audit.csv').open() as b:
        for k,(row,geometry) in enumerate(zip_longest(csv.DictReader(a),csv.DictReader(b))):
            assert row is not None and geometry is not None
            index, ms=divmod(k,16); previous=trace[index-1] if index else initial; t=(ms+1)*.001
            assert index<len(trace) and abs(float(row['time_s'])-(k+1)*.001)<1e-9
            assert row['time_s']==geometry['time_s'] and int(row['target_index'])==int(geometry['target_index'])==trace[index]['target_index']
            for key in ('environment_h_m','self_h_m'):
                if geometry[key]: assert float(geometry[key])>=-1e-5
            for j in range(6):
                q,v,a,u=previous['q'][j],previous['v'][j],previous['a'][j],trace[index]['jerk'][j]
                expected={'q':q+v*t+a*t*t/2+u*t**3/6,'v':v+a*t+u*t*t/2,'a':a+u*t,'j':u}
                for key,value in expected.items(): assert abs(float(row[f'{key}{j+1}'])-value)<2e-10
            samples+=1
    assert samples==len(trace)*16
    timings={}
    for label,predicate in [('all',lambda i:True),('safe17',lambda i:i<17),('dangerous10',lambda i:i>=17)]:
        rows=[t for t in trace if predicate(t['target_index'])]
        if rows:
            attempts=[t for t in result['cycle_attempts'] if predicate(t['target_index'])]
            timings[label]={'full_online_ms':timing_distribution([t['full_online_ms'] for t in attempts]),
                'mir_mpc_ms':timing_distribution([t['elapsed_ms'] for t in rows]),
                'completion_from_release_ms':timing_distribution([t['completion_from_release_ms'] for t in rows])}
    return {'audit_passed':True,'passed':result['passed'],'accepted_targets':sum(s['accepted'] for s in segments),
        'safe_targets_reached':sum(s['accepted'] for s in segments[:17]),
        'dangerous_targets_stopped':sum(s['accepted'] for s in segments[17:]),
        'cycles':len(trace),'samples_1ms':samples,'failure':result.get('failure',''),'stops':stops,
        'configuration':config,'safe_phase_policy':segments[0]['effective_policy'],
        'dangerous_phase_policy':segments[17]['effective_policy'] if len(segments)>17 else None,
        'phase_transitions':transitions,'timing':timings,'physical_limits':physical_audit,
        'original_geometry_audit':original,'files':[ref(case/n) for n in
            ('request.json','result.json','actual_1ms.csv','original_command_audit.csv')]}


def audit(experiment, label='full_once', prefix=None, prior_cases=()):
    experiment=Path(experiment).resolve()
    identity=read(experiment/'identity.json')
    for item in identity['files']: assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
    base=ROOT/identity['base_directory']; original=read(base/'identity.json')
    assert entry.comm.sha(base/'identity.json')==identity['base_identity_sha256']
    for item in original['files']: assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    if 'parent_identity' in identity:
        parent=identity['parent_identity']
        assert entry.comm.sha(ROOT/parent['path'])==parent['sha256']
        for item in read(ROOT/parent['path'])['files']:
            assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
    request=read(experiment/label/'request.json'); canonical=read(experiment/'profile17_request.json')
    overrides={'targets','start','output_json','maximum_cycles_per_target'}
    if (experiment/'safe17_request.json').exists():
        safe=read(experiment/'safe17_request.json')
        for k in ('segment_samples','max_solver_iterations','near_stationary_cost_tolerance',
            'hpipm_inset_tolerance_fraction','correction_projection_iterations','nonlinear_restoration_steps',
            'restoration_cost_increase_fraction'):
            assert request[k]==safe[k],k
            overrides.add(k)
    for k,v in canonical.items():
        if k not in overrides: assert request[k]==v,(k,v,request.get(k))
    allowed_extra={'robot_transport','unsafe_goal_policy','stop_update_policy','original_geometry_policy',
        'minimum_response_cycles','safe_stop_dwell_cycles','safe_stop_drift_rad','maximum_cycles_per_target',
        'nearest_stop_reserve_m','absolute_velocity_weight','absolute_acceleration_weight','damping_feedback_cost',
        'batch_execution_geometry','shadow_execution_geometry','dangerous_max_solver_iterations',
        'dangerous_maximum_cycles_per_target'} | overrides
    assert not (request.keys()-canonical.keys()-allowed_extra),request.keys()-canonical.keys()-allowed_extra
    report=check_case(experiment/label)
    summary=read(experiment/label/'summary.json')
    assert summary['passed']==report['passed'] and summary['cycles']==report['cycles']
    assert summary['accepted_targets']==report['accepted_targets'] and summary['returncode']==(0 if report['passed'] else 1)
    assert summary['result_sha256']==entry.comm.sha(experiment/label/'result.json')
    report.update(schema='microimpc.c12b-full27-damping-validation.v1',date='2026-11-23',verified_date='2026-11-24',
        scope='continuous offline original17+dangerous10; no transport; finite 200-cycle stopping observations',
        product_sha256=identity['base_product_sha256'],build_identity=ref(experiment/'identity.json'))
    report['native_execution_summary']=ref(experiment/label/'summary.json')
    if prefix:
        control=check_case(experiment/prefix)
        full=read(experiment/label/'result.json'); baseline=read(experiment/prefix/'result.json')
        end=full['segments'][16]['end_cycle']
        assert control['passed'] and end==baseline['cycles']
        assert all(a[k]==b[k] for a,b in zip(full['trace'][:end],baseline['trace']) for k in ('q','v','a','jerk'))
        report['safe_prefix_comparison']={'targets':17,'cycles':end,'q_v_a_jerk_exactly_equal':True,'control':control['files']}
    elif len(read(experiment/label/'result.json')['segments'])>=17 and (experiment/'safe17_request.json').exists():
        full=read(experiment/label/'result.json')
        baseline_case=ROOT/'build-deps/c12b-dangerous-goals/provider-online/full_once'
        baseline=read(baseline_case/'result.json')
        end=full['segments'][16]['end_cycle']
        assert full['segments'][16]['accepted'] and end==baseline['segments'][16]['end_cycle']
        assert all(a[k]==b[k] for a,b in zip(full['trace'][:end],baseline['trace'][:end]) for k in ('q','v','a','jerk'))
        report['safe_prefix_comparison']={'targets':17,'cycles':end,'q_v_a_jerk_exactly_equal':True,
            'scope':'same numerical safe-prefix configuration; scheduling/timing not compared',
            'control':[ref(baseline_case/n) for n in ('request.json','result.json')]}
    verification=experiment/(label+'_verification.json')
    if verification.exists():
        checked=read(verification)
        assert checked['passed'] and checked['case_result_sha256']==entry.comm.sha(experiment/label/'result.json')
        for item in checked['files']: assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
        report['verification']=checked
    report['audit_source']=ref(Path(__file__))
    if prior_cases:
        report['prior_attempts']=[]
        for case in prior_cases:
            case=Path(case).resolve()
            prior_request=read(case/'request.json')
            for k in request.keys() | prior_request.keys():
                if k not in ('output_json','dangerous_max_solver_iterations','damping_feedback_cost',
                    'dangerous_maximum_cycles_per_target'):
                    assert request.get(k)==prior_request.get(k),k
            previous=check_case(case)
            previous['changed_parameters_to_selected']={}
            for k,current,prior in (
                ('dangerous_qp_cap',request.get('dangerous_max_solver_iterations',20),prior_request.get('dangerous_max_solver_iterations',20)),
                ('dangerous_damping_weight',request['damping_feedback_cost']['weight'],prior_request['damping_feedback_cost']['weight']),
                ('dangerous_diagnostic_cycle_cap',request.get('dangerous_maximum_cycles_per_target',1000),
                    prior_request.get('dangerous_maximum_cycles_per_target',1000))):
                if current!=prior:previous['changed_parameters_to_selected'][k]={'from':prior,'to':current}
            if (request.get('dangerous_max_solver_iterations',20)==prior_request.get('dangerous_max_solver_iterations',20)
                    and request['damping_feedback_cost']==prior_request['damping_feedback_cost']):
                selected_trace=read(experiment/label/'result.json')['trace']
                previous_trace=read(case/'result.json')['trace']
                assert len(selected_trace)>=len(previous_trace)
                assert all(a[k]==b[k] for a,b in zip(selected_trace,previous_trace) for k in ('q','v','a','jerk'))
                previous['common_command_prefix_exactly_equal']={'cycles':len(previous_trace),'passed':True}
            report['prior_attempts'].append(previous)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('experiment',type=Path);p.add_argument('--label',default='full_once')
    p.add_argument('--prefix');p.add_argument('--output',type=Path,required=True)
    p.add_argument('--prior',type=Path,action='append',default=[])
    args=p.parse_args();report=audit(args.experiment,args.label,args.prefix,args.prior)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('audit_passed','passed','accepted_targets','cycles','failure')},ensure_ascii=False))


if __name__=='__main__': main()
