#!/usr/bin/env python3
"""Verify 17+10 with cabinet-style 4N geometry and physical-only 1 ms gates."""
import argparse
from collections import deque
import csv
from itertools import zip_longest,islice
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_hardware_gate27 import HARDWARE,budget,entry
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution


def read(p):return json.loads(p.read_text())
def ref(p):return {'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)}


def check_case(case,hardware_request):
    case=Path(case).resolve();request=read(case/'request.json');result=read(case/'result.json');task=entry.load_task()
    permitted={'targets','output_json','runtime_profile','settle_position_rad','settle_velocity_rad_s',
        'settle_acceleration_rad_s2','settle_cycles'}
    for key,value in hardware_request.items():
        if key not in permitted:assert request[key]==value,key
    assert request['start']==task['start'] and request['targets']==task['targets']
    assert request['robot_transport']=='disabled' and not result['robot_transport_opened']
    assert not any(k in request for k in ('controller_ip','tcp_port','diagnostic_start_state'))
    assert request['segment_samples']==4 and request['max_solver_iterations']==12
    assert request['near_stationary_cost_tolerance']==.0001 and request.get('hpipm_inset_tolerance_fraction',0)==0
    assert request['dangerous_max_solver_iterations']==40 and request['dangerous_maximum_cycles_per_target']==2000
    assert request['damping_feedback_cost']=={'weight':.001,'acceleration_gain':20.,'velocity_gain':100.}
    assert request['maximum_cycles_per_target']==1250 and request['safe_stop_dwell_cycles']==request['minimum_response_cycles']==200
    assert request['safe_stop_drift_rad']==.0001 and request['settle_position_rad']==.0001
    assert request['settle_velocity_rad_s']==.0002 and request['settle_acceleration_rad_s2']==.001 and request['settle_cycles']==5
    assert request['unsafe_goal_policy']=='direct' and not result['stop_updates'] and 'failed_dense_sample' not in result
    assert result['validation_policy']=={'prediction_geometry_samples_per_segment':4,
        'execution_physical_sample_period_s':.001,'execution_geometry_queries_per_cycle':0,
        'execution_geometry_veto':False,'original_geometry_audit':'after_run',
        'stop_geometry_evidence':'accepted 4N prediction; original convex post-audit'}
    assert result['original_geometry_queries_during_online']==0 and result['model_queries_during_online']==28
    assert result['physical_sampling']['minimum_model_h_m'] is None and not result['physical_sampling']['original_before_commit']
    assert result['configuration']['motion_limit_scales']=={'velocity':.5,'acceleration':1.,'jerk':1.}
    assert result['configuration']['environment_clearance_m']==.030 and result['configuration']['self_clearance_m']==.001
    trace=result['trace'];segments=result['segments'];assert len(trace)==result['cycles']>0
    assert result['online_passed']==(len(segments)==27 and all(s['accepted'] for s in segments))
    original=result['original_geometry_audit'];assert original['passed'] and original['complete'] and original['after_online']
    assert original['command_samples']==len(trace)*16 and original['parking_samples']==0
    assert result['passed']==(result['online_passed'] and original['passed'])
    if not result['passed']:assert result['failure']
    entry.validate_depth_schedule(task,result['endpoint_geometry'][17:])
    hw=read(ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json')['limits']
    limits={'dof':6,'q_min':hw['position_min'],'q_max':hw['position_max'],
        'v_max':[.5*v for v in hw['velocity_max']],'a_max':hw['acceleration_max'],'jerk_max':hw['jerk_max']}
    initial={'q':request['start'],'v':[0]*6,'a':[0]*6}
    physical=audit_command_limits(dict(result,initial_state=initial,joint_limits=limits,control_period_s=.016))
    stops=[]
    for i,s in enumerate(segments):
        assert s['index']==i and s['goal']==s['execution_goal_rad']==request['targets'][i]['position']
        assert not s['nearest_safe_stop']['enabled']
        assert s['initial_state']==(initial if i==0 else segments[i-1]['final_state'])
        rows=trace[s['start_cycle']:s['end_cycle']];assert rows and all(t['target_index']==i for t in rows)
        assert all(rows[-1][key]==s['final_state'][key] for key in ('q','v','a'))
        policy={'damping_weight':0 if i<17 else .001,'max_solver_iterations':12 if i<17 else 40,
            'near_stationary_cost_tolerance':.0001 if i<17 else .0002}
        assert s['effective_policy']==policy and s['maximum_cycles']==(1250 if i<17 else 2000)
        if s['accepted']:
            tail=rows[-5:] if i<17 else rows[-200:]
            assert len(tail)==(5 if i<17 else 200) and s['settled_cycles']>=(5 if i<17 else 200)
            if i<17:
                assert all(t['goal_error_rad']<=.0001 and max(map(abs,t['v']))<=.0002 and max(map(abs,t['a']))<=.001 for t in tail)
            else:
                assert all(t['position_drift_rad']<=.0001 for t in tail)
                assert all(t['executed_maximum_velocity_rad_s']<=.0002 and t['executed_maximum_acceleration_rad_s2']<=.001 for t in tail)
        history=deque(maxlen=200)
        for t in rows:
            assert t['effective_policy']==policy and t['physical_limits_verified'] and t['execution_goal_rad']==s['goal']
            assert t['accepted_prediction_minimum_h_m']>=-1e-5
            assert 'executed_minimum_model_h_m' not in t and t['geometry']['model_h_m'] is None
            assert t['latency']['execution_geometry_ms']==0
            history.append(t['q'])
            drift=max(abs(q[j]-t['q'][j]) for q in history for j in range(6))
            assert abs(drift-t['position_drift_rad'])<2e-12
            c=t['cost_audit'];m=t['damping_moments'];weight=policy['damping_weight']
            expected=weight*(m['jj']+400*m['aa']+10000*m['vv']+40*m['ja']+200*m['jv']+4000*m['av'])
            assert abs(expected-c['damping_feedback'])<=1e-8*max(1,abs(expected))
            assert c['absolute_velocity']==c['absolute_acceleration']==0 and c['mir_seed_error']<=1e-9
            assert abs(sum(c[k] for k in ('position_tracking','velocity_tracking','acceleration_tracking','jerk_tracking','damping_feedback'))-
                c['native_objective'])<=1e-8*max(1,c['native_objective'])
        if i>=17:
            tail=rows[-200:]
            stops.append({'name':s['name'],'passed':s['accepted'],'cycles':len(rows),
                'maximum_velocity_rad_s':max(t['executed_maximum_velocity_rad_s'] for t in tail),
                'maximum_acceleration_rad_s2':max(t['executed_maximum_acceleration_rad_s2'] for t in tail),
                'maximum_drift_rad':max(t['position_drift_rad'] for t in tail),
                'native_converged_cycles':sum(t['qp_result']['solver_converged'] for t in tail)})
    if len(segments)>17:
        change=result['phase_transitions'][0]
        assert change['before']==change['after']==segments[16]['final_state']==segments[17]['initial_state']
    samples=0
    peaks={'v':0.,'a':0.,'j':0.}
    with (case/'actual_1ms.csv').open() as a,(case/'original_command_audit.csv').open() as b:
        for k,(r,g) in enumerate(zip_longest(csv.DictReader(a),csv.DictReader(b))):
            assert r is not None and g is not None
            i,ms=divmod(k,16);assert i<len(trace);previous=initial if i==0 else trace[i-1];t=(ms+1)*.001
            assert r['time_s']==g['time_s'] and abs(float(r['time_s'])-(k+1)*.001)<1e-9
            assert int(r['target_index'])==int(g['target_index'])==trace[i]['target_index']
            for key in ('environment_h_m','self_h_m'):
                if g[key]:assert float(g[key])>=-1e-5
            for j in range(6):
                q,v,a,u=previous['q'][j],previous['v'][j],previous['a'][j],trace[i]['jerk'][j]
                values={'q':q+v*t+a*t*t/2+u*t**3/6,'v':v+a*t+u*t*t/2,'a':a+u*t,'j':u}
                for key,value in values.items():assert abs(float(r[f'{key}{j+1}'])-value)<2e-10
                for key in peaks:peaks[key]=max(peaks[key],abs(values[key]))
            if ms==15:
                for key,field in [('v','executed_maximum_velocity_rad_s'),('a','executed_maximum_acceleration_rad_s2'),('j','executed_maximum_jerk_rad_s3')]:
                    assert abs(peaks[key]-trace[i][field])<2e-10
                peaks={'v':0.,'a':0.,'j':0.}
            samples+=1
    assert samples==len(trace)*16
    assert result['query_realtime']['effective_before_restore'] and result['query_realtime']['restore_errors']==0
    assert result['cpu_residency']['threads_joined'] and not result['cpu_residency']['expired']
    return {'audit_passed':True,'passed':result['passed'],'cycles':len(trace),'samples_1ms':samples,
        'accepted_targets':sum(s['accepted'] for s in segments),'failure':result.get('failure',''),
        'stops':stops,'physical_limits':physical,'original_geometry_audit':original,'validation_policy':result['validation_policy'],
        'timing':{label:timing_distribution([t[key] for t in result['cycle_attempts'] if t['committed']])
            for label,key in [('full_work_ms','full_online_ms'),('mir_mpc_ms','reference_mpc_ms')]},
        'files':[ref(case/n) for n in ('request.json','result.json','summary.json','actual_1ms.csv','original_command_audit.csv')]}


def audit(directory,label='full_once'):
    directory=Path(directory).resolve();identity=budget.verify(directory);case=directory/label
    report=check_case(case,read(directory/'hardware_request.json'))
    source=(directory/'source/main.cpp').read_text()
    start=source.index('                for(int ms=1;ms<=16;++ms)\n                {\n                    const double t=ms*.001;reference::MirFrame f;')
    loop=source[start:source.index('                checked(controller.commitStep(out));',start)]
    assert 'checkAnalyticState' in loop
    assert not any(token in loop for token in ('geometry(', 'provider->', 'queryClearance', 'queryBatch'))
    result=read(case/'result.json');summary=read(case/'summary.json')
    assert summary['result_sha256']==entry.comm.sha(case/'result.json') and summary['passed']==report['passed']
    assert summary['returncode']==(0 if report['passed'] else 1)
    report.update(schema='microimpc.c12b-hardware-gate27-validation.v1',date='2026-11-24',
        scope='offline 17+10; original cabinet 4N prediction acceptance, 1 ms physical checks, original convex post-audit; no transport',
        hardware_request=ref(directory/'hardware_request.json'),build_identity=ref(directory/'identity.json'),audit_source=ref(Path(__file__)))
    if len(result['segments'])>=17 and result['segments'][16]['accepted']:
        hardware=read(HARDWARE/'result.json');end=result['segments'][16]['end_cycle']
        assert hardware['passed'] and hardware['physical_arrival_verified'] and end==hardware['cycles']
        trace_error=max(abs(x-y) for a,b in zip(result['trace'][:end],hardware['trace']) for x,y in zip(a['q'],b['q']))
        assert trace_error<=1e-12
        assert all(s['final_state'][k]==hardware['reached_targets'][i][k] for i,s in enumerate(result['segments'][:17]) for k in ('q','v','a'))
        sample_errors={k:0. for k in ('q','v','a')}
        with (case/'actual_1ms.csv').open() as a,(HARDWARE/'command_1ms.csv').open() as b:
            current=csv.DictReader(a);previous=islice(csv.DictReader(b),32,None)
            for _ in range(end*16):
                r,g=next(current),next(previous)
                for key in sample_errors:
                    difference=max(abs(float(r[f'{key}{j}'])-float(g[f'{key}{j}'])) for j in range(1,7))
                    assert difference<=1e-12
                    sample_errors[key]=max(sample_errors[key],difference)
        report['hardware_prefix_comparison']={'passed':True,'targets':17,'cycles':end,
            'analytic_samples':end*16,'q_v_a_equal_within_tolerance':True,'comparison_tolerance':1e-12,
            'maximum_sample_difference':sample_errors,'maximum_trace_q_difference':trace_error,
            'all_reached_states_exactly_equal':True,'startup_hold_samples_skipped':32,
            'files':[ref(HARDWARE/n) for n in ('request.json','result.json','command_1ms.csv')]}
    verification=directory/(label+'_verification.json')
    if verification.exists():
        data=read(verification);assert data['passed'] and data['case_result_sha256']==entry.comm.sha(case/'result.json')
        for item in data['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
        report['verification']=data
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('experiment',type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();report=audit(args.experiment);args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('audit_passed','passed','accepted_targets','cycles','failure')},ensure_ascii=False))


if __name__=='__main__':main()
