#!/usr/bin/env python3
"""Validate offline stop-reselection traces and quantify stop-point motion."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution


def read(path):return json.loads(path.read_text())


def audit(case):
    case=Path(case).resolve()
    result,request=read(case/'result.json'),read(case/'request.json')
    assert request['robot_transport']=='disabled' and not result['robot_transport_opened']
    assert not any(k in request for k in ('controller_ip','tcp_port'))
    assert request['maximum_cycles_per_target']==1000 and request['segment_samples']==16
    assert request['nearest_stop_reserve_m']==.0005
    assert result['stop_update_policy']==request['stop_update_policy']
    trace=result['trace'];events=result['stop_updates']
    terminal_tolerance=request.get('mir_terminal_position_tolerance_rad',1e-9)
    assert terminal_tolerance in (1e-9,1e-8)
    with (case/'stop_updates.jsonl').open() as f:assert [json.loads(line) for line in f]==events
    profile=read(ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json')['limits']
    limits={'dof':6,'q_min':profile['position_min'],'q_max':profile['position_max'],
        'v_max':[.5*x for x in profile['velocity_max']],'a_max':profile['acceleration_max'],'jerk_max':profile['jerk_max']}
    assert len(trace)==result['cycles']
    physical=audit_command_limits(dict(result,initial_state=result['segments'][0]['initial_state'],
        control_period_s=.016,joint_limits=limits)) if trace else None
    assert result['dense_audit']['samples']==len(trace)*16
    deferred=request.get('original_geometry_policy')=='deferred'
    if deferred:
        assert result['original_geometry_queries_during_online']==0
        audit=result['original_geometry_audit']
        assert audit['passed'] and audit['complete'] and audit['after_online']
        assert audit['command_samples']==len(trace)*16
        assert not result['dense_audit']['original_before_commit']
    for key in ('minimum_model_h_m','minimum_original_environment_h_m','minimum_original_self_h_m'):
        h=result['dense_audit'][key]
        assert h is None or h>=-1e-5
    task=entry.load_task()
    for segment in result['segments']:
        target=request['targets'][segment['index']]
        assert segment['goal']==target['position'] and segment['name']==target['name']
    for previous,current in zip(result['segments'],result['segments'][1:]):
        assert previous['accepted'] and previous['final_state']==current['initial_state']
        assert previous['end_cycle']==current['start_cycle']

    files=[case/name for name in ('result.json','request.json','stop_updates.jsonl','actual_1ms.csv')]
    if deferred:
        for name,count in [('original_command_audit.csv',result['original_geometry_audit']['command_samples']),
                           ('original_parking_audit.csv',result['original_geometry_audit']['parking_samples'])]:
            path=case/name;files.append(path)
            with path.open() as f:rows=list(csv.DictReader(f))
            assert len(rows)==count
            for row in rows:
                for key in ('environment_h_m','self_h_m'):
                    if row[key]!='':assert float(row[key])>=-1e-5
    latest={}
    for event in events:
        index,k=event['target_index'],event['global_cycle'];selection=event['selection']
        expected=result['segments'][0]['initial_state'] if k==0 else {key:trace[k-1][key] for key in ('q','v','a')}
        assert event['state_unchanged'] and selection['initial_state']==expected
        assert event['requested_goal']==request['targets'][index]['position']
        assert selection['frozen_for_target']==(request['stop_update_policy']=='once')
        assert event['target_cycle']==k-result['segments'][index]['start_cycle']
        if index in latest:
            assert request['stop_update_policy']=='each_cycle'
            assert event['target_cycle']==latest[index]['target_cycle']+1
        else:assert event['target_cycle']==0
        latest[index]=event
        raw_path,parking_path=[case/selection[key] for key in ('raw_profile_csv','parking_profile_csv')]
        files += [raw_path,parking_path]
        with raw_path.open() as f:raw=list(csv.DictReader(f))
        with parking_path.open() as f:parking=list(csv.DictReader(f))
        assert len(raw)==selection['raw_samples'] and len(parking)==selection['parking_samples']
        chosen,blocked=selection['selected_raw_index'],selection['first_blocked_raw_index']
        assert 0<=chosen<blocked<len(raw)
        assert selection['candidates_tested']==blocked-chosen
        for row in raw[:blocked]:assert float(row['checked_clearance_h_m'])>=-1e-5
        assert float(raw[blocked]['checked_clearance_h_m']) < -1e-5
        assert float(raw[chosen]['checked_clearance_h_m'])>=.0005
        for rows in (raw,parking):
            for i,row in enumerate(rows):
                time=float(row['time_s'])
                if i==0:assert abs(time)<=1e-9
                else:assert 0<time-float(rows[i-1]['time_s'])<=.001+1e-9
                for axis in range(6):
                    values=[float(row[f'{key}{axis+1}']) for key in ('q','v','a','j')]
                    assert all(math.isfinite(v) for v in values)
                    q,v,a,j=values
                    assert limits['q_min'][axis]-1e-9<=q<=limits['q_max'][axis]+1e-9
                    assert abs(v)<=limits['v_max'][axis]+1e-9
                    assert abs(a)<=limits['a_max'][axis]+1e-9
                    assert abs(j)<=limits['jerk_max'][axis]+1e-9
                    if i==0:
                        for key,value in zip(('q','v','a'),values[:3]):
                            assert abs(value-expected[key][axis])<=1e-9
        for row in parking:assert float(row['checked_clearance_h_m'])>=-1e-5
        assert float(parking[-1]['checked_clearance_h_m'])>=.0005
        for axis in range(6):
            q=selection['position_rad'][axis]
            assert float(raw[chosen][f'q{axis+1}'])==q
            assert abs(float(parking[-1][f'q{axis+1}'])-q)<=terminal_tolerance
            assert abs(float(raw[-1][f'q{axis+1}'])-event['requested_goal'][axis])<=terminal_tolerance
            for key in ('v','a'):assert abs(float(parking[-1][f'{key}{axis+1}']))<=1e-9

    event_map={(event['target_index'],event['target_cycle']):event for event in events}
    for segment in result['segments']:
        samples=trace[segment['start_cycle']:segment['end_cycle']]
        if request['targets'][segment['index']].get('acceptance_mode')=='safe_stop':
            chosen=None
            for cycle,row in enumerate(samples):
                event=event_map.get((segment['index'],cycle))
                if event:chosen=event['selection']['position_rad']
                assert chosen is not None and row['execution_goal_rad']==chosen
            if segment['accepted']:
                assert len(samples)>=30 and segment['settled_cycles']>=20
                for row in samples[-20:]:
                    assert row['executed_maximum_velocity_rad_s']<=.0002
                    assert row['executed_maximum_acceleration_rad_s2']<=.001
                    assert row['position_drift_rad']<=.0001
            else:assert result['failure']
    if 'failed_reselection' in result:assert result['failed_reselection']['committed_state_unchanged']
    timings=[event['selection']['preparation_ms'] for event in events]
    points=[event['selection']['position_rad'] for event in events]
    step=max((max(abs(a-b) for a,b in zip(points[i],points[i-1])) for i in range(1,len(points))
        if events[i]['target_index']==events[i-1]['target_index']),default=0.)
    safe_prefix_comparison=None
    if len(request['targets'])==27:
        baseline=read(ROOT/'build-deps/c12b-dangerous-goals/full_27_nearest_final/result.json')
        length=baseline['segments'][16]['end_cycle']
        assert len(trace)>=length
        assert result['segments'][16]['end_cycle']==length
        for current,original in zip(trace[:length],baseline['trace'][:length]):
            for key in ('q','v','a','jerk'):assert current[key]==original[key]
        safe_prefix_comparison={'passed':True,'targets':17,'cycles':length,'q_v_a_jerk_equal':True}
    return {'case':str(case.relative_to(ROOT)),'audit_passed':True,'passed':result['passed'],
        'stop_update_policy':result['stop_update_policy'],'cycles':result['cycles'],
        'accepted_targets':sum(s['accepted'] for s in result['segments']),
        'failure':result.get('failure',''),'failed_reselection':result.get('failed_reselection'),
        'stop_updates':len(events),'maximum_stop_update_rad':step,
        'safe_prefix_comparison':safe_prefix_comparison,
        'selection_ms':{'mean':statistics.mean(timings) if timings else None,
            'maximum':max(timings) if timings else None,'minimum':min(timings) if timings else None,
            'over16_count':sum(t>16 for t in timings),
            'scope':('successful online model-only selections; evidence writes and original audit deferred' if deferred else
                     'successful selections including profile evidence writes; failed searches excluded')},
        'physical_limits':physical,'dense_audit':result['dense_audit'],
        'online_passed':result.get('online_passed'),
        'original_geometry_queries_during_online':result.get('original_geometry_queries_during_online'),
        'original_geometry_audit':result.get('original_geometry_audit'),
        'full_online_ms':timing_distribution([a['full_online_ms'] for a in result['cycle_attempts']]) if deferred else None,
        'reference_mpc_ms':timing_distribution([r['elapsed_ms'] for r in trace]) if trace else None,
        'evidence_io_ms':result.get('evidence_io_ms'),
        'online_timing_scope':result.get('online_timing_scope'),
        'segments':[{'name':s['name'],'accepted':s['accepted'],'cycles':s['end_cycle']-s['start_cycle'],
            'last20_max_velocity_rad_s':max((t['executed_maximum_velocity_rad_s'] for t in trace[max(s['start_cycle'],s['end_cycle']-20):s['end_cycle']]),default=None),
            'last20_max_acceleration_rad_s2':max((t['executed_maximum_acceleration_rad_s2'] for t in trace[max(s['start_cycle'],s['end_cycle']-20):s['end_cycle']]),default=None)} for s in result['segments']],
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();experiment=args.experiment.resolve()
    identity=read(experiment/'identity.json');suite=read(experiment/'summary.json')
    assert identity['product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    runner=experiment/'runner_source.py'
    assert identity['runner_sha256']==entry.comm.sha(runner if runner.exists() else ROOT/'tools/run_c12b_stop_reselection.py')
    assert identity['binary_sha256']==entry.comm.sha(experiment/'native/c12b_dangerous_goals')
    for group in ('baseline_sources','generated_sources'):
        for path,digest in identity[group].items():assert entry.comm.sha(ROOT/path)==digest
    cases=[audit(ROOT/trial['case']) for trial in suite['trials']]
    report={'schema':'microimpc.c12b-stop-reselection-validation.v1','date':'2026-11-23',
        'audit_passed':True,'suite':suite['suite'],'identity':identity,'cases':cases,
        'scope':suite['scope'],'auditor_sha256':entry.comm.sha(Path(__file__))}
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:case[k] for k in ('case','passed','cycles','failure','stop_updates','selection_ms')} for case in cases],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
