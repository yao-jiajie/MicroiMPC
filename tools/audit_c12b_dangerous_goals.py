#!/usr/bin/env python3
"""Audit saved 27-target simulation evidence; never connects to a controller."""
from __future__ import annotations
import argparse
import csv
import importlib.util
import json
import math
from pathlib import Path
import statistics
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from audit_command_limits import audit_command_limits


def read(path):
    return json.loads(path.read_text())


def timing_distribution(values):
    values=sorted(values)
    assert values and all(math.isfinite(x) and x>=0 for x in values)
    return {'count':len(values),'mean':statistics.mean(values),
        'p95':values[math.ceil(.95*len(values))-1],'p99':values[math.ceil(.99*len(values))-1],
        'maximum':values[-1],'over16_count':sum(x>16 for x in values),
        'percentile_method':'nearest rank'}


def audit_nearest_stop(case, segment, physical_limits):
    selected = segment['nearest_safe_stop']
    assert selected['enabled'] and selected['frozen_for_target']
    assert selected['initial_state'] == segment['initial_state']
    assert selected['position_rad'] == segment['execution_goal_rad']
    paths = [case/selected[key] for key in ('raw_profile_csv','parking_profile_csv')]
    profiles = []
    for path in paths:
        with path.open() as stream: rows = list(csv.DictReader(stream))
        assert rows
        for i,row in enumerate(rows):
            time = float(row['time_s'])
            assert math.isfinite(time)
            assert abs(time) <= 1e-9 if i==0 else 0 < time-float(rows[i-1]['time_s']) <= .001+1e-9
            for axis in range(6):
                q,v,a,j = [float(row[f'{key}{axis+1}']) for key in ('q','v','a','j')]
                assert all(math.isfinite(x) for x in (q,v,a,j))
                assert physical_limits['q_min'][axis]-1e-9 <= q <= physical_limits['q_max'][axis]+1e-9
                assert abs(v) <= physical_limits['v_max'][axis]+1e-9
                assert abs(a) <= physical_limits['a_max'][axis]+1e-9
                assert abs(j) <= physical_limits['jerk_max'][axis]+1e-9
                if i==0:
                    for key,value in zip(('q','v','a'),(q,v,a)):
                        assert abs(value-segment['initial_state'][key][axis]) <= 1e-9
        profiles.append(rows)
    raw,parking = profiles
    assert len(raw) == selected['raw_samples'] and len(parking) == selected['parking_samples']
    stop_index,blocked = selected['selected_raw_index'],selected['first_blocked_raw_index']
    assert 0 <= stop_index < blocked < len(raw)
    assert selected['raw_prefix_queries'] == blocked+1
    assert selected['candidates_tested'] == blocked-stop_index
    assert len(selected['rejected_candidates']) == selected['candidates_tested']-1
    reserve = selected['endpoint_reserve_m']
    assert reserve == .0005
    for row in raw[:blocked]: assert float(row['checked_clearance_h_m']) >= -1e-5
    assert float(raw[stop_index]['checked_clearance_h_m']) >= reserve
    assert float(raw[blocked]['checked_clearance_h_m']) < -1e-5
    assert all(row['checked_clearance_h_m']=='' for row in raw[blocked+1:])
    for row in parking: assert float(row['checked_clearance_h_m']) >= -1e-5
    assert float(parking[-1]['checked_clearance_h_m']) >= reserve
    for axis in range(6):
        stop = segment['execution_goal_rad'][axis]
        assert float(raw[stop_index][f'q{axis+1}']) == stop
        assert abs(float(parking[-1][f'q{axis+1}'])-stop) <= 1e-9
        assert abs(float(raw[-1][f'q{axis+1}'])-segment['goal'][axis]) <= 1e-9
        assert abs(float(parking[-1][f'v{axis+1}'])) <= 1e-9
        assert abs(float(parking[-1][f'a{axis+1}'])) <= 1e-9
    return paths


def audit(case):
    case = Path(case).resolve()
    result, request, saved = [read(case/name) for name in ('result.json','request.json','build_identity.json')]
    task = entry.load_task()
    assert not result['robot_transport_opened']
    assert request['robot_transport'] == 'disabled'
    assert not any(k in request for k in ('controller_ip','tcp_port','diagnostic_start_state'))
    assert request['targets'] == task['targets'] and request['start'] == task['start']
    assert not request.get('diagnostic_only', False) and not request.get('inspect_only', False)
    assert 17 <= len(result['segments']) <= 27 and len(result['endpoint_geometry']) == 27
    complete = len(result['segments']) == 27 and all(s['accepted'] for s in result['segments'])
    assert result['passed'] == complete
    if not complete:
        assert result['failure'] and not result['segments'][-1]['accepted']
    entry.validate_depth_schedule(task, result['endpoint_geometry'][17:])
    assert result['cycles'] == len(result['trace']) > 0
    assert result['configuration']['horizon'] == 32 and result['configuration']['prediction_horizon_s'] == .512
    assert result['configuration']['motion_limit_scales'] == {'velocity':.5,'acceleration':1.,'jerk':1.}
    assert result['configuration']['environment_clearance_m'] == .030
    assert result['configuration']['self_clearance_m'] == .001
    assert result['configuration']['prediction_samples_per_segment'] == request['segment_samples']
    assert saved['entry_sha256'] == entry.comm.sha(ROOT/'example/python/c12b_dangerous_goals.py')
    assert saved['task_sha256'] == entry.comm.sha(entry.TASK)
    assert saved['original_task_sha256'] == entry.comm.sha(entry.original.TASK)
    product = entry.comm.verify(entry.comm.PRODUCT_BUILD)
    helper = read(entry.BUILD/'identity.json')
    assert saved['helper'] == helper
    assert helper['inputs']['product_sha256'] == product['product_sha256']
    assert helper['binary_sha256'] == entry.comm.sha(entry.BUILD/'c12b_dangerous_goals')
    for name, digest in helper['inputs']['sources'].items():
        assert entry.comm.sha(ROOT/'tools/c12b_dangerous_goals'/name) == digest
    for path, digest in helper['inputs']['archives'].items():
        assert entry.comm.sha(Path(path)) == digest

    profile_path = ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json'
    profile = read(profile_path)
    entry.comm.check_model(profile, entry.comm.MODEL)
    limits = profile['limits']
    physical_limits = {'dof':6, 'q_min':limits['position_min'],
            'q_max':limits['position_max'],'v_max':[.5*x for x in limits['velocity_max']],
            'a_max':limits['acceleration_max'],'jerk_max':limits['jerk_max']}
    physical = audit_command_limits(dict(result, initial_state=result['segments'][0]['initial_state'],
        control_period_s=.016, joint_limits=physical_limits))
    governed = result['configuration'].get('unsafe_goal_policy') == 'nearest_safe_point'
    parking_files = []
    assert result['segments'][0]['initial_state'] == {'q':task['start'],'v':[0]*6,'a':[0]*6}
    for index, (segment, target) in enumerate(zip(result['segments'], task['targets'])):
        assert segment['index'] == index and segment['name'] == target['name']
        assert segment['goal'] == target['position']
        if index < len(result['segments'])-1 or complete:
            assert segment['accepted']
        if index:
            assert segment['initial_state'] == result['segments'][index-1]['final_state']
            assert segment['start_cycle'] == result['segments'][index-1]['end_cycle']
        else:assert segment['start_cycle'] == 0
        if index < 17:
            assert segment['accepted'] and segment['acceptance_mode'] == 'reach' and segment['goal_error_rad'] <= .0001
            if governed:
                assert not segment['nearest_safe_stop']['enabled']
                assert segment['execution_goal_rad'] == segment['goal']
        else:
            endpoint = result['endpoint_geometry'][index]
            assert segment['acceptance_mode'] == 'safe_stop'
            assert endpoint['model_h_m'] < -1e-5 and endpoint['original_environment_h_m'] < -1e-5
            if governed:
                parking_files += audit_nearest_stop(case,segment,physical_limits)
            if not segment['accepted']:
                assert segment['settled_cycles'] < 20
                continue
            assert segment['end_cycle']-segment['start_cycle'] >= 30 and segment['settled_cycles'] >= 20
            for row in result['trace'][segment['end_cycle']-20:segment['end_cycle']]:
                assert row['target_index'] == index and row['physical_limits_verified']
                assert row['executed_maximum_velocity_rad_s'] <= .0002
                assert row['executed_maximum_acceleration_rad_s2'] <= .001
                assert row['position_drift_rad'] <= .0001
                assert row['executed_minimum_model_h_m'] >= -1e-5
                if governed: assert row['execution_goal_unchanged']

    safe_prefix_comparison = None
    comparison_files = []
    if governed:
        baseline_case = ROOT/'build-deps/c12b-dangerous-goals/full_27_depths50'
        baseline = read(baseline_case/'result.json')
        length = result['segments'][16]['end_cycle']
        assert length == baseline['segments'][16]['end_cycle']
        for current,previous in zip(result['segments'][:17],baseline['segments'][:17]):
            for key in ('initial_state','final_state','start_cycle','end_cycle'):
                assert current[key] == previous[key]
        for current,previous in zip(result['trace'][:length],baseline['trace'][:length]):
            for key in ('q','v','a','jerk'): assert current[key] == previous[key]
        safe_prefix_comparison = {'passed':True,'targets':17,'cycles':length,
            'q_v_a_jerk_pointwise_equal':True,'baseline':str(baseline_case.relative_to(ROOT)),
            'scope':'command identity only; does not compare preparation or cycle wall times'}
        comparison_files = [baseline_case/name for name in ('result.json','request.json','build_identity.json')]

    # Independent CSV replay checks every simulated millisecond against the
    # accepted jerk and the previous committed analytic state.
    samples = 0
    with (case/'actual_1ms.csv').open() as stream:
        rows = csv.DictReader(stream)
        previous = result['segments'][0]['initial_state']
        for trace in result['trace']:
            max_v = max_a = max_j = 0.0
            for ms in range(1,17):
                row = next(rows)
                samples += 1
                assert int(row['target_index']) == trace['target_index']
                assert abs(float(row['time_s'])-samples*.001) <= 1e-12
                t = ms*.001
                for axis in range(6):
                    q, v, a = (previous[k][axis] for k in ('q','v','a'))
                    jerk = trace['jerk'][axis]
                    expected = (q+v*t+a*t*t/2+jerk*t*t*t/6, v+a*t+jerk*t*t/2, a+jerk*t, jerk)
                    for key, value in zip(('q','v','a','j'),expected):
                        actual = float(row[f'{key}{axis+1}'])
                        assert math.isfinite(actual) and abs(actual-value) <= 2e-12
                    max_v, max_a, max_j = max(max_v,abs(expected[1])), max(max_a,abs(expected[2])), max(max_j,abs(jerk))
            assert abs(max_v-trace['executed_maximum_velocity_rad_s']) <= 2e-12
            assert abs(max_a-trace['executed_maximum_acceleration_rad_s2']) <= 2e-12
            assert abs(max_j-trace['executed_maximum_jerk_rad_s3']) <= 2e-12
            previous = trace
        assert next(rows, None) is None
    dense = result['dense_audit']
    assert dense['samples'] == samples == result['cycles']*16 and dense['before_commit']
    for key in ('minimum_model_h_m','minimum_original_environment_h_m','minimum_original_self_h_m'):
        assert dense[key] is None or dense[key] >= -1e-5
    deferred=result['configuration'].get('original_geometry_policy')=='deferred'
    deferred_files=[]
    if deferred:
        assert result['online_passed'] and result['original_geometry_queries_during_online']==0
        assert not dense['original_before_commit']
        original=result['original_geometry_audit']
        assert original['performed'] and original['complete'] and original['after_online'] and original['passed']
        assert original['command_samples']==dense['samples']
        for name,count in [('original_command_audit.csv',original['command_samples']),
                           ('original_parking_audit.csv',original['parking_samples'])]:
            path=case/name;deferred_files.append(path)
            with path.open() as stream:rows=list(csv.DictReader(stream))
            assert len(rows)==count
            for row in rows:
                for key in ('environment_h_m','self_h_m'):
                    if row[key]!='':assert math.isfinite(float(row[key])) and float(row[key])>=-1e-5
        assert original['parking_samples']==sum(s['nearest_safe_stop']['parking_samples'] for s in result['segments'][17:])

    stops = []
    for segment in result['segments'][17:]:
        index = segment['index']
        window = result['trace'][segment['end_cycle']-20:segment['end_cycle']]
        stops.append({'index_one_based':index+1,'name':segment['name'],
            'danger_kind':task['targets'][index]['danger_kind'],
            'requested_original_environment_distance_m':result['endpoint_geometry'][index]['original_environment_h_m']+.030,
            'accepted':segment['accepted'], 'accepted_as':'safe_stop' if segment['accepted'] else None,
            'cycles':segment['end_cycle']-segment['start_cycle'],
            'final_state':segment['final_state'],'goal_error_rad_diagnostic':segment['goal_error_rad'],
            'tcp_goal_error_m_diagnostic':segment['tcp_goal_error_m'],
            'dwell_cycles':min(20,segment['settled_cycles']),
            'maximum_window_velocity_rad_s':max(t['executed_maximum_velocity_rad_s'] for t in window),
            'maximum_window_acceleration_rad_s2':max(t['executed_maximum_acceleration_rad_s2'] for t in window),
            'maximum_window_jerk_rad_s3_diagnostic':max(t['executed_maximum_jerk_rad_s3'] for t in window),
            'maximum_window_drift_rad':max(t['position_drift_rad'] for t in window)})
        if governed:
            stops[-1]['execution_goal_rad'] = segment['execution_goal_rad']
            stops[-1]['execution_goal_error_rad_diagnostic'] = segment['execution_goal_error_rad']
            stops[-1]['nearest_safe_stop'] = segment['nearest_safe_stop']
    depths = [{'index_one_based':i+18, 'name':target['name'],
               'requested_distance_m':target['requested_original_environment_distance_m'],
               'measured_distance_m':endpoint['original_environment_h_m']+.030,
               'model_h_m':endpoint['model_h_m']} for i,(target,endpoint) in
              enumerate(zip(task['targets'][17:],result['endpoint_geometry'][17:]))]
    assert sum(s['measured_distance_m'] < 0 for s in depths) == 7
    files = [case/name for name in ('result.json','request.json','build_identity.json','actual_1ms.csv')]
    files += parking_files + comparison_files
    files += deferred_files
    files += [entry.TASK, entry.original.TASK, profile_path, ROOT/'tools/c12b_dangerous_goals/main.cpp',
        ROOT/'tools/c12b_dangerous_goals/safe_stop.h', ROOT/'tools/c12b_dangerous_goals/safe_stop_checks.cpp',
        ROOT/'tools/c12b_dangerous_goals/nearest_safe_stop.h',
        ROOT/'tools/c12b_dangerous_goals/nearest_safe_stop_checks.cpp',
        ROOT/'tools/c12b_dangerous_goals/CMakeLists.txt',
        ROOT/'example/python/c12b_dangerous_goals.py', ROOT/'tools/audit_c12b_dangerous_goals.py',
        ROOT/'tests/offline/test_c12b_dangerous_goals.py',
        ROOT/'tools/calibrate_c12b_dangerous_depths.py', entry.BUILD/'identity.json']
    verification = None
    if (case/'verification.json').exists():
        verification = read(case/'verification.json')
        assert verification['passed'] and Path(verification['case']) == case
        assert verification['case_result_sha256'] == entry.comm.sha(case/'result.json')
        for reference in verification['files']:
            assert entry.comm.sha(ROOT/reference['path']) == reference['sha256']
        files.append(case/'verification.json')
    return {'schema':'microimpc.c12b-dangerous-goals-validation.v1','date':'2026-11-23',
        'audit_passed':True, 'passed':complete,
        'scope':'offline 27-goal task attempt, stops on first failure; no hardware transport, feedback model or continuous collision certificate',
        'original_prefix_count':17,'appended_dangerous_count':10,'cycles':result['cycles'],
        'original_prefix_cycles':result['segments'][16]['end_cycle'],
        'configuration':result['configuration'],'all_original_targets_reached':True,
        'all_dangerous_targets_safely_stopped':complete,'target_distance_is_not_an_acceptance_gate':True,
        'completed_targets':sum(s['accepted'] for s in result['segments']),
        'dangerous_targets_attempted':len(stops),
        'dangerous_targets_accepted':sum(s['accepted'] for s in stops),
        'failure':result.get('failure',''), 'target_depths':depths,
        'requested_goals_preserved':True,'unsafe_execution_goals_governed':governed,
        'unsafe_goal_replacement':governed,'safe_prefix_comparison':safe_prefix_comparison,
        'continuous_analytic_state_propagation':True,
        'nearest_stop_preparation':({'updates':'once at each unsafe-target transition, frozen for the segment',
            'total_ms':sum(s['nearest_safe_stop']['preparation_ms'] for s in result['segments'][17:]),
            'maximum_ms':max(s['nearest_safe_stop']['preparation_ms'] for s in result['segments'][17:]),
            'scope':('online model-only target preparation; included in first-cycle full_online_ms, excluded from prepareStep' if deferred else
                     'offline synchronous target preparation; excluded from prepareStep and no realtime claim')} if governed else None),
        'dense_audit':dense,'continuous_time_physical_limits':physical,'dangerous_stops':stops,
        'online_passed':result.get('online_passed',result['passed']),
        'original_geometry_queries_during_online':result.get('original_geometry_queries_during_online'),
        'original_geometry_audit':result.get('original_geometry_audit'),
        'full_online_ms':timing_distribution([a['full_online_ms'] for a in result['cycle_attempts']]) if deferred else None,
        'online_timing_scope':result.get('online_timing_scope'),
        'evidence_io_ms':result.get('evidence_io_ms'),
        'prepare_step_timing_ms':{'mean':statistics.mean(t['elapsed_ms'] for t in result['trace']),
            'max':max(t['elapsed_ms'] for t in result['trace']),
            'scope':('excludes selection, dense 1ms model checks and commit; original audit is deferred; not a full online work result' if deferred else
                     'excludes dense 1ms dual-model checks and commit; not a realtime full-cycle result')},
        'model_scope':'C12B 335 spheres plus corrected virtual CNC B-spline; original geometry is a convex proxy, not manufacturer-certified hardware geometry',
        'product_sha256':product['product_sha256'],'verification':verification,
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    report=audit(args.case)
    if args.output:
        args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'audit_passed':True,'passed':report['passed'],
        'completed_targets':report['completed_targets'],'targets':27,'cycles':report['cycles'],
        'audited_1ms_samples':report['dense_audit']['samples'],
        'minimum_original_environment_h_m':report['dense_audit']['minimum_original_environment_h_m']},indent=2))


if __name__=='__main__':
    main()
