#!/usr/bin/env python3
"""Audit feedback tests without treating unsuccessful motion runs as passes."""
import argparse
import hashlib
import json
import math
import re
from pathlib import Path

from audit_command_limits import audit_command_limits
from audit_sampling_density import statistics, wire_audit
from optimized_realtime_build import REPO, sha, verify


MODES = ('disabled', 'observe', 'closed_loop')
MOTION = ('ideal', 'bias', 'lag', 'noise', 'full17')
TRANSPORT = ('drop', 'drop_some', 'freeze', 'clock_jump', 'duplicates', 'reorder', 'malformed', 'ack_drop')


def require(value, message):
    if not value:
        raise ValueError(message)


def read(path):
    return json.loads(Path(path).read_text())


def ref(path):
    path = Path(path).resolve()
    return {'path': str(path.relative_to(REPO)), 'sha256': sha(path)}


def digest(values):
    return hashlib.sha256(json.dumps(values, allow_nan=False, separators=(',', ':')).encode()).hexdigest()


def commands(result, offline):
    if offline:
        return [{key: row[key] for key in ('q', 'v', 'a', 'jerk')} for row in result['trace']]
    return [{key: row[key] for key in ('q', 'v', 'a')} for row in result.get('wire', [])]


def actual_metrics(result, points, offline):
    if not points:
        return {'samples': 0, 'sampled_q_v_limits_passed': None, 'scope': 'no simulated actual samples'}
    limits = result['joint_limits']
    dof = limits['dof']
    errors = [0.0] * dof
    squares = [0.0] * dof
    q_violation = v_violation = 0.0
    for point in points:
        if offline:
            t = point['time_s']
            index = min(len(result['trace']) - 1, int(max(0.0, t - .031 - 1e-12) / .016))
            if t <= .031 or index < 0:
                command = result['initial_state']['q']
            else:
                start = result['trace'][index - 1] if index else result['initial_state']
                dt = t - (.031 + index * .016)
                jerk = result['trace'][index]['jerk']
                command = [start['q'][j] + start['v'][j] * dt + start['a'][j] * dt**2 / 2 +
                           jerk[j] * dt**3 / 6 for j in range(dof)]
        else:
            command = point['command_q']
        for j, (q, v, c) in enumerate(zip(point['q'], point['v'], command)):
            require(all(math.isfinite(x) for x in (q, v, c)), 'nonfinite simulated actual state')
            error = abs(q - c)
            errors[j] = max(errors[j], error)
            squares[j] += error**2
            q_violation = max(q_violation, limits['q_min'][j] - q, q - limits['q_max'][j])
            v_violation = max(v_violation, abs(v) - limits['v_max'][j])
    return {'samples': len(points), 'maximum_command_tracking_error_rad': errors,
            'rms_command_tracking_error_rad': [math.sqrt(x / len(points)) for x in squares] if points else None,
            'maximum_position_bound_violation_rad': q_violation,
            'maximum_velocity_bound_violation_rad_s': v_violation,
            'sampled_q_v_limits_passed': q_violation <= 1e-7 and v_violation <= 1e-7,
            'scope': 'same-time actual versus sent command, including fixed prefix; not actual goal error or a/j certification'}


def audit_matrix(build, folder, offline):
    summary = read(folder / 'summary.json')
    binary = build / 'native' / ('run_feedback_sequence' if offline else 'run_optimized_realtime')
    require(summary['binary_sha256'] == sha(binary), 'matrix binary identity changed')
    require(summary['product_sha256'] == sha(build / 'product-install/lib/libmicroi_mpc.so'), 'matrix product changed')
    require(summary['native_build_inputs_sha256'] == sha(build / 'native/build_inputs.json'), 'native inputs changed')
    require(summary['model'] == read(REPO / 'config/servo_model_mock.json'), 'servo test model changed')
    for name, expected in summary['source_sha256'].items():
        archived = build / 'validation/source_snapshots' / (expected + '.py')
        require(sha(REPO / name) == expected or (archived.is_file() and sha(archived) == expected),
                'test source changed without an exact archived source: ' + name)
    expected = {(case, mode, 0) for case in MOTION for mode in MODES}
    if not offline:
        expected |= {(case, 'closed_loop', 0) for case in TRANSPORT}
    actual = [(row['case'], row['mode'], row['repeat']) for row in summary['runs']]
    require(len(actual) == len(set(actual)) and set(actual) == expected, 'missing/duplicate matrix cases')
    rows, by_case = [], {}
    for row in summary['runs']:
        path = Path(row['result'])
        require(sha(path) == row['result_sha256'], 'result changed: ' + str(path))
        result = read(path)
        request = read(path.with_name('request.json'))
        goals = read(REPO / 'example/python/optimized_targets.json')
        require(request['start'] == goals['start'] and request['horizon'] == 32 and request['segment_samples'] == 4 and
                request['safe_distance_m'] == .030 and request['terminal_environment_clearance_m'] == .030 and
                request['field_shift_m'] == .0001, 'declared experiment/hard geometry configuration differs')
        if row['case'] == 'full17':
            require([item['position'] for item in request['targets']] == [item['position'] for item in goals['targets']],
                    'full target chain changed')
        if row['mode'] != 'disabled':
            require(request['feedback_control'] == dict(summary['model'], mode=row['mode']), 'feedback configuration differs')
        else:
            require('feedback_control' not in request, 'disabled mode unexpectedly configured feedback')
        require(result.get('robot_transport_opened') is False, 'physical transport opened')
        require(row['all_reached'] == result.get('all_reached', False), 'arrival summary differs')
        require(row['failure'] == result.get('failure', ''), 'failure summary differs')
        trace = result.get('trace', [])
        if offline:
            expected_plant = {'time_constant_s': .010 if row['case'] == 'lag' else .008,
                              'bias_rad': [.003 if row['case'] == 'bias' else 0.0] + [0.0] * 5,
                              'measurement_delay_s': .002, 'noise_rad': .00001 if row['case'] == 'noise' else 0.0}
            require(request['plant'] == expected_plant and row['plant_settings'] == expected_plant,
                    'offline plant does not exercise the named case')
            physical = audit_command_limits(result) if trace else {'passed': True, 'cycles': 0}
            failed = result.get('failed_attempt')
            if failed:
                require(failed['command_unchanged'], 'offline rejection changed committed command')
            if trace:
                require(result['final_command_position'] == trace[-1]['q'], 'offline final command differs')
            geometry = result['actual_original_geometry_audit']
            points = result['actual_samples']
        else:
            require(sha(path.with_name('request.json')) == row['request_sha256'], 'request changed')
            require(sha(path.with_name('session.json')) == row['session_sha256'], 'session changed')
            session = read(path.with_name('session.json'))
            require(session['transport'] == 'mock' and session['controller_ip'] == '127.0.0.1', 'non-localhost transport')
            require(row['plant_threads_joined'] and row['mock_thread_joined'], 'mock thread not joined')
            require(row['received_sequences'] == list(range(len(row['received_sequences']))), 'sequence retry/gap')
            if result.get('wire'):
                physical = wire_audit(result, result['joint_limits'])['physical']
            else:
                physical = {'passed': True, 'cycles': 0, 'scope': 'rejected before wire'}
            if trace:
                end = result['wire'][16 * (trace[-1]['seq'] + 1) - 1]
                require(result['final_state']['q'] == end['q'], 'unconfirmed/rejected packet changed final position')
                # Existing StateEstimator stores analytic v/a via a synthetic
                # position history. Verify that exact round trip separately
                # from the independent continuous-cubic physical audit above.
                expected = {'q': end['q'], 'v': [], 'a': []}
                for q, v, a in zip(end['q'], end['v'], end['a']):
                    q1 = q - .016 * v
                    q0 = q1 - (v - .016 * a) * .016
                    velocity = (q - q1) / .016
                    expected['v'].append(velocity)
                    expected['a'].append((velocity - (q1 - q0) / .016) / .016)
                require(result['final_state'] == expected, 'final state does not match the committed wire endpoint')
                require(max(abs(a - b) for key in ('v', 'a') for a, b in zip(expected[key], end[key])) < 1e-10,
                        'committed derivative round trip exceeds cubic audit precision')
                require(all(point['last_fragment'] or point['seq'] in row['acknowledged_sequences'] for point in trace),
                        'unacknowledged ordinary segment was committed')
            plant = read(row['plant'])
            points = plant['actual_samples']
            require(sha(row['plant']) == row['plant_sha256'], 'plant trace changed')
            require(plant['time_constant_s'] == (.010 if row['case'] == 'lag' else .008) and
                    plant['input_delay_ms'] == (2 if row['case'] == 'lag' else 0) and
                    plant['noise_rad'] == (.00001 if row['case'] == 'noise' else 0.0) and
                    plant['disturbance_rad'] == (.0005 if row['case'] == 'noise' else 0.0) and
                    plant['bias_rad'] == ([.003 if row['case'] == 'bias' else 0.0] + [0.0] * 5),
                    'TCP plant does not exercise the named case')
            require(result['speed_scale'] == (1.0 if row['case'] == 'full17' else .1), 'motion limit scaling differs')
            geometry = row['actual_geometry']
            if plant['actual_samples']:
                require(geometry['samples'] == len(plant['actual_samples']), 'actual geometry coverage differs')
            rr, idle = result.get('query_realtime', {}), result.get('cpu_residency', {})
            if rr.get('enabled'):
                require(rr['restore_errors'] == 0 and rr['effective_before_restore'], 'query scheduling failed')
            if idle.get('enabled'):
                require(idle['threads_joined'] and not idle['expired'], 'CPU residency resource failure')
        require(physical['passed'], 'command physical limit audit failed')
        if geometry['samples']:
            require(geometry['samples'] == len(points), 'actual audit sample count differs')
        times = [t['work_ms'] for t in trace]
        if result.get('failed_attempt'):
            times.append(result['failed_attempt']['work_ms'])
        entry = {key: row[key] for key in ('case', 'mode', 'cycles', 'all_reached', 'failure', 'final_actual_error_rad')}
        entry.update(result=ref(path), request=ref(path.with_name('request.json')),
                     command_sha256=digest(commands(result, offline)),
                     command_limits=physical, actual_geometry=geometry,
                     actual_metrics=actual_metrics(result, points, offline),
                     attempted_work=statistics(times) if times else None)
        if not offline:
            entry.update(stationary_fault_probe=row['stationary_fault_probe'],
                         work_budget_s=row['work_budget_s'], stops=row['stops'],
                         queue_underflows=row['queue_underflows'], maximum_queue=row['maximum_queue'])
            require(row['work_budget_s'] == (.100 if row['stationary_fault_probe'] else .016), 'budget scope changed')
            expected_fault = {
                'drop': ('stale', 'expired'), 'freeze': ('stale', 'expired'),
                'clock_jump': ('clock',), 'malformed': ('decode', 'field', 'parse', 'truncated', 'protobuf', 'position_list'),
                'ack_drop': ('ACK timeout',)
            }
            if row['case'] in expected_fault:
                intended = (row['stops'] >= 1 and not row['all_reached'] and result.get('tcp_opened') and
                            any(word in row['failure'] for word in expected_fault[row['case']]))
                entry['intended_fault_detected'] = bool(intended)
                require(intended, 'intended fault was preempted or not detected: ' + row['case'])
            if row['case'] == 'ack_drop':
                require(9 in row['received_sequences'] and 9 not in row['acknowledged_sequences'], 'ACK fault not injected')
                require(all(point['seq'] < 9 for point in trace), 'ACK-lost segment was committed')
        rows.append(entry)
        by_case[row['case'], row['mode']] = result
    equivalence = []
    for case in MOTION:
        a, b = (commands(by_case[case, mode], offline) for mode in ('disabled', 'observe'))
        length = min(len(a), len(b))
        require(a[:length] == b[:length], 'observe changed commands for ' + case)
        equivalence.append({'case': case, 'matching_prefix_states': length,
                            'complete_trace_equal': a == b,
                            'both_reached': all(by_case[case, m]['all_reached'] for m in ('disabled', 'observe'))})
    return {'summary': ref(folder / 'summary.json'), 'runs': rows, 'observe_equivalence': equivalence,
            'all_motion_runs_reached': all(r['all_reached'] for r in rows if r['case'] in MOTION),
            'all_actual_original_geometry_audits_passed': all(
                r['actual_geometry']['passed'] for r in rows if r['actual_geometry']['samples'])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', type=Path, default=REPO / 'build-deps/feedback-loop')
    parser.add_argument('--output', type=Path,
                        default=REPO / 'assets/environment_fields/c12a_frame_30mm/feedback_closed_loop_validation.json')
    args = parser.parse_args()
    build = args.build_dir.resolve()
    identity = verify(build)
    offline = audit_matrix(build, build / 'validation/offline', True)
    loopback = audit_matrix(build, build / 'validation/loopback', False)
    guards_path = build / 'validation/guards/summary.json'
    guards = read(guards_path)
    require(guards['binary_sha256'] == sha(build / 'native/run_optimized_realtime'), 'guard build differs')
    expected_guards = {'hardware_closed_loop', 'feedback_disabled', 'clock_not_verified', 'recording_closed_loop',
                       'negative_receiver_cpu', 'bad_time_constant', 'zero_position_noise', 'missing_model_identity',
                       'unsupported_input_delay', 'unbounded_backtracking', 'unbounded_scp', 'invalid_qp_cap',
                       'hard_terminal_rest'}
    require(len(guards['cases']) == 13 and {row['case'] for row in guards['cases']} == expected_guards and
            all(row['passed'] for row in guards['cases']), 'guard matrix incomplete')
    require(guards['source_sha256'] == sha(REPO / 'tools/test_feedback_guards.py'), 'guard test source changed')
    for row in guards['cases']:
        require(sha(row['result']) == row['result_sha256'], 'guard result changed')
        result = read(row['result'])
        require(result['failure'] == row['failure'] and not result['tcp_connection_attempted'] and
                not result['robot_transport_opened'], 'guard did not reject before transport')
    checks = read(build / 'validation/checks.json')
    for item in checks['artifacts'].values():
        require(sha(item['path']) == item['sha256'], 'regression log changed')
    for key, expected in [('cpp', 337), ('sanitized', 10)]:
        text = Path(checks['artifacts'][key]['path']).read_text()
        counts = re.findall(r'\[\s*PASSED\s*\]\s+(\d+) tests', text)
        require(counts == [str(expected)], key + ' regression missing')
    require('146 passed, 1 skipped' in Path(checks['artifacts']['python']['path']).read_text(), 'Python regression missing')
    output = {'schema': 'microimpc.feedback-validation.v1',
              'scope': 'synthetic feedback and original VIRTUAL geometry; no physical robot, no WCET/stability certificate',
              'build': ref(build / 'build_identity.json'), 'product_sha256': identity['product_sha256'],
              'model': ref(REPO / 'config/servo_model_mock.json'),
              'audit_source': ref(REPO / 'tools/audit_feedback_validation.py'),
              'target_source': ref(REPO / 'example/python/optimized_targets.json'),
              'configuration': {'horizon': 32, 'control_period_s': .016, 'geometry_samples_per_segment_per_role': 4,
                                'closed_loop_trajectory_roles': 2, 'environment_clearance_m': .030,
                                'terminal_environment_clearance_m': .030, 'self_clearance_m': .001,
                                'field_shift_m': .0001, 'extra_actual_geometry_margin_m': 0.0,
                                'offline_speed_scale': 1.0, 'loopback_short_speed_scale': .1,
                                'loopback_full17_speed_scale': 1.0},
              'guards': ref(guards_path), 'checks': ref(build / 'validation/checks.json'),
              'offline': offline, 'loopback': loopback,
              'all_motion_runs_reached': offline['all_motion_runs_reached'] and loopback['all_motion_runs_reached']}
    args.output.write_text(json.dumps(output, ensure_ascii=False, allow_nan=False, indent=2) + '\n')
    print('Audited', len(offline['runs']), 'offline and', len(loopback['runs']), 'localhost tests; all motion reached:',
          output['all_motion_runs_reached'])


if __name__ == '__main__':
    main()
