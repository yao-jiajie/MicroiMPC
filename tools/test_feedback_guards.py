#!/usr/bin/env python3
"""Exercise feedback preflight rejection without opening any transport."""
import argparse
import copy
import json
import os
from pathlib import Path
import subprocess

from optimized_realtime_build import REPO, sha, verify


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', type=Path, default=REPO / 'build-deps/feedback-loop')
    parser.add_argument('--base-case',type=Path,help='read request/session from this existing case')
    parser.add_argument('--output-dir',type=Path,help='separate guard report directory')
    args = parser.parse_args()
    build = args.build_dir.resolve()
    verify(build)
    base = args.base_case or build / 'validation/loopback/ideal_closed_loop_0'
    request = json.loads((base / 'request.json').read_text())
    session = json.loads((base / 'session.json').read_text())
    session['controller_ip'] = '127.0.0.1'
    # Isolate each guard even when the accepted base case enabled queue credit.
    session['queued_work_cap_s'] = 0.0
    folder = args.output_dir or build / 'validation/guards'
    folder.mkdir(parents=True,exist_ok=True)
    cases = [
        ('hardware_closed_loop', {}, {'transport': 'agilebot'}, 'mock-only'),
        ('feedback_disabled', {}, {'use_feedback': False}, 'requires mock UDP'),
        ('clock_not_verified', {}, {'trajectory_clock_verified': False}, 'verified trajectory clock'),
        ('recording_closed_loop', {}, {'transport': 'recording'}, 'requires mock UDP'),
        ('negative_receiver_cpu', {}, {'feedback_receiver_cpu': -2}, 'invalid feedback receiver CPU'),
        ('negative_receiver_priority', {}, {'feedback_receiver_realtime_priority': -1}, 'priority must be 0 or 1'),
        ('large_receiver_priority', {}, {'feedback_receiver_realtime_priority': 2}, 'priority must be 0 or 1'),
        ('noninteger_receiver_priority', {}, {'feedback_receiver_realtime_priority': .5}, 'priority must be an integer'),
        ('observe_receiver_rr1', {'mode':'observe'}, {'feedback_receiver_realtime_priority':1}, 'receiver RR1 requires'),
        ('bad_time_constant', {'time_constant_s': .0005}, {}, 'valid observer settings'),
        ('zero_position_noise', {'position_noise_rad': 0.0}, {}, 'valid observer settings'),
        ('missing_model_identity', {'model_id': ''}, {}, 'identified model'),
        ('unsupported_input_delay', {'input_delay_s': .002}, {}, 'pure input delay states'),
        ('unbounded_backtracking', {'maximum_backtracking_steps': 9}, {}, 'bounded feedback SCP'),
        ('unbounded_scp', {'maximum_scp_iterations': 13}, {}, 'bounded feedback SCP'),
        ('invalid_qp_cap', {'maximum_qp_iterations': 0}, {}, 'valid observer settings'),
        ('invalid_slack_initialization', {'qp_slack_initialization':4}, {}, 'slack initialization must be'),
        ('noninteger_slack_initialization', {'qp_slack_initialization':.5}, {}, 'slack initialization must be an integer'),
        ('invalid_execution_samples', {'execution_segment_samples':17}, {}, 'execution samples must retain'),
        ('noninteger_execution_samples', {'execution_segment_samples':.5}, {}, 'execution samples must be an integer'),
        ('hard_terminal_rest', {'request_terminal_rest': True}, {}, 'hard terminal-rest'),
        ('rr7_without_shared_mode', {}, {'feedback_receiver_realtime_priority':7,
                                         'feedback_receiver_shared_cpu':False}, 'explicit shared feedback CPU'),
        ('shared_rr1_rejected', {}, {'feedback_receiver_realtime_priority':1,
                                     'feedback_receiver_shared_cpu':True}, 'shared feedback CPU requires'),
        ('shared_unreserved_profile', {}, {'feedback_receiver_realtime_priority':7,
                                           'feedback_receiver_shared_cpu':True}, 'shared feedback CPU requires'),
        ('queued_cap_too_large', {}, {'queued_work_cap_s':.033}, 'queued work cap must'),
        ('queued_cap_negative', {}, {'queued_work_cap_s':-.001}, 'queued work cap must'),
        ('queued_cap_too_small', {}, {'queued_work_cap_s':.015}, 'queued work cap must'),
        ('queued_observe', {'mode':'observe'}, {'queued_work_cap_s':.024}, 'queued work cap requires'),
        ('queued_fault_probe', {}, {'queued_work_cap_s':.024, 'feedback_fault_probe':True}, 'queued work cap requires'),
    ]
    env = dict(os.environ)
    env['LD_LIBRARY_PATH'] = str(build / 'product-install/lib') + ':' + str(REPO / 'build-deps/hpipm-modern/install/lib') + ':' + env.get('LD_LIBRARY_PATH', '')
    rows = []
    binary = build / 'native/run_optimized_realtime'
    for name, updates, session_updates, expected in cases:
        current, connection = copy.deepcopy(request), dict(session, **session_updates)
        if updates.get('request_terminal_rest'):
            current['terminal_rest'] = True
        else:
            current['feedback_control'].update(updates)
        if name=='observe_receiver_rr1':
            # Isolate the receiver guard from the stricter RR6 query profile.
            current.update(runtime_profile='baseline',query_realtime_priority=0,cpu_residency=False)
        if name=='shared_unreserved_profile':
            # Valid CPU map/profile, but fewer than eight lanes cannot opt in.
            current['query_workers']=7
            current['query_affinity_cpus']=[1,2,3,4,5,6,7]
        target = folder / name
        target.mkdir(exist_ok=True)
        request_file, session_file, result_file = (target / f'{key}.json' for key in ('request', 'session', 'result'))
        connection['output_json'] = str(result_file)
        request_file.write_text(json.dumps(current))
        session_file.write_text(json.dumps(connection))
        with (target / 'native.log').open('w') as output:
            run = subprocess.run([str(binary), str(request_file), str(session_file), '--validate-only'],
                                 cwd=REPO, env=env, stdout=output, stderr=subprocess.STDOUT, timeout=60)
        result = json.loads(result_file.read_text())
        if run.returncode != 1 or expected not in result['failure'] or result['tcp_connection_attempted'] or result['robot_transport_opened']:
            raise AssertionError(name + ': ' + result['failure'])
        rows.append({'case': name, 'failure': result['failure'], 'result': str(result_file),
                     'result_sha256': sha(result_file), 'passed': True})
        print(name, 'passed', flush=True)
    report = {'schema': 'microimpc.feedback-guards.v1', 'binary_sha256': sha(binary),
              'source_sha256': sha(Path(__file__)), 'scope': 'validate-only; no TCP or physical controller', 'cases': rows}
    (folder / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
