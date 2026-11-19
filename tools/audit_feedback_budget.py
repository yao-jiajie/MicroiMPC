#!/usr/bin/env python3
"""Audit repeated full-target queue-backed feedback tests, retaining failures."""
import argparse
import json
import math
from pathlib import Path

from audit_feedback_validation import actual_metrics, read, ref, require
from audit_sampling_density import statistics, wire_audit
from optimized_realtime_build import REPO, sha, verify


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', type=Path, required=True)
    parser.add_argument('--summaries', type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--model', type=Path, help='verify the published selected model/configuration')
    args = parser.parse_args()
    build = args.build_dir.resolve()
    identity = verify(build)
    targets = read(REPO/'example/python/optimized_targets.json')
    rows, times, seen, model, common_request, common_session = [], [], set(), None, None, None
    for summary_path in args.summaries:
        summary = read(summary_path)
        require(summary['binary_sha256'] == identity['native_sha256'] and
                summary['product_sha256'] == identity['product_sha256'], 'test/build mismatch')
        if model is None: model = summary['model']
        require(summary['model'] == model, 'different feedback models cannot be pooled')
        for row in summary['runs']:
            path = Path(row['result']).resolve()
            require(path not in seen, 'duplicate result alias')
            seen.add(path)
            require(row['case'] == 'full17' and row['mode'] == 'closed_loop', 'not a full17 closed loop')
            for name, source in [('result', path), ('request', path.with_name('request.json')),
                                 ('session', path.with_name('session.json')), ('plant', Path(row['plant']))]:
                require(sha(source) == row[name+'_sha256'], name+' changed')
            result, request, session = read(path), read(path.with_name('request.json')), read(path.with_name('session.json'))
            problem = {k:v for k,v in request.items() if k != 'output_json'}
            if common_request is None: common_request = problem
            require(problem == common_request, 'different effective problems cannot be pooled')
            scheduling = {k:v for k,v in session.items() if k not in ('tcp_port', 'udp_port', 'output_json')}
            if common_session is None: common_session = scheduling
            require(scheduling == common_session, 'different session budgets/scheduling cannot be pooled')
            require(request['start'] == targets['start'] and
                    [x['position'] for x in request['targets']] == [x['position'] for x in targets['targets']], 'targets changed')
            require(request['horizon'] == 32 and request['segment_samples'] == 4 and
                    request['safe_distance_m'] == .030 and request['terminal_environment_clearance_m'] == .030 and
                    request['field_shift_m'] == .0001 and model['execution_segment_samples'] == 16,
                    'physical horizon/clearance/sampling changed')
            require(session['transport'] == 'mock' and session['controller_ip'] == '127.0.0.1' and
                    session['trajectory_clock_verified'] and not result['robot_transport_opened'] and
                    result['speed_scale'] == 1., 'transport/clock/speed scope changed')
            require(result['non_ack_work_budget_s'] == .016 and result['startup_hold_segments'] == 2,
                    'nominal budget/startup cushion changed')
            cap = session['queued_work_cap_s']*1000
            require(result['queued_work_budget']['enabled'] and result['queued_work_budget']['cap_s']*1000 == cap,
                    'queue-backed cap not applied')
            trace = result['trace']
            attempts = [point['work_ms'] for point in trace]
            if result.get('failed_attempt'): attempts.append(result['failed_attempt']['work_ms'])
            require(attempts and all(math.isfinite(x) and x >= 0 for x in attempts), 'invalid attempt timings')
            times.extend(attempts)
            for point in trace:
                require(point['nominal_work_budget_ms'] == 16 and point['effective_work_budget_ms'] <= cap and
                        point['queue_headroom_before_send_ms'] > 3, 'admission budget/credit differs')
                require(point['last_fragment'] or point['seq'] in row['acknowledged_sequences'], 'unacknowledged commit')
            plant = read(row['plant'])
            require(plant['actual_samples'] and
                    plant['actual_samples'][-1]['time_s'] >= result['wire'][-1]['time_s'] - 1e-12,
                    'actual audit ends before the transmitted command tail')
            through_tail = sum(point['time_s'] <= result['wire'][-1]['time_s'] + 1e-12
                               for point in plant['actual_samples'])
            physical = wire_audit(result, result['joint_limits'])
            actual = actual_metrics(result, plant['actual_samples'], False)
            require(physical['physical']['passed'] and actual['sampled_q_v_limits_passed'], 'physical audit failed')
            require(row['actual_geometry']['samples'] == len(plant['actual_samples']) and
                    row['actual_geometry']['passed'] and result['original_geometry_audit']['passed'], 'geometry audit failed')
            healthy = (row['queue_continuity']['gap_count'] == 0 and row['queue_underflows'] == 0 and
                       plant['schedule_mismatch_ms'] <= .001 and row['mock_thread_joined'] and row['plant_threads_joined'])
            complete = (row['all_reached'] and result['all_reached'] and not row['failure'] and
                        not result.get('failed_attempt') and row['stops'] == 0 and
                        result['reached_target_indices'] == list(range(17)))
            rows.append({'result':ref(path), 'summary':ref(summary_path), 'complete':bool(complete),
                         'queue_continuous':bool(healthy), 'queue_continuity':row['queue_continuity'],
                         'work':statistics(attempts), 'actual_geometry':row['actual_geometry'],
                         'actual_samples_through_transmitted_tail':through_tail,
                         'command_limits':physical, 'actual_limits':actual,
                         'minimum_pre_send_guarded_headroom_ms':min(p['queue_headroom_before_send_ms'] for p in trace),
                         'failure':row['failure']})
    pooled = statistics(times)
    if args.model:
        require(model == read(args.model), 'published model differs from the tested model')
    miss_rate = pooled['over_16ms']/pooled['cycles']
    accepted = len(rows) >= 2 and all(r['complete'] and r['queue_continuous'] for r in rows) and miss_rate <= .01
    report = {'schema':'microimpc.feedback-budget-audit.v1', 'build':ref(build/'build_identity.json'),
              'auditor':ref(Path(__file__)),
              'model_file':ref(args.model) if args.model else None,
              'scope':'localhost synthetic servo and static virtual geometry; finite observations, no WCET/hardware claim',
              'nominal_period_ms':16, 'model':model, 'runs':rows, 'pooled_work':pooled,
              'over_16ms_fraction':miss_rate, 'engineering_rare_overrun_threshold':.01,
              'schedule_comparison_numerical_allowance_ms':.001, 'accepted':accepted}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)+'\n')
    print(json.dumps({'accepted':accepted, 'runs':len(rows), **pooled, 'over_16ms_fraction':miss_rate}))
    return 0 if accepted else 1


if __name__ == '__main__':
    raise SystemExit(main())
