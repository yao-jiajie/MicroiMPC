#!/usr/bin/env python3
"""Audit all transfer trials and summarize the explicit command-only profile."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from audit_command_limits import audit_command_limits
from audit_sampling_density import statistics
from benchmark_openloop_transfer import VARIANTS
from optimized_realtime_build import REPO, sha, verify
from run_optimized_sequence import verify_segments


def read(path):
    return json.loads(Path(path).read_text())


def normalized_request(request):
    result = dict(request)
    result.pop('output_json', None)
    result.setdefault('segment_samples', 4)
    return result


def check_request(base, request, variant):
    if normalized_request(request) != normalized_request(dict(base, **VARIANTS[variant])):
        raise ValueError('request differs from the declared base/variant')


def audited_result(result, request, variant):
    trace = result['trace']
    if result['robot_transport_opened'] or result['horizon'] != 32 or result['control_period_s'] != .016:
        raise ValueError('unexpected transport, horizon or period')
    if result['control_cycle_budget_s'] != 0:
        raise ValueError('unexpected cycle deadline configuration')
    if result['clearance_profile']['initial_environment_m'] != .03 or \
            result['clearance_profile']['terminal_environment_m'] != .03 or \
            result['clearance_profile']['self_m'] != .001:
        raise ValueError('clearance changed')
    if result['prediction_sampling']['future_geometry_poses'] != 128:
        raise ValueError('geometry sampling changed')
    provider = result['provider']
    if provider['query_workers'] != 7 or provider['field_shift_m'] != .0001 or \
            provider['validation_clearance_kind'] != 'complete_minimum' or \
            provider['self_backend'] != 'shua':
        raise ValueError('geometry model or complete candidate gate changed')
    effective = result['prediction_configuration']
    for output, option, default in (
            ('riccati_metric', 'hpipm_riccati_metric', False),
            ('seed_repair_iterations', 'hpipm_seed_repair_iterations', 0),
            ('primal_check_after', 'hpipm_primal_check_after', 0),
            ('primal_check_interval', 'hpipm_primal_check_interval', 0),
            ('max_solver_iterations', 'max_solver_iterations', 8)):
        if effective[output] != request.get(option, default):
            raise ValueError('requested and effective solver settings differ')
    physical = audit_command_limits(result)
    geometry, null_counts = {}, {}
    for label, key in (('all', 'min_original_1ms_h_m'),
                       ('environment', 'min_original_environment_1ms_h_m'),
                       ('self', 'min_original_self_1ms_h_m')):
        raw_values = [point[key] for point in trace]
        null_counts[label] = sum(x is None for x in raw_values)
        values = [x for x in raw_values if x is not None]
        # MORA's original audit emits no environment row outside its 60 mm
        # distance activation range (self: 20 mm). Null is not a measured zero.
        if not values or (label == 'all' and null_counts[label]) or \
                any(not math.isfinite(x) for x in values):
            raise ValueError('missing original-geometry samples')
        geometry[label] = min(values)
        if geometry[label] < -1e-5:
            raise ValueError('original-geometry audit failed')
    if result['all_reached']:
        if len(result['segments']) != 17:
            raise ValueError('incomplete target chain')
        verify_segments(result)
        if [leg['goal'] for leg in result['segments']] != [t['position'] for t in request['targets']]:
            raise ValueError('target goals changed')
    attempts = [p['elapsed_ms'] for p in trace]
    if result.get('failed_cycle'):
        attempts.append(result['failed_cycle']['elapsed_ms'])
    counters = {key: sum(p.get(key, 0) for p in trace) for key in (
        'qp_ipm_iterations', 'qp_ipm_calls', 'qp_calls', 'geometry_iterations',
        'qp_seed_repair_attempts', 'qp_seed_repair_successes', 'qp_seed_repair_rollbacks',
        'qp_seed_repair_projections', 'qp_primal_checks', 'qp_primal_early_stops',
        'qp_primal_continuations', 'qp_primal_descent_rejections')}
    phase_means = {key: sum(p.get(key, 0) for p in trace)/len(trace) for key in (
        'geometry_batch_ms', 'qp_assembly_ms', 'qp_ipm_ms', 'qp_primal_polish_ms',
        'qp_primal_check_ms', 'qp_seed_repair_ms')}
    return {'variant': variant, 'completed': result['all_reached'],
            'failure': result['failure'], 'timing': statistics(attempts),
            'committed_cycles': len(trace), 'physical_limits': physical,
            'original_geometry_minimum_h_m': geometry,
            'original_geometry_null_cycle_counts': null_counts,
            'committed_counters': counters, 'phase_means_ms': phase_means,
            'effective_solver': effective}, attempts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', type=Path, required=True)
    parser.add_argument('--benchmarks', type=Path, nargs='+', required=True)
    parser.add_argument('--paired', type=Path, required=True)
    parser.add_argument('--official-report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    build = args.build_dir.resolve()
    identity = verify(build)
    seen, runs, times, selected, paired = set(), [], {}, [], {}
    base = read(build/'base_request.json')
    goals = read(REPO/'example/python/optimized_targets.json')
    if 'feedback_control' in base or base['start'] != goals['start'] or \
            [t['position'] for t in base['targets']] != [t['position'] for t in goals['targets']] or \
            base['horizon'] != 32 or base['safe_distance_m'] != .03 or \
            base['terminal_environment_clearance_m'] != .03 or base['field_shift_m'] != .0001:
        raise ValueError('base is not the declared command-only 17-target experiment')
    for summary_path in args.benchmarks:
        summary = read(summary_path)
        if summary['build'] != identity or summary['binary_sha256'] != sha(build/'native/run_target_sequence'):
            raise ValueError('cannot pool builds')
        if normalized_request(summary['base_request']) != normalized_request(base):
            raise ValueError('cannot pool base configurations')
        source_snapshot = summary.get('source_snapshot',
            str(build/'validation/source_snapshots'/(summary['source_sha256']+'.py')))
        if sha(source_snapshot) != summary['source_sha256']:
            raise ValueError('benchmark source archive changed')
        for row in summary['runs']:
            result_path = Path(row['result']).resolve()
            if result_path in seen:
                raise ValueError('duplicate run')
            seen.add(result_path)
            if sha(result_path) != row['result_sha256'] or sha(row['request']) != row['request_sha256']:
                raise ValueError('raw run changed')
            request = read(row['request'])
            check_request(base, request, row['variant'])
            record, elapsed = audited_result(read(result_path), request, row['variant'])
            if record['completed'] != row['all_reached']:
                raise ValueError('summary completion mismatch')
            record.update(result=str(result_path), result_sha256=sha(result_path),
                          request=row['request'], request_sha256=sha(row['request']),
                          summary=str(summary_path), repeat=row['repeat'])
            runs.append(record)
            times.setdefault(row['variant'], []).extend(elapsed)
            if row['variant'] == 'seed4':
                if not record['completed']:
                    raise ValueError('selected configuration did not complete')
                selected.extend(elapsed)
            if summary_path.resolve() == args.paired.resolve():
                paired.setdefault(row['variant'], []).extend(elapsed)
    official = read(args.official_report)
    if Path(official['request']['output_json']).resolve() in seen:
        raise ValueError('official entry duplicates a benchmark run')
    check_request(base, official['request'], 'seed4')
    if official['native_executable_sha256'] != sha(build/'native/run_target_sequence') or \
            official['product_library_sha256'] != identity['product_sha256']:
        raise ValueError('official entry used a different build')
    official_record, elapsed = audited_result(official['result'], official['request'], 'seed4')
    if not official_record['completed']:
        raise ValueError('official entry failed')
    official_record.update(report=str(args.official_report), report_sha256=sha(args.official_report))
    selected.extend(elapsed)
    paired_stats = {name: statistics(value) for name, value in paired.items()}
    if not {'baseline', 'seed4'} <= paired_stats.keys():
        raise ValueError('missing paired baseline or selected configuration')
    report = {
        'schema': 'microimpc.openloop-transfer-validation.v1',
        'scope': 'static virtual C12A, command-only computeStep; MIR regenerated every cycle; no transport',
        'original_audit_scope': '1 ms command samples, MORA activation distances environment 60 mm / self 20 mm; null means no returned contact in range, not zero distance',
        'profile': 'openloop_recovery', 'selected_overlay': VARIANTS['seed4'],
        'build_identity': identity, 'base_request': str(build/'base_request.json'),
        'base_request_sha256': sha(build/'base_request.json'),
        'reference_contract_source': 'tools/environment_bspline/target_sequence_config.h',
        'reference_contract_source_sha256': sha(REPO/'tools/environment_bspline/target_sequence_config.h'),
        'benchmarks': [{'file': str(p), 'sha256': sha(p)} for p in args.benchmarks],
        'runs': runs, 'official_entry': official_record,
        'all_trial_attempts_by_variant': {name: statistics(value) for name, value in times.items()},
        'paired': paired_stats,
        'paired_mean_reduction_percent': 100*(1-paired_stats['seed4']['mean_ms']/paired_stats['baseline']['mean_ms']),
        'all_selected_known_runs': [r for r in runs if r['variant'] == 'seed4'] + [official_record],
        'all_selected_known_timing': statistics(selected),
        'limitations': ['finite offline observations; no WCET or cabinet-path bound',
                        'selected profile still has observed cycles above 16 ms',
                        '1 ms original geometry sampling is not a continuous collision certificate',
                        'early feasible checkpoints do not certify QP optimality or nonlinear convergence'],
        'verification_logs': {name: sha(build/name) for name in (
            'cpp-tests1.log', 'cpp-detail1.log', 'python-tests1.log', 'focused3.log',
            'sequence-tests.log', 'summary-tests.log')},
        'summary_source_sha256': sha(Path(__file__)),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)+'\n')
    print(json.dumps({k: report[k] for k in ('paired', 'paired_mean_reduction_percent',
                                          'all_selected_known_timing')}, indent=2))


if __name__ == '__main__':
    main()
