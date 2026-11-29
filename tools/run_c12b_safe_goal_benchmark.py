#!/usr/bin/env python3
"""Sample and run the offline C12B safe-endpoint, obstructed-direct benchmark."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess

import numpy as np

import c12b_qp12_hardware as qp12
from c12b_safe_goal_benchmark.prepare_prediction_recovery import build_recovery_overlay


ROOT = qp12.ROOT
BUILD = ROOT / 'build-deps/c12b-safe-goal-benchmark'
SOURCE = ROOT / 'tools/c12b_safe_goal_benchmark'
GEOMETRY_SOURCE = ROOT / 'tools/environment_bspline'
REFERENCE = qp12.VERIFIED / 'qp12_full27_queue/request.json'
DEFAULT_ENVIRONMENT_ROWS_PER_LINK = 4
DEFAULT_STOP_DRIFT_RAD = 0.0002
DEFAULT_STOP_DWELL_CYCLES = 100
DEFAULT_STOP_ACCELERATION_RAD_S2 = 0.0025
DEFAULT_DAMPING_WEIGHT = 0.0001
DEFAULT_QP_CAP = 12
DEFAULT_QP_PRIMAL_POLISH_ITERATIONS = 16
DEFAULT_CORRECTION_PROJECTION_ITERATIONS = 32
DEFAULT_NONLINEAR_RESTORATION_STEPS = 2
DEFAULT_RECOVERY_POLICY = 'speed-gap'
DEFAULT_TRUST_REGION_RAD = 0.075
MAX_QUERY_LANES = 8
DEFAULT_GEOMETRY_BACKOFF_M = 50e-6
DEFAULT_NEAR_STATIONARY_COST_TOLERANCE = 2e-3
DEFAULT_CANDIDATE_ROW_HOLD_CYCLES = 0
DEFAULT_QUERY_THREAD_TIMING = False
DEFAULT_MANIFEST = ROOT / 'build-deps/environment-bspline/c12b_proxy_30mm_x/manifest.json'
DEFAULT_TILED_CONTROLS = (ROOT / 'build-deps/environment-bspline/fields/'
                          'expanded_ec5d2d27e1f055b967da/tiled8/tiled_controls.json')
DEFAULT_TILE_METADATA = (ROOT / 'build-deps/environment-bspline/fields/'
                         'expanded_ec5d2d27e1f055b967da/selection_tiles_8/bounds.json')
DEFAULT_ENDPOINT_CYCLES = 48
DEFAULT_FIRST_KNOT_CYCLES = 80
DEFAULT_HOLD_CONFIRMATION_CYCLES = 16
DEFAULT_HOLD_PROGRESS_RAD = 0.02
read, write, sha = qp12.read, qp12.write, qp12.sha


def resolve_deadline_optimization(recovery_policy, requested):
    if requested is None:
        return recovery_policy == 'speed-gap'
    if requested and recovery_policy != 'speed-gap':
        raise ValueError('--deadline-optimization requires the speed-gap recovery policy')
    return requested


def build(recovery_policy=DEFAULT_RECOVERY_POLICY, *, deadline_optimization=None):
    deadline_optimization = resolve_deadline_optimization(recovery_policy, deadline_optimization)
    _, request, identity = qp12.approved()
    if request != read(REFERENCE):
        raise ValueError('benchmark request differs from the verified QP12 run')
    product = qp12.legacy.entry.comm.PRODUCT_BUILD
    overlay = qp12.OVERLAY
    support = qp12.legacy.BUILD / 'support'
    for name in ('stream_observer.h', 'acked_queue_guard.h'):
        path = support / name
        expected = identity['hardware_build']['generated_sources'][str(path.relative_to(ROOT))]
        if sha(path) != expected:
            raise ValueError(f'queue observer dependency changed: {path}')
    recovery_sources = []
    native = BUILD / 'native'
    if recovery_policy == 'speed-gap':
        profile = 'speed-gap-deadline' if deadline_optimization else 'speed-gap'
        overlay, recovery_sources = build_recovery_overlay(
            ROOT, BUILD / f'{profile}-overlay', product, qp12.VERIFIED, identity,
            deadline_optimization=deadline_optimization)
        native = BUILD / f'native-{profile}'
    binary = native / 'c12b_safe_goal_benchmark'
    distance_project = ROOT.parent / 'distance-query-method-comparison'
    reference_headers = distance_project / 'methods/method_05_bspline/native'
    with (BUILD / 'build.log').open('w') as log:
        for command in [
            ['cmake', '-S', str(SOURCE), '-B', str(native), '-DCMAKE_BUILD_TYPE=Release',
             f'-Dmicroi_mpc_DIR={product}/product-install/lib/cmake/microi_mpc',
             f'-DMICROI_MPC_VERIFIED_NATIVE={product}/native',
             f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install',
             f'-DVERIFIED_OVERLAY={overlay}', f'-DSEALED_SUPPORT={support}',
             f'-DMICROI_MPC_C12B_DEADLINE_OPTIMIZATION={"ON" if deadline_optimization else "OFF"}',
             f'-DBSPLINE_REFERENCE_HEADERS={reference_headers}', f'-DSHUA_ROOT={distance_project}/thirdparty/shua'],
            ['cmake', '--build', str(native), '-j2'],
        ]:
            subprocess.run(['bash', str(ROOT / 'build-deps/run_microimpc.sh'), *command], cwd=ROOT,
                           stdout=log, stderr=subprocess.STDOUT, check=True)
    env = qp12.legacy.environment(overlay)
    linked = subprocess.check_output(['ldd', str(binary)], env=env, text=True)
    if str(overlay / 'libmicroi_mpc.so') not in linked:
        raise ValueError(f'benchmark does not load the selected QP12 runtime: {overlay}')
    files = [binary, *sorted(SOURCE.iterdir()), Path(__file__).resolve(), REFERENCE,
             qp12.VERIFIED / 'identity.json', overlay / 'libmicroi_mpc.so', native / 'bspline_fused_kernel.cpp',
             product / 'native/build_inputs.json', *sorted((native / 'row_geometry').iterdir()),
             GEOMETRY_SOURCE / 'prepare_bspline_fused.py', GEOMETRY_SOURCE / 'selection_buffer.h',
             *sorted(GEOMETRY_SOURCE.glob('experimental_bspline_provider.*')),
             *sorted(GEOMETRY_SOURCE.glob('fused_bspline_*')), *recovery_sources]
    return binary, env, {str(path.relative_to(ROOT)): sha(path) for path in files if path.is_file()}


def stats(samples):
    if not samples:
        return None
    return {'count': len(samples), 'mean': float(np.mean(samples)),
            'p99': float(np.percentile(samples, 99)), 'maximum': max(samples)}


def failure_group(result):
    phase = result['failure_phase']
    message = result['failure'].lower()
    if phase in ('queue_admission', 'queue_send', 'simulated_ack'):
        return 'queue_or_send_deadline'
    if 'deadline' in message or phase.startswith('deadline'):
        return 'work_deadline'
    if phase == 'target_completion':
        return 'observation_cap'
    if phase == 'settled_short_of_goal' and not result['original_audit']['passed']:
        return 'original_geometry_audit'
    if phase == 'original_geometry':
        return 'original_geometry_audit'
    if 'domain' in message or 'field bounds' in message:
        return 'distance_field_domain'
    return phase or 'other'


def failed_segment_details(case, result, dataset_start, request, period, *, stop_drift_rad, stop_dwell_cycles,
                           stop_acceleration_rad_s2):
    original = case.get('endpoint_original')
    provider_h = case.get('endpoint_provider_h_m')
    endpoint_safe = None
    if original is not None and 'endpoint_provider_h_m' in case:
        environment = original['environment_distance_m']
        self_distance = original['self_distance_m']
        endpoint_safe = ((environment is None or environment >= request['safe_distance_m'])
                         and (self_distance is None or self_distance >= .001)
                         and (provider_h is None or provider_h >= 0.))

    failure = failure_group(result)
    details = {'reason': failure, 'blocked_location': 'endpoint' if endpoint_safe is False else 'undetermined',
               'endpoint_safe': endpoint_safe, 'endpoint_original': original, 'endpoint_provider_h_m': provider_h,
               'settled_at_end': None, 'last_command_goal_error_rad': None, 'tail': None}
    trace = result['trace']
    if not trace:
        return details

    diagnostic_cycles = request['safe_stop_dwell_cycles']
    history_length = max(stop_dwell_cycles, diagnostic_cycles)
    history = trace[-history_length:]
    tail = trace[-stop_dwell_cycles:]
    initial = result.get('initial_command', {'q': dataset_start, 'v': [0.] * 6, 'a': [0.] * 6})
    history_start = trace[-history_length - 1] if len(trace) > history_length else initial
    starts = [history_start, *history[:-1]]
    q, v, a = (np.asarray([t[key] for t in starts])[:, None, :] for key in ('q', 'v', 'a'))
    jerk = np.asarray([t['jerk'] for t in history])[:, None, :]
    t = np.linspace(0., period, 17)[None, :, None]  # Include both ends of each 16 × 1 ms command segment.
    position = q + t * (v + t * (a / 2 + t * jerk / 6))
    velocity = v + t * (a + t * jerk / 2)
    acceleration = a + t * jerk
    drift = float(np.max(np.ptp(position[-stop_dwell_cycles:], axis=(0, 1))))
    max_v = float(np.max(np.abs(velocity[-stop_dwell_cycles:])))
    max_a = float(np.max(np.abs(acceleration[-stop_dwell_cycles:])))
    goal = np.asarray(case['goal_rad'])
    error = float(np.max(np.abs(np.asarray(trace[-1]['q']) - goal)))
    goal_errors = np.max(np.abs(position - goal), axis=-1)
    goal_error_span = float(np.ptp(goal_errors[-stop_dwell_cycles:]))
    min_h = min(step['online_prediction_h_m'] for step in tail)
    max_h = max(step['online_prediction_h_m'] for step in tail)
    settled = (drift <= stop_drift_rad and max_v <= request['settle_velocity_rad_s']
               and max_a <= stop_acceleration_rad_s2)
    details.update(settled_at_end=settled if len(tail) == stop_dwell_cycles or not settled else None,
                   last_command_goal_error_rad=error,
                   tail={'cycles': len(tail), 'duration_s': len(tail) * period, 'max_joint_drift_rad': drift,
                         'max_abs_velocity_rad_s': max_v, 'max_abs_acceleration_rad_s2': max_a,
                         'joint_goal_error_span_rad': goal_error_span,
                         'min_prediction_h_m': min_h, 'max_prediction_h_m': max_h})
    # Infer a stall only when the full window shows little progress near the clearance threshold.
    if (failure in ('observation_cap', 'settled_short_of_goal') and endpoint_safe and len(history) >= diagnostic_cycles
            and error > request['settle_position_rad'] and np.ptp(goal_errors[-diagnostic_cycles:]) <= .01
            and max(step['online_prediction_h_m'] for step in history[-diagnostic_cycles:]) <= .001):
        details.update(reason='stall_near_clearance_boundary', blocked_location='mid_route')
    return details


def summarize_chains(dataset, results):
    chain_length = dataset.get('chain_length', 1)
    if chain_length == 1:
        return []

    chains = []
    for begin in range(0, len(results), chain_length):
        chain = results[begin:begin + chain_length]
        expected_command = {'q': dataset['start_rad'], 'v': [0.] * 6, 'a': [0.] * 6}
        expected_seq = 2
        stopped = False
        for segment in chain:
            if segment['attempted'] != (not stopped):
                raise ValueError(f"unexpected attempt state in segment {segment['id']}")
            if stopped:
                continue
            if segment['initial_command'] != expected_command or segment['first_packet_seq'] != expected_seq:
                raise ValueError(f"command state or packet sequence reset at segment {segment['id']}")
            if segment['trace']:
                expected_command = {key: segment['trace'][-1][key] for key in ('q', 'v', 'a')}
                expected_seq += segment['committed_cycles']
            stopped = not segment['passed'] and segment['failure_phase'] != 'original_geometry'
        chains.append({'chain_index': dataset['cases'][begin]['chain_index'],
                       'planned': len(chain), 'attempted': sum(s['attempted'] for s in chain),
                       'passed': sum(s['passed'] for s in chain), 'completed': all(s['passed'] for s in chain),
                       'ct_s': sum(s['observed_trajectory_s'] for s in chain),
                       'stopped_at_id': next((s['id'] for s in chain if s['attempted'] and not s['passed']
                                              and s['failure_phase'] != 'original_geometry'), None)})
    return chains


def summarize(dataset, raw, request, *, stop_drift_rad=DEFAULT_STOP_DRIFT_RAD,
              stop_dwell_cycles=DEFAULT_STOP_DWELL_CYCLES, stop_acceleration_rad_s2=None):
    collision_rows = {key: request[key] for key in ('rows_per_link', 'self_row_capacity', 'bspline_row_capacity')}
    if any(key in raw and raw[key] != value for key, value in collision_rows.items()):
        raise ValueError('native and requested collision row limits differ')
    if raw['horizon'] != request['horizon']:
        raise ValueError('native and requested prediction horizons differ')
    native_stop_acceleration = raw.get('stop_acceleration_rad_s2', request['settle_acceleration_rad_s2'])
    if stop_acceleration_rad_s2 is None:
        stop_acceleration_rad_s2 = native_stop_acceleration
    if raw.get('early_stop') and (raw['stop_drift_rad'] != stop_drift_rad or raw['stop_dwell_cycles'] != stop_dwell_cycles
                                 or native_stop_acceleration != stop_acceleration_rad_s2):
        raise ValueError('online and offline partial-stop thresholds differ')
    results = raw['results']
    if [r['id'] for r in results] != [c['id'] for c in dataset['cases']]:
        raise ValueError('measured results do not cover the frozen cases in order')
    if not results:
        raise ValueError('no benchmark results')
    attempted = [r for r in results if r.get('attempted', True)]
    accepted = [r for r in attempted if r['passed']]
    work = [t['work_ms'] for r in attempted for t in r['trace']]
    failed_attempts = [r for r in attempted if r['failed_cycle_work_ms'] > 0]
    chains = summarize_chains(dataset, results)
    obstruction_groups = {}
    region_groups = {}
    case_reports = []
    for case, result in zip(dataset['cases'], results):
        was_attempted = result.get('attempted', True)
        details = None
        outcome = 'not_attempted'
        if was_attempted:
            if result['original_audit']['samples'] != 16 * result['committed_cycles']:
                raise ValueError(f"original audit missed samples in case {case['id']}")
            if result['passed']:
                if result['settle_cycles'] != request['settle_cycles'] or not result['original_audit']['passed']:
                    raise ValueError(f"incomplete success evidence for case {case['id']}")
                outcome = 'success'
            else:
                details = failed_segment_details(case, result, dataset['start_rad'], request, raw['control_period_s'],
                                                 stop_drift_rad=stop_drift_rad, stop_dwell_cycles=stop_dwell_cycles,
                                                 stop_acceleration_rad_s2=stop_acceleration_rad_s2)
                clean_stop = (failure_group(result) in ('observation_cap', 'settled_short_of_goal')
                              and details['settled_at_end'] is True
                              and result['original_audit']['passed'])
                outcome = 'partial_success' if clean_stop else 'failure'
        for groups, key in [(obstruction_groups, case['obstruction']), (region_groups, case['region'])]:
            group = groups.setdefault(key, {'cases': 0, 'attempted': 0, 'passed': 0, 'partial_success': 0, 'failed': 0})
            group['cases'] += 1
            group['attempted'] += was_attempted
            group['passed'] += outcome == 'success'
            group['partial_success'] += outcome == 'partial_success'
            group['failed'] += outcome == 'failure'
        weights = [step.get('damping_weight', 0.) for step in result['trace']]
        if was_attempted and weights and weights[0] != 0.:
            raise ValueError(f"damping did not reset at the start of segment {case['id']}")
        case_reports.append({**{key: case[key] for key in ('id', 'region', 'obstruction', 'tcp_world_m', 'direct_mir',
                                                          'chain_index', 'segment_index', 'direct_start_rad') if key in case},
                             **{key: value for key, value in result.items() if key != 'trace'},
                             'outcome': outcome, 'failure_analysis': details,
                             'damping_first_cycle': next((i for i, weight in enumerate(weights, 1) if weight > 0.), None),
                             'damping_active_cycles': sum(weight > 0. for weight in weights),
                             'maximum_damping_weight': max(weights, default=0.)})
    partial = [r for r in case_reports if r['outcome'] == 'partial_success']
    failed = [r for r in case_reports if r['outcome'] == 'failure']
    outcomes = {r['id']: r['outcome'] for r in case_reports}
    for chain in chains:
        chain['stopped_at_outcome'] = outcomes.get(chain['stopped_at_id'])
    worst = max(((t['work_ms'], r['id'], i + 1) for r in results for i, t in enumerate(r['trace'])),
                default=None)
    budgeted_cycles = [
        (t['budget_ms'] - t['work_ms'], r['id'], i + 1, t['work_ms'], t['budget_ms'])
        for r in attempted for i, t in enumerate(r['trace'])
    ]
    tightest = min(budgeted_cycles, default=None)
    distances = {
        key: min((r['original_audit']['minimum'][key] for r in attempted
                  if r['original_audit']['minimum'][key] is not None), default=None)
        for key in ['environment_distance_m', 'self_distance_m']
    }
    return {'schema': 'microimpc.c12b-safe-goal-benchmark.v1',
            'transport': raw['transport'], 'seed': dataset['seed'],
            'collision_rows': collision_rows,
            'qp_cap': raw['qp_cap'],
            'horizon': raw['horizon'],
            'prediction_horizon_s': raw['horizon'] * raw['control_period_s'],
            'adaptive_damping': raw.get('adaptive_damping', False),
            'maximum_damping_weight': raw.get('maximum_damping_weight', 0.),
            'damping_endpoint_cycles': raw.get('damping_endpoint_cycles'),
            'damping_first_knot_cycles': raw.get('damping_first_knot_cycles'),
            'early_stop': raw.get('early_stop', False),
            'partial_stop_acceptance': {'position_drift_rad': stop_drift_rad,
                                        'dwell_cycles': stop_dwell_cycles,
                                        'dwell_s': stop_dwell_cycles * raw['control_period_s'],
                                        'velocity_rad_s': request['settle_velocity_rad_s'],
                                        'acceleration_rad_s2': stop_acceleration_rad_s2},
            'draws': len(dataset['draws']), 'screening_counts': dataset['counts'],
            'case_count': len(results), 'attempted_count': len(attempted), 'success_count': len(accepted),
            'partial_success_count': len(partial), 'failure_count': len(failed),
            'weighted_success_rate': (len(accepted) + .5 * len(partial)) / len(attempted) if attempted else None,
            'success_rate': len(accepted) / len(attempted) if attempted else None,
            'planned_completion_rate': len(accepted) / len(results),
            'not_attempted_count': len(results) - len(attempted),
            'chain_length': dataset.get('chain_length', 1), 'chains': chains,
            'completed_chain_count': sum(chain['completed'] for chain in chains),
            'failures': dict(Counter(failure_group(r) for r in failed)),
            'by_direct_obstruction': obstruction_groups, 'by_region': region_groups,
            'committed_cycle_work_ms': stats(work),
            'worst_committed_cycle': None if worst is None else {'work_ms': worst[0], 'id': worst[1], 'cycle': worst[2]},
            'committed_cycles_over_16ms': sum(t > 16 for t in work),
            'queue_work_budget': {
                'measured_committed_cycles': len(budgeted_cycles),
                'committed_cycles_over_budget': sum(c[0] < 0. for c in budgeted_cycles),
                'deadline_failures': sum(failure_group(r) in ('work_deadline', 'queue_or_send_deadline')
                                         for r in failed),
                'tightest_committed_cycle': None if tightest is None else dict(
                    zip(('margin_ms', 'id', 'cycle', 'work_ms', 'budget_ms'), tightest)),
            },
            'failed_cycle_work_ms': stats([r['failed_cycle_work_ms'] for r in failed_attempts]),
            'successful_trajectory_ct_s': stats([r['observed_trajectory_s'] for r in accepted]),
            'partial_success_trajectory_ct_s': stats([r['observed_trajectory_s'] for r in partial]),
            'failed_trajectory_elapsed_s': stats([r['observed_trajectory_s'] for r in failed]),
            'minimum_original_clearance_m': distances,
            'original_samples_1ms': sum(r['original_audit']['samples'] for r in attempted),
            'cases': case_reports,
            'timing_scope': 'MPC preparation, geometry, analytic packet safety checks, simulated send and commit; '
                            'excludes playback ACK wait, sampling, solver setup and the offline original audit',
            'geometry_scope': '1ms samples of the original virtual convex proxies; '
                              'null distance means no pair within the activation band'}


def run_batches(binary, env, output, request, dataset_path, dataset, batch_size, runtime_options):
    cases = dataset['cases']
    chain_length = dataset.get('chain_length', 1)
    options_argument = json.dumps(runtime_options)
    if len(cases) <= batch_size:
        result = output / 'result.json'
        subprocess.run([str(binary), 'run', str(request), str(result), str(dataset_path), options_argument],
                       cwd=ROOT, env=env, check=True)
        return result

    # Give each native batch whole chains, including when the final chain is shorter.
    batch_size -= batch_size % chain_length
    results, batches = [], []
    for begin in range(0, len(cases), batch_size):
        directory = output / f'batch-{len(batches) + 1:03d}'
        directory.mkdir()
        input_path, result_path = directory / 'cases.json', directory / 'result.json'
        write(input_path, {'start_rad': dataset['start_rad'], 'chain_length': chain_length,
                           'cases': cases[begin:begin + batch_size]})
        subprocess.run([str(binary), 'run', str(request), str(result_path), str(input_path), options_argument],
                       cwd=ROOT, env=env, check=True)
        recorded = read(result_path)
        results.extend(recorded.pop('results'))
        batches.append({**recorded, 'dataset_sha256': sha(input_path), 'result_sha256': sha(result_path),
                        'file': str(result_path.relative_to(output))})
    combined = {key: batches[0][key] for key in ('transport', 'chain_length', 'qp_cap', 'horizon', 'control_period_s',
                                                'segment_samples', 'clocked_fifo_packets', 'work_cap_ms',
                                                'rows_per_link', 'self_row_capacity', 'bspline_row_capacity',
                                                'adaptive_damping', 'maximum_damping_weight', 'damping_endpoint_cycles',
                                                'damping_first_knot_cycles', 'early_stop', 'stop_dwell_cycles',
                                                'hold_on_stall', 'brake_on_stall',
                                                'hold_confirmation_cycles', 'hold_progress_rad',
                                                'candidate_row_hold_cycles', 'candidate_row_min_budget_ms', 'query_thread_timing',
                                                'eager_geometry_correction',
                                                'primal_check_after', 'query_workers', 'query_affinity_cpus',
                                                'stop_drift_rad', 'stop_acceleration_rad_s2')}
    combined['independent_stop'] = batches[0].get('independent_stop', False)
    combined.update(batches=batches, results=results)
    result = output / 'result.json'
    write(result, combined)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=261126)
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--maximum-draws', type=int, default=400)
    parser.add_argument('--start-anchor', help='name of one of the original 17 safe poses, default scene start')
    parser.add_argument('--batch-size', type=int, default=20, help='maximum cases per native timed batch')
    parser.add_argument('--chain-length', type=int,
                        help='adjacent targets per chain, default 1; recorded in frozen datasets')
    parser.add_argument('--dataset', type=Path, help='repeat an existing frozen cases.json')
    parser.add_argument('--environment-rows-per-link', type=int, choices=(3, 4),
                        default=DEFAULT_ENVIRONMENT_ROWS_PER_LINK,
                        help='environment rows per moving link and configuration (default %(default)s)')
    parser.add_argument('--no-damping', action='store_true', help='disable safe-goal adaptive damping for a control run')
    parser.add_argument('--qp-cap', type=int, default=DEFAULT_QP_CAP,
                        help='HPIPM iteration cap per QP solve (default %(default)s)')
    parser.add_argument('--horizon', type=int, choices=(24, 28, 32),
                        help='optional offline prediction horizon in 16 ms steps, default 32')
    parser.add_argument('--primal-check-after', type=int,
                        help='first HPIPM iteration to check a primal candidate (default 8)')
    parser.add_argument('--qp-primal-polish-iterations', type=int, choices=range(257), metavar='0..256',
                        default=DEFAULT_QP_PRIMAL_POLISH_ITERATIONS,
                        help='offline HPIPM candidate polish limit (default %(default)s)')
    parser.add_argument('--correction-projection-iterations', type=int, choices=range(1, 257), metavar='1..256',
                        default=DEFAULT_CORRECTION_PROJECTION_ITERATIONS,
                        help='offline nonlinear correction projection limit (default %(default)s)')
    parser.add_argument('--nonlinear-restoration-steps', type=int, choices=range(1, 9), metavar='1..8',
                        default=DEFAULT_NONLINEAR_RESTORATION_STEPS,
                        help='offline nonlinear restoration limit (default %(default)s)')
    parser.add_argument('--recovery-policy', choices=('speed-gap', 'baseline'), default=DEFAULT_RECOVERY_POLICY,
                        help='offline geometric recovery and merit policy (default %(default)s)')
    parser.add_argument('--deadline-optimization', action=argparse.BooleanOptionalAction,
                        help='enable endpoint-adaptive trust, clearance-based backtracking and budget-aware seed reuse '
                             '(default with speed-gap)')
    parser.add_argument('--geometry-backoff-m', type=float, default=DEFAULT_GEOMETRY_BACKOFF_M,
                        help='conservative affine clearance margin in the QP rows, m (default %(default)s)')
    parser.add_argument('--near-stationary-cost-tolerance', type=float,
                        default=DEFAULT_NEAR_STATIONARY_COST_TOLERANCE,
                        help='bounded merit increase for small geometry-feasible steps (default %(default)s)')
    parser.add_argument('--candidate-row-hold-cycles', type=int,
                        default=DEFAULT_CANDIDATE_ROW_HOLD_CYCLES,
                        help='prefetch candidate Jacobian rows for this many cycles after a geometry retry '
                             '(default %(default)s)')
    parser.add_argument('--candidate-row-min-budget-ms', type=float,
                        help='minimum admitted work budget for optional candidate Jacobians')
    parser.add_argument('--query-thread-timing', action='store_true',
                        default=DEFAULT_QUERY_THREAD_TIMING,
                        help='enable per-worker CPU and context-switch measurements in timed batches '
                             '(default %(default)s)')
    parser.add_argument('--no-query-thread-timing', dest='query_thread_timing', action='store_false',
                        help=argparse.SUPPRESS)
    parser.add_argument('--query-cpus', type=int, nargs='+',
                        help='pin up to eight query lanes (default first eight permitted CPUs), '
                             'with the final CPU reserved for the caller')
    parser.add_argument('--eager-geometry-correction', action='store_true',
                        help='enable bounded nonlinear restoration from the first rejected geometry candidate')
    parser.add_argument('--manifest', type=Path, default=DEFAULT_MANIFEST,
                        help='sphere-field binding manifest (default: private -1.0 m field)')
    parser.add_argument('--tiled-controls', type=Path, default=DEFAULT_TILED_CONTROLS,
                        help='tiled control cache for the selected field')
    parser.add_argument('--tile-metadata', type=Path, default=DEFAULT_TILE_METADATA,
                        help='selection-tile bounds for the selected field')
    parser.add_argument('--damping-weight', type=float, default=DEFAULT_DAMPING_WEIGHT,
                        help='maximum adaptive weight (default %(default)s)')
    parser.add_argument('--damping-endpoint-cycles', type=int, default=DEFAULT_ENDPOINT_CYCLES,
                        help='accepted-forecast endpoint history (default %(default)s cycles)')
    parser.add_argument('--damping-first-knot-cycles', type=int, default=DEFAULT_FIRST_KNOT_CYCLES,
                        help='accepted-forecast first-knot history (default %(default)s cycles)')
    parser.add_argument('--no-early-stop', action='store_true', help='confirm partial stops at the observation cap')
    stall_mode = parser.add_mutually_exclusive_group()
    stall_mode.add_argument('--hold-on-stall', action='store_true', default=None,
                            help='hold the current command after confirming a stall (default with adaptive damping)')
    stall_mode.add_argument('--no-hold-on-stall', dest='hold_on_stall', action='store_false',
                            help='continue tracking the original goal after stall detection')
    stall_mode.add_argument('--brake-on-stall', action='store_true',
                            help='follow a checked MIR braking reference after stall detection')
    parser.add_argument('--hold-confirmation-cycles', type=int,
                        help=f'cycles without useful progress before holding (default {DEFAULT_HOLD_CONFIRMATION_CYCLES}, '
                             'with 0 for immediate hold)')
    parser.add_argument('--hold-progress-rad', type=float, default=DEFAULT_HOLD_PROGRESS_RAD,
                        help='minimum joint-space L2 error improvement that extends observation (default %(default)s)')
    parser.add_argument('--independent-stop', action=argparse.BooleanOptionalAction, default=None,
                        help='trigger hold from a quiet motion and forecast window (default with confirmed early stop)')
    parser.add_argument('--stop-drift-rad', type=float, default=DEFAULT_STOP_DRIFT_RAD,
                        help='maximum single-joint position span for a partial stop (default %(default)s rad)')
    parser.add_argument('--stop-dwell-cycles', type=int, default=DEFAULT_STOP_DWELL_CYCLES,
                        help='cycles of settled motion required for a partial stop (default %(default)s)')
    parser.add_argument('--stop-acceleration-rad-s2', type=float, default=DEFAULT_STOP_ACCELERATION_RAD_S2,
                        help='maximum single-joint acceleration for a partial stop (default %(default)s rad/s^2)')
    args = parser.parse_args()
    try:
        args.deadline_optimization = resolve_deadline_optimization(args.recovery_policy, args.deadline_optimization)
    except ValueError as error:
        parser.error(str(error))
    if not 1 <= args.batch_size <= 25 or not 1 <= args.count <= 200 or args.maximum_draws < args.count or not 0 <= args.seed < 2**32:
        parser.error('expected 1..25 cases per batch, 1..200 requested cases, sufficient draws and a 32-bit seed')
    if not np.isfinite(args.stop_drift_rad) or args.stop_drift_rad <= 0.:
        parser.error('stop drift must be positive and finite')
    if not 1 <= args.stop_dwell_cycles <= 1250:
        parser.error('stop dwell must be 1 to 1250 cycles')
    if not np.isfinite(args.stop_acceleration_rad_s2) or args.stop_acceleration_rad_s2 <= 0.:
        parser.error('stop acceleration must be positive and finite')
    primal_check_after = args.primal_check_after if args.primal_check_after is not None else 8
    if not 0 < primal_check_after < args.qp_cap:
        parser.error('primal checkpoint must be positive and precede the final QP iteration')
    if not np.isfinite(args.geometry_backoff_m) or not 0. <= args.geometry_backoff_m <= 1e-3:
        parser.error('geometry backoff must be in [0, 1e-3] m')
    if not np.isfinite(args.near_stationary_cost_tolerance) or args.near_stationary_cost_tolerance < 0.:
        parser.error('near-stationary cost tolerance must be finite and nonnegative')
    if args.candidate_row_hold_cycles is not None and args.candidate_row_hold_cycles < 0:
        parser.error('candidate row hold must be nonnegative')
    if args.candidate_row_min_budget_ms is not None and not 0 <= args.candidate_row_min_budget_ms <= 32.:
        parser.error('candidate row minimum budget must be between 0 and 32 ms')
    query_cpus = args.query_cpus
    if query_cpus is None:
        query_cpus = sorted(os.sched_getaffinity(0))[:MAX_QUERY_LANES]
    if (not 1 <= len(query_cpus) <= MAX_QUERY_LANES or min(query_cpus) < 0 or
            len(set(query_cpus)) != len(query_cpus)):
        parser.error('query CPUs must be one to eight distinct nonnegative CPU IDs')
    for label, path in (('manifest', args.manifest), ('tiled controls', args.tiled_controls),
                        ('tile metadata', args.tile_metadata)):
        if not path.exists():
            parser.error(f'{label} not found: {path}')
    if not np.isfinite(args.damping_weight) or args.damping_weight < 0.:
        parser.error('damping weight must be finite and nonnegative')
    damping_weight = 0. if args.no_damping else args.damping_weight
    hold_on_stall = args.hold_on_stall
    if hold_on_stall is None:
        hold_on_stall = damping_weight > 0. and not args.brake_on_stall
    hold_confirmation_cycles = args.hold_confirmation_cycles
    if hold_confirmation_cycles is None:
        hold_confirmation_cycles = DEFAULT_HOLD_CONFIRMATION_CYCLES if hold_on_stall and damping_weight > 0. else 0
    if not 0 <= hold_confirmation_cycles <= 1250:
        parser.error('hold confirmation must be 0 to 1250 cycles')
    if not np.isfinite(args.hold_progress_rad) or args.hold_progress_rad <= 0.:
        parser.error('hold progress must be finite and positive')
    if hold_confirmation_cycles and (not hold_on_stall or damping_weight == 0.):
        parser.error('hold confirmation requires hold-on-stall with adaptive damping')
    if args.brake_on_stall and args.no_early_stop:
        parser.error('brake-on-stall requires the partial-stop check')
    can_confirm_stop = not args.no_early_stop and hold_confirmation_cycles > 0
    independent_stop = can_confirm_stop if args.independent_stop is None else args.independent_stop
    if independent_stop and not can_confirm_stop:
        parser.error('independent stop requires early stop and hold confirmation')
    if not 2 <= args.damping_endpoint_cycles <= args.damping_first_knot_cycles <= 1250:
        parser.error('damping windows must satisfy 2 <= endpoint <= first knot <= 1250 cycles')
    if args.dataset and args.start_anchor:
        parser.error('the frozen dataset already provides the start pose')
    if args.dataset and args.chain_length is not None:
        parser.error('the frozen dataset already provides the chain length')
    frozen = read(args.dataset) if args.dataset else None
    chain_length = frozen.get('chain_length', 1) if frozen is not None else (args.chain_length or 1)
    if not 1 <= chain_length <= args.batch_size or args.chain_length == 0:
        parser.error('chain length must be positive and fit within a native batch')
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    BUILD.mkdir(parents=True, exist_ok=True)
    binary, env, identity = build(args.recovery_policy, deadline_optimization=args.deadline_optimization)
    screening_request_path = output / 'screening_request.json'
    request = read(REFERENCE)
    anchors = {target['name']: target['position'] for target in request['targets'][:17]}
    if args.start_anchor:
        request['start'] = anchors[args.start_anchor]
    dataset_path = output / 'cases.json'
    if args.dataset:
        dataset_path.write_bytes(args.dataset.read_bytes())
        dataset = read(dataset_path)
        if dataset['start_rad'] not in [request['start'], *anchors.values()]:
            raise ValueError('frozen dataset uses an unsupported start pose')
        request['start'] = dataset['start_rad']
    if request == read(REFERENCE):
        screening_request_path.write_bytes(REFERENCE.read_bytes())
    else:
        write(screening_request_path, request)
    screening_hash = sha(screening_request_path)
    if args.dataset:
        if dataset['request_sha256'] != screening_hash:
            raise ValueError('frozen dataset belongs to a different request')
    else:
        print(f'Screening {args.count} cases from seed {args.seed}', flush=True)
        subprocess.run([str(binary), 'sample', str(screening_request_path), str(dataset_path),
                        str(args.seed), str(args.count), str(args.maximum_draws), str(chain_length)],
                       cwd=ROOT, env=env, check=True)
        dataset = read(dataset_path)
        if len(dataset['cases']) != args.count:
            raise ValueError(f"screening found {len(dataset['cases'])} of {args.count} cases; see {dataset_path}")
        dataset['request_sha256'] = screening_hash
        write(dataset_path, dataset)
    if args.horizon is not None:
        request['horizon'] = args.horizon
    if args.recovery_policy == 'speed-gap':
        request['trust_region_rad'] = DEFAULT_TRUST_REGION_RAD
    if args.deadline_optimization:
        request['trial_tight_terminal_clearance_m'] = 0.010
    request['rows_per_link'] = args.environment_rows_per_link
    request['bspline_row_capacity'] = 6 * request['rows_per_link'] + request['self_row_capacity']
    # Conservative affine margin: the QP rows require predicted clearance above
    # this value; the original-geometry audit still uses the configured 30 mm.
    request['hpipm_geometry_backoff_m'] = args.geometry_backoff_m
    # Performance acceptance only: a small geometry-feasible step may raise the
    # merit by this bounded amount so a boundary stall can settle instead of
    # failing. Physical clearance and box checks are unchanged.
    request['near_stationary_cost_tolerance'] = args.near_stationary_cost_tolerance
    if args.primal_check_after is not None:
        request['latency_primal_checkpoint'] = primal_check_after
    request['hpipm_primal_polish_iterations'] = args.qp_primal_polish_iterations
    request['correction_projection_iterations'] = args.correction_projection_iterations
    request['nonlinear_restoration_steps'] = args.nonlinear_restoration_steps
    request['latency_rows_hold'] = args.candidate_row_hold_cycles
    if args.candidate_row_min_budget_ms is not None:
        request['candidate_row_min_budget_ms'] = args.candidate_row_min_budget_ms
    request['query_thread_timing'] = bool(args.query_thread_timing)
    request['query_affinity_cpus'] = query_cpus
    request['query_workers'] = len(query_cpus)
    if args.eager_geometry_correction:
        request['latency_eager_correction'] = True
    request['manifest'] = str(args.manifest.resolve())
    request['tiled_controls'] = str(args.tiled_controls.resolve())
    request['tile_metadata'] = str(args.tile_metadata.resolve())
    request_path = output / 'request.json'
    write(request_path, request)
    dataset_hash = sha(dataset_path)
    write(output / 'identity.json', {'inputs': identity, 'dataset_sha256': dataset_hash,
                                    'screening_request_sha256': screening_hash, 'request_sha256': sha(request_path),
                                    'recovery_policy': args.recovery_policy,
                                    'deadline_optimization': args.deadline_optimization})
    (output / 'runner_used.py').write_bytes(Path(__file__).read_bytes())
    print(f'Frozen {len(dataset["cases"])} cases from {len(dataset["draws"])} draws, '
          f'up to {chain_length} targets per chain', flush=True)
    runtime_options = {'damping_weight': damping_weight,
                       'qp_cap': args.qp_cap,
                       'endpoint_cycles': args.damping_endpoint_cycles, 'first_knot_cycles': args.damping_first_knot_cycles,
                       'early_stop': not args.no_early_stop and (damping_weight > 0. or args.brake_on_stall),
                       'stop_dwell_cycles': args.stop_dwell_cycles, 'stop_drift_rad': args.stop_drift_rad,
                       'stop_acceleration_rad_s2': args.stop_acceleration_rad_s2,
                       'hold_on_stall': hold_on_stall, 'brake_on_stall': args.brake_on_stall,
                       'hold_confirmation_cycles': hold_confirmation_cycles, 'hold_progress_rad': args.hold_progress_rad,
                       'independent_stop': independent_stop}
    results = run_batches(binary, env, output, request_path, dataset_path, dataset, args.batch_size, runtime_options)
    if sha(dataset_path) != dataset_hash:
        raise ValueError('dataset changed during the benchmark')
    raw_result = read(results)
    if raw_result['qp_cap'] != args.qp_cap:
        raise ValueError('native QP iteration cap does not match the requested cap')
    for key in ('hold_on_stall', 'brake_on_stall', 'hold_confirmation_cycles', 'hold_progress_rad', 'independent_stop'):
        if raw_result[key] != runtime_options[key]:
            raise ValueError(f'native {key} does not match the requested value')
    report = summarize(dataset, raw_result, request, stop_drift_rad=args.stop_drift_rad,
                       stop_dwell_cycles=args.stop_dwell_cycles, stop_acceleration_rad_s2=args.stop_acceleration_rad_s2)
    report['dataset_sha256'] = dataset_hash
    report['raw_result_sha256'] = sha(results)
    report['geometry_backoff_m'] = args.geometry_backoff_m
    report['near_stationary_cost_tolerance'] = args.near_stationary_cost_tolerance
    report['recovery_policy'] = args.recovery_policy
    report['deadline_optimization'] = args.deadline_optimization
    report['trust_region_rad'] = request.get('trust_region_rad', 0.1)
    report['hold_on_stall'] = raw_result['hold_on_stall']
    report['brake_on_stall'] = raw_result['brake_on_stall']
    report['hold_confirmation_cycles'] = raw_result['hold_confirmation_cycles']
    report['hold_progress_rad'] = raw_result['hold_progress_rad']
    report['independent_stop'] = raw_result['independent_stop']
    for key in ('hpipm_primal_polish_iterations', 'correction_projection_iterations', 'nonlinear_restoration_steps'):
        report[key] = request[key]
    for key in ('candidate_row_hold_cycles', 'candidate_row_min_budget_ms', 'query_thread_timing',
                'eager_geometry_correction', 'primal_check_after', 'query_workers', 'query_affinity_cpus'):
        report[key] = raw_result[key]
    report['manifest'] = str(args.manifest.resolve())
    report['tiled_controls'] = str(args.tiled_controls.resolve())
    report['tile_metadata'] = str(args.tile_metadata.resolve())
    write(output / 'summary.json', report)
    print(json.dumps({k: v for k, v in report.items() if k != 'cases'}, indent=2), flush=True)


if __name__ == '__main__':
    main()
