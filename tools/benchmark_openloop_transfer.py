#!/usr/bin/env python3
"""Paired full-goal tests of feedback-derived improvements in command-only MPC."""
import argparse
import json
import os
from pathlib import Path
import subprocess

from audit_command_limits import audit_command_limits
from audit_sampling_density import statistics
from optimized_realtime_build import REPO, sha, verify
from test_feedback_closed_loop import archive_build

VARIANTS = {
    'baseline': {},
    'riccati': {'hpipm_riccati_metric': True},
    'checkpoint2': {'hpipm_primal_check_after': 2},
    'repeat2': {'hpipm_primal_check_after': 2, 'hpipm_primal_check_interval': 2},
    'seed': {'hpipm_primal_check_after': 2, 'hpipm_primal_check_interval': 2,
             'hpipm_seed_repair_iterations': 8},
    'combined': {'hpipm_primal_check_after': 2, 'hpipm_primal_check_interval': 2,
                 'hpipm_seed_repair_iterations': 8, 'hpipm_riccati_metric': True},
    'checkpoint4': {'hpipm_primal_check_after': 4},
    'repeat4': {'hpipm_primal_check_after': 4, 'hpipm_primal_check_interval': 2},
    'seed4': {'hpipm_primal_check_after': 4, 'hpipm_primal_check_interval': 2,
              'hpipm_seed_repair_iterations': 8},
    'combined4': {'hpipm_primal_check_after': 4, 'hpipm_primal_check_interval': 2,
                  'hpipm_seed_repair_iterations': 8, 'hpipm_riccati_metric': True},
    'repeat6': {'hpipm_primal_check_after': 6, 'hpipm_primal_check_interval': 1},
}


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', type=Path, required=True)
    parser.add_argument('--base-request', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--variants', nargs='+', choices=tuple(VARIANTS), default=list(VARIANTS))
    parser.add_argument('--repeats', type=int, default=1)
    args = parser.parse_args()
    if args.repeats < 1 or len(set(args.variants)) != len(args.variants):
        parser.error('positive repetitions and distinct variants are required')
    build, output = args.build_dir.resolve(), args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    identity = verify(build)
    archive = archive_build(build)
    source_path=build/'validation/source_snapshots'/(sha(Path(__file__))+'.py')
    source_path.parent.mkdir(parents=True,exist_ok=True)
    source_path.write_bytes(Path(__file__).read_bytes())
    base = json.loads(args.base_request.read_text())
    targets = json.loads((REPO/'example/python/optimized_targets.json').read_text())
    if ('feedback_control' in base or base['start'] != targets['start'] or
            [x['position'] for x in base['targets']] != [x['position'] for x in targets['targets']] or
            base['horizon'] != 32 or base.get('segment_samples', 4) != 4 or
            base['safe_distance_m'] != .03 or base['terminal_environment_clearance_m'] != .03 or
            base['field_shift_m'] != .0001):
        raise ValueError('requires the original open-loop 17 targets, N32/4N and uniform 30 mm clearance')
    prefix = build/'product-install'
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    env['LD_LIBRARY_PATH'] = str(prefix/'lib')+':'+str(REPO/'build-deps/hpipm-modern/install/lib')+':'+env.get('LD_LIBRARY_PATH', '')
    binary = build/'native/run_target_sequence'
    report = {'schema':'microimpc.openloop-transfer-benchmark.v1',
              'scope':'command-only computeStep, no servo feedback or transport; fixed static virtual scene',
              'build':identity, 'build_archive':archive, 'binary_sha256':sha(binary),
              'source_sha256':sha(Path(__file__)), 'source_snapshot':str(source_path),
              'base_request_sha256':sha(args.base_request),
              'base_request':base, 'variants':{k:VARIANTS[k] for k in args.variants}, 'runs':[]}
    for repeat in range(args.repeats):
        order = args.variants if repeat % 2 == 0 else list(reversed(args.variants))
        for name in order:
            folder = output/f'{name}_{repeat}'
            folder.mkdir(exist_ok=True)
            request_file, result_file = folder/'request.json', folder/'result.json'
            request = dict(base, **VARIANTS[name], output_json=str(result_file))
            write(request_file, request)
            with (folder/'native.log').open('w') as log:
                run = subprocess.run([str(binary), str(request_file)], cwd=REPO, env=env,
                                     stdout=log, stderr=subprocess.STDOUT, timeout=600)
            if not result_file.is_file():
                raise ValueError('native result missing: '+str(folder))
            result = json.loads(result_file.read_text())
            trace = result.get('trace', [])
            attempts = [p['elapsed_ms'] for p in trace]
            if result.get('failed_cycle'): attempts.append(result['failed_cycle']['elapsed_ms'])
            physical = audit_command_limits(result) if trace else None
            counters = {key:sum(p.get(key, 0) for p in trace) for key in (
                'qp_ipm_iterations', 'qp_ipm_calls', 'qp_calls', 'geometry_iterations',
                'qp_riccati_hint_solves', 'qp_dense_hint_solves',
                'qp_riccati_metric_directions', 'qp_dense_metric_directions',
                'qp_seed_repair_attempts', 'qp_seed_repair_successes', 'qp_seed_repair_rollbacks',
                'qp_seed_repair_projections', 'qp_primal_checks', 'qp_primal_early_stops',
                'qp_primal_continuations', 'qp_primal_descent_rejections')}
            phase_means = {key:sum(p.get(key, 0) for p in trace)/len(trace) for key in (
                'geometry_batch_ms', 'qp_assembly_ms', 'qp_ipm_ms', 'qp_primal_polish_ms',
                'qp_primal_check_ms', 'qp_seed_repair_ms')} if trace else {}
            row = {'variant':name, 'repeat':repeat, 'returncode':run.returncode,
                   'all_reached':result.get('all_reached', False), 'failure':result.get('failure', ''),
                   'attempted_work':statistics(attempts) if attempts else None,
                   'command_limits':physical, 'minimum_original_h_m':result.get('min_original_1ms_h_m'),
                   'counters':counters, 'phase_means_ms':phase_means,
                   'result':str(result_file), 'result_sha256':sha(result_file),
                   'request':str(request_file), 'request_sha256':sha(request_file)}
            report['runs'].append(row)
            write(output/'summary.json', report)
            print(name, repeat, 'reached=', row['all_reached'], row['attempted_work'], row['failure'], flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
