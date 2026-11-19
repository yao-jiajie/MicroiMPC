#!/usr/bin/env python3
"""Run complete virtual-obstacle sequences, retaining failures and every timing."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

from profile_sequence_latency import metrics, system_snapshot
from run_optimized_sequence import HPIPM, REPO, read_json, sha, write_json


def command_digest(result):
    states = [[s[k] for k in ('q', 'v', 'a', 'jerk', 'target_index')] for s in result['trace']]
    return hashlib.sha256(json.dumps(states, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def complete_run_metrics(result):
    if result['trace']:
        output = metrics(result)
    else:
        if result['all_reached']:
            raise ValueError('empty completed sequence cannot establish a latency result')
        output = {'all_reached': False, 'failure': result['failure'], 'cycles': 0,
                  'mean_ms': None, 'p95_ms': None, 'p99_ms': None, 'max_ms': None, 'above_16ms': 0}
    failed = result.get('failed_cycle')
    values = [s['elapsed_ms'] for s in result['trace']]
    if failed is not None:
        values.append(failed['elapsed_ms'])
    output['maximum_attempt_ms'] = max(values) if values else None
    output['attempts_over_16ms'] = sum(v>16 for v in values)
    output['failed_cycle'] = failed
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--matrix', type=Path, required=True, help='JSON object of variant names and request overrides')
    parser.add_argument('--base-request', type=Path, default=REPO/'build-deps/optimized-realtime/offline_sequence/request.json')
    parser.add_argument('--native-dir', type=Path, default=REPO/'build-deps/optimized-realtime/native')
    parser.add_argument('--product-prefix', type=Path, default=REPO/'build-deps/optimized-realtime/product-install')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=1)
    args = parser.parse_args()
    if not 1 <= args.repeats <= 20:
        parser.error('repeats must be in 1..20')
    base, matrix = read_json(args.base_request), read_json(args.matrix)
    if base['horizon'] != 32 or len(base['targets']) != 17 or not matrix:
        parser.error('retain the complete 17-target N=32 workload')
    native, product = args.native_dir.resolve(), args.product_prefix.resolve()
    binary = native/'run_target_sequence'
    identity = {'native': sha(binary), 'native_inputs': read_json(native/'build_inputs.json'),
                'product': sha(product/'lib/libmicroi_mpc.so'), 'base_request': sha(args.base_request)}
    output = args.output_dir.resolve(); output.mkdir(parents=True, exist_ok=True)
    report = {'scope': 'complete offline computeStep; original 1 ms geometry and analytic audits outside timing; no physical robot',
              'identity': identity, 'matrix': matrix, 'runs': []}
    environment = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    libraries = [str(product/'lib'), str(HPIPM/'lib'), str(REPO/'build-deps/sdk-20261014/usr/local/lib'),
                 str(REPO/'build-deps/sdk-20261014/usr/lib'), str(REPO/'build-deps/install/lib')]
    for repeat in range(args.repeats):
        order = list(matrix) if repeat % 2 == 0 else list(reversed(matrix))
        for name in order:
            if not name.replace('_', '').isalnum():
                raise ValueError('variant names must be alphanumeric with underscores')
            stem = output/f'{name}_{repeat}'
            request = {**base, **matrix[name], 'output_json': str(stem.with_suffix('.json'))}
            fixed = ('targets','start','horizon','safe_distance_m','terminal_environment_clearance_m',
                     'environment_clearance_full_steps','field_shift_m','rows_per_link',
                     'self_row_capacity','bspline_row_capacity','manifest','arm_urdf','scene_dir')
            if any(request.get(key) != base.get(key) for key in fixed):
                raise ValueError('do not shorten the workload or change the declared hard geometry model')
            clamp = request.get('benchmark_uclamp_min')
            if clamp is not None:
                if isinstance(clamp,bool) or not isinstance(clamp,int) or not 0<=clamp<=1024:
                    raise ValueError('uclamp minimum must be an integer in 0..1024')
                request['capture_thread_scheduler'] = True
            request_path = stem.with_name(stem.name+'_request.json'); write_json(request_path, request)
            before = system_snapshot()
            run_environment=environment.copy()
            extra_environment=request.get('benchmark_environment',{})
            for key,value in extra_environment.items():
                allowed = ('OMP_WAIT_POLICY','GOMP_SPINCOUNT','OMP_THREAD_LIMIT',
                           'MALLOC_MMAP_THRESHOLD_','MALLOC_TRIM_THRESHOLD_')
                if key not in allowed or not isinstance(value,str):
                    raise ValueError('unsupported benchmark process environment')
                if key.startswith('MALLOC_') and (not value.isdecimal() or not 131072<=int(value)<=67108864):
                    raise ValueError('malloc thresholds must be decimal bytes within 128 KiB..64 MiB')
                run_environment[key]=value
            command = ['bash', str(REPO/'build-deps/run_microimpc.sh'), 'env',
                       'LD_LIBRARY_PATH='+':'.join(libraries), str(binary), str(request_path)]
            if clamp is not None:
                command = ['uclampset','-m',str(clamp),*command]
            with stem.with_suffix('.log').open('w') as log:
                completed = subprocess.run(command, cwd=REPO, env=run_environment, stdout=log, stderr=subprocess.STDOUT)
            if identity['native'] != sha(binary) or identity['product'] != sha(product/'lib/libmicroi_mpc.so'):
                raise ValueError('a measured binary changed during the run')
            if identity['native_inputs'] != read_json(native/'build_inputs.json'):
                raise ValueError('native build identity changed during the run')
            if not stem.with_suffix('.json').is_file():
                row = {'variant': name, 'repeat': repeat, 'returncode': completed.returncode,
                       'all_reached': False, 'failure': 'native exited without result; inspect log'}
            else:
                result = read_json(stem.with_suffix('.json'))
                if 'segment_samples' in request:
                    sampling = result.get('prediction_sampling',{})
                    if (sampling.get('segment_samples') != request['segment_samples'] or
                        sampling.get('future_geometry_poses') != request['horizon']*request['segment_samples']):
                        raise ValueError('native result did not apply the requested geometry sampling')
                if clamp is not None and (not result.get('thread_scheduler') or any(
                        s.get('uclamp.min') != clamp or s.get('effective uclamp.min') != clamp
                        for s in result['thread_scheduler'])):
                    raise ValueError('requested scheduler hint was not effective on every thread')
                if bool(completed.returncode) == result['all_reached']:
                    raise ValueError('native exit code disagrees with result')
                row = {'variant': name, 'repeat': repeat, 'returncode': completed.returncode,
                       'prediction_sampling':result.get('prediction_sampling'),
                       'request_sha256': sha(request_path), 'result_sha256': sha(stem.with_suffix('.json')),
                       'runtime_environment':{k:run_environment.get(k) for k in ('OMP_NUM_THREADS','OMP_WAIT_POLICY','GOMP_SPINCOUNT','OMP_THREAD_LIMIT','MALLOC_MMAP_THRESHOLD_','MALLOC_TRIM_THRESHOLD_')},
                       'command_sha256': command_digest(result), 'result': str(stem.with_suffix('.json').relative_to(REPO)),
                       'before': before, 'after': system_snapshot(), **complete_run_metrics(result)}
            report['runs'].append(row); write_json(output/'summary.json', report)
            print(json.dumps(row, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
