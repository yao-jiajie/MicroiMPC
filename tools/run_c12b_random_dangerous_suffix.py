#!/usr/bin/env python3
"""Extend the offline C12B 100-case suite from its last committed command."""

import argparse
import json
from pathlib import Path
import subprocess

from run_c12b_safe_goal_benchmark import (
    BUILD, ROOT, build, failed_segment_details, failure_group, read, sha, stats, write,
)


DEFAULT_PREFIX = BUILD / 'deadline-acceleration-20261128/deadline-verified100'
STATE_KEYS = ('q', 'v', 'a')


def command(step):
    return {key: step[key] for key in STATE_KEYS}


def runtime_options(archive):
    keys = ('damping_weight', 'endpoint_cycles', 'first_knot_cycles')
    recorded = ('maximum_damping_weight', 'damping_endpoint_cycles', 'damping_first_knot_cycles')
    options = {key: archive[source] for key, source in zip(keys, recorded, strict=True)}
    for key in ('qp_cap', 'early_stop', 'stop_dwell_cycles', 'stop_drift_rad', 'stop_acceleration_rad_s2',
                'hold_on_stall', 'brake_on_stall', 'hold_confirmation_cycles', 'hold_progress_rad'):
        options[key] = archive[key]
    options['independent_stop'] = archive.get('independent_stop', False)
    return options


def run_chain(binary, env, directory, request_path, fixture, prefix_results, options):
    dataset_path = directory / 'cases.json'
    report_path = directory / 'result.json'
    if report_path.exists():
        if read(dataset_path) != fixture:
            raise ValueError(f'archived chain differs from the requested target sequence: {directory}')
    else:
        directory.mkdir(exist_ok=True)
        write(dataset_path, fixture)
        subprocess.run([str(binary), 'run', str(request_path), str(report_path), str(dataset_path), json.dumps(options)],
                       cwd=ROOT, env=env, check=True)
    raw = read(report_path)
    expected_policy = 'observe_and_continue' if options['continue_on_timeout'] else 'abort'
    if raw['timeout_policy'] != expected_policy:
        raise ValueError('native timeout policy differs from the requested policy')
    if len(raw['results']) != len(fixture['cases']):
        raise ValueError('native results do not cover the frozen chain')
    for replay, original in zip(raw['results'][:len(prefix_results)], prefix_results, strict=True):
        if (not replay['passed'] or replay['id'] != original['id'] or
                command(replay['trace'][-1]) != command(original['trace'][-1])):
            raise ValueError(f"prefix replay did not reproduce the committed endpoint of case {original['id']}")
    previous = raw['results'][len(prefix_results) - 1]
    suffix = raw['results'][len(prefix_results):]
    for case, result in zip(fixture['cases'][len(prefix_results):], suffix, strict=True):
        if result['id'] != case['id']:
            raise ValueError('native results do not match the frozen chain order')
        if not result['attempted']:
            continue
        if (not previous['passed'] or result['initial_command'] != command(previous['trace'][-1]) or
                result['first_packet_seq'] != previous['first_packet_seq'] + previous['committed_cycles']):
            raise ValueError(f"unsafe transition or broken command continuity at case {result['id']}")
        previous = result
    return suffix


def analyze(case, result, request, options, mode):
    report = {**case, **{key: value for key, value in result.items() if key != 'trace'}, 'mode': mode}
    if not result['attempted']:
        report['outcome'] = 'not_attempted'
        return report
    trace = result['trace']
    report['cycle_work_ms'] = stats([step['work_ms'] for step in trace])
    report['failure_analysis'] = failed_segment_details(
        case, result, result['initial_command']['q'], request, .016,
        **{key: options[key] for key in ('stop_drift_rad', 'stop_dwell_cycles', 'stop_acceleration_rad_s2')})
    if result['original_audit']['samples'] != 16 * len(trace):
        raise ValueError(f"incomplete original geometry audit at case {case['id']}")
    if result['passed']:
        if (result['failure_phase'] != 'dangerous_goal_safe_stop' or not result['original_audit']['passed']
                or report['failure_analysis']['settled_at_end'] is not True):
            raise ValueError(f"incomplete safe stop evidence at case {case['id']}")
        report['outcome'] = 'safe_stop'
        report['failure_analysis']['reason'] = None
    else:
        report['outcome'] = 'failure'
    return report


def sample_dangerous(binary, env, directory, request, start, seed, count, previous_path=None):
    sampled_path = directory / 'sampled_cases.json'
    sampling_request = directory / 'sampling_request.json'
    write(sampling_request, {**request, 'start': start})
    arguments = [str(binary), 'sample-dangerous', str(sampling_request), str(sampled_path),
                 str(seed), '16000', str(count)]
    if previous_path is not None:
        arguments.append(str(previous_path))
    subprocess.run(arguments, cwd=ROOT, env=env, check=True)
    sampled = read(sampled_path)
    if len(sampled['cases']) != count:
        raise ValueError(f"sampled {len(sampled['cases'])} of {count} targets: {sampled['counts']}")
    return sampled


def append_dangerous_cases(previous_run, output, seed):
    previous_run = previous_run.resolve()
    previous_path = previous_run / 'extended_cases.json'
    manifest = read(previous_path)
    cases = manifest['cases']
    identity = read(previous_run / 'identity.json')
    result_path = previous_run / 'continuous/result.json'
    result = read(result_path)
    if len(cases) != 110 or cases[-1].get('ordinal') != 110 or sha(previous_path) != identity['extended_cases_sha256']:
        raise ValueError('expected the frozen 110-target manifest')
    previous_suffix = result['results'][-10:]
    if ([case['id'] for case in cases[-10:]] != [item['id'] for item in previous_suffix] or
            any(not item['passed'] or not item['original_audit']['passed'] or not item['trace']
                for item in previous_suffix)):
        raise ValueError('expected a complete and audited run through target 110')
    anchor = command(previous_suffix[-1]['trace'][-1])
    request_path = previous_run / 'request.json'
    if sha(request_path) != identity['request_sha256']:
        raise ValueError('archived request hash does not match the verified run')
    output.mkdir(parents=True, exist_ok=False)
    binary, env, inputs = build()
    sampled = sample_dangerous(binary, env, output, read(request_path), anchor['q'],
                               seed, 30, previous_path)
    next_id = max(case['id'] for case in cases) + 1
    last_case = cases[-1]
    added = [{**case, 'draw_id': case['id'], 'id': next_id + i, 'ordinal': 111 + i,
              'chain_index': last_case['chain_index'], 'segment_index': last_case['segment_index'] + i + 1}
             for i, case in enumerate(sampled['cases'])]
    extended_path = output / 'extended_cases.json'
    write(extended_path, {**manifest, 'cases': cases + added, 'appended_seed': seed,
                          'previous_manifest_sha256': sha(previous_path),
                          'append_after': {'ordinal': 110, 'case_id': last_case['id'], 'command': anchor}})
    write(output / 'identity.json', {'inputs': inputs, 'request_sha256': sha(request_path),
                                    'parent_result_sha256': sha(result_path),
                                    'sampling_request_sha256': sha(output / 'sampling_request.json'),
                                    'sampled_cases_sha256': sha(output / 'sampled_cases.json'),
                                    'extended_cases_sha256': sha(extended_path)})
    print(f"Appended targets 111–140 from seed {seed} after {len(sampled['draws'])} draws: {extended_path}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', type=Path, default=DEFAULT_PREFIX, help='verified 100-case archive')
    parser.add_argument('--seed', type=int, help='use seed 261129 for a run or 261130 for an append by default')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--append-to', type=Path, metavar='VERIFIED_RUN',
                        help='sample 30 more targets for the 110-target manifest from a verified run')
    source.add_argument('--dataset', type=Path, metavar='EXTENDED_CASES',
                        help='run the frozen dangerous suffix from the 100-target prefix')
    parser.add_argument('--abort-on-timeout', action='store_true',
                        help='enforce the original simulated queue deadlines')
    parser.add_argument('--resume', action='store_true', help='reuse audited chains in the existing output directory')
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    if args.dataset and args.seed is not None:
        parser.error('the frozen dataset already provides the sampling seed')
    if args.resume and not args.dataset:
        parser.error('--resume requires the original --dataset')
    if args.seed is None:
        args.seed = 261130 if args.append_to else 261129
    if not 0 <= args.seed < 2**32:
        parser.error('seed must be a 32-bit unsigned integer')
    output = args.output_dir.resolve()
    if args.append_to:
        append_dangerous_cases(args.append_to, output, args.seed)
        return
    prefix = args.prefix.resolve()
    dataset, archive, request = (read(prefix / f'{name}.json') for name in ('cases', 'result', 'request'))
    cases = dataset['cases']
    if len(cases) != 100 or len(archive['results']) != 100:
        raise ValueError('expected the frozen 100-case suite and its run')
    length = dataset['chain_length']
    begin = (len(cases) - 1) // length * length
    tail_cases, tail_results = cases[begin:], archive['results'][begin:]
    if ([c['id'] for c in tail_cases] != [r['id'] for r in tail_results]
            or any(not r['passed'] or not r['trace'] for r in tail_results)):
        raise ValueError('the final chain must have verified endpoints')
    prefix_hash = sha(prefix / 'cases.json')
    frozen_bytes = args.dataset.read_bytes() if args.dataset else None
    frozen = json.loads(frozen_bytes) if frozen_bytes is not None else None
    if frozen is not None:
        added = frozen['cases'][100:]
        if (frozen['prefix_cases_sha256'] != prefix_hash or frozen['cases'][:100] != cases or not added
                or len(tail_cases) + len(added) > 50
                or any(c.get('ordinal') != 101 + i or c.get('dangerous_goal') is not True for i, c in enumerate(added))
                or len({c['id'] for c in frozen['cases']}) != len(frozen['cases'])):
            raise ValueError('expected an ordered, frozen dangerous suffix of the archived 100-target prefix')
    options = runtime_options(archive)
    options['continue_on_timeout'] = not args.abort_on_timeout
    anchor = command(tail_results[-1]['trace'][-1])
    if not args.resume:
        output.mkdir(parents=True, exist_ok=False)
    binary, env, inputs = build()
    extended_path = output / 'extended_cases.json'
    evidence = {}
    if frozen is None:
        sampled = sample_dangerous(binary, env, output, request, anchor['q'], args.seed, 10)
        next_id = max(case['id'] for case in cases) + 1
        chain_index = tail_cases[-1]['chain_index']
        added = [{**case, 'draw_id': case['id'], 'id': next_id + i, 'ordinal': 101 + i,
                  'chain_index': chain_index, 'segment_index': len(tail_cases) + i + 1}
                 for i, case in enumerate(sampled['cases'])]
        frozen = {'prefix_cases_sha256': prefix_hash, 'seed': args.seed, 'cases': cases + added}
        write(extended_path, frozen)
        evidence['sampled_cases_sha256'] = sha(output / 'sampled_cases.json')
    else:
        if not args.resume:
            extended_path.write_bytes(frozen_bytes)
        elif extended_path.read_bytes() != frozen_bytes:
            raise ValueError('the dataset changed since the original run')
        evidence['source_dataset'] = str(args.dataset.resolve())
    request_path = output / 'request.json'
    if not args.resume:
        request_path.write_bytes((prefix / 'request.json').read_bytes())
    elif request_path.read_bytes() != (prefix / 'request.json').read_bytes():
        raise ValueError('the control request changed since the original run')
    identity = {'inputs': inputs, 'request_sha256': sha(request_path),
                'archived_result_sha256': sha(prefix / 'result.json'),
                'extended_cases_sha256': sha(extended_path), **evidence,
                'runtime_options': options, 'anchor_case_id': tail_cases[-1]['id'], 'anchor_command': anchor}
    identity_path = output / 'identity.json'
    if args.resume:
        if read(identity_path) != identity:
            raise ValueError('the runtime identity changed since the original run')
    else:
        write(identity_path, identity)
    print(f"Running {len(added)} frozen dangerous targets from case {tail_cases[-1]['id']}", flush=True)
    fixture = {'start_rad': dataset['start_rad'], 'chain_length': len(tail_cases) + len(added),
               'cases': tail_cases + added}
    continuous = run_chain(binary, env, output / 'continuous', request_path, fixture, tail_results, options)
    reports = [analyze(case, result, request, options, 'continuous')
               for case, result in zip(added, continuous, strict=True)]
    measured = [r for r in continuous if r['attempted']]
    isolated = []
    restarts = []
    remaining = [case for case, result in zip(added, continuous, strict=True) if not result['attempted']]
    while remaining:
        restart = len(added) > 10
        segment = remaining if restart else remaining[:1]
        first = segment[0]['ordinal']
        name = f'restart-{first}' if restart else f'isolated-{first}'
        mode = 'restart_from_100' if restart else 'isolated_from_100'
        print(f"Testing targets {first}–{segment[-1]['ordinal']} from case {tail_cases[-1]['id']}", flush=True)
        replay = {'start_rad': dataset['start_rad'], 'chain_length': len(tail_cases) + len(segment),
                  'cases': tail_cases + [{**case, 'segment_index': len(tail_cases) + i + 1}
                                         for i, case in enumerate(segment)]}
        retries = run_chain(binary, env, output / name, request_path, replay, tail_results, options)
        attempted = [(case, result) for case, result in zip(segment, retries, strict=True) if result['attempted']]
        if not attempted:
            raise ValueError(f'no target was attempted in {name}')
        additional = [analyze(case, result, request, options, mode) for case, result in attempted]
        if restart:
            restarts.append({'first_ordinal': first, 'results': additional})
        else:
            isolated.extend(additional)
        measured.extend(result for _, result in attempted)
        remaining = remaining[len(attempted):]
    completed = [r for r in reports + isolated + [r for chain in restarts for r in chain['results']]
                 if r['outcome'] != 'not_attempted']
    stopped = [r for r in completed if r['outcome'] == 'safe_stop']
    work = [s for r in measured for s in r['trace']]
    distances = [r['original_audit']['minimum']['environment_distance_m'] for r in measured]
    summary = {
        'anchor_case_id': tail_cases[-1]['id'], 'anchor_command': anchor, 'seed': frozen['seed'],
        'planned_count': len(added), 'dataset_sha256': sha(extended_path),
        'timeout_policy': 'observe_and_continue' if options['continue_on_timeout'] else 'abort',
        'continuous_safe_stops': sum(r['outcome'] == 'safe_stop' for r in reports),
        'tested_count': len(completed), 'safe_stops': len(stopped),
        'safe_stop_rate': len(stopped) / len(added),
        'failures': {r['ordinal']: failure_group(r) for r in completed if r['outcome'] == 'failure'},
        'cycle_work_ms': stats([s['work_ms'] for s in work]),
        'safe_stop_ct_s': stats([r['observed_trajectory_s'] for r in stopped]),
        'cycles_over_16_ms': sum(s['work_ms'] > 16. for s in work),
        'committed_over_budget': sum(s['work_ms'] > s['budget_ms'] for s in work),
        'deadline_retries': sum(len(r['deadline_retries']) for r in measured),
        'paused_queue_admissions': sum(r['paused_queue_admissions'] for r in measured),
        'minimum_queue_margin_ms': min((s['budget_ms'] - s['work_ms'] for s in work), default=None),
        'original_geometry_samples': sum(r['original_audit']['samples'] for r in measured),
        'minimum_original_environment_distance_m': min((d for d in distances if d is not None), default=None),
        'continuous': reports, 'isolated': isolated, 'restarts': restarts,
    }
    write(output / 'summary.json', summary)
    print(json.dumps({key: value for key, value in summary.items() if key not in ('continuous', 'isolated', 'restarts')},
                     ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
