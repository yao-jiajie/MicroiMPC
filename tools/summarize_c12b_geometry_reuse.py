#!/usr/bin/env python3
"""Summarize bounded geometry reuse trials without treating prefixes as success."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'assets/environment_fields/c12b_proxy_30mm/geometry_query_reuse_validation.json'


def read(path):
    return json.loads(path.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    damping_path = ROOT / 'assets/environment_fields/c12b_proxy_30mm/prediction_damping_validation.json'
    damping = read(damping_path)
    for name, digest in damping['hardware_entry_unchanged'].items():
        assert sha(ROOT / name) == digest, f'hardware input changed: {name}'
    tail_case = ROOT / 'build-deps/c12b-forecast-stable-release-20261125/stable_release_algorithm'
    tail = read(tail_case / 'result.json')['trace']
    original = read(ROOT / 'example/python/output/c12b_dangerous_goals/20261125_130306_715312/result.json')['trace']
    safe = [t for t in original if t['target_index'] < 17]
    assert len(safe) == 2029
    cases = [
        ('shadow_critical', 'c12b-forecast-cycle-cache-20261125'),
        ('exact_full27', 'c12b-forecast-cycle-cache-verified-20261125'),
        ('full_row_cache27', 'c12b-forecast-full-row-cache-20261125'),
        ('full_row_cache_eager27', 'c12b-forecast-full-row-cache-20261125'),
        ('row_move_full27', 'c12b-forecast-row-move-cache-20261125'),
        ('row_move_eager_tail', 'c12b-forecast-row-move-cache-20261125'),
    ]
    trials = []
    for label, build in cases:
        case = ROOT / 'build-deps' / build / label
        r, s = read(case / 'result.json'), read(case / 'session.json')
        assert s['transport'] == 'recording' and not r['tcp_connection_attempted'] and not r['tcp_opened']
        assert read(case / 'request.json') == read(tail_case / 'request.json')
        assert not r['passed']  # Current evidence consists of bounded or deadline prefixes.
        first = s.get('initial_target_index', 17)
        reference = safe + tail if first == 0 else tail
        assert len(r['trace']) <= len(reference)
        for actual, expected in zip(r['trace'], reference):
            assert actual['target_index'] == expected['target_index']
            for key in ('q', 'v', 'a', 'jerk'):
                assert actual[key] == expected[key], (label, actual['seq'], key)
        stats = r['cycle_geometry_cache']['cycle_trace']
        profile = r.get('performance_trace', [])
        failed = r.get('failed_attempt')
        if failed:
            assert not failed['committed'] and failed['command_state_preserved']
        item = {
            'label': label, 'case': str(case.relative_to(ROOT)),
            'result_sha256': sha(case / 'result.json'),
            'compiled_identity_sha256': sha(case / 'build_identity.json'),
            'mode': r['cycle_geometry_cache']['mode'],
            'task_passed': r['passed'], 'failure': r['failure'],
            'algorithm_only': bool(s.get('algorithm_only', False)),
            'committed_prefix_cycles': r['cycles'],
            'committed_prefix_bit_identical': True,
            'prefix_is_successful_task_ct': False,
            'cache_hits': sum(t['hits'] for t in stats),
            'shadow_verified': sum(t['shadow_verified'] for t in stats),
            'failed_attempt': failed,
            'last_cycle_profile': profile[-1] if profile else None,
            'last_cycle_cache': stats[-1] if stats else None,
        }
        if failed and failed['target_index'] == 20:
            in_goal = [t for t in r['forecast_damping_trace'] if t['target_index'] == 20]
            assert in_goal and all(t['weight'] == 0 and t['next_weight'] == 0 for t in in_goal)
            item['damping_zero_through_failed_goal_prefix'] = True
        trials.append(item)
    report = {
        'schema': 'microimpc.c12b-cycle-geometry-reuse-validation.v1',
        'date': '2026-11-25', 'hardware_actions': False, 'adopted_for_hardware': False,
        'status': 'exact_reuse_verified_but_queued_forecast_task_still_rejected',
        'request_scope': 'Identical same-mode requests in one static scene cycle; no cross-mode or cross-pose reuse.',
        'current_prototype': 'Dangerous phase only, 512 full-row entries, single-use row-buffer transfer; overflow queries stay fresh.',
        'invariants': damping['invariants'],
        'trials': trials,
        'conclusions': [
            'Shadow verification matched all CbfRow fields for 128 exact repeats.',
            'Every committed prefix remains bit identical to the corresponding forecast baseline.',
            'Neither copy-based nor row-transfer caching resolved the goal21 deadline.',
            'Goal21 failed before its terminal damping was enabled; changing only the maximum weight does not directly address this cycle.',
            'Different interrupted profiles do not measure completed-cycle speedup.',
            'No hardware entry, hard geometry requirement, motion check or queue deadline was relaxed.',
        ],
        'hardware_entry_unchanged': damping['hardware_entry_unchanged'],
        'generator_sha256': sha(Path(__file__).resolve()),
    }
    OUTPUT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    damping['geometry_reuse_validation'] = {
        'report': str(OUTPUT.relative_to(ROOT)), 'sha256': sha(OUTPUT),
        'adopted_for_hardware': False, 'queued_validation_passed': False,
    }
    damping_path.write_text(json.dumps(damping, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({'trials': len(trials), 'bit_identical_prefixes': True,
                      'queued_validation_passed': False, 'output': str(OUTPUT)}, ensure_ascii=False))


if __name__ == '__main__':
    main()
