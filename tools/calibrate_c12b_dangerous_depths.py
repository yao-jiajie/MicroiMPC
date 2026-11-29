#!/usr/bin/env python3
"""Fit offline unsafe joint targets to original-convex-proxy signed distances.

Only J1 is varied on each existing target's alternating side. The offline
inspector measures the whole-arm minimum; this tool never runs robot transport.
The output task is a candidate until separately inspected and simulated.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'example/python'))
import c12b_dangerous_goals as entry

DISTANCES_M = [.025, .015, .005, -.002, -.005, -.010, -.020, -.030, -.040, -.050]
TOLERANCE_M = 1e-6


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    entry.comm.verify(entry.comm.PRODUCT_BUILD)
    task = entry.load_task()
    request = entry.prepare(output, task)
    request.update(query_workers=1, inspect_only=True, inspect_original_all=True)
    request.pop('query_affinity_cpus', None)
    inspector = entry.comm.PRODUCT_BUILD/'native/run_target_sequence'
    anchor = task['targets'][16]['position'][0]
    signs = [-1 if i % 2 == 0 else 1 for i in range(10)]
    templates = copy.deepcopy(task['targets'][17:])
    rounds = []

    def measure(offsets, label):
        candidates = copy.deepcopy(templates)
        for i, (target, offset) in enumerate(zip(candidates, offsets)):
            target['position'][0] = anchor + signs[i]*offset
        result_path = output/f'{label}_geometry.json'
        probe = dict(request, targets=candidates, output_json=str(result_path))
        request_path = output/f'{label}_request.json'
        request_path.write_text(json.dumps(probe, indent=2)+'\n')
        with (output/f'{label}.log').open('w') as log:
            subprocess.run([str(inspector), str(request_path)], cwd=ROOT,
                env=entry.comm.runtime_environment(), stdout=log, stderr=subprocess.STDOUT, check=True)
        result = json.loads(result_path.read_text())
        assert result['inspection_only'] and not result['robot_transport_opened']
        measured = result['targets']
        assert len(measured) == 10 and all(not x['error'] for x in measured)
        distances = [x['original_environment_h_m']+.030 for x in measured]
        rounds.append({'label':label, 'offsets_rad':offsets, 'distances_m':distances})
        return measured, distances

    low, high = [0.]*10, [.30]*10
    low_geometry, low_distances = measure(low, 'bracket_shallow')
    _, high_distances = measure(high, 'bracket_deep')
    assert all(a >= d >= b for a, d, b in zip(low_distances, DISTANCES_M, high_distances))
    # Retain the shallower endpoint, so rounding never selects a target deeper
    # than the requested -50 mm cap. Each iteration re-evaluates real geometry.
    for iteration in range(20):
        mid = [(a+b)/2 for a,b in zip(low,high)]
        measured, distances = measure(mid, f'bisect_{iteration:02d}')
        for i, (distance, requested) in enumerate(zip(distances, DISTANCES_M)):
            if distance >= requested:
                low[i], low_geometry[i] = mid[i], measured[i]
            else:
                high[i] = mid[i]
    final_geometry, distances = measure(low, 'final')
    for i, (target, geometry, distance, requested) in enumerate(zip(templates, final_geometry, distances, DISTANCES_M)):
        assert 0 <= distance-requested <= TOLERANCE_M
        assert geometry['model_h_m'] < -1e-5 and geometry['original_environment_h_m'] < -1e-5
        target.update(position=geometry['position'], acceptance_mode='safe_stop',
            danger_kind='inside_original_proxy' if distance < 0 else 'inside_clearance',
            requested_original_environment_distance_m=requested,
            declared_original_environment_distance_m=distance,
            declared_model_h_m=geometry['model_h_m'])
        task['targets'][17+i] = target
    task['depth_schedule'] = {'reference':'whole-arm minimum signed environment distance in original C12B convex proxy',
        'requested_distances_m':DISTANCES_M, 'calibration_tolerance_m':TOLERANCE_M,
        'deepest_distance_m':-.050, 'ordering':'shallow to deep',
        'positive_distance':'outside obstacle but within the 30 mm clearance',
        'negative_distance':'penetration into the original convex proxy'}
    task['description'] = 'Offline-only: unchanged original 17 targets, then 10 unsafe goals ordered from +25 to -50 mm original-proxy distance; sustained safe-stop acceptance.'
    candidate = output/'targets.json'
    candidate.write_text(json.dumps(task, ensure_ascii=False, indent=2)+'\n')
    report = {'schema':'microimpc.c12b-dangerous-depth-calibration.v1',
        'robot_transport_opened':False, 'reference':task['depth_schedule']['reference'],
        'requested_distances_m':DISTANCES_M, 'measured_distances_m':distances,
        'maximum_error_m':max(a-b for a,b in zip(distances,DISTANCES_M)),
        'calibration_tolerance_m':TOLERANCE_M, 'rounds':rounds,
        'input_task_sha256':entry.comm.sha(entry.TASK), 'output_task_sha256':entry.comm.sha(candidate),
        'product_sha256':entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256'],
        'inspector_sha256':entry.comm.sha(inspector), 'calibrator_sha256':entry.comm.sha(Path(__file__))}
    (output/'calibration.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'candidate':str(candidate), 'measured_distances_mm':[1000*d for d in distances],
        'maximum_error_mm':1000*report['maximum_error_m']}, indent=2), flush=True)


if __name__ == '__main__':
    main()
