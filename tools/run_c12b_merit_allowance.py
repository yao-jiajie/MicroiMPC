#!/usr/bin/env python3
"""Single-parameter cost-allowance trial under the saved 17-goal profile.

Only near_stationary_cost_tolerance changes. Original goals, MIR, damping,
geometric tolerance, physical bounds, and QP settings remain fixed. A longer
observation run changes only the dwell window and its diagnostic cycle cap.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import run_c12b_profile17_damping as profile17
from run_c12b_damping_latency import entry, environment, replace_once


def driver_source(source):
    source = profile17.driver_source(source)
    return replace_once(source,
        'config.cbf.prediction.near_stationary_cost_tolerance==.0001',
        '''std::isfinite(config.cbf.prediction.near_stationary_cost_tolerance) &&
            config.cbf.prediction.near_stationary_cost_tolerance>=.0001 &&
            config.cbf.prediction.near_stationary_cost_tolerance<=.001''')


def build(output, base):
    output.mkdir(parents=True, exist_ok=False)
    profile17.latency.build(output, base)
    generated = output/'source'
    (generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    (output/'profile17_request.json').write_bytes(profile17.PROFILE.read_bytes())
    with (output/'allowance_build.log').open('w') as log:
        subprocess.run(['bash', str(ROOT/'build-deps/run_microimpc.sh'), 'cmake', '--build',
                        str(output/'native'), '-j2'], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
    profile17.seal_identity(output)
    identity = json.loads((output/'identity.json').read_text())
    identity['files'].append({'path': str(Path(__file__).relative_to(ROOT)), 'sha256': entry.comm.sha(Path(__file__))})
    (output/'identity.json').write_text(json.dumps(identity, indent=2)+'\n')


def run_case(output, base, label, target, tolerance, dwell=20):
    case = output/label
    case.mkdir()
    request = json.loads((output/'profile17_request.json').read_text())
    task = entry.load_task()
    request.update(start=task['targets'][16]['position'], targets=[target], output_json=str(case/'result.json'),
        robot_transport='disabled', unsafe_goal_policy='direct', stop_update_policy='once', original_geometry_policy='deferred',
        minimum_response_cycles=30 if dwell==20 else 200, safe_stop_dwell_cycles=dwell, safe_stop_drift_rad=.0001,
        nearest_stop_reserve_m=.0005, absolute_velocity_weight=0, absolute_acceleration_weight=0,
        damping_feedback_cost={'weight': .0001, 'acceleration_gain': 20., 'velocity_gain': 100.},
        batch_execution_geometry=False, shadow_execution_geometry=False, near_stationary_cost_tolerance=tolerance)
    if dwell==200:
        request['maximum_cycles_per_target'] = 1000
    (case/'request.json').write_text(json.dumps(request, ensure_ascii=False, indent=2)+'\n')
    print('start', label, 'cost allowance', tolerance, 'dwell', dwell, flush=True)
    with (case/'native.log').open('w') as log:
        result = subprocess.run([str(output/'native/c12b_dangerous_goals'), str(case/'request.json'), str(case)],
            cwd=ROOT, env=environment(base/'overlay'), stdout=log, stderr=subprocess.STDOUT)
    data = json.loads((case/'result.json').read_text())
    record = {'case': str(case.relative_to(ROOT)), 'passed': data.get('passed', False), 'cycles': data.get('cycles', 0),
        'failure': data.get('failure', ''), 'returncode': result.returncode, 'cost_allowance': tolerance, 'dwell': dwell,
        'result_sha256': entry.comm.sha(case/'result.json')}
    print(json.dumps(record, ensure_ascii=False), flush=True)
    return record


def run_trials(output, base):
    targets = {t['name']: t for t in entry.load_task()['targets'] if t['name'] in ('danger_25', 'danger_27')}
    suite = {'source_profile': str(profile17.PROFILE.relative_to(ROOT)),
        'source_profile_sha256': entry.comm.sha(output/'profile17_request.json'), 'trials': [], 'selected_cost_allowance': None}

    def record(label, name, tolerance, dwell=20):
        trial = run_case(output, base, label, targets[name], tolerance, dwell)
        suite['trials'].append(trial)
        (output/'summary.json').write_text(json.dumps(suite, ensure_ascii=False, indent=2)+'\n')
        return trial

    # Same-build check of the exact rejection before testing any relaxation.
    record('original_allowance_danger_27', 'danger_27', .0001)
    for label, tolerance in [('allowance0002', .0002), ('allowance0005', .0005), ('allowance001', .001)]:
        deep = record(label+'_danger_27', 'danger_27', tolerance)
        if not deep['passed']:
            continue
        other = record(label+'_danger_25', 'danger_25', tolerance)
        if not other['passed']:
            continue
        suite['selected_cost_allowance'] = tolerance
        (output/'summary.json').write_text(json.dumps(suite, ensure_ascii=False, indent=2)+'\n')
        for name in targets:
            repeat = record('repeat_'+name, name, tolerance)
            if not repeat['passed']:
                raise RuntimeError('same-profile repeat did not stop; retain failure evidence')
        for name in targets:
            extended = record('hold200_'+name, name, tolerance, dwell=200)
            if not extended['passed']:
                raise RuntimeError('extended stop observation failed; retain evidence')
        break


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir', type=Path, required=True)
    p.add_argument('--base', type=Path, default=ROOT/'build-deps/c12b-damping-cost')
    args = p.parse_args()
    output, base = args.output_dir.resolve(), args.base.resolve()
    build(output, base)
    run_trials(output, base)


if __name__ == '__main__':
    main()
