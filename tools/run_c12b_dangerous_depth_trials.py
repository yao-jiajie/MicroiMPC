#!/usr/bin/env python3
"""Offline isolated depth trials from the same safe original-goal-17 rest state.

Each depth is attempted even if an earlier depth fails. These independent
diagnostics do not represent continuous execution of the complete 27-goal task.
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
from audit_command_limits import audit_command_limits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    task = entry.load_task()
    binary = entry.ensure_native()
    base = entry.prepare(output, task, tail_only=True)
    profile = json.loads((ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json').read_text())
    limits = profile['limits']
    physical_limits = {'dof':6, 'q_min':limits['position_min'], 'q_max':limits['position_max'],
        'v_max':[.5*x for x in limits['velocity_max']], 'a_max':limits['acceleration_max'],
        'jerk_max':limits['jerk_max']}
    results, endpoints = [], []
    identity = {'entry_sha256':entry.comm.sha(ROOT/'example/python/c12b_dangerous_goals.py'),
        'task_sha256':entry.comm.sha(entry.TASK),
        'original_task_sha256':entry.comm.sha(entry.original.TASK),
        'helper':json.loads((entry.BUILD/'identity.json').read_text())}
    for target in task['targets'][17:]:
        case = output/target['name']
        case.mkdir()
        request = copy.deepcopy(base)
        request.update(targets=[target], diagnostic_purpose='isolated depth response from original goal 17 at rest')
        (case/'request.json').write_text(json.dumps(request, ensure_ascii=False, indent=2)+'\n')
        (case/'build_identity.json').write_text(json.dumps(identity, indent=2)+'\n')
        print(f"Testing {target['name']}: {1000*target['requested_original_environment_distance_m']:+g} mm", flush=True)
        with (case/'native.log').open('w') as log:
            process = subprocess.run([str(binary), str(case/'request.json'), str(case)],
                env=entry.comm.runtime_environment(), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        result = json.loads((case/'result.json').read_text())
        assert not result['robot_transport_opened']
        endpoint = result['endpoint_geometry'][0]
        assert endpoint['position'] == target['position']
        endpoints.append(endpoint)
        physical = None
        if result.get('trace'):
            physical = audit_command_limits(dict(result,
                initial_state={'q':base['start'],'v':[0.]*6,'a':[0.]*6},
                control_period_s=.016, joint_limits=physical_limits))
        window = result.get('trace', [])[-20:]
        record = {'name':target['name'], 'requested_distance_m':target['requested_original_environment_distance_m'],
            'measured_distance_m':endpoint['original_environment_h_m']+.030,
            'passed':result['passed'], 'returncode':process.returncode, 'failure':result.get('failure',''),
            'cycles':result.get('cycles',len(result.get('trace',[]))),
            'continuous_time_physical_limits':physical, 'dense_audit':result.get('dense_audit'),
            'last20_max_velocity_rad_s':max((x['executed_maximum_velocity_rad_s'] for x in window),default=None),
            'last20_max_acceleration_rad_s2':max((x['executed_maximum_acceleration_rad_s2'] for x in window),default=None),
            'last20_max_drift_rad':max((x['position_drift_rad'] for x in window),default=None),
            'case':str(case.relative_to(ROOT)), 'result_sha256':entry.comm.sha(case/'result.json'),
            'request_sha256':entry.comm.sha(case/'request.json'),
            'trajectory_sha256':entry.comm.sha(case/'actual_1ms.csv') if (case/'actual_1ms.csv').exists() else None}
        if result.get('segments'):
            record['nearest_safe_stop']=result['segments'][0].get('nearest_safe_stop')
            record['execution_goal_rad']=result['segments'][0].get('execution_goal_rad')
            record['execution_goal_error_rad_diagnostic']=result['segments'][0].get('execution_goal_error_rad')
        results.append(record)
        print(json.dumps({k:record[k] for k in ('name','passed','cycles','failure')},ensure_ascii=False),flush=True)
        (output/'progress.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    entry.validate_depth_schedule(task, endpoints)
    report = {'schema':'microimpc.c12b-isolated-depth-trials.v1','robot_transport_opened':False,
        'scope':'ten independent offline trials; each resets to original goal 17 at rest; not full-task completion',
        'all_depths_tested':True, 'passed':all(r['passed'] for r in results),
        'accepted_count':sum(r['passed'] for r in results), 'total':10, 'initial_position_rad':base['start'],
        'maximum_cycles_per_target':1000, 'identity':identity, 'trials':results,
        'unsafe_goal_policy':base['unsafe_goal_policy'],
        'runner_sha256':entry.comm.sha(Path(__file__))}
    (output/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'all_depths_tested':True,'accepted_count':report['accepted_count'],'total':10},indent=2))


if __name__ == '__main__':
    main()
