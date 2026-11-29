#!/usr/bin/env python3
"""Continuous 27-goal run using the previously validated dense safe prefix.

Retains the seven-lane scheduling/geometry accelerations. Uses 16 samples
per prediction segment because the older 4N request failed the unchanged
1 ms executed-segment gate even before reaching a dangerous target.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_full27_damping as full
from run_c12b_damping_latency import entry, environment, replace_once

SAFE_PROFILE=ROOT/'build-deps/c12b-dangerous-goals/provider-online/full_once/request.json'


def driver_source(source):
    source=full.driver_source(source)
    source=replace_once(source,'config.cbf.prediction.segment_samples==4 && config.mpc.max_solver_iterations==8',
        'config.cbf.prediction.segment_samples==16 && config.mpc.max_solver_iterations==12')
    source=replace_once(source,
        'config.cbf.prediction.near_stationary_cost_tolerance==.0001 && config.mpc.hpipm_inset_tolerance_fraction==0',
        'config.cbf.prediction.near_stationary_cost_tolerance==.001 && config.mpc.hpipm_inset_tolerance_fraction==.01')
    return source


def build(output,base):
    output.mkdir(parents=True,exist_ok=False)
    full.iterations.allowance.profile17.latency.build(output,base)
    (output/'source/main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    (output/'profile17_request.json').write_bytes(full.iterations.allowance.profile17.PROFILE.read_bytes())
    (output/'safe17_request.json').write_bytes(SAFE_PROFILE.read_bytes())
    with (output/'dense_build.log').open('w') as log:
        subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh'),'cmake','--build',str(output/'native'),'-j2'],
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    full.iterations.allowance.profile17.seal_identity(output)
    identity=json.loads((output/'identity.json').read_text())
    for p in (Path(__file__),Path(full.__file__),ROOT/'tools/run_c12b_merit_allowance.py',
            ROOT/'tools/run_c12b_damping_qp_iterations.py',entry.TASK,SAFE_PROFILE,output/'safe17_request.json'):
        identity['files'].append({'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)})
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,base,label,count=27):
    case=output/label;case.mkdir()
    task=entry.load_task()
    request=json.loads((output/'profile17_request.json').read_text())
    safe=json.loads((output/'safe17_request.json').read_text())
    # Exactly the previously validated safe-prefix numerical options; scheduler
    # and parallel kernels remain the saved accelerated profile.
    for key in ('segment_samples','max_solver_iterations','near_stationary_cost_tolerance',
        'hpipm_inset_tolerance_fraction','correction_projection_iterations','nonlinear_restoration_steps',
        'restoration_cost_increase_fraction'):
        request[key]=safe[key]
    request.update(start=task['start'],targets=task['targets'][:count],output_json=str(case/'result.json'),
        robot_transport='disabled',unsafe_goal_policy='direct',stop_update_policy='once',original_geometry_policy='deferred',
        minimum_response_cycles=200,safe_stop_dwell_cycles=200,safe_stop_drift_rad=.0001,
        maximum_cycles_per_target=1000,nearest_stop_reserve_m=.0005,
        absolute_velocity_weight=0,absolute_acceleration_weight=0,
        damping_feedback_cost={'weight':.0001,'acceleration_gain':20.,'velocity_gain':100.},
        batch_execution_geometry=False,shadow_execution_geometry=False)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'targets',count,'16N; safe QP12/no damping; dangerous QP20/damping/200-cycle stop',flush=True)
    with (case/'native.log').open('w') as log:
        completed=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((case/'result.json').read_text())
    record={'case':str(case.relative_to(ROOT)),'passed':result.get('passed',False),'cycles':result.get('cycles',0),
        'accepted_targets':sum(s['accepted'] for s in result.get('segments',[])), 'returncode':completed.returncode,
        'failure':result.get('failure',''),'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True)
    (case/'summary.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    return record


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost')
    p.add_argument('--run-existing',action='store_true');p.add_argument('--safe-prefix-only',action='store_true')
    p.add_argument('--label',default='full_once')
    args=p.parse_args();output,base=args.output_dir.resolve(),args.base.resolve()
    if not args.run_existing:build(output,base)
    run_case(output,base,args.label,17 if args.safe_prefix_only else 27)


if __name__=='__main__':main()
