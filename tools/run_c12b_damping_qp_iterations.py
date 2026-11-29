#!/usr/bin/env python3
"""Compare QP caps 8/12/20 while keeping the damping and 17-goal profile fixed.

Every run uses the same 200-cycle stop observation and 1000-cycle diagnostic
limit. The cost allowance is fixed at 2e-4, with all physical/geometry gates
unchanged. Only the native QP iteration cap differs across matrix entries.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_merit_allowance as allowance
from run_c12b_damping_latency import entry,environment,replace_once


def driver_source(source):
    source=allowance.driver_source(source)
    source=replace_once(source,'config.mpc.max_solver_iterations==8',
        '(config.mpc.max_solver_iterations==8 || config.mpc.max_solver_iterations==12 || config.mpc.max_solver_iterations==20)')
    source=replace_once(source,'''std::isfinite(config.cbf.prediction.near_stationary_cost_tolerance) &&
            config.cbf.prediction.near_stationary_cost_tolerance>=.0001 &&
            config.cbf.prediction.near_stationary_cost_tolerance<=.001''',
        'config.cbf.prediction.near_stationary_cost_tolerance==.0002')
    needle='                report["trace"].back()["damping_moments"]='
    source=replace_once(source,needle,'''                report["trace"].back()["qp_result"]={{"solver_status",plan->solver_status},
                    {"solver_converged",plan->solver_converged},{"solver_iterations",plan->solver_iterations},
                    {"projected_geometry_correction",plan->projected_geometry_correction}};
''' + needle)
    return source


def build(output,base):
    output.mkdir(parents=True,exist_ok=False)
    allowance.profile17.latency.build(output,base)
    generated=output/'source'
    (generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    (output/'profile17_request.json').write_bytes(allowance.profile17.PROFILE.read_bytes())
    with (output/'iterations_build.log').open('w') as log:
        subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh'),'cmake','--build',str(output/'native'),'-j2'],
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    allowance.profile17.seal_identity(output)
    identity=json.loads((output/'identity.json').read_text())
    for p in (Path(__file__),ROOT/'tools/run_c12b_merit_allowance.py'):
        identity['files'].append({'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)})
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,base,label,target,cap):
    case=output/label;case.mkdir()
    request=json.loads((output/'profile17_request.json').read_text())
    request.update(start=entry.load_task()['targets'][16]['position'],targets=[target],output_json=str(case/'result.json'),
        robot_transport='disabled',unsafe_goal_policy='direct',stop_update_policy='once',original_geometry_policy='deferred',
        minimum_response_cycles=200,safe_stop_dwell_cycles=200,safe_stop_drift_rad=.0001,
        maximum_cycles_per_target=1000,nearest_stop_reserve_m=.0005,
        absolute_velocity_weight=0,absolute_acceleration_weight=0,
        damping_feedback_cost={'weight':.0001,'acceleration_gain':20.,'velocity_gain':100.},
        batch_execution_geometry=False,shadow_execution_geometry=False,
        near_stationary_cost_tolerance=.0002,max_solver_iterations=cap)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'QP cap',cap,'dwell 200, allowance 2e-4, original damping',flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text())
    trial={'case':str(case.relative_to(ROOT)),'passed':data.get('passed',False),'cycles':data.get('cycles',0),
        'failure':data.get('failure',''),'returncode':result.returncode,'qp_cap':cap,
        'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(trial,ensure_ascii=False),flush=True)
    return trial


def run_trials(output,base):
    task=entry.load_task();targets={t['name']:t for t in task['targets'] if t['name'] in ('danger_25','danger_27')}
    suite={'source_profile':str(allowance.profile17.PROFILE.relative_to(ROOT)),
        'source_profile_sha256':entry.comm.sha(output/'profile17_request.json'),
        'comparison_variable':'max_solver_iterations','fixed_cost_allowance':.0002,'fixed_dwell_cycles':200,'trials':[]}
    for name in ('danger_27','danger_25'):
        for cap in (8,12,20):
            trial=run_case(output,base,f'qp{cap}_'+name,targets[name],cap)
            suite['trials'].append(trial)
            (output/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')
    # Reproduce successful larger-cap outcomes once; preserve failures too.
    for prior in list(suite['trials']):
        if prior['qp_cap']==8 or not prior['passed']:continue
        name=next(n for n in targets if prior['case'].endswith(n))
        trial=run_case(output,base,f'repeat_qp{prior["qp_cap"]}_'+name,targets[name],prior['qp_cap'])
        suite['trials'].append(trial)
        (output/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost')
    args=p.parse_args();output,base=args.output_dir.resolve(),args.base.resolve()
    build(output,base);run_trials(output,base)


if __name__=='__main__':main()
