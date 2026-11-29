#!/usr/bin/env python3
"""Continuous offline 17+10 task; only dangerous goals use damping/QP20.

Uses the sealed damping library and saved seven-lane accelerated request.
Reconfiguration at the safe/danger boundary restores the exact committed
analytic q/v/a, reattaches the same provider, and is timed explicitly.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import run_c12b_damping_qp_iterations as iterations
from run_c12b_damping_latency import entry, environment, replace_once


def driver_source(source):
    source = iterations.driver_source(source)
    source = replace_once(source,
        'const experiment::DampingFeedbackCost d{damping.at("weight"),damping.at("acceleration_gain"),damping.at("velocity_gain")};\n'
        '        require(targets.size()==1 && unsafe_policy=="direct","damping test requires one direct target");',
        '''experiment::DampingFeedbackCost d{0,damping.at("acceleration_gain"),damping.at("velocity_gain")};
        require(targets.size()>=17 && targets.size()<=27 && unsafe_policy=="direct",
            "continuous task requires the original 17-goal prefix and at most ten direct dangerous goals");
        require(damping.at("weight")==.0001 && d.acceleration_gain==20 && d.velocity_gain==100,
            "fixed previously tested dangerous-target damping required");
        for(std::size_t i=0;i<targets.size();++i)
            require(targets[i].value("acceptance_mode",std::string("reach"))==(i<17?"reach":"safe_stop"),
                "task must retain the safe prefix followed by dangerous goals");''')
    source = replace_once(source,
        '''        require(!endpoint_safe[0] && targets[0].value("acceptance_mode",std::string("reach"))=="safe_stop",
            "damping experiment requires a geometrically unsafe endpoint");''',
        '''        report["phase_transitions"]=Json::array();
        report["damping_feedback_cost"]["activation"]="dangerous goals only; zero on original 17";''')
    source = replace_once(source,
        '(config.mpc.max_solver_iterations==8 || config.mpc.max_solver_iterations==12 || config.mpc.max_solver_iterations==20)',
        'config.mpc.max_solver_iterations==8')
    source = replace_once(source, 'config.cbf.prediction.near_stationary_cost_tolerance==.0002',
        'config.cbf.prediction.near_stationary_cost_tolerance==.0001')
    source = replace_once(source, '            double cycle_selection_ms=0;', '''            double cycle_selection_ms=0;
            if(dangerous && !d.enabled())
            {
                const auto transition_started=Clock::now();
                const auto q=controller.estimator().commandPosition();
                const auto v=controller.estimator().commandVelocity();
                const auto a=controller.estimator().commandAcceleration();
                d.weight=damping.at("weight");
                config.mpc.max_solver_iterations=20;
                config.cbf.prediction.near_stationary_cost_tolerance=.0002;
                {
                    experiment::DampingFeedbackCostScope danger_scope(d);
                    checked(controller.configure(config));
                    checked(controller.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
                }
                controller.estimator().setCommandState(q,v,a);
                controller.capturePredictionForAudit(true);
                require(state(controller)==initial,"phase transition changed committed analytic q/v/a");
                cycle_selection_ms=std::chrono::duration<double,std::milli>(Clock::now()-transition_started).count();
                report["phase_transitions"].push_back({{"target_index",index},{"global_cycle",report["trace"].size()},
                    {"before",initial},{"after",state(controller)},{"analytic_state_preserved",true},
                    {"duration_ms",cycle_selection_ms},{"included_in_first_cycle_work",true},
                    {"qp_warm_start_reset",true},{"max_solver_iterations",20},
                    {"damping_weight",d.weight},{"near_stationary_cost_tolerance",.0002}});
            }''')
    source = replace_once(source, '            for(int cycle=0;cycle<maximum && !cancelled;++cycle)',
        '''            segment["effective_policy"]={{"damping_weight",d.weight},
                {"max_solver_iterations",config.mpc.max_solver_iterations},
                {"near_stationary_cost_tolerance",config.cbf.prediction.near_stationary_cost_tolerance}};
            for(int cycle=0;cycle<maximum && !cancelled;++cycle)''')
    needle = '                report["trace"].back()["qp_result"]='
    source = replace_once(source, needle,
        '                report["trace"].back()["effective_policy"]=segment.at("effective_policy");\n'+needle)
    source = replace_once(source,
        '        report["simulation_clock_scope"]="16ms command propagation; no wall-time pacing, transport or deadline";',
        '        report["simulation_clock_scope"]="16ms absolute wall releases and analytic propagation; offline, no transport or hard deadline";')
    return source


def build(output, base):
    output.mkdir(parents=True, exist_ok=False)
    iterations.allowance.profile17.latency.build(output, base)
    generated = output/'source'
    (generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    (output/'profile17_request.json').write_bytes(iterations.allowance.profile17.PROFILE.read_bytes())
    with (output/'full27_build.log').open('w') as log:
        subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh'),'cmake','--build',str(output/'native'),'-j2'],
            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
    iterations.allowance.profile17.seal_identity(output)
    identity = json.loads((output/'identity.json').read_text())
    for p in (Path(__file__), ROOT/'tools/run_c12b_merit_allowance.py', ROOT/'tools/run_c12b_damping_qp_iterations.py',
              entry.TASK):
        identity['files'].append({'path':str(p.relative_to(ROOT)), 'sha256':entry.comm.sha(p)})
    (output/'identity.json').write_text(json.dumps(identity, indent=2)+'\n')


def run_case(output, base, label, count=27):
    case = output/label
    case.mkdir()
    task = entry.load_task()
    request = json.loads((output/'profile17_request.json').read_text())
    request.update(start=task['start'], targets=task['targets'][:count], output_json=str(case/'result.json'),
        robot_transport='disabled', unsafe_goal_policy='direct', stop_update_policy='once', original_geometry_policy='deferred',
        minimum_response_cycles=200, safe_stop_dwell_cycles=200, safe_stop_drift_rad=.0001,
        maximum_cycles_per_target=1000, nearest_stop_reserve_m=.0005,
        absolute_velocity_weight=0, absolute_acceleration_weight=0,
        damping_feedback_cost={'weight':.0001,'acceleration_gain':20.,'velocity_gain':100.},
        batch_execution_geometry=False, shadow_execution_geometry=False)
    (case/'request.json').write_text(json.dumps(request, ensure_ascii=False, indent=2)+'\n')
    print('start',label,'targets',count,'safe: original QP8 / no damping; dangerous: QP20 / damping / 200-cycle stop',flush=True)
    with (case/'native.log').open('w') as log:
        completed = subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT, env=environment(base/'overlay'), stdout=log, stderr=subprocess.STDOUT)
    result = json.loads((case/'result.json').read_text())
    record = {'case':str(case.relative_to(ROOT)), 'passed':result.get('passed',False), 'cycles':result.get('cycles',0),
        'accepted_targets':sum(s['accepted'] for s in result.get('segments',[])), 'returncode':completed.returncode,
        'failure':result.get('failure',''), 'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True)
    (case/'summary.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--base', type=Path, default=ROOT/'build-deps/c12b-damping-cost')
    parser.add_argument('--build-only', action='store_true')
    parser.add_argument('--run-existing', action='store_true')
    parser.add_argument('--safe-prefix-only', action='store_true')
    parser.add_argument('--label', default='full_once')
    args = parser.parse_args()
    output, base = args.output_dir.resolve(), args.base.resolve()
    if not args.run_existing: build(output,base)
    if not args.build_only:
        run_case(output,base,args.label,17 if args.safe_prefix_only else 27)


if __name__ == '__main__': main()
