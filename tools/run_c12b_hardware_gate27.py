#!/usr/bin/env python3
"""Offline 17+10 using the successful cabinet group's acceptance boundaries.

Collision acceptance stays inside the existing 4N prediction path. The 1 ms
execution loop checks analytic physical states only. Original convex geometry
is audited after the complete run. No cabinet connection is possible here.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_full27_damping_budget as budget
from run_c12b_damping_latency import entry,environment,replace_once

HARDWARE=ROOT/'example/python/output/c12b_all_goals/20261119_172326_883343'


def driver_source(source):
    source=replace_once(source,
        'config.cbf.prediction.near_stationary_cost_tolerance==.001 && config.mpc.hpipm_inset_tolerance_fraction==.01',
        'config.cbf.prediction.near_stationary_cost_tolerance==.0001 && config.mpc.hpipm_inset_tolerance_fraction==0')
    start=source.index('                if(batch_execution)\n                {\n                    execution_requests.clear();')
    end=source.index('                for(int ms=1;ms<=16;++ms)\n                {\n                    const double t=ms*.001;reference::MirFrame f;',start)
    source=source[:start]+source[end:]
    start=source.index('                    const auto query_started=Clock::now();')
    end=source.index('                    observation.maximum_velocity=',start)
    source=source[:start]+'''                    const auto physical=safety::checkAnalyticState(limits,f.position,f.velocity,f.acceleration,f.jerk);
                    require(physical.valid,"1 ms physical-state gate: "+physical.message());
                    const Geometry g;  // No distance query at the execution samples.
'''+source[end:]
    source=replace_once(source,
        '                observation.minimum_model_h=observation.minimum_original_environment_h=observation.minimum_original_self_h=INFINITY;',
        '''                observation.minimum_prediction_h=out.min_geometry_h;
                require(std::isfinite(out.min_geometry_h) && out.min_geometry_h>=-tolerance,
                    "accepted 4N prediction lacks valid geometry clearance");''')
    for line in (
        '                    observation.minimum_model_h=std::min(observation.minimum_model_h,g.model);\n',
        '                    observation.minimum_original_environment_h=std::min(observation.minimum_original_environment_h,g.environment);\n',
        '                    observation.minimum_original_self_h=std::min(observation.minimum_original_self_h,g.self);\n'):
        source=replace_once(source,line,'')
    source=source.replace('observation.complete_dense_audit','observation.complete_physical_samples')
    source=replace_once(source,'{"executed_minimum_model_h_m",observation.minimum_model_h}',
        '{"accepted_prediction_minimum_h_m",observation.minimum_prediction_h}')
    source=replace_once(source,'<<" h "<<end_geometry.model','<<" prediction_h "<<out.min_geometry_h')
    source=source.replace('"dense_audit"','"physical_sampling"')
    source=replace_once(source,
        'inline_original_geometry?"dual model sampled checks before commit":"sphere/field + SHUA sampled checks before commit; original geometry deferred"',
        '"1 ms physical states only; geometry accepted at 4N prediction samples; original geometry audited after run"')
    source=replace_once(source,
        'selection + MIR/MPC + analytic limits + 16 model samples + commit/settling; excludes warmup, FK diagnostics, JSON/CSV and original audits; first cycle includes target preparation',
        'target preparation + MIR/MPC with 4N geometry + analytic limits + 16 physical-state checks + commit/settling; excludes warmup, FK diagnostics, JSON/CSV and original audits')
    source=replace_once(source,'        report["stop_updates"]=Json::array();',
        '''        report["validation_policy"]={{"prediction_geometry_samples_per_segment",4},
            {"execution_physical_sample_period_s",.001},{"execution_geometry_queries_per_cycle",0},
            {"execution_geometry_veto",false},{"original_geometry_audit","after_run"},
            {"stop_geometry_evidence","accepted 4N prediction; original convex post-audit"}};
        report["stop_updates"]=Json::array();''')
    source=replace_once(source,'        require(!batch_execution || !inline_original_geometry,"batch execution requires deferred original audit");',
        '        require(!batch_execution && !shadow_execution && !inline_original_geometry,"physical-only execution checks require deferred geometry audit");')
    return source


def stop_header(source):
    source=replace_once(source,
        'double minimum_model_h = 0, minimum_original_environment_h = 0, minimum_original_self_h = 0;',
        'double minimum_prediction_h = 0;')
    source=source.replace('complete_dense_audit','complete_physical_samples')
    source=replace_once(source,
        '''                std::isfinite(o.minimum_model_h) && o.minimum_model_h >= -tolerance_ &&
                !std::isnan(o.minimum_original_environment_h) && o.minimum_original_environment_h >= -tolerance_ &&
                !std::isnan(o.minimum_original_self_h) && o.minimum_original_self_h >= -tolerance_;''',
        '                std::isfinite(o.minimum_prediction_h) && o.minimum_prediction_h >= -tolerance_;')
    return source.replace('Only a sustained, fully audited safe stop completes it.',
        'Kinematic dwell uses physical samples and accepted prediction clearance; original geometry is audited after the run.')


def build(output,parent):
    identity=budget.verify(parent)
    output.mkdir(parents=True,exist_ok=False);generated=output/'source';generated.mkdir()
    for name in ('nearest_safe_stop.h','CMakeLists.txt'):
        (generated/name).write_bytes((parent/'source'/name).read_bytes())
    (generated/'safe_stop.h').write_text(stop_header((parent/'source/safe_stop.h').read_text()))
    (generated/'main.cpp').write_text(driver_source((parent/'source/main.cpp').read_text()))
    for name in ('profile17_request.json','safe17_request.json'):
        (output/name).write_bytes((parent/name).read_bytes())
    (output/'hardware_request.json').write_bytes((HARDWARE/'request.json').read_bytes())
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    old={parent/'native/c12b_dangerous_goals',parent/'profile17_request.json',parent/'safe17_request.json'}
    files=[ROOT/f['path'] for f in identity['files'] if ROOT/f['path'] not in old and (ROOT/f['path']).parent!=parent/'source']
    files += [Path(__file__),*sorted(generated.iterdir()),native/'c12b_dangerous_goals',
        output/'profile17_request.json',output/'safe17_request.json',output/'hardware_request.json',
        HARDWARE/'request.json',HARDWARE/'result.json']
    identity['files']=[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]
    identity['parent_identity']={'path':str((parent/'identity.json').relative_to(ROOT)),
        'sha256':entry.comm.sha(parent/'identity.json')}
    identity['hardware_baseline']=str(HARDWARE.relative_to(ROOT))
    identity['comparison_variable']='successful cabinet numerical profile; 4N geometry + 1 ms physical checks + deferred original audit'
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,label):
    identity=budget.verify(output);case=output/label;case.mkdir()
    request=json.loads((output/'hardware_request.json').read_text());task=entry.load_task()
    assert request['start']==task['start']
    assert all(a['name']==b['name'] and a['position']==b['position'] for a,b in zip(request['targets'],task['targets']))
    request.update(targets=task['targets'],output_json=str(case/'result.json'),robot_transport='disabled',
        runtime_profile='openloop_low_latency',offline_period_s=.016,original_audit_mode='deferred',
        unsafe_goal_policy='direct',stop_update_policy='once',original_geometry_policy='deferred',
        settle_position_rad=.0001,settle_velocity_rad_s=.0002,settle_acceleration_rad_s2=.001,settle_cycles=5,
        maximum_cycles_per_target=1250,minimum_response_cycles=200,safe_stop_dwell_cycles=200,safe_stop_drift_rad=.0001,
        nearest_stop_reserve_m=.0005,absolute_velocity_weight=0,absolute_acceleration_weight=0,
        damping_feedback_cost={'weight':.001,'acceleration_gain':20.,'velocity_gain':100.},
        dangerous_max_solver_iterations=40,dangerous_maximum_cycles_per_target=2000,
        batch_execution_geometry=False,shadow_execution_geometry=False)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    base=ROOT/identity['base_directory']
    print('start',label,'27 continuous goals; hardware 4N acceptance; 1 ms physical checks only; original convex post-audit',flush=True)
    with (case/'native.log').open('w') as log:
        completed=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((case/'result.json').read_text())
    record={'case':str(case.relative_to(ROOT)),'passed':result['passed'],'cycles':result['cycles'],
        'accepted_targets':sum(s['accepted'] for s in result.get('segments',[])),'returncode':completed.returncode,
        'failure':result.get('failure',''),'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True)
    (case/'summary.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-full27-4n')
    p.add_argument('--run-existing',action='store_true');p.add_argument('--label',default='full_once')
    args=p.parse_args();output,parent=args.output_dir.resolve(),args.parent.resolve()
    if not args.run_existing:build(output,parent)
    run_case(output,args.label)


if __name__=='__main__':main()
