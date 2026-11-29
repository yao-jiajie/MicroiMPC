#!/usr/bin/env python3
"""Reuse the saved 17-target accelerated configuration for dangerous targets.

All geometry/QP/scheduling options come from that exact request. Task-specific
unsafe-target acceptance and the previously tested physical limit scales stay.
The original damping library and all controller/hardware entries are unchanged.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_damping_latency as latency
from run_c12b_damping_latency import entry,environment,replace_once

PROFILE=ROOT/'example/python/output/c12b_openloop_accelerated/request.json'


def driver_source(source):
    source=latency.driver_source(source)
    source=replace_once(source,'#include "damping_feedback_cost.h"', '''#include "damping_feedback_cost.h"
#include "caller_affinity.h"
#include "cpu_residency.h"
#include "query_realtime.h"
#include "offline_cycle_policy.h"
#include "realtime_profile.h"''')
    needle='        checked(controller.configure(config));'
    source=replace_once(source,needle,'''        require(config.cbf.prediction.segment_samples==4 && config.mpc.max_solver_iterations==8 &&
            config.cbf.prediction.near_stationary_cost_tolerance==.0001 && config.mpc.hpipm_inset_tolerance_fraction==0 &&
            config.mpc.hpipm_primal_check_after==0 && config.mpc.hpipm_primal_polish_iterations==32,
            "native configuration differs from the declared 17-goal profile");
        const bool residency_enabled=experiment::lowLatencyProfile(request,"offline");
        const experiment::OfflineCyclePolicy cycle_policy(request);
        require(residency_enabled && cycle_policy.period_s==.016,"17-goal paced RR1/residency profile required");
        const auto execution_cpus=experiment::requestedQueryCpus(request);
        report["effective_profile17"]={{"horizon",config.mpc.horizon},{"segment_samples",config.cbf.prediction.segment_samples},
            {"max_solver_iterations",config.mpc.max_solver_iterations},{"near_stationary_cost_tolerance",config.cbf.prediction.near_stationary_cost_tolerance},
            {"hpipm_inset_tolerance_fraction",config.mpc.hpipm_inset_tolerance_fraction}};
''' + needle)
    needle='        const bool defer_warmup=nearest_enabled && !endpoint_safe.front();'
    source=replace_once(source,needle,'        std::optional<experiment::CallerAffinity> caller_affinity;\n'+needle)
    source=replace_once(source,'            for(int i=0;i<2;++i)checked(controller.prepareStep());', '''            for(int i=0;i<2;++i)
            {checked(controller.prepareStep());if(i==0)caller_affinity.emplace(request);}''')
    needle='        const int maximum=request.value("maximum_cycles_per_target",1250);'
    source=replace_once(source,needle,'''        experiment::CpuResidency residency(true,execution_cpus,600);
        experiment::QueryRealtimeSchedule realtime(request,request.at("query_workers").get<int>()-
            int(request.value("query_caller_participates",false)),"offline");
        experiment::AbsoluteCycleRelease releases(cycle_policy.period_s);
''' + needle)
    needle='                const auto online_started=Clock::now();'
    source=replace_once(source,needle,'                const auto release=releases.wait();\n'+needle)
    needle='                report["trace"].back()["latency"]={'
    source=replace_once(source,needle,'''                const double release_lateness=std::chrono::duration<double,std::milli>(online_started-release).count();
                report["trace"].back()["release_lateness_ms"]=release_lateness;
                report["trace"].back()["completion_from_release_ms"]=release_lateness+online_ms;
                report["trace"].back()["release_deadline_missed"]=release_lateness+online_ms>16;
''' + needle)
    needle='        report["online_timing_scope"]='
    source=replace_once(source,needle,'''        report["query_realtime"]=realtime.finish();
        report["cpu_residency"]=residency.finish();
        require(report["query_realtime"].at("effective_before_restore") && report["query_realtime"].at("restore_errors")==0,
            "RR1 profile was not effective or failed restoration");
        require(report["cpu_residency"].at("threads_joined") && !report["cpu_residency"].at("expired"),"residency did not finish normally");
''' + needle)
    return source


def build(output,base):
    output.mkdir(parents=True,exist_ok=False);latency.build(output,base)
    generated=output/'source';(generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    (output/'profile17_request.json').write_bytes(PROFILE.read_bytes())
    with (output/'profile17_build.log').open('w') as log:
        subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh'),'cmake','--build',str(output/'native'),'-j2'],
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    seal_identity(output)


def seal_identity(output):
    identity=json.loads((output/'identity.json').read_text());files=[ROOT/f['path'] for f in identity['files']]
    files += [Path(__file__),PROFILE,output/'profile17_request.json',*[ROOT/'tools/environment_bspline'/n for n in
        ('caller_affinity.h','cpu_residency.h','query_realtime.h','offline_cycle_policy.h','realtime_profile.h')]]
    identity['files']=[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,base,label,target,weight=.0001):
    case=output/label;case.mkdir();profile=json.loads((output/'profile17_request.json').read_text())
    task=entry.load_task()
    # The exact saved profile supplies the complete geometry and solver options.
    request=dict(profile)
    request.update(start=task['targets'][16]['position'],targets=[target],output_json=str(case/'result.json'),
        robot_transport='disabled',unsafe_goal_policy='direct',stop_update_policy='once',original_geometry_policy='deferred',
        minimum_response_cycles=30,safe_stop_dwell_cycles=20,safe_stop_drift_rad=.0001,
        nearest_stop_reserve_m=.0005,absolute_velocity_weight=0,absolute_acceleration_weight=0,
        damping_feedback_cost={'weight':weight,'acceleration_gain':20.,'velocity_gain':100.},
        batch_execution_geometry=False,shadow_execution_geometry=False)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'profile17: 4N, QP8, seven RR1, residency, 16 ms releases','damping',weight,flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text())
    record={'case':str(case.relative_to(ROOT)),'passed':data.get('passed',False),'cycles':data.get('cycles',0),
        'failure':data.get('failure',''),'returncode':result.returncode,'weight':weight,
        'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True);return record


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost');args=p.parse_args()
    output=args.output_dir.resolve();base=args.base.resolve();build(output,base)
    suite={'source_profile':str(PROFILE.relative_to(ROOT)),'source_profile_sha256':entry.comm.sha(PROFILE),'trials':[]}
    targets=[t for t in entry.load_task()['targets'] if t['name'] in ('danger_25','danger_27')]
    for label,weight in [('baseline',0.),('damping',.0001)]:
        for target in targets:
            suite['trials'].append(run_case(output,base,label+'_'+target['name'],target,weight))
            (output/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
