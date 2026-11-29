#!/usr/bin/env python3
"""Bounded latency trials of the sealed QP20/combined-merit task."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_merit_qp20 as base
from run_c12b_damping_latency import entry,environment,replace_once


def driver_source(source):
    source=replace_once(source,'#include "merit_globalization.h"',
        '#include "merit_globalization.h"\n#include "query_thread_stats.h"')
    source=replace_once(source,'        MicroiMPC controller;checked(controller.loadRobotModel(request.at("arm_urdf")));',
        '''        auto controller=std::make_unique<MicroiMPC>();checked(controller->loadRobotModel(request.at("arm_urdf")));''')
    source=source.replace('controller.','controller->').replace('state(controller)','state(*controller)')
    needle='        auto config=experiment::targetSequenceConfig(request);'
    source=replace_once(source,needle,needle+'''
        const bool prebuild=request.value("latency_prebuild_phase",false);
        config.mpc.hpipm_riccati_metric=request.value("latency_riccati_metric",false);
        const std::size_t benchmark_limit=request.value("latency_benchmark_commits",0);
        report["latency_experiment"]={{"prebuild_phase",prebuild},{"riccati_metric",config.mpc.hpipm_riccati_metric},
            {"benchmark_commits",benchmark_limit},{"native_qp_cap",20},{"hardware",false}};''')
    needle='        controller->capturePredictionForAudit(true);\n        if(request.value("inspect_only",false))'
    source=replace_once(source,needle,'''        std::unique_ptr<MicroiMPC> prepared_danger;
        double phase_prepare_ms=0;
        if(prebuild)
        {
            const auto began=Clock::now();
            prepared_danger=std::make_unique<MicroiMPC>();
            checked(prepared_danger->loadRobotModel(request.at("arm_urdf")));
            prepared_danger->model().setJointLimit(limits);
            auto future=config;future.mpc.max_solver_iterations=20;
            future.cbf.prediction.near_stationary_cost_tolerance=.0002;
            auto cost=d;cost.weight=damping.at("weight");
            {
                experiment::DampingFeedbackCostScope scope(cost);
                checked(prepared_danger->configure(future));
                checked(prepared_danger->loadScene(request.at("scene_dir"),options));
                checked(prepared_danger->setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
            }
            prepared_danger->capturePredictionForAudit(true);
            phase_prepare_ms=std::chrono::duration<double,std::milli>(Clock::now()-began).count();
        }
        report["latency_experiment"]["startup_phase_preparation_ms"]=phase_prepare_ms;
''' +needle)
    needle='''                    checked(controller->configure(config));
                    checked(controller->setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));'''
    source=replace_once(source,needle,'''                    if(prebuild)
                    {
                        require(bool(prepared_danger),"missing prepared dangerous controller");
                        controller.swap(prepared_danger); // keep previous resources alive until after the run
                    }
                    else
                    {
                        checked(controller->configure(config));
                        checked(controller->setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));
                    }''')
    needle='                const auto online_started=Clock::now();'
    source=replace_once(source,needle,needle+'''
                const auto usage_before=experiment::QueryThreadStats::read();
                timespec cpu_begin{};require(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu_begin)==0,"caller CPU clock");''')
    needle='                const double online_ms=std::chrono::duration<double,std::milli>(Clock::now()-online_started).count()+'
    source=replace_once(source,needle,'''                const auto usage=experiment::QueryThreadStats::read()-usage_before;
                timespec cpu_end{};require(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu_end)==0,"caller CPU clock");
                const double cpu_ms=1000*(cpu_end.tv_sec-cpu_begin.tv_sec)+1e-6*(cpu_end.tv_nsec-cpu_begin.tv_nsec);
''' +needle)
    needle='                report["trace"].back()["latency"]={'
    source=replace_once(source,needle,'''                report["trace"].back()["latency_detail"]={{"caller_cpu_ms",cpu_ms},
                    {"caller_minor_faults",usage.minor_faults},{"caller_major_faults",usage.major_faults},
                    {"caller_voluntary_switches",usage.voluntary},{"caller_involuntary_switches",usage.involuntary},
                    {"pool_minor_faults",pool_after.minor_faults-pool_before.minor_faults},
                    {"pool_major_faults",pool_after.major_faults-pool_before.major_faults},
                    {"pool_critical_cpu_ms",1000*(pool_after.critical_cpu-pool_before.critical_cpu)},
                    {"geometry_projection_ms",hp_after.geometry_projection_ms-hp_before.geometry_projection_ms},
                    {"geometry_projection_calls",hp_after.geometry_projection_calls-hp_before.geometry_projection_calls},
                    {"ipm_calls",hp_after.ipm_calls-hp_before.ipm_calls},
                    {"constraint_refinements",hp_after.constraint_refinements-hp_before.constraint_refinements}};
''' +needle)
    needle='                if(dangerous ? safe_stopped : settled>=exact_dwell) {accepted=true;break;}'
    source=replace_once(source,needle,'''                if(benchmark_limit && report["trace"].size()>=benchmark_limit)
                {report["failure"]="planned latency benchmark prefix finished";break;}
''' +needle)
    return source


def build(output,parent):
    identity=base.verify(parent);base.verify(ROOT/identity['parent_identity']['path'].rsplit('/',1)[0])
    output.mkdir(parents=True,exist_ok=False);generated=output/'source';generated.mkdir()
    for name in ('safe_stop.h','nearest_safe_stop.h','CMakeLists.txt'):(generated/name).write_bytes((parent/'source'/name).read_bytes())
    (generated/'main.cpp').write_text(driver_source((parent/'source/main.cpp').read_text()))
    (output/'baseline_request.json').write_bytes((parent/'full_once/request.json').read_bytes())
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    files=[Path(__file__),*generated.iterdir(),native/'c12b_dangerous_goals',output/'baseline_request.json']
    manifest={'parent_identity':{'path':str((parent/'identity.json').relative_to(ROOT)),'sha256':entry.comm.sha(parent/'identity.json')},
        'runtime_overlay':identity['runtime_overlay'],'base_product_sha256':identity['base_product_sha256'],
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output,label,prebuild,metric,limit):
    identity=base.verify(output);case=output/label;case.mkdir()
    request=json.loads((output/'baseline_request.json').read_text())
    request.update(output_json=str(case/'result.json'),latency_prebuild_phase=prebuild,
        latency_riccati_metric=metric,latency_benchmark_commits=limit)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'prebuild',prebuild,'metric',metric,'prefix limit',limit,flush=True)
    with (case/'native.log').open('w') as log:
        r=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(ROOT/identity['runtime_overlay']),stdout=log,stderr=subprocess.STDOUT)
    d=json.loads((case/'result.json').read_text())
    values=[t['full_online_ms'] for t in d['cycle_attempts']]
    summary={'passed':d['passed'],'cycles':d['cycles'],'accepted_targets':sum(s['accepted'] for s in d['segments']),
        'failure':d.get('failure',''),'returncode':r.returncode,'result_sha256':entry.comm.sha(case/'result.json'),
        'mean_work_ms':sum(values)/len(values) if values else None,'maximum_work_ms':max(values) if values else None}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-merit-qp20');p.add_argument('--run-existing',action='store_true')
    p.add_argument('--build-only',action='store_true');p.add_argument('--label',default='prefix_baseline')
    p.add_argument('--prebuild',action='store_true');p.add_argument('--metric',action='store_true');p.add_argument('--limit',type=int,default=2050)
    a=p.parse_args();out=a.output_dir.resolve()
    if not a.run_existing:build(out,a.parent.resolve())
    if not a.build_only:run_case(out,a.label,a.prebuild,a.metric,a.limit)


if __name__=='__main__':main()
