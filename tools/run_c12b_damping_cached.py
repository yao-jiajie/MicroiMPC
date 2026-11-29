#!/usr/bin/env python3
"""Exact-pose reuse of fully queried candidate clearances for the 1 ms gate."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_damping_latency as latency
from run_c12b_damping_latency import entry,replace_once,environment


def driver_source(source):
    source=latency.driver_source(source)
    source=replace_once(source,'#include "damping_feedback_cost.h"',
        '#include "damping_feedback_cost.h"\n#include "execution_clearance_cache.h"')
    needle='        checked(controller.setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider));'
    source=replace_once(source,needle,'''        const bool reuse_execution=request.value("reuse_execution_clearance",false);
        auto recorded=std::make_shared<experiment::RecordingClearanceProvider>(provider);
        checked(controller.setPredictionGeometryProvider(reuse_execution?recorded:std::shared_ptr<collision::PredictionGeometryProvider>(provider),
            collision::PredictionGeometryValidation::kProvider));''')
    needle='        report["latency_options"]={{"batch_execution_geometry",batch_execution},'
    source=replace_once(source,needle,'''        require(!reuse_execution || (!batch_execution && !inline_original_geometry),"exact-pose reuse requires serial logical gate and deferred original audit");
        report["execution_clearance_reuse"]={{"enabled",reuse_execution},{"key","exact pose, same cycle, live source geometry revision, uniform threshold"}};
''' + needle)
    needle='                const auto hp_before=mpc::hpipmDiagnostics();'
    source=replace_once(source,needle,'''                if(reuse_execution)recorded->beginCycle();
                int execution_cache_hits=0,execution_fresh_queries=0;
''' + needle)
    needle='''                    const auto g=batch_execution?execution_geometry[ms-1]:geometry(*provider,auditor,f.position);'''
    source=replace_once(source,needle,'''                    Geometry g;
                    const auto cached=reuse_execution?recorded->lookup(f.position):std::optional<double>{};
                    if(cached) {g.model=*cached;++execution_cache_hits;}
                    else {g=batch_execution?execution_geometry[ms-1]:geometry(*provider,auditor,f.position);++execution_fresh_queries;}''')
    needle='                report["trace"].back()["latency"]={'
    source=replace_once(source,needle,'''                report["trace"].back()["execution_cache"]={{"hits",execution_cache_hits},{"fresh_queries",execution_fresh_queries},
                    {"logical_samples",16},{"geometry_revision_verified",true}};
''' + needle)
    needle='        report["online_timing_scope"]='
    source=replace_once(source,needle,'''        report["provider_statistics"]=provider->statistics();
''' + needle)
    return source


def build(output,base):
    output.mkdir(parents=True,exist_ok=False);latency.build(output,base)
    generated=output/'source';(generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    cmake=generated/'CMakeLists.txt'
    with cmake.open('a') as f:f.write(f'\nadd_executable(execution_cache_checks "{ROOT}/tools/c12b_stop_regularization/execution_cache_checks.cpp")\ntarget_link_libraries(execution_cache_checks PRIVATE microi_mpc::microi_mpc_shared)\n')
    native=output/'native'
    with (output/'cache_build.log').open('w') as log:
        subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh'),'cmake','--build',str(native),'-j2'],
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    with (output/'cache_checks.log').open('w') as log:
        subprocess.run([str(native/'execution_cache_checks')],env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT,check=True)
    manifest=json.loads((output/'identity.json').read_text())
    files=[ROOT/x['path'] for x in manifest['files']]
    files += [Path(__file__),ROOT/'tools/c12b_stop_regularization/execution_clearance_cache.h',
              ROOT/'tools/c12b_stop_regularization/execution_cache_checks.cpp',native/'execution_cache_checks']
    manifest['files']=[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost');p.add_argument('--build-only',action='store_true')
    args=p.parse_args();output=args.output_dir.resolve();base=args.base.resolve();build(output,base)
    if args.build_only:return
    suite={'trials':[]}
    for enabled in (False,True):
        for target in entry.load_task()['targets']:
            if target['name'] not in ('danger_25','danger_27'):continue
            trial=latency.run_case(output,base,('cached' if enabled else 'serial')+'_'+target['name'],target,
                options={'reuse_execution_clearance':enabled})
            suite['trials'].append(trial);(output/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
