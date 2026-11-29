#!/usr/bin/env python3
"""Tune only the existing MIR tracking weights in isolated failed-target tests.

Uses the unchanged verified product library. No absolute-state regularization,
reference compensation, target replacement or physical-threshold changes.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from run_c12b_stop_regularization import driver_source as audited_driver,replace_once

DEFAULT={'position':20.,'velocity':2.,'acceleration':.5,'jerk':0.}


def driver_source(source):
    # Reuse the independent per-cycle horizon-cost audit from the preceding
    # experiment, while removing its private-library configuration entirely.
    source=audited_driver(source)
    source=replace_once(source,'#include "absolute_derivative_cost.h"','')
    begin=source.index('        const experiment::AbsoluteDerivativeCost additional{')
    end=source.index('        MicroiMPC controller;',begin)
    source=source[:begin]+'''        require(targets.size()==1 && unsafe_policy=="direct","tracking-cost test requires one direct target");
        struct {const double velocity=0,acceleration=0;} additional;
        report["absolute_regularization"]={{"velocity",0},{"acceleration",0},{"position",0},{"jerk",0},{"reference_compensation",false}};
'''+source[end:]
    source=replace_once(source,'''        if(additional.enabled())require(!endpoint_safe[0] && targets[0].value("acceptance_mode",std::string("reach"))=="safe_stop",
            "nonzero regularization is restricted to a geometrically unsafe endpoint");''','''        require(!endpoint_safe[0] && targets[0].value("acceptance_mode",std::string("reach"))=="safe_stop",
            "tracking-cost test requires a geometrically unsafe endpoint");''')
    needle='''        auto config=experiment::targetSequenceConfig(request);'''
    source=replace_once(source,needle,needle+'''
        require(request.value("absolute_velocity_weight",0.)==0 && request.value("absolute_acceleration_weight",0.)==0,
            "tracking-only test forbids absolute derivative regularization");
        const auto& weights=request.at("tracking_cost");
        config.mpc.weight_tracking=weights.at("position");
        config.mpc.weight_track_velocity=weights.at("velocity");
        config.mpc.weight_track_acceleration=weights.at("acceleration");
        config.mpc.weight_track_jerk=weights.at("jerk");
        require(config.mpc.weight_tracking>0,"positive position tracking weight required");
        report["tracking_cost"]=weights;
''')
    return source


def build(output):
    product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    source=ROOT/'tools/c12b_dangerous_goals';generated=output/'source';generated.mkdir()
    (generated/'main.cpp').write_text(driver_source((source/'main.cpp').read_text()))
    for name in ('nearest_safe_stop.h','safe_stop.h'):(generated/name).write_bytes((source/name).read_bytes())
    cmake=(source/'CMakeLists.txt').read_text().split('enable_testing()',1)[0]
    cmake=cmake.replace('${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline',str(ROOT/'tools/environment_bspline'))
    (generated/'CMakeLists.txt').write_text(cmake)
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    loaded=subprocess.check_output(['ldd',str(native/'c12b_dangerous_goals')],env=entry.comm.runtime_environment(),text=True)
    assert str(entry.comm.PRODUCT_BUILD/'product-install/lib/libmicroi_mpc.so') in loaded
    (output/'loaded_libraries.txt').write_text(loaded)
    files=[Path(__file__),ROOT/'tools/run_c12b_stop_regularization.py',source/'main.cpp',*sorted(generated.iterdir()),native/'c12b_dangerous_goals']
    identity={'product_sha256':product['product_sha256'],'product_modified':False,'public_headers_modified':False,
              'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files if p.is_file()]}
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,label,target,weights,maximum=400):
    case=output/(label+'_'+target['name']);case.mkdir()
    request=entry.prepare(case,entry.load_task(),tail_only=True,unsafe_policy='direct',original_geometry_policy='deferred')
    request.update(targets=[target],tracking_cost=weights,absolute_velocity_weight=0,absolute_acceleration_weight=0,
                   maximum_cycles_per_target=maximum)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',case.name,weights,'max_cycles',maximum,flush=True)
    with (case/'native.log').open('w') as log:
        p=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
                         cwd=ROOT,env=entry.comm.runtime_environment(),stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((case/'result.json').read_text())
    trial={'case':str(case.relative_to(ROOT)),'weights':weights,'passed':result['passed'],'cycles':result['cycles'],
           'failure':result.get('failure',''),'returncode':p.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(trial,ensure_ascii=False),flush=True)
    return trial


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--build-only',action='store_true');args=parser.parse_args()
    output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=False);build(output)
    if args.build_only:return
    targets=[t for t in entry.load_task()['targets'] if t['name'] in ('danger_25','danger_27')]
    profiles=[('baseline',DEFAULT),('derivatives10',dict(DEFAULT,velocity=20.,acceleration=5.)),
              ('derivatives100',dict(DEFAULT,velocity=200.,acceleration=50.)),('jerk001',dict(DEFAULT,jerk=.01))]
    trials=[]
    for label,weights in profiles:
        group=[run_case(output,label,t,weights) for t in targets];trials+=group
        (output/'progress.json').write_text(json.dumps(trials,ensure_ascii=False,indent=2)+'\n')
        if label!='baseline' and all(t['passed'] for t in group):break
    (output/'summary.json').write_text(json.dumps({'scope':'isolated original tracking-weight tests, 400-cycle screening; no additional cost terms or hardware',
        'trials':trials},ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
