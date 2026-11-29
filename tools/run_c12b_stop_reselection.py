#!/usr/bin/env python3
"""Offline comparison of fixed versus per-cycle nearest-stop selection.

Builds an isolated copy of the existing offline driver. Product,
fixed-stop entry and cabinet sources are not changed. Simulated command time
advances by 16 ms after each commit; wall time includes synchronous reselection.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'example/python'))
import c12b_dangerous_goals as entry


def instrument(source):
    if 'report["cycle_attempts"]' not in source or 'original_geometry_policy' not in source:
        raise ValueError('the native driver must implement stop-update and deferred-audit policies')
    return source


def build(output, terminal_position_tolerance=1e-9):
    product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    source=ROOT/'tools/c12b_dangerous_goals'
    generated=output/'source';generated.mkdir()
    (generated/'main.cpp').write_text(instrument((source/'main.cpp').read_text()))
    for name in ('nearest_safe_stop.h','safe_stop.h'):
        (generated/name).write_bytes((source/name).read_bytes())
    if terminal_position_tolerance != 1e-9:
        header=generated/'nearest_safe_stop.h'
        text=header.read_text()
        needle='std::abs(f.position[j]-goal[j])>numerical'
        assert text.count(needle)==1
        header.write_text(text.replace(needle,f'std::abs(f.position[j]-goal[j])>{terminal_position_tolerance:.17g}'))
    cmake=(source/'CMakeLists.txt').read_text().split('enable_testing()',1)[0]
    cmake=cmake.replace('${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline',str(ROOT/'tools/environment_bspline'))
    (generated/'CMakeLists.txt').write_text(cmake)
    native=output/'native'
    wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
        f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
        f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
        f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,check=True)
    subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,check=True)
    identity={'product_sha256':product['product_sha256'],
        'baseline_sources':{str(p.relative_to(ROOT)):entry.comm.sha(p) for p in source.iterdir() if p.is_file()},
        'generated_sources':{str(p.relative_to(ROOT)):entry.comm.sha(p) for p in generated.iterdir() if p.is_file()},
        'runner_sha256':entry.comm.sha(Path(__file__)),
        'terminal_position_tolerance_rad':terminal_position_tolerance,
        'binary_sha256':entry.comm.sha(native/'c12b_dangerous_goals')}
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
    (output/'runner_source.py').write_bytes(Path(__file__).read_bytes())
    return native/'c12b_dangerous_goals'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--suite',choices=('focus','tail','full'),default='focus')
    parser.add_argument('--update-policy',choices=('once','each-cycle'),default='each-cycle')
    parser.add_argument('--terminal-position-tolerance-rad',type=float,choices=(1e-9,1e-8),default=1e-9,
                        help='Independent MIR terminal-position consistency check only; seed and hard bounds stay 1e-9')
    parser.add_argument('--original-geometry',choices=('deferred','inline'),default='deferred')
    args=parser.parse_args()
    output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=False)
    binary=build(output,args.terminal_position_tolerance_rad)
    task=entry.load_task()
    trials=[('full',task['targets'])] if args.suite=='full' else [
        ('tail',task['targets'][17:])] if args.suite=='tail' else [
        (target['name'],[target]) for target in task['targets'][17:] if target['name'] in ('danger_25','danger_27')]
    summaries=[]
    for name,targets in trials:
        case=output/name;case.mkdir()
        request=entry.prepare(case,task,tail_only=args.suite!='full',unsafe_policy='nearest_safe_point',
                              original_geometry_policy=args.original_geometry)
        request.update(targets=targets,stop_update_policy=args.update_policy.replace('-','_'))
        request['mir_terminal_position_tolerance_rad']=args.terminal_position_tolerance_rad
        (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
        print('start',name,args.update_policy,flush=True)
        with (case/'native.log').open('w') as log:
            process=subprocess.run([str(binary),str(case/'request.json'),str(case)],cwd=ROOT,
                env=entry.comm.runtime_environment(),stdout=log,stderr=subprocess.STDOUT)
        result=json.loads((case/'result.json').read_text())
        summary={'case':str(case.relative_to(ROOT)),'passed':result['passed'],'returncode':process.returncode,
            'cycles':result.get('cycles',len(result.get('trace',[]))),'failure':result.get('failure',''),
            'stop_updates':len(result.get('stop_updates',[])),'result_sha256':entry.comm.sha(case/'result.json')}
        summaries.append(summary);print(json.dumps(summary,ensure_ascii=False),flush=True)
    report={'suite':args.suite,'update_policy':args.update_policy,'trials':summaries,
        'original_geometry_policy':args.original_geometry,
        'terminal_position_tolerance_rad':args.terminal_position_tolerance_rad,
        'scope':'offline, 16ms simulated steps; synchronous selection wall time is measured, no hardware or real-time deadline'}
    (output/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':
    main()
