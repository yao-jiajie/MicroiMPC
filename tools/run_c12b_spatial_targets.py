#!/usr/bin/env python3
"""Run the spatially alternating 17+10 task with the verified QP20 binary.

Offline only. Solver, costs, limits, 4N geometry checks and 1 ms physical
checks are identical to the selected QP20 group. Original geometry is audited
after the run. Existing result and task assets are never overwritten.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import entry,environment
from run_c12b_merit_qp20 import verify
from run_c12b_damping_latency import replace_once

BUILD=ROOT/'build-deps/c12b-qp20-combo-latency'
TASK=ROOT/'example/python/c12b_dangerous_targets_spatial.json'
DEFAULT_CASE=ROOT/'build-deps/c12b-dangerous-layout/full_spatial4000'

def observation_source(source):
    for before,after in (
        ('report["configuration"]["dangerous_maximum_cycles_per_target"]=2000;',
         'report["configuration"]["dangerous_maximum_cycles_per_target"]=4000;'),
        ('request.at("dangerous_maximum_cycles_per_target")==2000,"extended dangerous-goal cap must be 2000"',
         'request.at("dangerous_maximum_cycles_per_target")==4000,"spatial observation cap must be 4000"'),
        ('const int target_maximum=dangerous?2000:maximum;',
         'const int target_maximum=dangerous?4000:maximum;')):
        source=replace_once(source,before,after)
    return source

def observation_driver():
    output=ROOT/'build-deps/c12b-dangerous-layout/observation4000'
    source=observation_source((BUILD/'source/main.cpp').read_text())
    stamp=output/'identity.json';binary=output/'native/c12b_dangerous_goals'
    files=['CMakeLists.txt','safe_stop.h','nearest_safe_stop.h']
    inputs={'base_identity_sha256':entry.comm.sha(BUILD/'identity.json'),
        'sources':{name:entry.comm.sha(BUILD/'source'/name) for name in files},
        'main_source':source}
    if stamp.exists() and binary.exists():
        saved=json.loads(stamp.read_text())
        if saved['inputs']==inputs and saved['binary_sha256']==entry.comm.sha(binary):return binary,stamp
    output.mkdir(parents=True,exist_ok=True);generated=output/'source';generated.mkdir(exist_ok=True)
    for name in files:(generated/name).write_bytes((BUILD/'source'/name).read_bytes())
    (generated/'main.cpp').write_text(source)
    with (output/'build.log').open('w') as log:
        commands=[['cmake','-S',str(generated),'-B',str(output/'native'),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],
            ['cmake','--build',str(output/'native'),'-j2']]
        for command in commands:subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh')]+command,
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    stamp.write_text(json.dumps({'inputs':inputs,'binary_sha256':entry.comm.sha(binary)},indent=2)+'\n')
    return binary,stamp

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--targets',type=Path,default=TASK)
    p.add_argument('--output-dir',type=Path,default=DEFAULT_CASE)
    p.add_argument('--observation-cycles',type=int,choices=(2000,4000),default=4000,
        help='per dangerous goal offline observation cap; no change to optimizer or stop gates')
    a=p.parse_args();task=entry.load_task(a.targets)
    identity=verify(BUILD)
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    request=json.loads((BUILD/'full_combo/request.json').read_text())
    assert request['max_solver_iterations']==request['dangerous_max_solver_iterations']==20
    assert request['segment_samples']==4 and request['latency_primal_checkpoint']==8
    binary,driver_identity=(observation_driver() if a.observation_cycles==4000 else (BUILD/'native/c12b_dangerous_goals',BUILD/'identity.json'))
    case=a.output_dir.resolve();case.mkdir(parents=True,exist_ok=False)
    (case/'runner_used.py').write_bytes(Path(__file__).read_bytes())
    request.update(start=task['start'],targets=task['targets'],output_json=str(case/'result.json'))
    request['dangerous_maximum_cycles_per_target']=a.observation_cycles
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    binding={'task':{'path':str(a.targets.resolve().relative_to(ROOT)),'sha256':entry.comm.sha(a.targets)},
        'build_identity':{'path':str((BUILD/'identity.json').relative_to(ROOT)),'sha256':entry.comm.sha(BUILD/'identity.json')},
        'baseline_request':{'path':str((BUILD/'full_combo/request.json').relative_to(ROOT)),
            'sha256':entry.comm.sha(BUILD/'full_combo/request.json')},
        'changed_request_keys':['targets','output_json','dangerous_maximum_cycles_per_target'],'robot_transport':'disabled',
        'execution_driver':{'path':str(binary.relative_to(ROOT)),'sha256':entry.comm.sha(binary)},
        'execution_driver_identity':{'path':str(driver_identity.relative_to(ROOT)),'sha256':entry.comm.sha(driver_identity)},
        'runner_sha256':entry.comm.sha(Path(__file__))}
    (case/'task_binding.json').write_text(json.dumps(binding,indent=2)+'\n')
    print('Spatial 17+10; verified QP20; no hardware; unchanged hard gates; observation cycles',a.observation_cycles,flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(binary),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(ROOT/identity['runtime_overlay']),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text())
    summary={'passed':data['passed'],'cycles':data['cycles'],
        'accepted_targets':sum(s['accepted'] for s in data.get('segments',[])),
        'failure':data.get('failure',''),'returncode':result.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(summary,ensure_ascii=False),flush=True)

if __name__=='__main__':main()
