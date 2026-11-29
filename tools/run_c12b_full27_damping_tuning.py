#!/usr/bin/env python3
"""Tune only dangerous-phase damping in the continuous fixed 27-goal task."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_full27_damping_budget as budget
from run_c12b_damping_latency import entry,environment,replace_once


def build(output,parent):
    identity=budget.verify(parent)
    output.mkdir(parents=True,exist_ok=False)
    generated=output/'source';generated.mkdir()
    for name in ('safe_stop.h','nearest_safe_stop.h','CMakeLists.txt'):
        (generated/name).write_bytes((parent/'source'/name).read_bytes())
    source=replace_once((parent/'source/main.cpp').read_text(),
        'require(damping.at("weight")==.0001 && d.acceleration_gain==20 && d.velocity_gain==100,',
        'require((damping.at("weight")==.0001 || damping.at("weight")==.001 || damping.at("weight")==.01) && d.acceleration_gain==20 && d.velocity_gain==100,')
    (generated/'main.cpp').write_text(source)
    for name in ('profile17_request.json','safe17_request.json'):
        (output/name).write_bytes((parent/name).read_bytes())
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
        output/'profile17_request.json',output/'safe17_request.json']
    identity['files']=[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]
    identity['parent_identity']={'path':str((parent/'identity.json').relative_to(ROOT)),
        'sha256':entry.comm.sha(parent/'identity.json')}
    (output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,parent,label,weight,cap):
    budget.verify(output)
    case=output/label;case.mkdir()
    request=json.loads((parent/'full_once/request.json').read_text())
    request.update(output_json=str(case/'result.json'),dangerous_max_solver_iterations=cap)
    request['damping_feedback_cost']['weight']=weight
    assert request['start']==entry.load_task()['start'] and request['targets']==entry.load_task()['targets']
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    base=ROOT/json.loads((output/'identity.json').read_text())['base_directory']
    print('start',label,'27 continuous goals; original safe prefix unchanged; dangerous damping',weight,'QP cap',cap,flush=True)
    with (case/'native.log').open('w') as log:
        completed=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((case/'result.json').read_text())
    record={'case':str(case.relative_to(ROOT)),'passed':result['passed'],'cycles':result['cycles'],
        'accepted_targets':sum(s['accepted'] for s in result['segments']),'returncode':completed.returncode,
        'failure':result.get('failure',''),'dangerous_qp_cap':cap,'dangerous_damping_weight':weight,
        'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True)
    (case/'summary.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-full27-damping-budget')
    p.add_argument('--weight',type=float,choices=(.0001,.001,.01),default=.001)
    p.add_argument('--qp-cap',type=int,choices=(20,40,80),default=40)
    p.add_argument('--run-existing',action='store_true');p.add_argument('--label',default='full_once')
    args=p.parse_args();output,parent=args.output_dir.resolve(),args.parent.resolve()
    if not args.run_existing:build(output,parent)
    run_case(output,parent,args.label,args.weight,args.qp_cap)


if __name__=='__main__':main()
