#!/usr/bin/env python3
"""Extend dangerous-goal observation, retaining the original safe-prefix cap."""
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
        '            for(int cycle=0;cycle<maximum && !cancelled;++cycle)',
        '''            require(request.at("dangerous_maximum_cycles_per_target").is_number_integer() &&
                request.at("dangerous_maximum_cycles_per_target")==2000,"extended dangerous-goal cap must be 2000");
            const int target_maximum=dangerous?2000:maximum;
            segment["maximum_cycles"]=target_maximum;
            for(int cycle=0;cycle<target_maximum && !cancelled;++cycle)''')
    source=replace_once(source,'        report["stop_updates"]=Json::array();',
        '''        report["configuration"]["dangerous_maximum_cycles_per_target"]=2000;
        report["stop_updates"]=Json::array();''')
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


def run_case(output,parent,label):
    budget.verify(output)
    case=output/label;case.mkdir()
    request=json.loads((parent/'full_once/request.json').read_text())
    request.update(output_json=str(case/'result.json'),dangerous_maximum_cycles_per_target=2000)
    assert request['maximum_cycles_per_target']==1000
    assert request['targets']==entry.load_task()['targets'] and request['start']==entry.load_task()['start']
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    base=ROOT/json.loads((output/'identity.json').read_text())['base_directory']
    print('start',label,'27 continuous goals; safe cap unchanged; dangerous diagnostic cap 2000; stop dwell still 200',flush=True)
    with (case/'native.log').open('w') as log:
        completed=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(base/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((case/'result.json').read_text())
    record={'case':str(case.relative_to(ROOT)),'passed':result['passed'],'cycles':result['cycles'],
        'accepted_targets':sum(s['accepted'] for s in result['segments']),'returncode':completed.returncode,
        'failure':result.get('failure',''),'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True)
    (case/'summary.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-full27-damping-tuning')
    p.add_argument('--run-existing',action='store_true');p.add_argument('--label',default='full_once')
    args=p.parse_args();output,parent=args.output_dir.resolve(),args.parent.resolve()
    if not args.run_existing:build(output,parent)
    run_case(output,parent,args.label)


if __name__=='__main__':main()
