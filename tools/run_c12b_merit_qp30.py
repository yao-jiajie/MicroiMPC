#!/usr/bin/env python3
"""Run the sealed combined-merit 17+10 task with both native QP caps at 30."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import entry,environment,replace_once


def verify(directory):
    identity=json.loads((directory/'identity.json').read_text())
    for f in identity['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256'],f['path']
    if 'parent_identity' in identity:
        p=identity['parent_identity'];assert entry.comm.sha(ROOT/p['path'])==p['sha256']
    return identity


def driver_source(source):
    source=replace_once(source,'config.cbf.prediction.segment_samples==4 && config.mpc.max_solver_iterations==40',
        'config.cbf.prediction.segment_samples==4 && config.mpc.max_solver_iterations==30')
    return replace_once(source,'dangerous_cap==20 || dangerous_cap==40 || dangerous_cap==80','dangerous_cap==30')


def build(output,parent):
    identity=verify(parent)
    product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    assert identity['base_product_sha256']==product['product_sha256']
    baseline=parent/'full_combined/request.json';request=json.loads(baseline.read_text())
    assert request['max_solver_iterations']==request['dangerous_max_solver_iterations']==40
    assert request['merit_globalization']=='combined' and request['merit_activate_cycle']==0
    output.mkdir(parents=True,exist_ok=False);generated=output/'source';generated.mkdir()
    for name in ('safe_stop.h','nearest_safe_stop.h','CMakeLists.txt'):
        (generated/name).write_bytes((parent/'source'/name).read_bytes())
    (generated/'main.cpp').write_text(driver_source((parent/'source/main.cpp').read_text()))
    (output/'baseline_request.json').write_bytes(baseline.read_bytes())
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    overlay=parent/'overlay';loaded=subprocess.check_output(['ldd',str(native/'c12b_dangerous_goals')],env=environment(overlay),text=True)
    assert str(overlay/'libmicroi_mpc.so') in loaded
    (output/'loaded_libraries.txt').write_text(loaded)
    files=[Path(__file__),*generated.iterdir(),native/'c12b_dangerous_goals',output/'baseline_request.json',overlay/'libmicroi_mpc.so']
    manifest={'base_product_sha256':product['product_sha256'],
        'parent_identity':{'path':str((parent/'identity.json').relative_to(ROOT)),'sha256':entry.comm.sha(parent/'identity.json')},
        'runtime_overlay':str(overlay.relative_to(ROOT)),
        'comparison_variable':'normal and dangerous max_solver_iterations: 40 -> 30; combined merit unchanged',
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output,label):
    identity=verify(output);case=output/label;case.mkdir()
    request=json.loads((output/'baseline_request.json').read_text())
    request.update(output_json=str(case/'result.json'),max_solver_iterations=30,dangerous_max_solver_iterations=30)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'27 targets; combined merit; uniform native QP30; unchanged hard checks',flush=True)
    with (case/'native.log').open('w') as log:
        r=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(ROOT/identity['runtime_overlay']),stdout=log,stderr=subprocess.STDOUT)
    d=json.loads((case/'result.json').read_text())
    summary={'passed':d['passed'],'cycles':d['cycles'],'accepted_targets':sum(s['accepted'] for s in d.get('segments',[])),
        'failure':d.get('failure',''),'returncode':r.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-merit-globalization')
    p.add_argument('--run-existing',action='store_true');p.add_argument('--build-only',action='store_true');p.add_argument('--label',default='full_once')
    a=p.parse_args();output=a.output_dir.resolve()
    if not a.run_existing:build(output,a.parent.resolve())
    if not a.build_only:run_case(output,a.label)


if __name__=='__main__':main()
