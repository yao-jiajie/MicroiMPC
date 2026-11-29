#!/usr/bin/env python3
"""Combine exact candidate-row retention and safe-phase QP20 checkpoints."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_qp20_rows_latency as rows
from run_c12b_damping_latency import entry,environment,replace_once

original_driver_source=rows.driver_source


def driver_source(source):
    source=original_driver_source(source)
    needle='        const bool residency_enabled=experiment::lowLatencyProfile(request,"offline");'
    source=replace_once(source,needle,'''        require(request.value("latency_primal_checkpoint",0)==8,"combined latency trial requires checkpoint eight");
        config.mpc.hpipm_primal_check_after=8;config.mpc.hpipm_primal_check_interval=4;
        report["latency_experiment"]["safe_primal_checkpoint"]=8;
''' +needle)
    source=replace_once(source,'            auto future=config;future.mpc.max_solver_iterations=20;',
        '''            auto future=config;future.mpc.max_solver_iterations=20;
            future.mpc.hpipm_primal_check_after=future.mpc.hpipm_primal_check_interval=0;''')
    source=replace_once(source,'                config.mpc.max_solver_iterations=dangerous_cap;',
        '''                config.mpc.max_solver_iterations=dangerous_cap;
                config.mpc.hpipm_primal_check_after=config.mpc.hpipm_primal_check_interval=0;''')
    return source


def build(output,parent):
    rows.driver_source=driver_source
    try:rows.build(output,parent)
    finally:rows.driver_source=original_driver_source
    p=output/'identity.json';identity=json.loads(p.read_text())
    identity['files'].append({'path':str(Path(__file__).relative_to(ROOT)),'sha256':entry.comm.sha(Path(__file__))})
    p.write_text(json.dumps(identity,indent=2)+'\n')


def run_case(output,label,limit):
    identity=rows.prior.latency.base.verify(output);case=output/label;case.mkdir()
    request=json.loads((output/'baseline_request.json').read_text())
    request.update(output_json=str(case/'result.json'),latency_prebuild_phase=True,latency_riccati_metric=False,
        latency_eager_correction=False,latency_retain_failed_rows=True,latency_rows_hold=4,
        latency_primal_checkpoint=8,latency_benchmark_commits=limit)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'QP20/check8/interval4 + exact rows + prepared danger; limit',limit,flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],cwd=ROOT,
            env=environment(ROOT/identity['runtime_overlay']),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text());values=[t['full_online_ms'] for t in data['cycle_attempts']]
    summary={'passed':data['passed'],'cycles':data['cycles'],'accepted_targets':sum(s['accepted'] for s in data['segments']),
        'failure':data.get('failure',''),'returncode':result.returncode,'result_sha256':entry.comm.sha(case/'result.json'),
        'maximum_work_ms':max(values) if values else None,'mean_work_ms':sum(values)/len(values) if values else None}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-merit-qp20');p.add_argument('--run-existing',action='store_true')
    p.add_argument('--build-only',action='store_true');p.add_argument('--label',default='combo_a');p.add_argument('--limit',type=int,default=2050)
    a=p.parse_args();out=a.output_dir.resolve()
    if not a.run_existing:build(out,a.parent.resolve())
    if not a.build_only:run_case(out,a.label,a.limit)


if __name__=='__main__':main()
