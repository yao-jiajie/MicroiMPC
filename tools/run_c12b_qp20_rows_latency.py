#!/usr/bin/env python3
"""Preserve exact candidate rows during QP20 geometric corrections."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_qp20_restoration_latency as prior
from run_c12b_damping_latency import entry,environment,replace_once

original_runtime_source=prior.runtime_source
original_driver_source=prior.driver_source


def runtime_source(source):
    source=original_runtime_source(source)
    needle='            if (!actual) return Out::failure(actual.code, actual.message);'
    source=replace_once(source,needle,needle+'\n            bool candidate_rows_complete=!clearance_only;')
    source=replace_once(source,'''                    auto linearized = evaluate(candidate.value, prediction_candidate_, false);
                    if (!linearized) return Out::failure(linearized.code, linearized.message);''',
        '''                    if(!candidate_rows_complete)
                    {
                        auto linearized = evaluate(candidate.value, prediction_candidate_, false);
                        if (!linearized) return Out::failure(linearized.code, linearized.message);
                    }
                    candidate_rows_complete=true;''')
    source=replace_once(source,'                    candidate = std::move(corrected);',
        '                    candidate_rows_complete=false;\n                    candidate = std::move(corrected);')
    source=replace_once(source,'                    bool complete_rows = !clearance_only;',
        '                    bool complete_rows = candidate_rows_complete;')
    source=replace_once(source,'''                    if (clearance_only)
                    {
                        auto linearized = evaluate(candidate.value, prediction_candidate_, false);''',
        '''                    if (!candidate_rows_complete)
                    {
                        auto linearized = evaluate(candidate.value, prediction_candidate_, false);''')
    source=replace_once(source,'            if (clearance_only && !candidate.value.geometry_converged && iteration + 1 < options.max_iterations)',
        '            if (!candidate_rows_complete && !candidate.value.geometry_converged && iteration + 1 < options.max_iterations)')
    # Both merit and geometry backtracking publish rows with the declared
    # initial query mode; a projection's value-only check cannot claim rows.
    needle='prediction_candidate_.swap(prediction_correction_base_);'
    source=source.replace(needle,needle+' candidate_rows_complete=!clearance_only;')
    # The swap in the inner projection does not use the initial query mode.
    source=replace_once(source,'if(retain)prediction_candidate_.swap(prediction_correction_base_); candidate_rows_complete=!clearance_only;',
        'if(retain)prediction_candidate_.swap(prediction_correction_base_);')
    return source


def driver_source(source):
    source=original_driver_source(source)
    needle='        std::size_t samples=0;double minimum_model=INFINITY,minimum_environment=INFINITY,minimum_self=INFINITY;'
    source=replace_once(source,needle,needle+'''
        const int row_hold=request.value("latency_rows_hold",0);
        require(row_hold==0 || row_hold==4,"unsupported row-retention window");
        int row_countdown=0;
        report["latency_experiment"]["candidate_row_hold_cycles"]=row_hold;''')
    needle='                const auto usage_before=experiment::QueryThreadStats::read();'
    source=replace_once(source,needle,'''                provider->setCandidateLinearization(row_countdown>0);
                const bool candidate_rows_requested=row_countdown>0;
''' +needle)
    needle='                report["trace"].back()["latency_detail"]='
    source=replace_once(source,needle,'''                report["trace"].back()["candidate_rows_requested"]=candidate_rows_requested;
                if(out.geometry_iterations>1 || out.nonlinear_restorations>0)row_countdown=row_hold;
                else row_countdown=std::max(0,row_countdown-1);
''' +needle)
    return source


def build(output,parent):
    prior.runtime_source=runtime_source;prior.driver_source=driver_source
    try:prior.build(output,parent)
    finally:prior.runtime_source=original_runtime_source;prior.driver_source=original_driver_source
    p=output/'identity.json';manifest=json.loads(p.read_text())
    for item in (Path(__file__),ROOT/'tools/run_c12b_qp20_restoration_latency.py'):
        record={'path':str(item.relative_to(ROOT)),'sha256':entry.comm.sha(item)}
        if record not in manifest['files']:manifest['files'].append(record)
    p.write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output,label,metric,limit):
    identity=prior.latency.base.verify(output);case=output/label;case.mkdir()
    request=json.loads((output/'baseline_request.json').read_text())
    request.update(output_json=str(case/'result.json'),latency_prebuild_phase=True,latency_riccati_metric=metric,
        latency_eager_correction=False,latency_retain_failed_rows=True,latency_rows_hold=4,latency_benchmark_commits=limit)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'exact candidate rows, prebuilt phase, metric',metric,'limit',limit,flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],cwd=ROOT,
            env=environment(ROOT/identity['runtime_overlay']),stdout=log,stderr=subprocess.STDOUT)
    d=json.loads((case/'result.json').read_text());values=[t['full_online_ms'] for t in d['cycle_attempts']]
    summary={'passed':d['passed'],'cycles':d['cycles'],'accepted_targets':sum(s['accepted'] for s in d['segments']),
        'failure':d.get('failure',''),'returncode':result.returncode,'result_sha256':entry.comm.sha(case/'result.json'),
        'maximum_work_ms':max(values) if values else None,'mean_work_ms':sum(values)/len(values) if values else None}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-merit-qp20');p.add_argument('--run-existing',action='store_true')
    p.add_argument('--build-only',action='store_true');p.add_argument('--metric',action='store_true')
    p.add_argument('--label',default='rows_a');p.add_argument('--limit',type=int,default=2050)
    a=p.parse_args();out=a.output_dir.resolve()
    if not a.run_existing:build(out,a.parent.resolve())
    if not a.build_only:run_case(out,a.label,a.metric,a.limit)


if __name__=='__main__':main()
