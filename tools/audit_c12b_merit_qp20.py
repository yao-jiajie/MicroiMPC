#!/usr/bin/env python3
"""Verify uniform QP20 against the sealed combined-merit QP40 request."""
import argparse
from collections import Counter
import inspect
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import audit_c12b_uniform40_merit as hard
import audit_c12b_merit_globalization as merit
import run_c12b_merit_globalization as globalization
import run_c12b_merit_qp20 as experiment
from run_c12b_damping_latency import entry,replace_once


def validate_request(request,baseline):
    assert baseline['max_solver_iterations']==baseline['dangerous_max_solver_iterations']==40
    assert request['max_solver_iterations']==request['dangerous_max_solver_iterations']==20
    assert request['merit_globalization']=='combined' and request['merit_activate_cycle']==0
    for key in request.keys()|baseline.keys():
        if key not in ('output_json','max_solver_iterations','dangerous_max_solver_iterations'):
            assert request.get(key)==baseline.get(key),key


def cap20_auditor():
    # Reuse the sealed physical/collision/stop audit without changing it or
    # normalizing actual input data. Only these three literal expectations
    # change. In particular the damping cross-term coefficient 40 stays 40.
    source=inspect.getsource(hard.check_case)
    for before,after in (("request['max_solver_iterations']==40","request['max_solver_iterations']==20"),
                         ("request['dangerous_max_solver_iterations']==40","request['dangerous_max_solver_iterations']==20"),
                         ("'max_solver_iterations':40","'max_solver_iterations':20")):
        source=replace_once(source,before,after)
    namespace=dict(vars(hard));exec(compile(source,'<QP20 physical and stop audit>','exec'),namespace)
    checker=namespace['check_case']
    source=inspect.getsource(merit.audit_case)
    source=replace_once(source,"if key not in ('output_json','merit_globalization','merit_activate_cycle'):",
        "if key not in ('output_json','merit_globalization','merit_activate_cycle','max_solver_iterations','dangerous_max_solver_iterations'):")
    namespace=dict(vars(merit));namespace['check_case']=checker
    exec(compile(source,'<QP20 merit audit>','exec'),namespace)
    return namespace['audit_case']


def audit(directory,label='full_once'):
    directory=directory.resolve();identity=experiment.verify(directory)
    parent=ROOT/identity['parent_identity']['path'];experiment.verify(parent.parent)
    product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    assert identity['base_product_sha256']==product['product_sha256']
    assert identity['runtime_overlay']==str((parent.parent/'overlay').relative_to(ROOT))
    assert (directory/'source/main.cpp').read_text()==experiment.driver_source((parent.parent/'source/main.cpp').read_text())
    assert (parent.parent/'source/prediction_geometry.cpp').read_text()==globalization.runtime_source((ROOT/'src/runtime/prediction_geometry.cpp').read_text())
    request=hard.read(directory/label/'request.json');baseline=hard.read(directory/'baseline_request.json')
    validate_request(request,baseline)
    assert baseline==hard.read(parent.parent/'full_combined/request.json')
    previous=ROOT/'build-deps/c12b-merit-qp30/full_once/request.json'
    previous_request=hard.read(previous)
    assert previous_request['max_solver_iterations']==previous_request['dangerous_max_solver_iterations']==30
    for key in request.keys()|previous_request.keys():
        if key not in ('output_json','max_solver_iterations','dangerous_max_solver_iterations'):
            assert request.get(key)==previous_request.get(key),key
    report=cap20_auditor()(directory,label)
    result=hard.read(directory/label/'result.json')
    assert result['effective_profile17']['max_solver_iterations']==20
    for transition in result['phase_transitions']:assert transition['max_solver_iterations']==20
    report.update(schema='microimpc.c12b-merit-qp20-validation.v1',date='2026-11-24',
        scope='single offline 17+10 attempt, combined merit, native QP20 in both phases; unchanged 4N/physical-only/post-audit gates; no robot transport',
        comparison_variable='normal and dangerous native iteration caps 40 -> 20',
        native_iteration_cap=20,iteration_cap_scope='per native IPM call, not summed SCP/refinement iterations',
        baseline_request=hard.ref(parent.parent/'full_combined/request.json'),
        baseline_result=hard.ref(parent.parent/'full_combined/result.json'),
        previous_qp30_request=hard.ref(previous),
        previous_qp30_result=hard.ref(previous.parent/'result.json'),
        build_identity=hard.ref(directory/'identity.json'),auditor=hard.ref(Path(__file__)))
    report['aggregate_iterations_above_20']=sum(t['qp_result']['solver_iterations']>20 for t in result['trace'])
    report['native_converged_cycles']=sum(t['qp_result']['solver_converged'] for t in result['trace'])
    events=Counter();small_needed=0
    for t in result['trace']:
        for e in t['merit']['events']:
            events[{0:'regular',1:'backtrack',2:'late_restoration'}[e['phase']]]+=1
            if e['phase']==0 and e['geometry_feasible'] and not e['merit_pass']:
                events['geometry_feasible_merit_rejections']+=1
        selected=[e for e in t['merit']['events'] if e['phase'] in (0,2) and e['geometry_feasible'] and e['merit_pass']]
        if selected:
            e=selected[-1];small_needed+=bool(e['small_step'] and not e['ordinary'] and not e['restoration'])
    report['merit_event_statistics']=dict(events)
    report['small_tolerance_needed_cycles']=small_needed
    report['largest_work_cycles']=[{'cycle':t['cycle'],'target_index':t['target_index'],
        'target_name':request['targets'][t['target_index']]['name'],'full_online_ms':t['full_online_ms'],
        'geometry_iterations':t['geometry_iterations'],'qp_result':t['qp_result'],'latency':t['latency'],
        'globalization':t['globalization']} for t in sorted(result['trace'],key=lambda t:t['full_online_ms'],reverse=True)[:5]]
    if result['segments']:
        last=result['segments'][-1]
        report['last_target']={'index':last['index'],'name':last['name'],'accepted':last['accepted']}
    v=directory/'verification.json'
    if v.exists():
        verification=hard.read(v);assert verification['passed']
        for f in verification['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256'],f['path']
        report['verification']=verification
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--label',default='full_once')
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();report=audit(a.directory,a.label)
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('passed','cycles','accepted_targets','failure','all_attempt_work_ms','globalization_statistics')},ensure_ascii=False))


if __name__=='__main__':main()
