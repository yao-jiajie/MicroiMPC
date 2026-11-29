#!/usr/bin/env python3
"""Verify QP20 latency trials without reducing any command acceptance gate."""
import argparse
from collections import Counter
import inspect
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_uniform40_merit import read,ref,check_event,HARDWARE
from audit_c12b_merit_qp20 import cap20_auditor
from audit_c12b_merit_globalization import check_globalization
import audit_c12b_merit_globalization as merit_audit
from audit_c12b_dangerous_goals import timing_distribution
from run_c12b_damping_latency import entry,environment
import run_c12b_merit_qp20 as sealed
import run_c12b_qp20_latency as latency
import run_c12b_qp20_restoration_latency as restoration
import run_c12b_qp20_rows_latency as rows
import run_c12b_qp20_checkpoint_latency as checkpoint
import run_c12b_qp20_combo_latency as combo


def globalization_checker():
    # The polynomial describes J, while 'proposed' is M=J+box penalty
    # for these already geometry-feasible trials. Keep raw records intact.
    source=inspect.getsource(merit_audit.check_globalization)
    source=latency.replace_once(source,
        "            assert abs(e['constant']+b+a-e['proposed'])<=2e-7*max(1,abs(e['proposed']))",
        "            assert e['proposed']>=e['constant']+b+a-1e-8*max(1,abs(e['proposed']))")
    namespace=dict(vars(merit_audit));exec(compile(source,'<QP20 merit/cost direction audit>','exec'),namespace)
    return namespace['check_globalization']


check_globalization_values=globalization_checker()


def check_globalization_cycle(cycle,merit):
    counts=check_globalization_values(cycle)
    for direction in (e for e in cycle['events'] if e['trial']==-1):
        regular=[e for e in merit['events'] if e['phase']==0 and e['iteration']==direction['iteration']]
        assert len(regular)==1
        r=regular[0]
        assert abs(direction['before']-r['before'])<=1e-9*max(1,abs(r['before']))
        accepted=any(e['trial']>=0 and e['iteration']==direction['iteration'] and e['accepted'] for e in cycle['events'])
        if not accepted:
            cost=direction['constant']+direction['linear']+direction['quadratic']
            assert abs(cost-r['cost'])<=1e-8*max(1,abs(r['cost']))
            assert abs(direction['proposed']-r['after'])<=1e-9*max(1,abs(r['after']))
    return counts


FLAGS={'latency_prebuild_phase','latency_riccati_metric','latency_benchmark_commits','latency_rows_hold','latency_primal_checkpoint',
       'latency_eager_correction','latency_retain_failed_rows'}


def audit_case(case):
    case=case.resolve();directory=case.parent;identity=sealed.verify(directory)
    parent=ROOT/identity['parent_identity']['path'];sealed.verify(parent.parent)
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    baseline=read(directory/'baseline_request.json');request=read(case/'request.json');result=read(case/'result.json')
    assert baseline==read(parent.parent/'full_once/request.json')
    for k in baseline.keys()|request.keys():
        if k not in FLAGS|{'output_json'}:assert baseline.get(k)==request.get(k),k
    assert request['max_solver_iterations']==request['dangerous_max_solver_iterations']==20
    assert request['merit_globalization']=='combined' and request['merit_activate_cycle']==0
    assert request['latency_benchmark_commits'] in (0,2050)
    source=(parent.parent/'source/main.cpp').read_text()
    private=(directory/'source/prediction_geometry.cpp').exists()
    row_mode='latency_rows_hold' in request
    checkpoint_mode='latency_primal_checkpoint' in request
    assert (directory/'source/main.cpp').read_text()==(combo.driver_source(source) if row_mode and checkpoint_mode else rows.driver_source(source) if row_mode else checkpoint.driver_source(source) if checkpoint_mode else restoration.driver_source(source) if private else latency.driver_source(source))
    if private:
        original=ROOT/'build-deps/c12b-merit-globalization/source/prediction_geometry.cpp'
        assert (directory/'source/prediction_geometry.cpp').read_text()==(rows.runtime_source(original.read_text()) if row_mode else restoration.runtime_source(original.read_text()))
        assert identity['runtime_overlay']==str((directory/'overlay').relative_to(ROOT))
    else:assert identity['runtime_overlay']=='build-deps/c12b-merit-globalization/overlay'
    loaded=subprocess.check_output(['ldd',str(directory/'native/c12b_dangerous_goals')],env=environment(ROOT/identity['runtime_overlay']),text=True)
    assert str(ROOT/identity['runtime_overlay']/'libmicroi_mpc.so') in loaded
    checker=cap20_auditor().__globals__['check_case'];report=checker(case,read(HARDWARE/'request.json'))
    summary=read(case/'summary.json');assert summary['result_sha256']==entry.comm.sha(case/'result.json')
    assert summary['passed']==result['passed'] and summary['returncode']==(0 if result['passed'] else 1)
    assert result['effective_profile17']['max_solver_iterations']==20
    assert result['latency_options']['hpipm_riccati_metric']==request['latency_riccati_metric']
    assert result['latency_experiment']['prebuild_phase']==request['latency_prebuild_phase']
    assert result['latency_experiment']['benchmark_commits']==request['latency_benchmark_commits']
    assert result['latency_experiment']['native_qp_cap']==20 and not result['latency_experiment']['hardware']
    routes=Counter();globalizations=Counter()
    for t in result['trace']:
        assert t['globalization']['policy']==3 and t['merit']['dropped']==0
        globalizations.update(check_globalization_cycle(t['globalization'],t['merit']))
        for e in t['merit']['events']:check_event(e)
        prior=[e for e in t['globalization']['events'] if e['trial']==-2 and e['accepted']]
        candidates=[e for e in t['merit']['events'] if e['phase'] in (0,2) and e['geometry_feasible'] and e['merit_pass']]
        if prior:
            assert not candidates;chosen=prior[-1];routes['incumbent']+=1
            assert t['qp_result']['solver_status']==-1 and not t['qp_result']['solver_converged']
        else:
            assert candidates;chosen=candidates[-1];routes[check_event(chosen)]+=1
        assert abs(chosen['cost']-t['cost_audit']['native_objective'])<=1e-8*max(1,abs(chosen['cost']))
        assert t['latency_detail']['caller_cpu_ms']>=0 and t['latency_detail']['geometry_projection_ms']>=0
        # Faults are observations, not a reason to censor a slow valid cycle.
        assert t['latency_detail']['caller_major_faults']>=0 and t['latency_detail']['pool_major_faults']>=0
    if row_mode:
        assert request['latency_rows_hold']==4 and request['latency_retain_failed_rows'] and not request['latency_eager_correction']
        countdown=0
        for t in result['trace']:
            assert t['candidate_rows_requested']==(countdown>0)
            countdown=4 if t['geometry_iterations']>1 or t['nonlinear_restorations']>0 else max(0,countdown-1)
    if checkpoint_mode:assert request['latency_primal_checkpoint']==8
    if 'failed_merit' in result:
        assert result['failed_merit']['dropped']==0
        for e in result['failed_merit']['events']:check_event(e)
        globalizations.update(check_globalization_cycle(result['failed_globalization'],result['failed_merit']))
    limit=request['latency_benchmark_commits'];planned=limit>0 and result['cycles']==limit
    if planned:assert not result['passed'] and result['failure']=='planned latency benchmark prefix finished'
    if result['passed']:assert limit==0 and report['accepted_targets']==27 and len(report['stops'])==10
    report.update(case=str(case.relative_to(ROOT)),planned_prefix_complete=planned,options={k:request.get(k,False) for k in FLAGS},
        timing=timing_distribution([t['full_online_ms'] for t in result['cycle_attempts']]),
        build_identity=ref(directory/'identity.json'),committed_routes=dict(routes),globalization_statistics=dict(globalizations),
        phase_transitions=result['phase_transitions'],startup_phase_preparation_ms=result['latency_experiment']['startup_phase_preparation_ms'],
        largest_cycles=[{'cycle':t['cycle'],'target_index':t['target_index'],'full_online_ms':t['full_online_ms'],
            'latency':t['latency'],'detail':t['latency_detail'],'geometry_iterations':t['geometry_iterations'],
            'nonlinear_restorations':t['nonlinear_restorations']} for t in sorted(result['trace'],key=lambda t:t['full_online_ms'],reverse=True)[:5]])
    return report


def audit(cases):
    reports=[audit_case(case) for case in cases]
    report={'schema':'microimpc.c12b-qp20-latency-validation.v1','date':'2026-11-24','audit_passed':True,
        'scope':'same QP20 and hard acceptance, offline trials, planned prefixes distinct from complete 27-target runs',
        'auditor':ref(Path(__file__)),'cases':reports}
    by_name={Path(r['case']).name:r for r in reports}
    report['paired_prefix_trials']={};report['prefix_pooled_maxima_ms']={};report['repeat_commands_exactly_equal']={}
    for family in ('prepared_metric','rows','combo'):
        pairs=[]
        for suffix in ('a','b'):
            if 'baseline_'+suffix in by_name and family+'_'+suffix in by_name:
                before=by_name['baseline_'+suffix];after=by_name[family+'_'+suffix]
                assert before['planned_prefix_complete'] and after['planned_prefix_complete']
                pairs.append({'baseline':before['case'],'candidate':after['case'],
                    'baseline_maximum_ms':before['timing']['maximum'],'candidate_maximum_ms':after['timing']['maximum'],
                    'maximum_reduction_fraction':1-after['timing']['maximum']/before['timing']['maximum']})
        report['paired_prefix_trials'][family]=pairs
        if len(pairs)!=2:continue
        for names in (('baseline_a','baseline_b'),(family+'_a',family+'_b')):
            first=read(ROOT/by_name[names[0]]['case']/'result.json');second=read(ROOT/by_name[names[1]]['case']/'result.json')
            assert len(first['trace'])==len(second['trace'])==2050
            assert all(x[k]==y[k] for x,y in zip(first['trace'],second['trace']) for k in ('q','v','a','jerk'))
        report['repeat_commands_exactly_equal'][family]=True
        report['prefix_pooled_maxima_ms'][family]={label:max(by_name[name+'_'+s]['timing']['maximum'] for s in ('a','b'))
            for label,name in [('baseline','baseline'),('candidate',family)]}
    full=[r for r in reports if r['passed']]
    report['full_task_passed_cases']=[r['case'] for r in full]
    selected=[r for r in reports if Path(r['case']).name=='full_combo']
    if selected:
        assert len(selected)==1
        report['selected_case']=selected[0]['case'];report['selected_passed']=selected[0]['passed']
        adopted=[r for r in reports if Path(r['case']).name in ('combo_a','combo_b','full_combo')]
        report['selected_all_observed_maximum_ms']=max(r['timing']['maximum'] for r in adopted)
        report['all_experimental_maximum_ms']=max(r['timing']['maximum'] for r in reports)
        sealed_report=ROOT/'assets/environment_fields/c12b_proxy_30mm/merit_qp20_validation.json'
        report['historical_full_qp20']=ref(sealed_report)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('cases',nargs='+',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--verification',type=Path)
    a=p.parse_args();report=audit(a.cases);a.output.parent.mkdir(parents=True,exist_ok=True)
    if a.verification:
        v=read(a.verification);assert v['passed']
        for item in v['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
        report['verification']=v
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{'case':r['case'],'passed':r['passed'],'prefix':r['planned_prefix_complete'],'cycles':r['cycles'],
        'accepted_targets':r['accepted_targets'],'timing':r['timing']} for r in report['cases']],ensure_ascii=False))


if __name__=='__main__':main()
