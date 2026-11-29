#!/usr/bin/env python3
"""Audit private globalization trials, hard gates and fixed-state replay."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_uniform40_merit import read,ref,check_case,check_event,HARDWARE,entry,budget
from audit_c12b_dangerous_goals import timing_distribution
import run_c12b_merit_globalization as experiment


def check_globalization(cycle):
    assert cycle['dropped']==0 and cycle['policy'] in range(4)
    directions={};counts=Counter()
    for e in cycle['events']:
        assert all(math.isfinite(e[k]) for k in ('before','proposed','constant','linear','quadratic','alpha','cost','box'))
        assert e['h'] is None or math.isfinite(e['h'])
        counts['events']+=1
        if e['trial']==-1:
            assert cycle['policy'] in (1,3)
            assert e['quadratic']>=0 and not e['accepted']
            b,a=e['linear'],e['quadratic']
            optimum=0 if b>=0 else min(1.,-b/(2*a)) if a>0 else 1.
            assert abs(e['alpha']-optimum)<=1e-12
            assert abs(e['constant']+b+a-e['proposed'])<=2e-7*max(1,abs(e['proposed']))
            directions[e['iteration']]=e
            counts['non_descent_directions' if b>=0 else 'descent_directions']+=1
        elif e['trial']>=0:
            assert cycle['policy'] in (1,3) and e['iteration'] in directions
            d=directions[e['iteration']];alpha=d['alpha'] if d['alpha']<1 else .5
            assert alpha>0 and e['trial']<3 and abs(e['alpha']-alpha*.5**e['trial'])<=1e-12
            for key in ('constant','linear','quadratic','before','proposed'):assert e[key]==d[key]
            predicted=e['constant']+e['alpha']*(e['linear']+e['alpha']*e['quadratic'])
            assert abs(predicted-e['cost'])<=1e-8*max(1,abs(e['cost']))
            if e['accepted']:
                assert e['affine'] and e['geometry'] and e['h']>=-1e-5 and e['box']<=1e-12
                assert e['cost']<=e['constant']+1e-4*e['alpha']*e['linear']+1e-12
                assert e['cost']<=e['before']+1e-8
                counts['accepted_line_trials']+=1
            counts['line_trials']+=1
        else:
            assert e['trial']==-2 and cycle['policy'] in (2,3)
            counts['incumbent_attempts']+=1
            if e['accepted']:
                assert e['affine'] and e['geometry'] and e['h']>=-1e-5 and e['box']<=1e-12
                score=e['cost']+1e6*(max(0,-e['h']-1e-5)+e['box'])
                assert score<=e['before']+1e-8
                counts['accepted_incumbents']+=1
    return counts


def audit_case(directory,label):
    case=directory/label;request=read(case/'request.json');result=read(case/'result.json')
    baseline=read(directory/'baseline_request.json')
    for key in request.keys()|baseline.keys():
        if key not in ('output_json','merit_globalization','merit_activate_cycle'):assert request.get(key)==baseline.get(key),key
    assert baseline['max_solver_iterations']==baseline['dangerous_max_solver_iterations']==40
    report=check_case(case,read(HARDWARE/'request.json'))
    expected={'legacy':0,'line_search':1,'incumbent':2,'combined':3}[request['merit_globalization']]
    counts=Counter();routes=Counter();selected=[]
    for i,t in enumerate(result['trace']):
        assert t['globalization']['policy']==(expected if i>=request['merit_activate_cycle'] else 0)
        counts.update(check_globalization(t['globalization']))
        assert t['merit']['dropped']==0
        for e in t['merit']['events']:check_event(e)
        fallback=[e for e in t['globalization']['events'] if e['trial']==-2 and e['accepted']]
        regular=[e for e in t['merit']['events'] if e['phase'] in (0,2) and e['geometry_feasible'] and e['merit_pass']]
        if fallback:
            assert not regular
            e=fallback[-1];assert t['qp_result']['solver_status']==-1 and not t['qp_result']['solver_converged']
            routes['incumbent']+=1
        else:
            assert regular
            e=regular[-1];routes[check_event(e)]+=1
        assert abs(e['cost']-t['cost_audit']['native_objective'])<=1e-8*max(1,abs(e['cost']))
        assert t['accepted_prediction_minimum_h_m']>=-1e-5
        accepted=[e for e in t['globalization']['events'] if e['accepted']]
        if accepted:selected.append({'cycle':i,'target_index':t['target_index'],'events':accepted})
    if 'failed_globalization' in result:
        counts.update(check_globalization(result['failed_globalization']))
        assert result['failed_merit']['dropped']==0
        for e in result['failed_merit']['events']:check_event(e)
    assert sum(routes.values())==result['cycles']
    summary=read(case/'summary.json')
    assert summary['result_sha256']==entry.comm.sha(case/'result.json') and summary['passed']==result['passed']
    assert summary['returncode']==(0 if result['passed'] else 1)
    report.update(merit_globalization=request['merit_globalization'],activation_cycle=request['merit_activate_cycle'],
        globalization_statistics=dict(counts),committed_routes=dict(routes),accepted_globalization=selected,
        all_attempt_work_ms=timing_distribution([e['full_online_ms'] for e in result['cycle_attempts']]),
        dangerous_phase_entered=any(t['target_index']>=17 for t in result['trace']))
    if 'failed_attempt' in result:report['failed_attempt']=result['failed_attempt']
    if 'failed_globalization' in result:report['failed_globalization']=result['failed_globalization']
    return report


def audit(directory,labels):
    directory=directory.resolve();identity=read(directory/'identity.json')
    for item in identity['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
    parent=ROOT/identity['parent_identity']['path'];assert entry.comm.sha(parent)==identity['parent_identity']['sha256']
    budget.verify(parent.parent)
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    assert (directory/'source/prediction_geometry.cpp').read_text()==experiment.runtime_source((ROOT/'src/runtime/prediction_geometry.cpp').read_text())
    assert (directory/'source/main.cpp').read_text()==experiment.driver_source((parent.parent/'source/main.cpp').read_text())
    reports={label:audit_case(directory,label) for label in labels}
    old=read(ROOT/'build-deps/c12b-uniform40-merit/full_once/result.json')
    control=read(directory/'legacy_control/result.json')
    assert old['cycles']==control['cycles']==974 and old['failure']==control['failure']
    assert all(x[k]==y[k] for x,y in zip(old['trace'],control['trace']) for k in ('q','v','a','jerk'))
    fixed=[]
    for label in labels:
        r=reports[label]
        if r['activation_cycle']==974:
            d=read(directory/label/'result.json');assert len(d['trace'])>=974
            assert all(x[k]==y[k] for x,y in zip(d['trace'][:974],control['trace']) for k in ('q','v','a','jerk'))
            fixed.append({'case':label,'identical_prefix_cycles':974,'crossed_original_failure':len(d['trace'])>974,
                'failed_cycle_globalization':d['trace'][974]['globalization'] if len(d['trace'])>974 else d.get('failed_globalization')})
    ablation=None
    if 'full_line_only' in labels and 'full_combined' in labels:
        line=read(directory/'full_line_only/result.json');combined=read(directory/'full_combined/result.json')
        assert len(line['trace'])<=len(combined['trace'])
        assert all(x[k]==y[k] for x,y in zip(line['trace'],combined['trace']) for k in ('q','v','a','jerk'))
        assert combined['trace'][len(line['trace'])]['globalization']['events'][-1]['trial']==-2
        assert combined['trace'][len(line['trace'])]['globalization']['events'][-1]['accepted']
        ablation={'line_only_identical_prefix_cycles':len(line['trace']),
            'combined_next_cycle_uses_revalidated_incumbent':True}
    report={'schema':'microimpc.c12b-merit-globalization-validation.v1','date':'2026-11-24','audit_passed':True,
        'scope':'offline private QP40 merit experiment; unchanged 4N/1 ms physical/original-proxy post-audit; no hardware or stability certificate',
        'build_identity':ref(directory/'identity.json'),'auditor':ref(Path(__file__)),
        'legacy_exactly_reproduces_uniform40':True,'fixed_state_replays':fixed,'line_only_ablation':ablation,'cases':reports}
    if 'full_combined' in reports:
        report.update(selected_case='full_combined',selected_passed=reports['full_combined']['passed'])
    test=directory/'verification.json'
    if test.exists():
        v=read(test)
        assert v['passed']
        for f in v['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256']
        report['verification']=v
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    p.add_argument('--labels',nargs='+',default=['legacy_control','fixed_failure_line','fixed_failure_combined','full_combined','full_line_only'])
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();report=audit(a.directory,a.labels)
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:{'passed':v['passed'],'cycles':v['cycles'],'accepted_targets':v['accepted_targets'],
        'globalization':v['globalization_statistics']} for k,v in report['cases'].items()},ensure_ascii=False))


if __name__=='__main__':main()
