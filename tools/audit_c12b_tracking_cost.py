#!/usr/bin/env python3
"""Audit original-cost tuning trials without introducing extra regularizers."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry
from audit_c12b_stop_regularization import audit_case,reference,read,normalize_request

DEFAULT={'position':20.,'velocity':2.,'acceleration':.5,'jerk':0.}


def audit(experiment):
    experiment=Path(experiment).resolve();suite=read(experiment/'summary.json');identity=read(experiment/'identity.json')
    product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    assert identity['product_sha256']==product['product_sha256']
    for item in identity['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    for path,digest in suite.get('additional_runners',{}).items():assert entry.comm.sha(ROOT/path)==digest
    cases=[];baselines={}
    for trial in suite['trials']:
        case=ROOT/trial['case'];request=read(case/'request.json');result=read(case/'result.json')
        assert entry.comm.sha(case/'result.json')==trial['result_sha256']
        assert request['tracking_cost']==result['tracking_cost']==trial['weights']
        assert request['absolute_velocity_weight']==request['absolute_acceleration_weight']==0
        maximum=request['maximum_cycles_per_target'];assert maximum in (400,1000)
        assert request['max_solver_iterations']==12
        item=audit_case(case,maximum_cycles=maximum)
        assert all(item['weights'][k]==0 for k in ('velocity','acceleration','position','jerk'))
        assert not item['weights']['reference_compensation']
        item['tracking_cost']=request['tracking_cost'];item['maximum_cycles_per_target']=maximum
        cases.append(item);name=request['targets'][0]['name']
        if request['tracking_cost']==DEFAULT:
            baselines[name]=case
            old_path=ROOT/'build-deps/c12b-dangerous-goals/isolated_depths50'/name/'result.json'
            old=read(old_path)
            assert all(a[k]==b[k] for a,b in zip(result['trace'],old['trace']) for k in ('q','v','a','jerk'))
            assert result['cycles']==maximum and not result['passed']
            item['historical_command_prefix_equal']=True;item['historical_baseline']=reference(old_path)
    assert set(baselines)=={'danger_25','danger_27'}
    continuations=[]
    for item in cases:
        case=ROOT/item['case'];request=read(case/'request.json');name=request['targets'][0]['name'];base=baselines[name]
        normalized=normalize_request(request,case);original=normalize_request(read(base/'request.json'),base)
        for value in (normalized,original):
            value.pop('tracking_cost');value.pop('maximum_cycles_per_target')
        assert normalized==original
        if item['maximum_cycles_per_target']==1000:
            name=request['targets'][0]['name']
            short=next(c for c in cases if c['maximum_cycles_per_target']==400 and
                c['tracking_cost']==item['tracking_cost'] and read(ROOT/c['case']/'request.json')['targets'][0]['name']==name)
            a,b=read(case/'result.json'),read(ROOT/short['case']/'result.json')
            assert len(a['trace'])>=len(b['trace'])
            assert all(x[k]==y[k] for x,y in zip(a['trace'],b['trace']) for k in ('q','v','a','jerk'))
            continuations.append({'case':item['case'],'short_case':short['case'],'equal_command_prefix_cycles':len(b['trace'])})
    verification=None
    if (experiment/'verification.json').exists():
        verification=read(experiment/'verification.json')
        assert verification['passed'] and verification['case_results']=={
            c['case']:entry.comm.sha(ROOT/c['case']/'result.json') for c in cases}
        for item in verification['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    return {'schema':'microimpc.c12b-original-tracking-cost-validation.v1','date':'2026-11-23','audit_passed':True,
        'scope':'isolated direct dangerous targets; only original q/v/a/jerk tracking coefficients changed; 400-cycle trials are bounded screening, not 1000-cycle failure claims',
        'product_sha256':product['product_sha256'],'identity':identity,'cases':cases,'verification':verification,
        'long_run_prefix_checks':continuations,
        'files':[reference(experiment/'summary.json'),reference(experiment/'identity.json'),reference(Path(__file__)),reference(ROOT/'tools/audit_c12b_stop_regularization.py')]}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();report=audit(args.experiment)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{k:c[k] for k in ('case','tracking_cost','passed','cycles','last20_max_velocity_rad_s','last20_max_acceleration_rad_s2','last20_max_drift_rad','joint_goal_progress_projection')} for c in report['cases']],ensure_ascii=False,indent=2))


if __name__=='__main__':main()
