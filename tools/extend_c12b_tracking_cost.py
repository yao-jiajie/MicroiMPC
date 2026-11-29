#!/usr/bin/env python3
"""Append a chosen original-weight profile using already verified input assets."""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry


def relocate(value,old,new):
    if isinstance(value,dict):return {k:relocate(v,old,new) for k,v in value.items()}
    if isinstance(value,list):return [relocate(v,old,new) for v in value]
    return value.replace(str(old),str(new)) if isinstance(value,str) else value


def extend(experiment,label,weights,maximum=400,names=('danger_25','danger_27')):
    experiment=Path(experiment).resolve();identity=json.loads((experiment/'identity.json').read_text())
    assert entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']==identity['product_sha256']
    for item in identity['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    assert set(weights)=={'position','velocity','acceleration','jerk'}
    assert all(math.isfinite(v) and v>=0 for v in weights.values()) and weights['position']>0
    assert re.fullmatch('[a-z0-9_]+',label) and maximum in (400,1000)
    summary=json.loads((experiment/'summary.json').read_text());trials=[]
    for name in names:
        assert name in ('danger_25','danger_27')
        source=experiment/('baseline_'+name);case=experiment/(label+'_'+name);case.mkdir()
        request=relocate(json.loads((source/'request.json').read_text()),source,case)
        request.update(tracking_cost=weights,maximum_cycles_per_target=maximum)
        assert request['absolute_velocity_weight']==request['absolute_acceleration_weight']==0
        (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
        print('start',case.name,weights,'max_cycles',maximum,flush=True)
        with (case/'native.log').open('w') as log:
            run=subprocess.run([str(experiment/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
                cwd=ROOT,env=entry.comm.runtime_environment(),stdout=log,stderr=subprocess.STDOUT)
        result=json.loads((case/'result.json').read_text())
        trial={'case':str(case.relative_to(ROOT)),'weights':weights,'passed':result['passed'],'cycles':result['cycles'],
               'failure':result.get('failure',''),'returncode':run.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
        trials.append(trial);summary['trials'].append(trial)
        summary.setdefault('additional_runners',{})[str(Path(__file__).relative_to(ROOT))]=entry.comm.sha(Path(__file__))
        (experiment/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(trial,ensure_ascii=False),flush=True)
    return trials


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True)
    p.add_argument('--label',required=True);p.add_argument('--weights',required=True,help='position,velocity,acceleration,jerk')
    p.add_argument('--maximum-cycles',type=int,choices=(400,1000),default=400)
    p.add_argument('--targets',nargs='+',choices=('danger_25','danger_27'),default=['danger_25','danger_27'])
    args=p.parse_args();values=[float(v) for v in args.weights.split(',')]
    if len(values)!=4:raise ValueError('four tracking weights required')
    extend(args.experiment,args.label,dict(zip(('position','velocity','acceleration','jerk'),values)),args.maximum_cycles,args.targets)


if __name__=='__main__':main()
