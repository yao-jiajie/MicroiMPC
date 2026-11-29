#!/usr/bin/env python3
"""Three interleaved same-build pairs, followed by longer stop observations.

Baseline: original damping cost, serial independent execution queries.
Candidate: exact-pose execution memo plus existing conservative motion bounds.
Both retain all 512 prediction samples and 16 executed samples per cycle.
"""
import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_damping_latency as runner

CANDIDATE={'reuse_execution_clearance':True,'self_motion_certificate':True,'environment_motion_certificate':True}
BASELINE={'reuse_execution_clearance':False,'self_motion_certificate':False,'environment_motion_certificate':False}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--experiment',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost')
    args=p.parse_args();out=args.experiment.resolve();base=args.base.resolve()
    runner.verify_base(base)
    identity=json.loads((out/'identity.json').read_text())
    for f in identity['files']:assert runner.entry.comm.sha(ROOT/f['path'])==f['sha256']
    suite=json.loads((out/'summary.json').read_text())
    suite['paired_protocol']={'repetitions':3,'targets':['danger_25','danger_27'],'baseline':BASELINE,
        'candidate':CANDIDATE,'order':'alternate A/B by repetition and target; sequential processes; no other benchmark jobs'}
    targets=[t for t in runner.entry.load_task()['targets'] if t['name'] in ('danger_25','danger_27')]
    for repeat in range(3):
        for index,target in enumerate(targets):
            for optimized in ((False,True) if (repeat+index)%2==0 else (True,False)):
                label=f'paired_r{repeat+1}_'+('opt_' if optimized else 'base_')+target['name']
                trial=runner.run_case(out,base,label,target,options=CANDIDATE if optimized else BASELINE)
                trial.update(stage='paired',repetition=repeat+1,optimized=optimized)
                suite['trials'].append(trial)
                suite['additional_runners']={str(Path(__file__).relative_to(ROOT)):runner.entry.comm.sha(Path(__file__))}
                (out/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')
                if not trial['passed']:raise RuntimeError('paired case failed; retain evidence before further testing')
    for target in targets:
        trial=runner.run_case(out,base,'optimized_hold200_'+target['name'],target,dwell=200,options=CANDIDATE)
        trial.update(stage='extended_observation',optimized=True)
        suite['trials'].append(trial)
        (out/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')
        if not trial['passed']:raise RuntimeError('longer stop observation failed')


if __name__=='__main__':main()
