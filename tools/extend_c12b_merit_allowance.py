#!/usr/bin/env python3
"""Continue a recorded allowance trial after longer stop observation failed.

Failure evidence remains in the suite. Selection requires both original and
200-cycle stop criteria, not merely passing the first 20-cycle window.
"""
import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_merit_allowance as runner


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment',type=Path,required=True)
    parser.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost')
    args=parser.parse_args();output=args.experiment.resolve();base=args.base.resolve()
    runner.profile17.latency.verify_base(base)
    identity=json.loads((output/'identity.json').read_text())
    for item in identity['files']:assert runner.entry.comm.sha(ROOT/item['path'])==item['sha256']
    suite=json.loads((output/'summary.json').read_text())
    suite['short_window_first_passing_cost_allowance']=suite['selected_cost_allowance']
    suite['selected_cost_allowance']=None
    suite['additional_runners']={str(Path(__file__).relative_to(ROOT)):runner.entry.comm.sha(Path(__file__))}
    targets={t['name']:t for t in runner.entry.load_task()['targets'] if t['name'] in ('danger_25','danger_27')}

    def run(label,name,tolerance,dwell=20):
        result=runner.run_case(output,base,label,targets[name],tolerance,dwell)
        suite['trials'].append(result)
        (output/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')
        return result

    for tag,tolerance in [('allowance0005',.0005),('allowance001',.001)]:
        deep=run(tag+'_danger_27','danger_27',tolerance)
        if not deep['passed']:continue
        long_deep=run(tag+'_hold200_danger_27','danger_27',tolerance,200)
        if not long_deep['passed']:continue
        other=run(tag+'_danger_25','danger_25',tolerance)
        if not other['passed']:continue
        long_other=run(tag+'_hold200_danger_25','danger_25',tolerance,200)
        if not long_other['passed']:continue
        repeats=[run(tag+'_repeat_'+name,name,tolerance) for name in targets]
        if not all(r['passed'] for r in repeats):continue
        suite['selected_cost_allowance']=tolerance
        (output/'summary.json').write_text(json.dumps(suite,ensure_ascii=False,indent=2)+'\n')
        break


if __name__=='__main__':main()
