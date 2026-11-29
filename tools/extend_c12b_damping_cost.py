#!/usr/bin/env python3
"""Repeat a successful damping profile with a stricter 200-cycle stop window.

The nominal goal, per-cycle MIR and QP are unchanged. Only the observation
window increases from 20 to 200 cycles, including the position drift window.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from run_c12b_damping_cost import entry, environment


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--experiment', type=Path, required=True)
    args = p.parse_args(); base = args.experiment.resolve()
    identity = json.loads((base/'identity.json').read_text())
    assert identity['base_product_sha256'] == entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    for item in identity['files']: assert entry.comm.sha(ROOT/item['path']) == item['sha256']
    suite = json.loads((base/'summary.json').read_text())
    successful = [t for t in suite['trials'] if t['passed'] and t['cost']['weight']>0]
    assert len(successful) == 2 and len({json.dumps(t['cost'], sort_keys=True) for t in successful}) == 1
    for previous in successful:
        short = ROOT/previous['case']; original = json.loads((short/'request.json').read_text())
        assert entry.comm.sha(short/'result.json') == previous['result_sha256']
        case = base/('hold200_'+original['targets'][0]['name']); case.mkdir()
        request = entry.prepare(case, entry.load_task(), tail_only=True, unsafe_policy='direct', original_geometry_policy='deferred')
        request.update(targets=original['targets'], damping_feedback_cost=original['damping_feedback_cost'],
                       absolute_velocity_weight=0, absolute_acceleration_weight=0, maximum_cycles_per_target=1000,
                       safe_stop_dwell_cycles=200, minimum_response_cycles=200)
        (case/'request.json').write_text(json.dumps(request, ensure_ascii=False, indent=2)+'\n')
        print('start', case.name, 'dwell 200 cycles', flush=True)
        with (case/'native.log').open('w') as log:
            completed = subprocess.run([str(base/'native/c12b_dangerous_goals'), str(case/'request.json'), str(case)],
                cwd=ROOT, env=environment(base/'overlay'), stdout=log, stderr=subprocess.STDOUT)
        result = json.loads((case/'result.json').read_text())
        record = {'case': str(case.relative_to(ROOT)), 'passed': result['passed'], 'cycles': result['cycles'],
                  'failure': result.get('failure', ''), 'cost': result['damping_feedback_cost'],
                  'returncode': completed.returncode, 'result_sha256': entry.comm.sha(case/'result.json'),
                  'short_case': previous['case']}
        suite['trials'].append(record)
        suite['additional_runners'] = {str(Path(__file__).relative_to(ROOT)): entry.comm.sha(Path(__file__))}
        (base/'summary.json').write_text(json.dumps(suite, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps(record, ensure_ascii=False), flush=True)


if __name__ == '__main__': main()
