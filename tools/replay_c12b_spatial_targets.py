#!/usr/bin/env python3
"""Export six-column trajectory data and replay the redesigned 27-target task."""
import argparse
import csv
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_spatial_targets import BUILD,entry,DEFAULT_CASE

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',type=Path,default=DEFAULT_CASE)
    p.add_argument('--speed',type=float,default=2.)
    p.add_argument('--prepare-only',action='store_true')
    a=p.parse_args();case=a.case.resolve()
    data=json.loads((case/'result.json').read_text());request=json.loads((case/'request.json').read_text())
    assert not data['robot_transport_opened'] and request['robot_transport']=='disabled'
    assert a.speed>0 and a.speed<=10
    out=case/'replay';out.mkdir(exist_ok=True)
    with (out/'actual_4ms.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(request['start']);count=1
        with (case/'actual_1ms.csv').open() as stream:
            for i,row in enumerate(csv.DictReader(stream),1):
                if i%4==0:writer.writerow([row[f'q{j}'] for j in range(1,7)]);count+=1
    with (out/'targets.csv').open('w',newline='') as f:
        csv.writer(f).writerows(t['position'] for t in request['targets'])
    command=['bash',str(ROOT/'build-deps/run_microimpc.sh'),str(BUILD/'viewer/microi_mpc_scene_viz'),
        str(ROOT/'assets/machine_c12b_virtual'),'--path',str(out/'actual_4ms.csv'),'--sample-period','.004',
        '--targets',str(out/'targets.csv'),'--play','--speed',str(a.speed),'--no-decimate','--no-tools',
        '--no-info','--no-collision','--safe','.030','--trace-overlay','--window','1280,800']
    # File content is six q columns only: scene_viz does not read time/target
    # columns from the native evidence CSV. Keep its 4 ms timebase explicit.
    script='#!/usr/bin/env bash\nset -euo pipefail\ncd '+shlex.quote(str(ROOT))+'\nexec '+shlex.join(command)+'\n'
    (out/'run.sh').write_text(script);(out/'run.sh').chmod(0o755)
    (out/'identity.json').write_text(json.dumps({'source_result_sha256':entry.comm.sha(case/'result.json'),
        'source_csv_sha256':entry.comm.sha(case/'actual_1ms.csv'),'request_sha256':entry.comm.sha(case/'request.json'),
        'trajectory_points':count,'sample_period_s':.004,'complete_task':data['passed'],
        'accepted_targets':sum(t['accepted'] for t in data['segments']),
        'path_sha256':entry.comm.sha(out/'actual_4ms.csv'),'targets_sha256':entry.comm.sha(out/'targets.csv')},indent=2)+'\n')
    print(f'{count} points; complete={data["passed"]}; {out}/run.sh',flush=True)
    if not a.prepare_only:
        with (out/'viewer.log').open('w') as log:
            subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)

if __name__=='__main__':main()
