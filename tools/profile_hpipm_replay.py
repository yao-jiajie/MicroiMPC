#!/usr/bin/env python3
"""Replay one frozen HPIPM dataset with isolated old/new libraries, in alternating order."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

REPO = Path(__file__).resolve().parents[1]

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def snapshot():
    paths = [Path('/sys/devices/system/cpu/cpu0/cpufreq')/name for name in
             ('scaling_governor','energy_performance_preference','scaling_cur_freq','scaling_min_freq','scaling_max_freq')]
    paths += list(Path('/sys/class/thermal').glob('thermal_zone*/temp'))
    result = {}
    for path in paths:
        try: result[str(path)] = path.read_text().strip()
        except OSError: pass
    return result

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dataset', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--repeats', type=int, default=3)
    args = p.parse_args()
    if args.repeats < 1: p.error('repeats must be positive')
    cache = REPO/'build-deps/hpipm-modern/replay'
    cache.mkdir(parents=True, exist_ok=True)
    report = {'scope':'frozen physical QP inputs and exact recorded primal seeds; no geometry queries or robot transport',
              'dataset':str(args.dataset.resolve()),'dataset_sha256':sha(args.dataset),'versions':{},'runs':[]}
    for repeat in range(args.repeats):
        for version in (('old','modern') if repeat % 2 == 0 else ('modern','old')):
            root = REPO/'build-deps'/('environment-bspline' if version == 'old' else 'hpipm-modern')
            prefix = REPO/'build-deps'/('ocs2-test/install' if version == 'old' else 'hpipm-modern/install')
            binary = root/'native/hpipm_replay'
            library = root/'product-install/lib/libmicroi_mpc.so'
            env = os.environ.copy()
            env['LD_LIBRARY_PATH'] = str(prefix/'lib') + ':' + env.get('LD_LIBRARY_PATH','')
            linked = subprocess.check_output(['bash',str(REPO/'build-deps/run_microimpc.sh'),'ldd',str(binary)],
                                             cwd=REPO,env=env,text=True)
            resolved = {}
            for line in linked.splitlines():
                parts = line.split()
                if len(parts) > 2 and parts[1] == '=>' and parts[0].startswith(('libhpipm','libblasfeo','libmicroi_mpc')):
                    resolved[parts[0]] = parts[2]
                    expected = root/'product-install' if parts[0].startswith('libmicroi_mpc') else prefix
                    if not Path(parts[2]).resolve().is_relative_to(expected.resolve()):
                        raise ValueError(f'wrong shared library for {version}: {line}')
            variants = ['baseline','dual','hot','scaled','reachable','combined']
            if repeat % 2: variants = variants[:1] + variants[1:][::-1]
            request = {'dataset':str(args.dataset.resolve()),'variants':variants,'repeats':1}
            stem = f'{args.dataset.stem}_{version}_{repeat}'
            request_file, result_file, log_file = (cache/f'{stem}{suffix}' for suffix in ('_request.json','.json','.log'))
            request_file.write_text(json.dumps(request,indent=2)+'\n')
            before = snapshot()
            with log_file.open('w') as log:
                subprocess.run(['bash',str(REPO/'build-deps/run_microimpc.sh'),str(binary),str(request_file),str(result_file)],
                               cwd=REPO,env=env,check=True,stdout=log,stderr=subprocess.STDOUT)
            output = json.loads(result_file.read_text())
            for run in output['runs']:
                run.update(version=version,repeat=repeat)
                report['runs'].append(run)
            report['versions'][version] = {'binary_sha256':sha(binary),'library_sha256':sha(library),
                'hpipm_sha256':sha(prefix/'lib/libhpipm.so'),'blasfeo_sha256':sha(prefix/'lib/libblasfeo.so'),
                'hot_start_supported':output['hot_start_supported']}
            report['versions'][version]['resolved_libraries'] = resolved
            report.setdefault('system_snapshots',[]).append({'version':version,'repeat':repeat,'before':before,'after':snapshot()})
            args.output.parent.mkdir(parents=True,exist_ok=True)
            args.output.write_text(json.dumps(report,indent=2)+'\n')
            print(f'{version} repeat={repeat}: {len(output["runs"])} runs',flush=True)
    print(args.output)

if __name__ == '__main__':
    main()
