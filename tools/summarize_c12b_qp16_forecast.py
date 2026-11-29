#!/usr/bin/env python3
"""Seal uniform QP-cap evidence; report completion and timing independently."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'build-deps/c12b-forecast-qp16-20261125'


def read(path):
    return json.loads(path.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stats(trace):
    values=np.array([t['work_ms'] for t in trace])
    return {'cycles':len(values),'mean_ms':float(values.mean()),
            'p95_ms':float(np.percentile(values,95)),'p99_ms':float(np.percentile(values,99)),
            'maximum_ms':float(values.max()),
            'over_16ms':int((values>16).sum()),'scope':'committed cycles only; includes forecast processing; excludes ACK'}


def main():
    global BUILD
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--qp-cap',type=int,choices=[12,16],default=16)
    p.add_argument('--labels',nargs='+',help='case labels in the sealed build; QP12 defaults to its two queued repetitions')
    args=p.parse_args();cap=args.qp_cap
    BUILD=ROOT/f'build-deps/c12b-forecast-qp{cap}-20261125'
    identity=read(BUILD/'identity.json')
    for name in ['source/main.cpp','source/hpipm_solver.cpp','overlay/libmicroi_mpc.so','native/c12b_dangerous_hardware']:
        path=BUILD/name
        assert sha(path)==identity['files'][str(path.relative_to(ROOT))]
    reports=[];results=[]
    labels=args.labels or [f'qp{cap}_full27_queue',
        f'qp{cap}_full27_queue_repeat' if cap==12 else f'qp{cap}_full27_algorithm']
    for label in labels:
        case=BUILD/label;r=read(case/'result.json');s=read(case/'session.json')
        a=read(case/('forecast_audit.json' if s['algorithm_only'] else 'audit.json'))
        assert a['audit_passed'] and a['result_sha256']==sha(case/'result.json')
        assert s['qp_iteration_cap']==cap and r['native_qp_cap']==cap
        assert r['qp_iteration_trial']['effective_safe_cap']==r['qp_iteration_trial']['effective_danger_cap']==cap
        assert s['transport']=='recording' and not r['tcp_connection_attempted'] and not r['tcp_opened']
        report={
            'case':str(case.relative_to(ROOT)),'passed':r['passed'],'failure':r['failure'],
            'algorithm_only':s['algorithm_only'],'realtime_validation_passed':r['realtime_validation_passed'],
            'cycles':r['cycles'],'accepted_targets':len(r['segments']),
            'effective_caps':r['qp_iteration_trial'],'failed_attempt':r.get('failed_attempt'),
            'committed_timing':stats(r['trace']),
            'maximum_consecutive_over_16ms':r['maximum_consecutive_nominal_overruns'],
            'maximum_work_cycle':{k:max(r['trace'],key=lambda t:t['work_ms'])[k]
                for k in ['seq','target_index','work_ms','solve_ms','budget_ms','geometry_iterations','prediction_h']},
            'command_ct_s':r['cycles']*.016 if r['passed'] else None,
            'targets':[{'target':t['index']+1,'cycles':t['cycles'],'command_ct_s':t['cycles']*.016} for t in r['segments']],
            'audit_sha256':sha(case/('forecast_audit.json' if s['algorithm_only'] else 'audit.json')),
            'result_sha256':sha(case/'result.json'),
        }
        if not s['algorithm_only'] and not r['passed']:
            assert not r['passed'] and r['failed_attempt']['command_state_preserved'] and not r['failed_attempt']['committed']
        if r['passed']:
            safe=[t for t in r['trace'] if t['target_index']<17];danger=[t for t in r['trace'] if t['target_index']>=17]
            report.update(safe_command_ct_s=len(safe)*.016,dangerous_command_ct_s=len(danger)*.016)
        original=case/'original_audit.json'
        if original.exists():
            g=read(original)
            assert g['passed'] and g['source_result_sha256']==sha(case/'result.json')
            report['original_geometry_audit']={
                'samples':g['samples'],'minimum_environment_h_m':g['minimum_environment_h_m'],
                'minimum_self_h_m':g['minimum_self_h_m'],'scope':g['scope'],'sha256':sha(original)}
        reports.append(report);results.append(r)
    reference=max(results,key=lambda r:len(r['trace']))
    for candidate in results:
        assert candidate['initial_state']==reference['initial_state']
        for a,b in zip(candidate['trace'],reference['trace']):
            assert all(a[k]==b[k] for k in ['target_index','q','v','a','jerk'])
        assert candidate['forecast_damping_trace']==reference['forecast_damping_trace'][:candidate['cycles']]
    queued_trials=[r for r in reports if not r['algorithm_only']]
    assert queued_trials
    passed=sum(r['passed'] for r in queued_trials)
    queued_success=passed==len(queued_trials)
    hardware=read(ROOT/'assets/environment_fields/c12b_proxy_30mm/prediction_damping_validation.json')['hardware_entry_unchanged']
    for name,digest in hardware.items():assert sha(ROOT/name)==digest
    report={
        'schema':f'microimpc.c12b-uniform-qp{cap}-forecast-validation.v1','date':'2026-11-25',
        'request':f'Uniform native QP iteration cap {cap} for safe17 and dangerous10.',
        'hardware_actions':False,'adopted_for_hardware':False,
        'status':f'qp{cap}_queued_task_'+('passed' if queued_success else 'not_all_passed'),'trials':reports,
        'all_submitted_prefixes_match_bit_for_bit':True,
        'original_audit_reuse_scope':'A complete same-initial-state, bit-identical q/v/a/jerk trace has identical 1ms execution samples; repeated timing does not create new geometry samples.',
        'queued_trials':len(queued_trials),'queued_trials_passed':passed,
        'pooled_queued_timing':stats([t for r,item in zip(results,reports)
            if not item['algorithm_only'] for t in r['trace']]),
        'preserved':'MIR direct, N32/512ms, v0.5/a1/j1, env30mm/self1mm, 7 lanes RR1, 4N geometry, 1ms motion and continuous extrema, danger200-cycle stop.',
        'cap_scope':f'{cap} is each native QP solve cap; one cycle may solve several QPs and perform correction/geometry queries.',
        'timing_caution':'Failed attempt elapsed time includes exception unwind; not a completed cycle or WCET. Algorithm-only timing has no queue bound.',
        'original_geometry_audit':'See trial-specific evidence; absent trial audit means runtime full 4N provider checks and independent motion audit only.',
        'hardware_entry_unchanged':hardware,'generator_sha256':sha(Path(__file__).resolve()),
    }
    path=ROOT/f'assets/environment_fields/c12b_proxy_30mm/qp{cap}_forecast_validation.json'
    path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'report':str(path),'trials':len(reports),'prefix_identical':True,
                      'queued_trials_passed':passed,'all_queued_passed':queued_success},ensure_ascii=False))


if __name__=='__main__':
    main()
