#!/usr/bin/env python3
"""Summarize the isolated HPIPM replay and four-variant closed-loop measurements."""
from pathlib import Path
import collections
import hashlib
import json
import statistics

ROOT = Path(__file__).resolve().parents[1]
ASSET = ROOT/'assets/environment_fields/c12a_per_link_30mm'

def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def stats(values):
    v=sorted(values)
    return {'samples':len(v),'mean_ms':statistics.mean(v),'p99_ms':v[int(.99*(len(v)-1))],
            'maximum_ms':v[-1],'over_16_ms':sum(x>16 for x in v)}

def main():
    summary={'scope':'offline computeStep timing; original geometry at 1 ms audited outside timing; no worst-case bound',
             'model':{'spheres':606,'environment_clearance_m':.030,'self_clearance_m':.001,'field_shift_m':.0001},
             'closed_loop':{},'replay':{},'artifacts':{},'tests':{'cpp_each_dependency':275,'python':121,'python_optional_sdk_skipped':1,'offline':37,'shua_checks':14}}
    for version,tag in [('old','solver_reuse'),('modern','modern_reuse')]:
        path=ASSET/f'runtime_solver_profile_{tag}.json'; r=json.loads(path.read_text())
        audit=ASSET/f'candidate_filter_validation_{tag}.json'; a=json.loads(audit.read_text())
        if not a['result']['passed']: raise ValueError('geometry audit failed')
        binary=Path(r['native_directory'])/'compare_bspline'
        library=Path(r['product_prefix'])/'lib/libmicroi_mpc.so'
        if sha(binary)!=r['executable_sha256'] or sha(library)!=r['microi_mpc_library_sha256']:
            raise ValueError('closed-loop binary/library changed after the profile')
        if a['executable_sha256']!=r['executable_sha256'] or a['microi_mpc_library_sha256']!=r['microi_mpc_library_sha256']:
            raise ValueError('audit and profile binary/library differ')
        summary['artifacts'][version]={'profile_sha256':sha(path),'audit_sha256':sha(audit)}
        groups=collections.defaultdict(list)
        for run in r['result']: groups[run['workload'],run['horizon'],run['variant']].append(run)
        for (name,horizon,variant),runs in groups.items():
            trace=[t for run in runs for t in run['run']['trace']]
            elapsed=[t['elapsed_ms'] for t in trace]
            item={**stats(elapsed),'runs':len(runs),'cycles':[len(x['run']['trace']) for x in runs],
                  'reached':all(x['run']['reached'] for x in runs),'errors':[x['run'].get('failure') for x in runs if not x['run']['reached']],
                  'original_geometry_deficient_cycles':sum(t.get('min_original_sample_h_m',0)<-1e-5 for t in trace),
                  'restorations':sum(t.get('feasibility_restorations',0) for t in trace),
                  'rows_mean':statistics.mean(t.get('qp_rows',0) for t in trace),
                  'qp_assembly_mean_ms':statistics.mean(t.get('qp_assembly_ms',0) for t in trace),
                  'qp_ipm_mean_ms':statistics.mean(t.get('qp_ipm_ms',0) for t in trace),
                  'qp_iterations_mean':statistics.mean(t.get('qp_iterations',0) for t in trace),
                  'reachable_rows_removed_mean':statistics.mean(t.get('qp_reachable_rows_removed',0) for t in trace),
                  'pool_wall_mean_ms':sum(x['provider']['batch_wall_seconds']*1000 for x in runs)/len(trace),
                  'online_mora_full_queries':sum(t.get('online_full_scene_queries',0) for t in trace),
                  'online_mora_self_queries':sum(t.get('online_self_queries',0) for t in trace),
                  'support_reuses':sum(x['provider'].get('support_reuses',0) for x in runs)}
            # Compare committed states only when corresponding traces have equal lengths.
            baseline=groups[name,horizon,'fused']; delta=0; comparable=True
            for run,b in zip(runs,baseline):
                if len(run['run']['trace'])!=len(b['run']['trace']): comparable=False; continue
                for t,u in zip(run['run']['trace'],b['run']['trace']):
                    if 'q' in t and 'q' in u: delta=max(delta,max(abs(x-y) for x,y in zip(t['q'],u['q'])))
            item['same_cycle_count_as_baseline']=comparable
            item['maximum_command_q_delta_rad']=delta if comparable else None
            summary['closed_loop'][f'{version}/{name}/N{horizon}/{variant}']=item
    replay_path=ASSET/'hpipm_replay_solver_reuse.json'; replay=json.loads(replay_path.read_text())
    if sha(replay['dataset'])!=replay['dataset_sha256']: raise ValueError('replay dataset changed')
    grouped=collections.defaultdict(list)
    for r in replay['runs']:
        if 'trace' in r: grouped[r['version'],r['horizon'],r['variant']]+=r['trace']
    for (version,horizon,variant),trace in grouped.items():
        summary['replay'][f'{version}/N{horizon}/{variant}']={**stats([t['elapsed_ms'] for t in trace]),
          'failed':sum(not t['success'] for t in trace),'rows_mean':statistics.mean(t['rows'] for t in trace),
          'iterations_mean_successful':statistics.mean(t['iterations'] for t in trace if t['success']),
          'maximum_q_delta_rad':max(t['q_delta'] for t in trace),'maximum_jerk_delta':max(t['jerk_delta'] for t in trace),
          'maximum_abs_tracking_objective_delta':max(abs(t['objective_delta']) for t in trace),
          'failures':[{'problem':t['problem'],'error':t['error']} for t in trace if not t['success']]}
    summary['artifacts']['replay_sha256']=sha(replay_path)
    recovery_path=ASSET/'hpipm_replay_recovery_cases.json'
    recovery=json.loads(recovery_path.read_text())
    if sha(recovery['dataset'])!=recovery['dataset_sha256']: raise ValueError('recovery dataset changed')
    recovery_groups=collections.defaultdict(list)
    for run in recovery['runs']:
        if 'trace' in run: recovery_groups[run['version'],run['variant']]+=run['trace']
    summary['recovery_replay']={f'{version}/{variant}':{'calls':len(trace),
       'failed':sum(not t['success'] for t in trace),
       'failed_problem_indices':sorted({t['problem'] for t in trace if not t['success']})}
       for (version,variant),trace in recovery_groups.items()}
    summary['artifacts']['recovery_replay_sha256']=sha(recovery_path)
    summary['post_measurement_change']='Only explicit offline capture of exhausted timed references now records the existing current-position/zero-derivative fallback; measured product-install binaries remain sealed. Control path unchanged.'
    summary['current_cpp_source_sha256']=sha(ROOT/'src/mpc/hpipm_solver.cpp')
    summary['recommended_configuration']={'hpipm_prefix':'build-deps/hpipm-modern/install',
        'fused_queries':True,'hpipm_reachable_screening':True,'compact_qp':True,
        'hpipm_condensed_horizon':0,'hpipm_dual_warm_start':False,'hpipm_hot_start':False,
        'hpipm_state_scaling':False,'reuse_supports':False,'library_defaults_changed':False}
    output=ASSET/'validation_summary_solver_reuse.json'
    output.write_text(json.dumps(summary,indent=2)+'\n')
    for k,v in summary['closed_loop'].items():
        if '/original_goal/' in k:
            print(k, f"{v['mean_ms']:.3f} ms; P99 {v['p99_ms']:.3f}; reached={v['reached']}")
    print(output)

if __name__=='__main__': main()
