#!/usr/bin/env python3
"""Audit the complete 4N/8N/16N offline and localhost sampling-density matrix."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from audit_command_limits import audit_command_limits
from optimized_realtime_build import REPO, sha, verify
from profile_sequence_latency import percentile
from run_optimized_sequence import analytic_positions, read_json, verify_segments, write_json


def require(condition, message):
    if not condition:
        raise ValueError(message)


def reference(path):
    path=Path(path)
    return {'path':str(path.relative_to(REPO)), 'sha256':sha(path)}


def statistics(values):
    require(values and all(math.isfinite(v) and v>=0 for v in values),'missing/invalid timings')
    return {'cycles':len(values),'mean_ms':sum(values)/len(values),'p95_ms':percentile(values,.95),
            'p99_ms':percentile(values,.99),'maximum_ms':max(values),'over_16ms':sum(v>16 for v in values)}


def sampling(result, samples):
    s=result['prediction_sampling']
    require(s['segment_samples']==samples and s['future_geometry_poses']==32*samples and
            s['control_period_s']==.016 and s['horizon_s']==.512 and
            abs(s['geometry_spacing_s']-.016/samples)<1e-15,'effective geometry sampling differs')


def resources(result):
    rr,idle=result['query_realtime'],result['cpu_residency']
    require(rr['enabled'] and rr['effective_before_restore'] and rr['restore_errors']==0,'RR1 not retained/restored')
    require(len(rr['before_restore'])==len(rr['after_restore'])==4 and rr['rttime_limit_us']==200000,'RR1 scope changed')
    require(all((t['policy']&~(1<<30))==2 and t['priority']==1 for t in rr['before_restore']),'RR1 not effective')
    require(all((t['policy']&~(1<<30))==0 and t['priority']==0 for t in rr['after_restore']),'RR1 not restored')
    require(idle['enabled'] and idle['threads_joined'] and not idle['expired'] and idle['policy']=='SCHED_IDLE',
            'owned residency did not finish normally')
    require([w['cpu'] for w in idle['workers']]==[1,2,3,7] and all(w['timing_valid'] for w in idle['workers']),
            'residency CPU map/accounting differs')
    return {'restored':True,'joined':True,'extra_cpu_seconds':idle['total_cpu_seconds'],
            'residency_wall_seconds':idle['wall_seconds'],'mean_additional_cores':idle['mean_additional_cores'],
            'scope':idle['scope']}


def wire_audit(result, limits):
    wire=result['wire']
    require(len(wire)>=32 and len(wire)%16==0,'wire packet size/startup differs')
    initial=result['initial_state'];current=initial
    for i,p in enumerate(wire):
        require(abs(p['time_s']-i*.001)<1e-11,'wire time axis changed')
        require(all(math.isfinite(v) for k in ('q','v','a') for v in p[k]),'invalid wire state')
        if i<32:require(all(p[k]==initial[k] for k in ('q','v','a')),'startup is not the accepted hold')
    trace=[];error=0
    for offset in range(32,len(wire),16):
        points=wire[offset:offset+16];end=points[-1]
        jerk=[(end['a'][j]-current['a'][j])/.016 for j in range(6)]
        for sample,p in enumerate(points,1):
            t=sample*.001
            for j in range(6):
                q=current['q'][j]+current['v'][j]*t+current['a'][j]*t*t/2+jerk[j]*t*t*t/6
                v=current['v'][j]+current['a'][j]*t+jerk[j]*t*t/2
                a=current['a'][j]+jerk[j]*t
                error=max(error,abs(p['q'][j]-q),abs(p['v'][j]-v),abs(p['a'][j]-a))
        trace.append({**{k:end[k] for k in ('q','v','a')},'jerk':jerk});current=end
    require(error<1e-10,'wire cubic propagation failed')
    if trace:
        physical=audit_command_limits({'joint_limits':limits,'control_period_s':.016,'initial_state':initial,
                                       'trace':trace,'cycles':len(trace)})
    else:
        physical={'passed':True,'cycles':0,'scope':'startup hold only; no motion segment sent'}
    return {'samples':len(wire),'maximum_propagation_residual':error,'physical':physical}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir',type=Path,default=REPO/'build-deps/sampling-density')
    parser.add_argument('--output',type=Path,default=REPO/'assets/environment_fields/c12a_frame_30mm/sampling_density_validation.json')
    args=parser.parse_args();root=args.build_dir.resolve();identity=verify(root)
    origin=read_json(root/'product_origin.json')
    require(identity['product_sources']==origin['product_sources'] and identity['product_sha256']==origin['product_sha256'],
            'product sources/ABI changed in this adapter experiment')
    base=read_json(REPO/'build-deps/optimized-realtime/offline_sequence/request.json')
    profile=read_json(REPO/'config/virtual_realtime_low_latency_native.json')
    matrix=read_json(root/'matrix.json')
    require(matrix=={f'samples{s}':dict(profile,segment_samples=s) for s in (4,8,16)},'matrix changes more than sampling')
    offline_summary=read_json(root/'offline/summary.json')
    require(len(offline_summary['runs'])==9,'offline matrix incomplete')
    require(offline_summary['identity']['native']==sha(root/'native/run_target_sequence') and
            offline_summary['identity']['native_inputs']==identity['native_build_inputs'],'offline build identity differs')
    offline={};limits=None
    for s in (4,8,16):
        rows=[r for r in offline_summary['runs'] if r['variant']==f'samples{s}']
        require(len(rows)==3 and {r['repeat'] for r in rows}=={0,1,2},'missing offline repetition')
        values=[];attempts=[];runs=[];digests=set();phases={k:[] for k in ('geometry_batch_ms','qp_assembly_ms','qp_ipm_ms')}
        for row in rows:
            path=REPO/row['result'];r=read_json(path);request_path=path.with_name(path.stem+'_request.json')
            request=read_json(request_path)
            require(sha(path)==row['result_sha256'] and sha(request_path)==row['request_sha256'],'offline result/request changed')
            require(request==dict(base,**matrix[f'samples{s}'],output_json=str(path)),'offline problem differs beyond sampling')
            require(r['runtime_profile']=='low_latency' and not r['robot_transport_opened'] and r['control_cycle_budget_s']==0,
                    'offline timing scope differs')
            sampling(r,s);resource=resources(r)
            if limits is None:limits=r['joint_limits']
            require(r['joint_limits']==limits,'physical limits changed')
            require(bool(row['returncode'])!=r['all_reached'],'offline exit status mismatch')
            require(r['cycles']==len(r['trace']) and r['trace'],'missing offline trace')
            if r['all_reached']:
                require(len(r['segments'])==17,'completed run omitted targets');verify_segments(r)
            dense=analytic_positions(r);physical=audit_command_limits(r)
            require(all(t['max_slack']==0 and math.isfinite(t['min_original_1ms_h_m']) and
                        t['min_original_1ms_h_m']>=-1e-5 and t['min_model_h_m']>=-1e-5 for t in r['trace']),
                    'offline prefix geometry/slack audit failed')
            failed=r.get('failed_cycle')
            if failed:
                require(not r['all_reached'] and failed['committed_state_unchanged'] and failed['cycle']==r['cycles'],
                        'failed offline cycle changed command state')
                require(r['final_state']=={k:r['trace'][-1][k] for k in ('q','v','a')},'rejected offline proposal was committed')
            times=[t['elapsed_ms'] for t in r['trace']];values.extend(times);attempts.extend(times)
            if failed:attempts.append(failed['elapsed_ms'])
            for key in phases:phases[key].extend(t[key] for t in r['trace'])
            digests.add(row['command_sha256'])
            runs.append({**reference(path),'repeat':row['repeat'],'all_reached':r['all_reached'],
                'reached_targets':sum(t['reached'] for t in r['segments']),'failure':r['failure'],
                'completed_cycles':r['cycles'],'failed_cycle':failed,'timing':statistics(times),
                'original_minimum_h_m':r['min_original_1ms_h_m'],'analytic_sample_count':len(dense),
                'physical_extrema':physical,'resource':resource,
                'geometry_queries_range':[min(t['geometry_queries'] for t in r['trace']),max(t['geometry_queries'] for t in r['trace'])]})
        offline[str(s)]={'complete_runs':sum(r['all_reached'] for r in runs),'attempted_runs':3,
            'committed_cycle_timing':statistics(values),'maximum_including_failed_attempt_ms':max(attempts),
            'attempts_over_16ms':sum(t>16 for t in attempts),'repeat_commands_identical':len(digests)==1,
            'phase_means_ms':{key:sum(v)/len(v) for key,v in phases.items()},'runs':runs,
            'scope':'unpaced computeStep; per-cycle original geometry/analytic audits excluded from timings but present between cycles; incomplete runs are prefixes only'}
    mock={}
    for s in (4,8,16):
        summary_path=root/f'mock_samples{s}/summary.json';summary=read_json(summary_path)
        require(len(summary['runs'])==3,'localhost matrix incomplete')
        require(summary['identity']['binary']==identity['native_sha256'] and
                summary['identity']['product']==identity['product_sha256'] and
                summary['identity']['native_build_inputs']==identity['native_build_inputs'],'localhost build identity differs')
        values=[];attempts=[];cycles=[];runs=[]
        for row in summary['runs']:
            path=REPO/row['result'];r=read_json(path)
            request_path=path.with_name(path.stem+'_request.json');session_path=path.with_name(path.stem+'_session.json')
            request=read_json(request_path);session=read_json(session_path)
            require(sha(path)==row['result_sha256'] and sha(request_path)==row['request_sha256'] and
                    sha(session_path)==row['session_sha256'],'localhost artifacts changed')
            require(request==dict(base,**profile,segment_samples=s) and r['effective_request']==request,'localhost problem differs')
            require(session['transport']=='mock' and session['controller_ip']=='127.0.0.1' and
                    session['targets']==base['targets'] and session['initial_command_rad']==base['start'] and
                    session['speed_scale']==1 and session.get('ack_timeout_s',.020)==.020,'localhost workload/protocol changed')
            require(r['prepared'] and not r['validation_only'] and not r['robot_transport_opened'],'localhost mode/startup differs')
            sampling(r,s);resource=resources(r);wire=wire_audit(r,limits)
            require(r['original_geometry_audit']['passed'] and r['original_geometry_audit']['samples']==len(r['wire']),
                    'original geometry wire audit failed')
            require(bool(row['returncode'])!=r['all_reached'],'localhost exit status mismatch')
            require(row['mock']['error'] is None,'mock protocol assertion failed')
            failed=r.get('failed_attempt')
            require(row['passed'] == (row['timing_complete'] and r['all_reached'] and not r['failure']),
                    'prefix marked as complete')
            if row['passed']:
                require(r['reached_target_indices']==list(range(17)) and failed is None,'incomplete success')
                require(row['mock']['stops']==row['mock']['queue_underflows']==0 and row['mock']['played_before_disconnect'],
                        'completed localhost stream did not play continuously')
            else:
                require(not r['all_reached'] and bool(r['failure']) and failed is not None and row['mock']['stops']>=1,
                        'rejected localhost attempt did not preserve diagnostics and stop')
            times=[t['work_ms'] for t in r['trace']];values.extend(times);attempts.extend(times)
            cycles.extend(t['cycle_ms'] for t in r['trace'])
            for t in r['trace']:require(abs(t['cycle_ms']-t['ack_ms']-t['work_ms'])<1e-8,'ACK timing accounting differs')
            if failed:attempts.append(failed['work_ms'])
            runs.append({**reference(path),'passed':row['passed'],'failure':r['failure'],'completed_cycles':len(times),
                'reached_targets':len(r['reached_target_indices']),'maximum_recorded_work_ms':max(times) if times else None,
                'maximum_including_failed_attempt_ms':max(times+[failed['work_ms']] if failed else times) if times or failed else None,
                'failed_attempt':failed,'failed_attempt_phases':r.get('failed_attempt_phases'),
                'resource':resource,'wire_audit':wire,'original_geometry':r['original_geometry_audit'],'mock':row['mock']})
        mock[str(s)]={'complete_runs':sum(r['passed'] for r in runs),'attempted_runs':3,
            'committed_cycle_timing':statistics(values) if values else None,
            'maximum_including_failed_attempt_ms':max(attempts) if attempts else None,
            'attempts_over_16ms':sum(t>16 for t in attempts),
            'maximum_ack_inclusive_completed_cycle_ms':max(cycles) if cycles else None,'runs':runs,
            'summary':reference(summary_path),
            'scope':'original16ms non-ACK work gate and20ms ACK timeout; failed attempts include stop/error handling, never a full-sequence maximum'}
    preflights=[]
    for s in (8,16):
        path=root/f'preflight{s}/result.json';r=read_json(path)
        require(r['prepared'] and r['validation_only'] and not r['failure'] and not r['tcp_connection_attempted'] and
                not r['query_realtime']['enabled'] and not r['cpu_residency']['enabled'],'dense public preflight failed')
        sampling(r,s);preflights.append(reference(path))
    require(all(f'{s}N:' in (root/'sampling_checks.log').read_text() for s in (4,8,16)),
            'missing native dense-row test')
    require('23 incompatible profile cases passed' in (root/'profile_checks.log').read_text(),
            'profile/hardware-density rejection checks failed')
    require('Ran 5 tests' in (root/'launcher_tests.log').read_text() and '\nOK\n' in (root/'launcher_tests.log').read_text(),
            'launcher regression failed')
    require('Ran 2 tests' in (root/'metrics_tests.log').read_text() and '\nOK\n' in (root/'metrics_tests.log').read_text(),
            'timing-prefix regression failed')
    verify(root)
    result={'schema':'microimpc.prediction-sampling-validation.v1','test_execution_complete':True,
        'scope':'C12A static virtual scene,17 sequential goals,N32/512ms; offline and127.0.0.1 only; no physical robot',
        'default_segment_samples':4,'hardware_dense_sampling_admitted':False,
        'matrix_definition':matrix,'execution_counts':{'offline_runs':9,'localhost_runs':9},
        'host_rt_bandwidth':{'runtime_us':int(Path('/proc/sys/kernel/sched_rt_runtime_us').read_text()),
            'period_us':int(Path('/proc/sys/kernel/sched_rt_period_us').read_text()),
            'scope':'read-only context; no kernel throttling events measured and no causal attribution'},
        'unchanged':{'control_period_ms':16,'horizon':32,'horizon_ms':512,'jerk_variables':192,
            'environment_clearance_mm':30,'self_clearance_mm':1,'field_shift_mm':.1,'query_lanes':4,
            'query_cpus':[1,2,3,7],'query_policy':'RR1','extra_residency_threads':4,
            'send_points_per_packet':16,'send_sample_ms':1,'sender_non_ack_budget_ms':16,'ack_timeout_ms':20},
        'offline':offline,'localhost':mock,'public_preflights':preflights,
        'identity':reference(root/'build_identity.json'),'product_origin':reference(root/'product_origin.json'),
        'offline_summary':reference(root/'offline/summary.json'),'matrix':reference(root/'matrix.json'),
        'regressions':{name:reference(root/name) for name in ('sampling_checks.log','profile_checks.log',
            'launcher_tests.log','metrics_tests.log')},
        'native_check_binaries':{name:reference(root/'native'/name) for name in
            ('sampling_density_checks','realtime_profile_checks')},
        'initial_fixture_failure_retained':reference(root/'sampling_checks_initial_fixture_failure.log'),
        'sources':{name:reference(REPO/name) for name in ('tools/audit_sampling_density.py','tools/benchmark_virtual_latency.py',
            'tools/benchmark_virtual_realtime.py','tools/run_optimized_sequence.py','tools/run_optimized_realtime.py',
            'tools/build_optimized_realtime.sh')},
        'limitations':['finite observations, not WCET','offline unpaced RR workload is different from paced ACK sender',
            'failed sequences are prefixes, not full workload statistics','denser discrete samples are not continuous collision certification',
            'original geometry audit is outside timing','no actual controller, visual servo or servo tracking measurement']}
    write_json(args.output,result)
    print(json.dumps({mode:{s:{k:v[k] for k in ('complete_runs','attempted_runs','committed_cycle_timing',
        'maximum_including_failed_attempt_ms')} for s,v in result[mode].items()} for mode in ('offline','localhost')},indent=2))


if __name__=='__main__':
    main()
