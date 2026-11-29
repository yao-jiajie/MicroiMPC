#!/usr/bin/env python3
"""Verify QP12 native preparation and localhost stream without hardware motion."""
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
import c12b_qp12_hardware as hardware

ROOT=hardware.ROOT
read=hardware.read
sha=hardware.sha


def main():
    base=hardware.BUILD
    prepared=read(base/'validate/result.json')
    assert prepared['prepared'] and prepared['validation_only'] and not prepared['tcp_connection_attempted']
    identity=read(base/'identity.json')
    binary=base/'native/c12b_dangerous_hardware'
    assert sha(binary)==identity['binary_sha256']
    assert sha(hardware.OVERLAY/'libmicroi_mpc.so')==identity['inputs']['overlay_sha256']
    for name,digest in identity['inputs']['sources'].items():assert sha(ROOT/name)==digest
    reference=read(hardware.VERIFIED/'qp12_full27_queue/result.json')
    trials=[]
    for label in ['mock_full27','mock_full27_repeat']:
        case=base/label;r=read(case/'result.json');session=read(case/'session.json');mock=read(case/'mock.json')
        assert session['transport']=='mock' and session['controller_ip']=='127.0.0.1'
        assert session['qp_iteration_cap']==12 and session['algorithm_only'] is False and session['store_forecasts'] is False
        assert r['target_count']==27
        assert r['qp_iteration_trial']['effective_safe_cap']==r['qp_iteration_trial']['effective_danger_cap']==12
        assert mock['queue_continuity']['gap_count']==0
        assert mock['maximum_queue']<=mock['fifo_size']==3 and mock['cache_requests']==[10]
        assert mock['cache_state']=={'value':10,'tcp_open_during_rpc':False}
        assert mock['received_packets']==r['cycles']+2
        assert r['trajectory_rpc_entered'] and r['trajectory_rpc_exited']
        assert r['initial_state']==reference['initial_state'] and r['cycles']<=reference['cycles']
        assert read(case/'request.json')==read(hardware.VERIFIED/'qp12_full27_queue/request.json')
        for a,b in zip(r['trace'],reference['trace']):
            assert all(a[key]==b[key] for key in ['q','v','a','jerk','target_index','stable_cycles','target_accepted'])
        assert r['forecast_damping_trace']==reference['forecast_damping_trace'][:r['cycles']]
        assert not r['prediction_capture']['enabled']
        if r['passed']:
            assert mock['passed'] and r['native_passed'] and len(r['segments'])==27
            assert mock['acknowledged_packets']==mock['received_packets']-1 and r['playout']['passed']
            assert r['query_realtime']['effective_before_restore'] and r['cpu_residency']['threads_joined']
        else:
            assert not mock['passed'] and r['failure']
            assert not r['failed_attempt']['committed'] and r['failed_attempt']['command_state_preserved']
            assert mock['stops']>0 and mock['played_before_disconnect']
        commands=np.array([t['work_ms'] for t in r['trace']])
        trials.append({'case':str(case.relative_to(ROOT)),'passed':r['passed'],'failure':r['failure'],
            'failed_attempt':r.get('failed_attempt'),'committed_cycles':r['cycles'],'accepted_targets':len(r['segments']),
            'packets':mock['received_packets'],'acknowledged_packets':mock['acknowledged_packets'],
            'queue_gaps':0,'cache_lower_limit':10,'fifo_packets':3,'stop_requests':mock['stops'],
            'submitted_prefix_and_damping_bit_identical':True,
            'mean_committed_work_ms':float(commands.mean()),'p99_committed_work_ms':float(np.percentile(commands,99)),
            'maximum_committed_work_ms':float(commands.max()),'over_16ms':int((commands>16).sum()),
            'maximum_ack_ms':max(t['ack_ms'] for t in r['trace']),
            'command_ct_s':r['cycles']*.016 if r['passed'] else None,
            'native_result_sha256':sha(case/'native_result.json'),'result_sha256':sha(case/'result.json'),
            'mock_sha256':sha(case/'mock.json')})
    # Exact init and full command equality bind this localhost execution to the
    # independently audited physical extrema, 1ms samples and stop counters.
    motion=read(hardware.VERIFIED/'qp12_full27_queue/audit.json')
    original=read(hardware.VERIFIED/'qp12_full27_queue/original_audit.json')
    assert motion['audit_passed'] and motion['result_sha256']==sha(hardware.VERIFIED/'qp12_full27_queue/result.json')
    assert original['passed'] and original['source_result_sha256']==motion['result_sha256']
    with (base/'preparation_checks.log').open('w') as log:
        subprocess.run([sys.executable,'-m','unittest','discover','-s','tests/offline',
                        '-p','test_c12b_qp12_hardware.py','-v'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    result={'schema':'microimpc.c12b-qp12-hardware-preparation.v1','date':'2026-11-25',
        'prepared':True,'hardware_motion_started':False,'physical_hardware_validation':False,
        'all_stream_trials_passed':all(t['passed'] for t in trials),
        'completed_stream_trials':sum(t['passed'] for t in trials),
        'entry':'example/python/c12b_dangerous_goals.py --mode send',
        'entry_sha256':sha(ROOT/'example/python/c12b_dangerous_goals.py'),
        'native_build_identity_sha256':sha(base/'identity.json'),'binary_sha256':sha(binary),
        'overlay_sha256':sha(hardware.OVERLAY/'libmicroi_mpc.so'),
        'forecast_report_sha256':sha(hardware.PROOF),'effective_qp_cap':12,
        'damping':{'maximum_weight':.0002,'acceleration_gain':20,'velocity_gain':100,
            'trigger':'previous committed accepted forecast terminal/postponed-progress evidence',
            'ramp_cycles':16,'safe17_additional_weight':0},
        'localhost_trials':trials,
        'checks':{'python_rejection_checks':16,'cpp_stop_and_queue_checks':2,
            'python_log_sha256':sha(base/'preparation_checks.log'),'build_log_sha256':sha(base/'build.log'),
            'python_test_source_sha256':sha(ROOT/'tests/offline/test_c12b_qp12_hardware.py')},
        'trajectory_audit':{'scope':'same initial q/v/a and bit-identical command trace; no duplicate geometry samples',
            'samples_1ms':original['samples'],'minimum_original_environment_clearance_m':.03+original['minimum_environment_h_m'],
            'minimum_original_self_h_m':original['minimum_self_h_m'],
            'null_scope':'no returned self pair within 20mm activation; no global distance bound',
            'original_audit_sha256':sha(hardware.VERIFIED/'qp12_full27_queue/original_audit.json')},
        'timing_scope':'localhost three-packet FIFO and original 32ms cap; not cabinet occupancy, physical feedback control or WCET',
        'hardware_profile_scope':'C12B bare flange; actual workspace without physical obstacles, virtual CNC geometry only',
        'generator_sha256':sha(Path(__file__).resolve())}
    path=ROOT/'assets/environment_fields/c12b_proxy_30mm/qp12_hardware_preparation_validation.json'
    hardware.write(path,result)
    print(json.dumps({'prepared':True,'hardware_motion_started':False,'report':str(path),
                      'all_stream_trials_passed':result['all_stream_trials_passed'],
                      'completed_stream_trials':result['completed_stream_trials']},ensure_ascii=False))


if __name__=='__main__':main()
