#!/usr/bin/env python3
"""Offline audit of native cabinet/loopback output. Never opens robot connections.

Original-convex evidence may be reused only when every command q/v/a/jerk is
identical to the sealed audited simulation, with matching task and build.
Different commands require a new original-geometry audit; no such audit is
silently inferred from endpoint clearance.
"""
import argparse
from collections import deque
from datetime import date
import csv
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from c12b_dangerous_hardware import REPORT,entry,DEFAULT_CASE,TASK
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution

def read(p):return json.loads(p.read_text())
def ref(p):return {'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)}

def audit(case):
    result=read(case/'result.json');native=read(case/'native_result.json')
    request=read(case/'request.json');session=read(case/'session.json');identity=read(case/'build_identity.json')
    task=entry.load_task(TASK);report=read(REPORT);prior=read(DEFAULT_CASE/'result.json')
    assert request==read(DEFAULT_CASE/'request.json') and request['targets']==task['targets']
    assert session['task_sha256']==entry.comm.sha(TASK) and session['approved_report_sha256']==entry.comm.sha(REPORT)
    assert native['native_qp_cap']==20 and native['horizon']==32 and native['control_period_s']==.016
    assert native['feedback_control']=='disabled' and native['original_geometry_audit']['performed'] is False
    assert native['motion_limit_scales']=={'velocity':.5,'acceleration':1,'jerk':1}
    trace=native['trace'];assert len(trace)==native['cycles']
    hw=read(ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json')['limits']
    limits={'dof':6,'q_min':hw['position_min'],'q_max':hw['position_max'],'v_max':[.5*x for x in hw['velocity_max']],
        'a_max':hw['acceleration_max'],'jerk_max':hw['jerk_max']}
    initial={'q':task['start'],'v':[0]*6,'a':[0]*6}
    physical=(audit_command_limits({'trace':trace,'cycles':len(trace),'initial_state':initial,'joint_limits':limits,'control_period_s':.016})
        if trace else {'passed':True,'cycles':0,'scope':'no committed MPC commands; attempted packets require separate accounting'})
    if not trace:assert native['final_state']==initial
    history=deque(maxlen=200);old_index=None;accepted=[]
    for i,t in enumerate(trace):
        assert t['seq']==i+2 and 0<=t['target_index']<session['target_count']
        assert math.isfinite(t['prediction_h']) and t['prediction_h']>=-1e-5
        if t['target_index']!=old_index:
            assert t['target_index']==(0 if old_index is None else old_index+1)
            old_index=t['target_index'];history.clear()
        history.append(t['q']);drift=max(abs(q[j]-t['q'][j]) for q in history for j in range(6))
        assert abs(drift-t['drift'])<2e-12
        if t['target_accepted']:
            assert t['target_index']==len(accepted);accepted.append(t)
            if t['target_index']>=17:assert t['stable_cycles']>=200
            else:
                assert t['stable_cycles']>=5
                assert max(abs(a-b) for a,b in zip(t['q'],task['targets'][t['target_index']]['position']))<=.0001
    previous=initial;samples=0;maxima=[0.,0.];wire_equal=True
    with (case/'command_1ms.csv').open() as f,(DEFAULT_CASE/'actual_1ms.csv').open() as baseline_csv:
        baseline_rows=iter(csv.DictReader(baseline_csv))
        for row in csv.DictReader(f):
            reference_row=next(baseline_rows,None)
            wire_equal &= reference_row is not None and row['target_index']==reference_row['target_index'] and all(
                float(row[f'{key}{j}'])==float(reference_row[f'{key}{j}']) for key in ('q','v','a','j') for j in range(1,7))
            i,ms=divmod(samples,16);t=trace[i];dt=(ms+1)*.001
            if ms==0:previous=initial if i==0 else trace[i-1];maxima=[0.,0.]
            assert int(row['target_index'])==t['target_index']
            assert abs(float(row['time_s'])-((i+2)*16+ms)*.001)<1e-9
            for j in range(6):
                q,v,a,u=previous['q'][j],previous['v'][j],previous['a'][j],t['jerk'][j]
                expected=(q+v*dt+a*dt*dt/2+u*dt**3/6,v+a*dt+u*dt*dt/2,a+u*dt,u)
                for key,x in zip(('q','v','a','j'),expected):assert abs(float(row[f'{key}{j+1}'])-x)<2e-10
                maxima[0]=max(maxima[0],abs(expected[1]));maxima[1]=max(maxima[1],abs(expected[2]))
            if ms==15 and t['target_index']>=17 and t['stable_cycles']:
                assert maxima[0]<=.0002 and maxima[1]<=.001 and t['drift']<=.0001
            samples+=1
    assert samples==len(trace)*16
    packets=read(case/'packet_timing.json');sent=[p for p in packets if p['sent']]
    assert all(p['seq']==i and p['samples']==16 for i,p in enumerate(packets))
    assert native['sent_samples']==sum(p['samples'] for p in sent)
    fifo=native.get('fifo_configuration')
    cache=native.get('cache_configuration')
    if cache is not None:
        cache_value=session['controller_cache_frames']
        assert type(cache_value) is int and cache_value in (1,10)
        assert cache['requested_value']==cache_value
        if cache_value==10:
            assert cache['parameter']=='trajectory_fifo/trajectory_control_fifo_lower_limit'
        assert 'controller_fifo_packets' not in session
        lifecycle=read(case/'lifecycle.json')
        starts=[e for e in lifecycle if e['event']=='cache_rpc_begin']
        ends=[e for e in lifecycle if e['event']=='cache_rpc_end']
        assert len(starts)==len(ends)==int(cache['rpc_attempted'])
        if starts:
            assert starts[0]['time']['steady_ns']<=ends[0]['time']['steady_ns']
            assert ends[0]['succeeded']==cache['rpc_succeeded']
        if native['tcp_connection_attempted']:
            entered=next(e for e in lifecycle if e['event']=='enter_rpc_begin')
            assert cache['rpc_succeeded'] and ends[0]['time']['steady_ns']<entered['time']['steady_ns']
        if cache['rpc_attempted'] and not cache['rpc_succeeded']:
            assert not packets and not trace and not native['tcp_connection_attempted']
    if fifo is not None:
        assert fifo['requested_packets']==session['controller_fifo_packets']
        assert fifo['rpc_required']==(session['transport']!='recording')
        if session['transport']=='agilebot':assert fifo['requested_packets']==3
        lifecycle=read(case/'lifecycle.json')
        starts=[e for e in lifecycle if e['event']=='fifo_rpc_begin']
        ends=[e for e in lifecycle if e['event']=='fifo_rpc_end']
        assert len(starts)==len(ends)==int(fifo['rpc_attempted'])
        if starts:
            entered=next(e for e in lifecycle if e['event']=='enter_rpc_end')
            assert entered['time']['steady_ns']<=starts[0]['time']['steady_ns']<=ends[0]['time']['steady_ns']
            assert starts[0]['fifo_packets']==fifo['requested_packets']
            assert ends[0]['succeeded']==fifo['rpc_succeeded']
        if session['transport']!='recording':
            if packets:
                assert fifo['rpc_attempted'] and fifo['rpc_succeeded']
                assert ends[0]['time']['steady_ns']<packets[0]['send_begin']['steady_ns']
            if not fifo['rpc_succeeded']:assert not packets and not trace
    if native['native_passed']:
        assert len(accepted)==session['target_count'] and packets[-1]['last_fragment'] and not packets[-1]['ack_requested']
        assert all(p['acknowledged'] and not p['last_fragment'] for p in packets[:-1])
        assert len(sent)==len(trace)+2
        if session['transport']!='recording':assert native['trajectory_rpc_exited']
    # The native trace records the sent cubic endpoint; the older simulation
    # trace records the committed solver state. Their v/a roundoff can differ
    # at 1e-12. Compare the actual analytic wire samples exactly instead.
    prefix_equal=wire_equal and len(trace)<=len(prior['trace'])
    # Check the actual stored original-distance evidence only during this
    # explicitly requested offline audit, outside cabinet operation.
    for item in report['files']:
        if item['path'].endswith(('result.json','original_command_audit.csv')):
            assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    uncommitted_sent_samples=max(0,native['sent_samples']-32-samples)
    original_reused=prefix_equal and not uncommitted_sent_samples and report['original_geometry_audit']['passed']
    if session['transport']=='mock':
        mock=read(case/'mock.json')
        assert mock['passed']==result['passed']
        if result['passed']:assert mock['queue_continuity']['gap_count']==0 and mock['played_before_disconnect']
        if fifo is not None:
            assert mock['fifo_size_requests']==([fifo['requested_packets']] if fifo['rpc_attempted'] else [])
            if fifo['rpc_succeeded']:assert mock['fifo_size']==fifo['requested_packets']
            if result['passed']:
                assert mock['rpc_requests']==[0x4FA5,87244,0x5F1F0,26793]
                assert mock['maximum_queue']<=fifo['requested_packets']
        if cache is not None:
            assert mock['cache_requests']==([cache_value] if cache['rpc_attempted'] else [])
            assert mock['fifo_size']==session['mock_fifo']
            if result['passed']:
                assert mock['rpc_requests']==[0x4FA5,0x5F1F0,87244,26793]
                assert mock['cache_state']=={'value':cache_value,'tcp_open_during_rpc':False}
                assert mock['maximum_queue']<=session['mock_fifo']
    if session['transport']=='agilebot' and result['passed']:
        assert result['physical_stop_verified'] and read(case/'after_readonly.json')['passed']
    return {'schema':'microimpc.c12b-dangerous-hardware-validation.v1','date':date.today().isoformat(),'audit_passed':True,
        'passed':result['passed'],'native_passed':native['native_passed'],'transport':session['transport'],
        'scope':'recorded command/physical/queue/stop evidence; no hardware action by this auditor',
        'cycles':len(trace),'samples_1ms':samples,'accepted_targets':len(accepted),'failure':native['failure'],
        'sent_but_uncommitted_motion_samples':uncommitted_sent_samples,
        'physical_limits':physical,'original_commands_match_approved_simulation':prefix_equal,
        'fifo_configuration':fifo,
        'cache_configuration':cache,
        'original_convex_evidence_reused':original_reused,
        'original_convex_evidence_scope':'identical committed analytic commands and same approved model only; not servo collision certification',
        'timing':timing_distribution([t['work_ms'] for t in trace]) if trace else None,
        'approved_offline_report':ref(REPORT),'build_identity':ref(case/'build_identity.json'),
        'files':[ref(case/n) for n in ('request.json','session.json','native_result.json','result.json','command_1ms.csv',
            'packet_timing.json','lifecycle.json')],'auditor':ref(Path(__file__))}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();d=audit(a.case.resolve());a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:d[k] for k in ('audit_passed','passed','cycles','accepted_targets','original_commands_match_approved_simulation')},ensure_ascii=False))

if __name__=='__main__':main()
