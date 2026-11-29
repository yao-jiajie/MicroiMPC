#!/usr/bin/env python3
"""Independent feature, causal weight, horizon-dynamics and command audit."""
import argparse
from collections import deque
from pathlib import Path
import numpy as np
from run_c12b_tail_damping_tuning import read,write,sha
from audit_c12b_tail_damping_tuning import audit as command_audit

def audit(case):
    report=command_audit(case);r=read(case/'result.json');req=read(case/'request.json')
    meta=r['prediction_capture'];policy=r['forecast_damping'];shape=tuple(meta['shape'])
    path=case/meta['data_file'];assert shape==(r['cycles'],32,4,6) and path.stat().st_size==np.prod(shape)*8
    plan=np.memmap(path,dtype='<f8',mode='r',shape=shape);assert np.isfinite(plan).all()
    assert len(r['forecast_damping_trace'])==r['cycles']
    endpoint_history=deque(maxlen=64);error_history=deque(maxlen=64)
    prev=r['initial_state'];old=None;level=evidence=release=hold=0;latched=False;groups={};max_dyn=0
    best_error=activation_best=float('inf')
    maximum=r['tail_damping_cost']['weight'];has_postponement='postponement_history' in policy
    for i,(forecast,t,d) in enumerate(zip(plan,r['trace'],r['forecast_damping_trace'])):
        index=t['target_index'];assert d['seq']==t['seq'] and d['target_index']==index
        if index!=old:
            old=index;level=evidence=release=hold=0;latched=False;endpoint_history.clear();error_history.clear()
            best_error=activation_best=float('inf')
            groups[str(index+1)]={'cycles':0,'nonzero_cycles':0,'first_nonzero_cycle':None,'releases':0,'postponement_cycles':0}
        group=groups[str(index+1)];group['cycles']+=1
        expected=maximum*level/16
        assert abs(d['weight']-expected)<1e-16 and abs(r['terminal_trace'][i]['weight']-expected)<1e-16
        assert not r['terminal_trace'][i]['probe_performed']
        if index<17:assert expected==0
        q,v,a,u=[forecast[:,k,:] for k in range(4)];goal=np.array(req['targets'][index]['position'])
        endpoint=q[-1];error=float(np.linalg.norm(endpoint-goal));endpoint_history.append(endpoint.copy());error_history.append(error)
        best_error=min(best_error,error)
        h=np.array(endpoint_history);es=np.array(error_history)
        data={'horizon_span':np.max(np.ptp(q,axis=0)),'tail_span':np.max(np.ptp(q[-8:],axis=0)),
            'tail_gain':np.linalg.norm(q[-8]-goal)-error,'endpoint_error':error,
            'endpoint_drift':np.max(np.abs(h[-9:]-endpoint)),
            'tail_velocity':np.max(np.abs(v[-8:])),'tail_acceleration':np.max(np.abs(a[-8:]))}
        long_span=shift=mean_gain=error_span=0
        if len(h)==64:
            long_span=np.max(np.ptp(h,axis=0));shift=np.max(np.abs(h[-16:].mean(0)-h[:16].mean(0)))
            mean_gain=es[:16].mean()-es[-16:].mean();error_span=np.ptp(es)
        postponed=has_postponement and len(h)==64 and long_span<=.010 and shift<=.003 and abs(mean_gain)<=.0005 and error_span<=.002
        if has_postponement:
            data.update(long_endpoint_span=long_span,mean_endpoint_shift=shift,mean_error_gain=mean_gain,endpoint_error_span=error_span)
            assert d['postponed']==bool(postponed)
        for key,value in data.items():assert abs(d[key]-value)<1e-10,(i,key,d[key],value)
        assert np.max(np.abs(np.array(d['endpoint'])-endpoint))<1e-12
        ready=len(h)>=9;assert d['history_ready']==ready
        terminal=r['terminal_policy']['goal_h'][index] < -1e-5 and error>.0001 and \
            ((ready and data['horizon_span']<=.030 and data['tail_span']<=.002 and abs(data['tail_gain'])<=.0001 and data['endpoint_drift']<=.001) or postponed)
        if policy.get('release_policy')=='new_endpoint_best_after_hold':
            if latched:hold+=1
            restarting=latched and hold>=48 and len(h)==64 and error<activation_best-.002 and mean_gain>.002 and shift>.003
        else:
            restarting=latched and not postponed and (data['horizon_span']>.060 or (data['endpoint_drift']>.003 and abs(data['tail_gain'])>.0005))
        release=release+1 if restarting else 0
        if release>=3:
            if latched:group['releases']+=1
            latched=False;hold=0;evidence=0
        else:
            evidence=evidence+1 if terminal else 0
            if evidence>=4 and not latched:latched=True;hold=0;activation_best=best_error
        level=min(16,level+1) if latched else max(0,level-1)
        assert d['terminal']==bool(terminal) and d['restart']==bool(restarting) and d['latched']==latched
        assert d['evidence']==evidence and d['release_evidence']==release and d['ramp']==level
        if 'best_endpoint_error' in d:
            assert abs(d['best_endpoint_error']-best_error)<1e-10 and d['latched_cycles']==hold
            if np.isfinite(activation_best):assert abs(d['activation_best_error']-activation_best)<1e-10
            else:assert d['activation_best_error'] is None
        assert abs(d['next_weight']-maximum*level/16)<1e-16
        if expected>0:
            group['nonzero_cycles']+=1
            if group['first_nonzero_cycle'] is None:group['first_nonzero_cycle']=i
        group['postponement_cycles']+=int(postponed)
        # Every captured prediction is the analytic constant-jerk chain from
        # the command that preceded its successful send/commit.
        q0=np.vstack([prev['q'],q[:-1]]);v0=np.vstack([prev['v'],v[:-1]]);a0=np.vstack([prev['a'],a[:-1]])
        errors=[np.max(np.abs(q-(q0+v0*.016+a0*.016**2/2+u*.016**3/6))),
            np.max(np.abs(v-(v0+a0*.016+u*.016**2/2))),np.max(np.abs(a-(a0+u*.016)))]
        max_dyn=max(max_dyn,*errors);assert max(errors)<1e-10
        assert np.max(np.abs(forecast[0]-np.array([t[k] for k in ['q','v','a','jerk']])))<1e-12
        prev=t
    report.update(forecast_features_verified=True,causal_previous_forecast_weights_verified=True,
        maximum_horizon_dynamics_residual=max_dyn,forecast_groups=groups,
        nonzero_damping_cycles=sum(g['nonzero_cycles'] for g in groups.values()),
        forecast_releases=sum(g['releases'] for g in groups.values()),
        source='accepted MPC forecasts after command commit; no current-command trend detector',
        data_sha256=sha(path),additional_cycle_geometry_queries=0)
    write(case/'forecast_audit.json',report)
    print({k:report[k] for k in ['audit_passed','simulation_passed','realtime_validation_passed','cycles','ct_s','nonzero_damping_cycles','forecast_releases']})
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);a=p.parse_args();audit(a.case)
