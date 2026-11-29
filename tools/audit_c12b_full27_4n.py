#!/usr/bin/env python3
"""Audit the 4N-only replay, including an uncommitted dense-check rejection."""
import argparse
import csv
from itertools import zip_longest
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import entry
from audit_command_limits import audit_command_limits
from audit_c12b_dangerous_goals import timing_distribution


def read(p):return json.loads(p.read_text())
def ref(p):return {'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)}


def audit(directory,label='full_once'):
    directory=Path(directory).resolve();case=directory/label
    identity=read(directory/'identity.json')
    for item in identity['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
    base=ROOT/identity['base_directory'];sealed=read(base/'identity.json')
    assert entry.comm.sha(base/'identity.json')==identity['base_identity_sha256']
    for item in sealed['files']:assert entry.comm.sha(ROOT/item['path'])==item['sha256'],item['path']
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    parent=ROOT/identity['parent_identity']['path']
    assert entry.comm.sha(parent)==identity['parent_identity']['sha256']
    baseline=read(directory/'baseline16_request.json');request=read(case/'request.json');result=read(case/'result.json')
    assert request.keys()==baseline.keys() and baseline['segment_samples']==16 and request['segment_samples']==4
    for k in request:
        if k not in ('segment_samples','output_json'):assert request[k]==baseline[k],k
    source=(directory/'source/main.cpp').read_text();parent_source=(parent.parent/'source/main.cpp').read_text()
    assert source==parent_source.replace('config.cbf.prediction.segment_samples==16 && config.mpc.max_solver_iterations==12',
        'config.cbf.prediction.segment_samples==4 && config.mpc.max_solver_iterations==12',1)
    assert request['start']==entry.load_task()['start'] and request['targets']==entry.load_task()['targets']
    assert request['robot_transport']=='disabled' and not result['robot_transport_opened']
    assert not result['stop_updates'] and result['original_geometry_queries_during_online']==0
    assert result['configuration']['prediction_samples_per_segment']==4
    assert result['configuration']['environment_clearance_m']==.030 and result['configuration']['self_clearance_m']==.001
    assert result['configuration']['motion_limit_scales']=={'velocity':.5,'acceleration':1.,'jerk':1.}
    trace=result['trace'];assert trace and len(trace)==result['cycles']
    initial={'q':request['start'],'v':[0]*6,'a':[0]*6}
    hardware=read(ROOT/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json')['limits']
    limits={'dof':6,'q_min':hardware['position_min'],'q_max':hardware['position_max'],
        'v_max':[.5*v for v in hardware['velocity_max']],'a_max':hardware['acceleration_max'],'jerk_max':hardware['jerk_max']}
    physical=audit_command_limits(dict(result,initial_state=initial,joint_limits=limits,control_period_s=.016))
    original=result['original_geometry_audit']
    assert original['passed'] and original['complete'] and original['after_online']
    assert original['command_samples']==len(trace)*16 and original['parking_samples']==0
    samples=0
    with (case/'actual_1ms.csv').open() as a,(case/'original_command_audit.csv').open() as b:
        for i,(row,geometry) in enumerate(zip_longest(csv.DictReader(a),csv.DictReader(b))):
            assert row is not None and geometry is not None
            k,ms=divmod(i,16);assert k<len(trace);t=(ms+1)*.001;prior=initial if k==0 else trace[k-1]
            assert abs(float(row['time_s'])-(i+1)*.001)<1e-9 and row['time_s']==geometry['time_s']
            assert int(row['target_index'])==int(geometry['target_index'])==trace[k]['target_index']
            for key in ('environment_h_m','self_h_m'):
                if geometry[key]:assert float(geometry[key])>=-1e-5
            for j in range(6):
                q,v,a,u=prior['q'][j],prior['v'][j],prior['a'][j],trace[k]['jerk'][j]
                values={'q':q+v*t+a*t*t/2+u*t**3/6,'v':v+a*t+u*t*t/2,'a':a+u*t,'j':u}
                for key,value in values.items():assert abs(float(row[f'{key}{j+1}'])-value)<2e-10
            samples+=1
    assert samples==len(trace)*16
    for t in trace:
        i=t['target_index'];assert t['execution_goal_rad']==request['targets'][i]['position'] and t['execution_goal_unchanged']
        policy={'damping_weight':0. if i<17 else .001,'max_solver_iterations':12 if i<17 else 40,
            'near_stationary_cost_tolerance':.001 if i<17 else .0002}
        assert t['effective_policy']==policy and t['physical_limits_verified'] and t['executed_minimum_model_h_m']>=-1e-5
        c=t['cost_audit'];m=t['damping_moments']
        damping=policy['damping_weight']*(m['jj']+400*m['aa']+10000*m['vv']+40*m['ja']+200*m['jv']+4000*m['av'])
        assert abs(damping-c['damping_feedback'])<=1e-8*max(1,abs(damping))
        assert c['mir_seed_error']<=1e-9 and c['absolute_velocity']==c['absolute_acceleration']==0
        assert abs(sum(c[k] for k in ('position_tracking','velocity_tracking','acceleration_tracking','jerk_tracking','damping_feedback'))-
            c['native_objective'])<=1e-8*max(1,c['native_objective'])
    failure=result.get('failed_dense_sample')
    if failure:
        assert not result['passed'] and result['failure']=='dense first-segment geometry rejected before commit'
        assert failure['committed_state_unchanged'] and failure['state_before']=={k:trace[-1][k] for k in ('q','v','a')}
        assert 1<=failure['offset_ms']<=16 and failure['geometry']['model_h_m']<-1e-5
        t=failure['offset_ms']*.001;s=failure['state_before'];u=failure['candidate_jerk']
        expected=[s['q'][j]+s['v'][j]*t+s['a'][j]*t*t/2+u[j]*t**3/6 for j in range(6)]
        assert max(abs(a-b) for a,b in zip(expected,failure['q']))<1e-12
    accepted=sum(s['accepted'] for s in result.get('segments',[]))
    assert result['passed']==(accepted==27 and original['passed'])
    summary=read(case/'summary.json')
    assert summary['accepted_targets']==accepted and summary['passed']==result['passed'] and summary['cycles']==len(trace)
    assert summary['returncode']==(0 if result['passed'] else 1) and summary['result_sha256']==entry.comm.sha(case/'result.json')
    return {'schema':'microimpc.c12b-full27-4n-validation.v1','date':'2026-11-24','audit_passed':True,
        'passed':result['passed'],'comparison_variable':'segment_samples:16->4; all other request options unchanged',
        'requested_targets':27,'accepted_targets':accepted,'committed_cycles':len(trace),'samples_1ms':samples,
        'dangerous_phase_entered':any(t['target_index']>=17 for t in trace),'failure':result.get('failure',''),
        'failed_dense_sample':failure,'failed_candidate_committed':False if failure else None,
        'committed_full_online_ms':timing_distribution([t['full_online_ms'] for t in result['cycle_attempts'] if t['committed']]),
        'timing_scope':'committed cycles only; the failed dense-check attempt has no complete-work timer',
        'physical_limits':physical,'original_geometry_audit':original,'baseline_request':ref(directory/'baseline16_request.json'),
        'build_identity':ref(directory/'identity.json'),'audit_source':ref(Path(__file__)),
        'files':[ref(case/n) for n in ('request.json','result.json','summary.json','actual_1ms.csv','original_command_audit.csv')]}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('experiment',type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();report=audit(args.experiment)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('audit_passed','passed','accepted_targets','committed_cycles','failure')},ensure_ascii=False))


if __name__=='__main__':main()
