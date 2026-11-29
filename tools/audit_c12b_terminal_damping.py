#!/usr/bin/env python3
"""Check recorded terminal-cost switches plus the existing full motion audit."""
import argparse
from collections import deque
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_tail_damping_tuning import read,write,sha
from audit_c12b_tail_damping_tuning import audit as motion_audit

def audit(case):
    report=motion_audit(case);r=read(case/'result.json');policy=r['terminal_policy']
    assert len(r['terminal_trace'])==len(r['trace'])
    old=None;level=0;latched=False;consecutive=0;segments={};errors=deque(maxlen=33)
    previous=r['initial_state'];request=read(case/'request.json');positions=deque(maxlen=33)
    release_consecutive=cooldown=release_count=latched_cycles=0;latch_anchor=None;best_error=best_at_activation=float('inf')
    for cycle,(d,t) in enumerate(zip(r['terminal_trace'],r['trace'])):
        assert d['seq']==t['seq'] and d['target_index']==t['target_index']
        index=d['target_index']
        if index!=old:
            old=index;level=0;latched=False;consecutive=0;errors.clear()
            positions.clear();release_consecutive=cooldown=release_count=latched_cycles=0;latch_anchor=None
            best_error=best_at_activation=float('inf')
            segments[str(index+1)]={'nonzero_cycles':0,'first_nonzero_cycle':None,'first_trigger':None,'release_cycles':[]}
        if index<17:
            assert d['weight']==0 and not d['probe_performed'] and not d['latched']
            previous=t
            continue
        goal=request['targets'][index]['position']
        error=math.sqrt(sum((goal[j]-previous['q'][j])**2 for j in range(6)))
        best_error=min(best_error,error)
        if 'best_error' in d:assert abs(d['best_error']-best_error)<1e-11
        errors.append(error)
        assert abs(d['error']-error)<1e-11 and abs(d['progress']-(errors[0]-error))<1e-11
        assert abs(d['velocity']-max(abs(v) for v in previous['v']))<1e-11
        assert abs(d['acceleration']-max(abs(a) for a in previous['a']))<1e-11
        positions.append(previous['q'])
        drift=max(abs(q[j]-previous['q'][j]) for q in positions for j in range(6))
        if policy.get('allow_small_position_oscillation',False):assert abs(d['window_drift']-drift)<1e-11
        quiet_acceleration=d['acceleration']<=.5 or (policy.get('allow_small_position_oscillation',False) and len(positions)==33 and drift<=.001)
        progress=abs(d['progress']) if policy.get('progress_absolute',False) else d['progress']
        eligible=len(errors)==33 and d['goal_h'] < -1e-5 and -1e-5<=d['h']<=policy['h_threshold_m'] and d['error']>.0001 and \
            progress<=.0005 and d['velocity']<=.03 and quiet_acceleration and \
            d['projected_ratio']<=policy['projected_ratio'] and d['projection_residual']<=1e-6
        assert bool(d['evidence'])==bool(eligible)
        if policy.get('release_on_progress',False):
            assert abs(d['window_drift']-drift)<1e-11
            cooldown=max(0,cooldown-1)
            if latched:latched_cycles+=1
            displacement=max(abs(previous['q'][j]-latch_anchor[j]) for j in range(6)) if latched else 0
            if 'activation_displacement' in d:assert abs(d['activation_displacement']-displacement)<1e-11
            progressing=(d['progress']>.002 and d['velocity']>.005) if policy.get('release_metric')=='goal_error_decrease' else \
                (d['progress']>.002 or (drift>.003 and d['velocity']>.005))
            if policy.get('release_requires_new_best',False):progressing=progressing and error<best_at_activation-.002
            qualifies=latched and latched_cycles>=policy.get('release_minimum_hold_cycles',0) and \
                displacement>=policy.get('release_displacement_rad',0) and len(errors)==33 and \
                progressing
            assert d['release_qualifies']==qualifies
            release_consecutive=release_consecutive+1 if qualifies else 0
            released=release_consecutive>=5
            assert d['released']==released
            if released:
                latched=False;latched_cycles=0;consecutive=0;cooldown=33;release_count+=1;release_consecutive=0
                segments[str(index+1)]['release_cycles'].append(cycle)
            else:
                consecutive=consecutive+1 if eligible and cooldown==0 else 0
                if consecutive>=10 and level==0:
                    latched=True;latched_cycles=0;latch_anchor=previous['q'];best_at_activation=best_error
            assert d['release_evidence_cycles']==release_consecutive
            assert d['release_count']==release_count and d['cooldown_cycles']==cooldown
            if 'latched_cycles' in d:assert d['latched_cycles']==latched_cycles
            if 'best_error_at_activation' in d:
                assert d['best_error_at_activation'] is None if math.isinf(best_at_activation) else abs(d['best_error_at_activation']-best_at_activation)<1e-11
            level=min(16,level+1) if latched else max(0,level-1)
        else:
            consecutive=consecutive+1 if d['evidence'] else 0
            latched=latched or consecutive>=10
            if latched:level=min(16,level+1)
        assert d['evidence_cycles']==consecutive
        assert d['latched']==latched
        expected=policy['maximum_weight']*level/16
        if policy['policy']=='fixed':expected=policy['maximum_weight']
        if policy['policy']=='off':expected=0
        assert abs(expected-d['weight'])<1e-16
        if d['weight']>0:
            entry=segments[str(index+1)];entry['nonzero_cycles']+=1
            if entry['first_nonzero_cycle'] is None:
                entry['first_nonzero_cycle']=cycle
                entry['first_trigger']=d
        previous=t
    for segment in r['segments']:
        entry=segments[str(segment['index']+1)];entry['cycles']=segment['cycles'];entry['ct_s']=segment['cycles']*.016
    report.update(policy=policy,terminal_segments=segments,
        terminal_nonzero_cycles=sum(v['nonzero_cycles'] for v in segments.values()),
        terminal_release_count=sum(len(v['release_cycles']) for v in segments.values()),
        original_geometry_audit_performed=False,
        scope='local terminal evidence and cost ramp; no global terminal-position certificate')
    write(case/'terminal_audit.json',report)
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);args=p.parse_args()
    report=audit(args.case);print({k:report[k] for k in ['audit_passed','simulation_passed','cycles','ct_s','terminal_nonzero_cycles']})
