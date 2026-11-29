#!/usr/bin/env python3
"""Audit spatial goals, unchanged QP20 configuration and recorded stop states."""
import argparse
import json
import math
import inspect
from pathlib import Path
import sys
from types import FunctionType,SimpleNamespace
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_spatial_targets import BUILD,TASK,DEFAULT_CASE,entry,verify
from audit_c12b_merit_qp20 import cap20_auditor
import audit_c12b_uniform40_merit as hard
from audit_c12b_uniform40_merit import HARDWARE,ref,read,check_event
from audit_c12b_qp20_latency import check_globalization_cycle
from design_c12b_dangerous_layout import layout_sector,rotation_angle,validate_layout

def audit(case,task_path):
    task=entry.load_task(task_path);request=read(case/'request.json');data=read(case/'result.json')
    validate_layout(task)
    binding=read(case/'task_binding.json');identity=verify(BUILD)
    assert entry.comm.sha(case/'runner_used.py')==binding['runner_sha256']
    for f in ('task','build_identity','baseline_request','execution_driver','execution_driver_identity'):
        assert entry.comm.sha(ROOT/binding[f]['path'])==binding[f]['sha256']
    assert (ROOT/binding['task']['path']).resolve()==task_path.resolve()
    assert request['targets']==task['targets'] and request['start']==task['start']
    baseline=read(BUILD/'full_combo/request.json')
    for k in request.keys()|baseline.keys():
        if k not in ('targets','output_json','dangerous_maximum_cycles_per_target'):assert request.get(k)==baseline.get(k),k
    cap=request['dangerous_maximum_cycles_per_target'];assert cap in (2000,4000)
    checker=cap20_auditor().__globals__['check_case']
    if cap==4000:
        source=inspect.getsource(hard.check_case)
        for before,after in (("request['max_solver_iterations']==40","request['max_solver_iterations']==20"),
            ("request['dangerous_max_solver_iterations']==40","request['dangerous_max_solver_iterations']==20"),
            ("'max_solver_iterations':40","'max_solver_iterations':20"),
            ("request['dangerous_maximum_cycles_per_target']==2000","request['dangerous_maximum_cycles_per_target']==4000"),
            ('1250 if i<17 else 2000','1250 if i<17 else 4000')):
            assert source.count(before)==1;source=source.replace(before,after)
        scope=dict(vars(hard));exec(compile(source,'<spatial physical audit: QP20, observation 4000>','exec'),scope)
        checker=scope['check_case']
        from run_c12b_spatial_targets import observation_source
        driver=ROOT/binding['execution_driver_identity']['path'];driver_identity=read(driver)
        assert driver_identity['inputs']['main_source']==observation_source((BUILD/'source/main.cpp').read_text())
        assert (driver.parent/'source/main.cpp').read_text()==driver_identity['inputs']['main_source']
    # Rebind only the task reader in an isolated function namespace. Actual
    # measurements and all physical/collision/settling audit formulas stay raw.
    namespace=dict(checker.__globals__)
    namespace['entry']=SimpleNamespace(load_task=lambda:task,
        validate_depth_schedule=entry.validate_depth_schedule,comm=entry.comm)
    report=FunctionType(checker.__code__,namespace)(case,read(HARDWARE/'request.json'))
    for t in data['trace']:
        check_globalization_cycle(t['globalization'],t['merit'])
        for e in t['merit']['events']:check_event(e)
    targets=task['targets'][17:];poses=[t['world_tcp_m'] for t in targets]
    rotations=[t['world_rotation'] for t in targets]
    angles=[math.degrees(rotation_angle(a,b)) for a,b in zip(rotations,rotations[1:])]
    assert all(layout_sector(i,t['world_tcp_m']) for i,t in enumerate(targets))
    assert min(math.dist(a,b) for i,a in enumerate(poses) for b in poses[:i])>=.1
    assert min(angles)>=35
    for r in rotations:
        r=np.array(r);assert np.max(np.abs(r.T@r-np.eye(3)))<1e-10 and abs(np.linalg.det(r)-1)<1e-10
    selected=read(ROOT/'build-deps/c12b-dangerous-layout/selection.json')
    assert [t['position'] for t in selected]==[t['position'] for t in targets]
    for t,s in zip(targets,selected):
        assert t['world_tcp_m']==s['world_tcp_m'] and t['world_rotation']==s['world_rotation']
        assert t['declared_original_environment_distance_m']==s['original_environment_distance_m']
    endpoint_file=ROOT/'build-deps/c12b-dangerous-layout/verification.json'
    verification=read(endpoint_file)
    assert not verification['robot_transport_opened']
    assert len(verification['targets'])==10
    for t,s in zip(targets,verification['targets']):
        assert t['position']==s['position'] and not s['error'] and not s['model_error']
        assert math.dist(t['world_tcp_m'],s['world_tcp_m'])<1e-9
        assert rotation_angle(t['world_rotation'],s['world_rotation'])<1e-6
        assert abs(t['declared_original_environment_distance_m']-s['original_environment_distance_m'])<1e-9
        assert abs(t['declared_model_h_m']-s['model_h_m'])<1e-9
    old=read(BUILD/'full_combo/result.json');count=next((t['cycle'] for t in data['trace'] if t['target_index']>=17),len(data['trace']))
    original_count=next(t['cycle'] for t in old['trace'] if t['target_index']>=17)
    same=(count==original_count and all(all(t[k]==o[k] for k in ('q','v','a','jerk','target_index'))
        for t,o in zip(data['trace'][:count],old['trace'][:original_count])))
    assert same
    summary=read(case/'summary.json')
    assert summary['result_sha256']==entry.comm.sha(case/'result.json') and summary['passed']==data['passed']
    report.update(schema='microimpc.c12b-spatial-dangerous-goals-validation.v1',date='2026-11-24',
        audit_passed=True,scope='offline 17+10 spatial/orientation redesign; no cabinet transport',
        unchanged_request_except=['targets','output_json','dangerous_maximum_cycles_per_target'],
        offline_observation_cycles_per_dangerous_target=cap,original17_commands_equal=same,
        adjacent_danger_orientation_deg=angles,
        tcp_span_m=(np.max(poses,axis=0)-np.min(poses,axis=0)).tolist(),
        targets=[{'name':t['name'],'world_tcp_m':t['world_tcp_m'],
            'original_distance_mm':1000*t['declared_original_environment_distance_m']} for t in targets],
        task=ref(task_path),build_identity=ref(BUILD/'identity.json'),
        endpoint_verification=ref(endpoint_file),
        endpoint_inspector=ref(ROOT/'build-deps/c12b-dangerous-layout/native/inspect_layout'),
        endpoint_inspector_sources=[ref(ROOT/'tools/c12b_dangerous_layout'/n) for n in ('main.cpp','CMakeLists.txt')],
        files=[ref(case/n) for n in ('request.json','result.json','summary.json','task_binding.json',
            'actual_1ms.csv','original_command_audit.csv')],auditor=ref(Path(__file__)))
    return report

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',type=Path,default=DEFAULT_CASE)
    p.add_argument('--targets',type=Path,default=TASK)
    p.add_argument('--output',type=Path,default=ROOT/'assets/environment_fields/c12b_proxy_30mm/spatial_dangerous_targets_validation.json')
    a=p.parse_args();report=audit(a.case.resolve(),a.targets.resolve())
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('audit_passed','passed','accepted_targets','cycles')},ensure_ascii=False))

if __name__=='__main__':main()
