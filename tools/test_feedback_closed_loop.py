#!/usr/bin/env python3
"""Exercise C++ joint feedback MPC with an independent localhost servo plant."""
import argparse
import importlib.util
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys

from mock_agilebot_controller import MockAgilebotController
from mock_servo import MockServo
from audit_sampling_density import wire_audit, statistics
from audit_command_limits import audit_command_limits
from optimized_realtime_build import REPO, sha, verify


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2)+'\n')


def archive_build(build):
    """Keep the tested identities and matching sources across later rebuilds."""
    identity = verify(build)
    archive = build/'validation/build_snapshots'
    archive.mkdir(parents=True, exist_ok=True)
    files = dict(identity['product_sources'])
    files.update(identity['entry_sources'])
    files.update({str((REPO/'tools/environment_bspline'/name).relative_to(REPO)): digest
                  for name, digest in identity['native_build_inputs']['sources'].items()})
    records = {}
    for name, digest in files.items():
        source = (REPO/name).resolve()
        if not source.is_relative_to(REPO):
            raise ValueError('build source escaped the repository')
        target = archive/(digest+source.suffix)
        target.write_bytes(source.read_bytes())
        if sha(target) != digest:
            raise ValueError(f'build source changed during archive: {name}')
        records[name] = {'sha256':digest, 'snapshot':str(target)}
    identities = {}
    for name, source in [('build_identity',build/'build_identity.json'),
                         ('native_build_inputs',build/'native/build_inputs.json')]:
        digest = sha(source)
        target = archive/(digest+'.json')
        target.write_bytes(source.read_bytes())
        if sha(target) != digest:
            raise ValueError('build identity changed during archive')
        identities[name] = {'sha256':digest, 'snapshot':str(target)}
    return {'identities':identities, 'sources':records}


def original_audit(codec, request, actual):
    auditor=codec.MicroiMPC()
    auditor.load_robot_model(request['arm_urdf'])
    cfg=codec.MicroiMPCConfig()
    cfg.cbf.enabled=True
    cfg.collision.safe_distance_m=request['safe_distance_m']
    cfg.collision.max_rows=cfg.collision.max_rows_per_group=4096
    auditor.configure(cfg)
    auditor.load_scene(request['scene_dir'],load_flange_tools=False)
    minimum=float('inf')
    for point in actual:
        minimum=min(minimum,auditor.barrier_clearance_at(point['q']).h)
    return {'samples':len(actual),'minimum_h_m':minimum if actual else None,
            'passed':bool(actual) and minimum>=-1e-5,
            'scope':'post-run 1 ms simulated actual states, original static VIRTUAL MORA geometry'}


def validate_plant_recording(plant, axes):
    """Reject malformed audit records before making a geometry claim."""
    for index, point in enumerate(plant['actual_samples']):
        if abs(point['time_s']-index*.001) > 1e-12:
            raise ValueError('mock actual trace is not a contiguous 1 ms time series')
        if len(point['q']) != axes or len(point['v']) != axes or len(point['command_q']) < axes:
            raise ValueError('mock actual trace lost active or stored command axes')
        if not all(math.isfinite(x) for key in ('q','v','command_q') for x in point[key]):
            raise ValueError('nonfinite mock actual trace')


def feedback_send_timing_summary(plant, wire):
    timing=plant['feedback_timing']
    summary={key:value for key,value in timing.items() if key!='sent_samples'}
    summary['scope']='whole mock lifetime, including shutdown after a control failure'
    summary['through_transmitted_tail']=None
    if timing['enabled'] and wire:
        tail=max(point['time_s'] for point in wire)+.001
        due_cutoff=tail+plant['measurement_delay_s']
        packets=[point for point in timing['sent_samples'] if point['scheduled_send_s']<=due_cutoff]
        summary['through_transmitted_tail']={
            'command_tail_s':tail,'scheduled_send_cutoff_s':due_cutoff,'packets':len(packets),
            'maximum_send_lateness_ms':max((1000*(p['sent_s']-p['scheduled_send_s']) for p in packets),default=None),
            'scope':'feedback packets due through the last transmitted command timestamp plus measurement delay; not a receiver-latency bound'}
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir',type=Path,default=REPO/'build-deps/feedback-loop')
    parser.add_argument('--base-request',type=Path,default=REPO/'build-deps/sampling-density/mock_samples4/mock_0_request.json')
    parser.add_argument('--output-dir',type=Path)
    parser.add_argument('--model',type=Path,default=REPO/'config/servo_model_mock.json')
    parser.add_argument('--cases',nargs='+',default=['ideal','bias','lag','noise','drop','freeze','clock_jump','duplicates'],
                        choices=['ideal','bias','lag','noise','drop','drop_some','freeze','clock_jump','duplicates','reorder','malformed','ack_drop','full17'])
    parser.add_argument('--modes',nargs='+',choices=['disabled','observe','closed_loop'],default=['disabled','observe','closed_loop'])
    parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--offline',action='store_true',help='unpaced independent RK4 plant; not a cabinet timing test')
    parser.add_argument('--mock-timing',action='store_true',help='record mock GC/decode/FIFO wait diagnostics')
    parser.add_argument('--mock-recording',choices=['compact','objects'],default='compact',
                        help='retain exact audit data as numeric/wire buffers or legacy Python objects')
    parser.add_argument('--feedback-receiver-cpu',type=int,default=0,
                        help='receiver CPU; reserved unless explicit shared background-query CPU mode is selected')
    parser.add_argument('--feedback-receiver-priority',type=int,choices=[0,1,7],default=0,
                        help='0 ordinary, 1 dedicated mock RR1, 7 explicit shared mock CPU above RR6 queries')
    parser.add_argument('--shared-feedback-cpu',action='store_true',
                        help='explicit mock-only eight-query-lane experiment; requires receiver RR7 above query RR6')
    parser.add_argument('--queued-work-cap-ms', type=float, default=0,
                        help='explicit mock closed-loop queue-backed overrun cap, e.g. 24; zero keeps strict 16 ms')
    args=parser.parse_args()
    if (not math.isfinite(args.queued_work_cap_ms) or args.queued_work_cap_ms < 0 or
            (args.queued_work_cap_ms and (not 16 <= args.queued_work_cap_ms <= 32 or
             args.offline or args.modes != ['closed_loop']))):
        parser.error('queued cap requires paced closed_loop mode and a cap in 16..32 ms (or zero)')
    build=args.build_dir.resolve();prefix=build/'product-install';native=build/'native/run_optimized_realtime'
    output=(args.output_dir or build/'feedback-tests').resolve();output.mkdir(parents=True,exist_ok=True)
    build_archive = archive_build(build)
    spec=importlib.util.spec_from_file_location('microi_mpc',next(prefix.glob('microi_mpc*.so')))
    codec=importlib.util.module_from_spec(spec);sys.modules['microi_mpc']=codec;spec.loader.exec_module(codec)
    model=json.loads(args.model.read_text())
    base=json.loads(args.base_request.read_text())
    environment=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    environment['LD_LIBRARY_PATH']=str(prefix/'lib')+':'+str(REPO/'build-deps/hpipm-modern/install/lib')+':'+environment.get('LD_LIBRARY_PATH','')
    tested_binary=build/'native/run_feedback_sequence' if args.offline else native
    report={'schema':'microimpc.feedback-test.v1',
            'scope':'unpaced C++ feedback and independent RK4 plant; no network or physical robot' if args.offline else
                    'localhost C++ control and independent synthetic plant; no physical robot',
            'binary_sha256':sha(tested_binary),'product_sha256':sha(prefix/'lib/libmicroi_mpc.so'),
            'python_module_sha256':sha(next(prefix.glob('microi_mpc*.so'))),
            'native_build_inputs_sha256':sha(build/'native/build_inputs.json'),
            'build_archive':build_archive,
            'mock_recording':args.mock_recording,
            'model':model,'runs':[], 'source_sha256':{str(path.relative_to(REPO)):sha(path) for path in
                [Path(__file__).resolve(),REPO/'tools/mock_servo.py',REPO/'tools/mock_agilebot_controller.py']}}
    snapshots=build/'validation/source_snapshots';snapshots.mkdir(parents=True,exist_ok=True)
    for name,digest in report['source_sha256'].items():
        (snapshots/(digest+'.py')).write_bytes((REPO/name).read_bytes())
    for case in args.cases:
        if args.offline and case in ('drop','drop_some','freeze','clock_jump','duplicates','reorder','malformed','ack_drop'):
            continue  # Transport faults are exercised by the actual TCP/UDP cases.
        modes=['closed_loop'] if case in ('drop','drop_some','freeze','clock_jump','duplicates','reorder','malformed','ack_drop') else args.modes
        for mode in modes:
            for repeat in range(args.repeats):
                name=f'{case}_{mode}_{repeat}';folder=output/name;folder.mkdir(exist_ok=True)
                request=dict(base)
                if mode!='disabled':request['feedback_control']=dict(model,mode=mode)
                else:request.pop('feedback_control',None)
                initial=base['start']
                first=list(initial);first[0]+=.0005
                second=list(initial);second[0]+=.001
                targets=base['targets'] if case=='full17' else [dict(name='first',position=first),dict(name='second',position=second)]
                if args.offline:
                    request['targets']=targets
                    request['plant']={'time_constant_s':.010 if case=='lag' else .008,
                        'bias_rad':[.003 if case=='bias' else 0.]+[0.]*5,
                        'measurement_delay_s':.002,'noise_rad':.00001 if case=='noise' else 0.}
                    write(folder/'request.json',request)
                    with (folder/'native.log').open('w') as log:
                        completed=subprocess.run([str(build/'native/run_feedback_sequence'),str(folder/'request.json'),str(folder/'result.json')],
                            cwd=REPO,env=environment,stdout=log,stderr=subprocess.STDOUT,timeout=600)
                    result=json.loads((folder/'result.json').read_text())
                    actual=result.get('actual_samples',[])
                    final_error=max(abs(a-b) for a,b in zip(result.get('final_actual_position',[]),targets[-1]['position'])) if actual else None
                    values=[p['work_ms'] for p in result.get('trace',[])]
                    attempts=values+([result['failed_attempt']['work_ms']] if result.get('failed_attempt') else [])
                    row={'case':case,'mode':mode,'repeat':repeat,'transport':'offline_unpaced',
                        'all_reached':result.get('all_reached',False),'failure':result.get('failure',''),
                        'cycles':len(values),'work':statistics(attempts) if attempts else None,
                        'plant_settings':request['plant'],
                        'final_actual_error_rad':final_error,'actual_geometry':result.get('actual_original_geometry_audit'),
                        'command_limits':audit_command_limits(result) if result.get('trace') else None,
                        'result':str(folder/'result.json'),'result_sha256':sha(folder/'result.json')}
                    report['runs'].append(row);write(output/'summary.json',report)
                    print(name,'offline reached=',row['all_reached'],'cycles=',row['cycles'],
                          'error=',final_error,'failure=',row['failure'],flush=True)
                    del result, actual
                    continue
                udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);udp.bind(('127.0.0.1',0));port=udp.getsockname()[1];udp.close()
                settings={'time_constant_s':.008,'bias':[0.]*6,'measurement_delay_s':.002}
                if case=='bias':settings['bias'][0]=.003
                if case=='lag':settings.update(time_constant_s=.010,input_delay_ms=2)
                if case=='noise':settings.update(noise_rad=.00001,disturbance_rad=.0005)
                if case in ('drop','drop_some','freeze','clock_jump','duplicates','reorder','malformed'):settings['fault']=case
                fault_probe=case in ('drop','freeze','clock_jump','malformed','ack_drop')
                if fault_probe:
                    settings['fault_after_s']=.015
                    targets=[dict(name='stationary_feedback_fault',position=initial)]
                servo=MockServo(codec,('127.0.0.1',port),initial,
                                compact_recording=args.mock_recording=='compact',
                                diagnostic_timing=args.mock_timing,**settings)
                mock=MockAgilebotController(codec,servo=servo,fifo_size=8 if fault_probe else 2,
                    compact_recording=args.mock_recording=='compact',
                    diagnostic_timing=args.mock_timing,
                    fault='drop_ack' if case=='ack_drop' else None,fault_seq=9 if case=='ack_drop' else 3).start()
                session={'schema':'microimpc.virtual-realtime-session.v1','environment_mode':'virtual',
                    'virtual_scene_frame':'robot_base','transport':'mock','controller_ip':'127.0.0.1',
                    'tcp_port':mock.port,'udp_port':port,'trajectory_clock_verified':True,
                    'initial_command_rad':initial,'initial_velocity_rad_s':[0.]*6,'initial_acceleration_rad_s2':[0.]*6,
                    'targets':targets,'maximum_target_step_rad':10.,'speed_scale':1. if case=='full17' else .1,
                    'max_duration_s':120. if case=='full17' else 10.,'use_feedback':mode!='disabled',
                    'feedback_receiver_cpu':args.feedback_receiver_cpu,
                    'feedback_receiver_realtime_priority':args.feedback_receiver_priority,
                    'feedback_receiver_shared_cpu':args.shared_feedback_cpu,
                    'audit_original_geometry':True,'output_json':str(folder/'result.json'),'ack_timeout_s':.020}
                if fault_probe:session['feedback_fault_probe']=True
                if args.queued_work_cap_ms and not fault_probe:
                    session['queued_work_cap_s'] = .001 * args.queued_work_cap_ms
                write(folder/'request.json',request);write(folder/'session.json',session)
                try:
                    with (folder/'native.log').open('w') as log:
                        completed=subprocess.run([str(native),str(folder/'request.json'),str(folder/'session.json')],
                            cwd=REPO,env=environment,stdout=log,stderr=subprocess.STDOUT,timeout=180)
                    early=json.loads((folder/'result.json').read_text())
                    if not early.get('tcp_opened'):
                        mock.close()
                    mock.join()
                finally:
                    mock.close()
                result=json.loads((folder/'result.json').read_text())
                plant=servo.report()
                validate_plant_recording(plant,len(initial))
                write(folder/'plant.json',plant)
                actual_audit=original_audit(codec,request,plant['actual_samples']) if plant['actual_samples'] else {
                    'samples':0,'passed':None,'scope':'no actual motion: rejected before transport execution'}
                write(folder/'actual_audit.json',actual_audit)
                wire=wire_audit(result,result['joint_limits']) if len(result.get('wire',[]))>=32 else None
                work=[point['work_ms'] for point in result.get('trace',[])]
                failed=result.get('failed_attempt')
                attempts=work+([failed['work_ms']] if failed else [])
                last=plant['actual_samples'][-1]['q'] if plant['actual_samples'] else None
                final_error=max(abs(a-b) for a,b in zip(last,targets[-1]['position'])) if last else None
                row={'case':case,'mode':mode,'repeat':repeat,'returncode':completed.returncode,
                     'work_budget_s':result.get('non_ack_work_budget_s',.016),'stationary_fault_probe':fault_probe,
                     'plant_settings':settings,'acknowledged_sequences':mock.acknowledged,
                     'received_sequences':[segment['seq'] for segment in mock.segments],
                     'mock_thread_joined':not mock.thread.is_alive(),
                     'mock_peer_reset':mock.peer_reset,
                     'all_reached':result.get('all_reached',False),'failure':result.get('failure',''),
                     'cycles':len(work),'work':statistics(attempts) if attempts else None,
                     'final_actual_error_rad':final_error,'actual_geometry':actual_audit,'wire_audit':wire,
                     'stops':mock.stops,'queue_underflows':mock.queue_underflows,
                     'queue_continuity':mock.continuity_report(),
                     'plant_schedule_mismatch_ms':plant['schedule_mismatch_ms'],
                     'queued_work_budget':result.get('queued_work_budget'),
                     'maximum_queue':mock.max_queue,'plant_threads_joined':plant['threads_joined'],
                     'mock_timing':dict(mock.timing_report(),enabled=args.mock_timing),
                     'feedback_send_timing':feedback_send_timing_summary(plant,result.get('wire',[])),
                     'result':str(folder/'result.json'),'result_sha256':sha(folder/'result.json'),
                     'request_sha256':sha(folder/'request.json'),'session_sha256':sha(folder/'session.json'),
                     'plant':str(folder/'plant.json'),'plant_sha256':sha(folder/'plant.json')}
                report['runs'].append(row);write(output/'summary.json',report)
                print(name,'reached=',row['all_reached'],'cycles=',row['cycles'],
                      'error=',final_error,'failure=',row['failure'],flush=True)
                # Audits are post-run. Do not carry their expanded object graph
                # into the next timed mock session.
                del result, plant
    return 0


if __name__=='__main__':
    raise SystemExit(main())
