#!/usr/bin/env python3
"""Run the full 17-target C++ send path using recording or localhost transport."""
import argparse
import gc
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys

from optimized_realtime_build import sha
from run_optimized_sequence import REPO, read_json, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native-dir', type=Path, required=True)
    parser.add_argument('--base-request', type=Path, default=REPO/'build-deps/optimized-realtime/offline_sequence/request.json')
    parser.add_argument('--overrides', type=Path, required=True)
    parser.add_argument('--product-prefix', type=Path, default=REPO/'build-deps/optimized-realtime/product-install')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--transport', choices=('recording','mock'), default='recording')
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--segment-samples',type=int,choices=(4,8,16),
                        help='explicit geometry samples per 16 ms segment; model horizon unchanged')
    parser.add_argument('--mock-diagnostics',action='store_true',help='record mock GC/decode/queue timing; diagnostic runs only')
    args=parser.parse_args()
    if not 1<=args.repeats<=10: parser.error('repeats must be in 1..10')
    request=read_json(args.base_request)
    overrides=read_json(args.overrides)
    if args.segment_samples is not None:
        if overrides.get('segment_samples',args.segment_samples) != args.segment_samples:
            parser.error('--segment-samples conflicts with the overrides file')
        overrides['segment_samples']=args.segment_samples
    # Scheduling, query implementations and an equivalent cost redistribution
    # may change. Keep scene, horizon, goals, bounds and clearance fixed.
    allowed={'query_workers','query_affinity_cpus','query_wait_spin_us','query_worker_spin_us',
             'self_validation_bound','environment_validation_bound','self_motion_certificate','environment_motion_certificate',
             'capture_thread_scheduler','hpipm_column_repair_scan','hpipm_acceleration_cost_shift','cell_support_cache',
             'compact_self_keys','query_hedge_us','query_realtime_priority','backtracking_steps','trust_region_rad',
             'hpipm_capped_hessian_repair','max_solver_iterations','hpipm_primal_polish_iterations',
             'clearance_validation','candidate_rows_below_m','hpipm_geometry_backoff_m',
             'hpipm_primal_check_after','correction_projection_iterations','runtime_profile','cpu_residency','segment_samples'}
    if set(overrides)-allowed: parser.error('only explicit geometry/scheduling overrides are supported')
    request.update(overrides)
    if request['horizon']!=32 or len(request['targets'])!=17: parser.error('retain all 17 targets and N=32')
    native=args.native_dir.resolve(); product=args.product_prefix.resolve()
    binary=native/'run_optimized_realtime'
    identity={'binary':sha(binary),'native_build_inputs':read_json(native/'build_inputs.json'),
              'product':sha(product/'lib/libmicroi_mpc.so'),'base_request':sha(args.base_request),
              'host_tools':{name:sha(REPO/'tools'/name) for name in
                  ('benchmark_virtual_realtime.py','mock_agilebot_controller.py','with_cpu_idle_residency.py')},
              'python_executable':sys.executable,'python_version':sys.version}
    for name,digest in identity['native_build_inputs']['sources'].items():
        if sha(REPO/'tools/environment_bspline'/name)!=digest: raise ValueError('native source/build mismatch: '+name)
    output=args.output_dir.resolve(); output.mkdir(parents=True,exist_ok=True)
    report={'scope':'complete 17-target RealtimeLoop, recording or localhost; no physical robot',
            'transport':args.transport,'identity':identity,
            'runtime_environment':{'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'},'runs':[]}
    environment=dict(os.environ,**report['runtime_environment'])
    codec=None
    if args.transport=='mock':
        # Load this prefix explicitly; an editable finder may select an older
        # module even when PYTHONPATH points to the intended installation.
        module=next(product.glob('microi_mpc*.so'))
        spec=importlib.util.spec_from_file_location('microi_mpc',module)
        codec=importlib.util.module_from_spec(spec);sys.modules['microi_mpc']=codec;spec.loader.exec_module(codec)
        from mock_agilebot_controller import MockAgilebotController
    for repeat in range(args.repeats):
        stem=output/f'{args.transport}_{repeat}'
        result_path=stem.with_suffix('.json')
        session={'schema':'microimpc.virtual-realtime-session.v1','environment_mode':'virtual',
                 'virtual_scene_frame':'robot_base','transport':args.transport,'controller_ip':'127.0.0.1',
                 'initial_command_rad':request['start'],'initial_velocity_rad_s':[0]*6,
                 'initial_acceleration_rad_s2':[0]*6,'targets':request['targets'],
                 'speed_scale':1.0,'maximum_target_step_rad':6.3,'max_duration_s':120,
                 'udp_port':0,'audit_original_geometry':True,'output_json':str(result_path)}
        # Each repetition starts without a previous full decoded wire result.
        # The native sender retains the full wire and performs its original
        # geometry audit. The FIFO model checks every packet, but needs only
        # two queue deadlines; retaining all Python packet objects caused
        # cyclic-GC pauses longer than the unchanged ACK timeout.
        gc.collect()
        server=MockAgilebotController(codec,diagnostic_timing=args.mock_diagnostics,
                                     retain_segments=False).start() if codec is not None else None
        if server: session['tcp_port']=server.port
        request_file=stem.with_name(stem.name+'_request.json');write_json(request_file,request)
        session_file=stem.with_name(stem.name+'_session.json');write_json(session_file,session)
        libraries=[product/'lib',REPO/'build-deps/hpipm-modern/install/lib',
                   REPO/'build-deps/sdk-20261014/usr/local/lib',REPO/'build-deps/sdk-20261014/usr/lib',REPO/'build-deps/install/lib']
        command=['bash',str(REPO/'build-deps/run_microimpc.sh'),'env','LD_LIBRARY_PATH='+':'.join(map(str,libraries)),
                 str(binary),str(request_file),str(session_file)]
        mock_error=None
        try:
            with stem.with_suffix('.log').open('w') as log:
                completed=subprocess.run(command,cwd=REPO,env=environment,stdout=log,stderr=subprocess.STDOUT,timeout=240)
            result=read_json(result_path)
            if 'segment_samples' in request and result.get('prepared',False):
                sampling=result.get('prediction_sampling',{})
                if (sampling.get('segment_samples') != request['segment_samples'] or
                    sampling.get('future_geometry_poses') != request['horizon']*request['segment_samples']):
                    raise ValueError('native result did not apply the requested geometry sampling')
            if server:
                if not result.get('tcp_opened',False):server.close()
                try:server.join()
                except Exception as error:mock_error=str(error)
        finally:
            if server: server.close()
        if identity['binary']!=sha(binary) or identity['product']!=sha(product/'lib/libmicroi_mpc.so'):
            raise ValueError('measured binary changed')
        if identity['native_build_inputs']!=read_json(native/'build_inputs.json'): raise ValueError('native identity changed')
        trace=result.get('trace',[])
        passed=(completed.returncode==0 and result['all_reached'] and
                result.get('reached_target_indices')==list(range(17)) and
                result.get('original_geometry_audit',{}).get('passed',False))
        row={'repeat':repeat,'passed':passed,'all_reached':result['all_reached'],
             'prediction_sampling':result.get('prediction_sampling'),
             'failure':result['failure'],'returncode':completed.returncode,'cycles':len(trace),
             'result_sha256':sha(result_path),'request_sha256':sha(request_file),
             'session_sha256':sha(session_file),'result':str(result_path.relative_to(REPO)),
             'mean_work_ms':sum(d['work_ms'] for d in trace)/len(trace) if trace else None,
             'maximum_recorded_work_ms':max((d['work_ms'] for d in trace),default=None),
             'maximum_recorded_cycle_ms':max((d['cycle_ms'] for d in trace),default=None),
             'recorded_over_16ms':sum(d['work_ms']>16 for d in trace),
             'timing_complete':passed,'audit':result.get('original_geometry_audit')}
        failed=result.get('failed_attempt')
        row['failed_attempt']=failed
        if failed is not None:
            row['maximum_observed_attempt_ms']=max([d['work_ms'] for d in trace]+[failed['work_ms']])
            row['failed_attempt_timing_scope']=result['failed_attempt_timing_scope']
            row['failed_attempt_phases']=result.get('failed_attempt_phases')
        if not passed:
            row['timing_caveat']='failure attempts before diagnostic publication may be absent; recorded prefix is not a full-run maximum'
        if server:
            row['mock']={'stops':server.stops,'queue_underflows':server.queue_underflows,
                         'max_queue':server.max_queue,'played_before_disconnect':server.played_before_disconnect,
                         'segments_received':server.received_segments,'segments_retained':len(server.segments)}
            row['mock']['error']=mock_error
            if args.mock_diagnostics:row['mock']['diagnostic_timing']=server.timing_report()
            row['passed']=passed and mock_error is None and server.stops==0 and server.queue_underflows==0 and server.played_before_disconnect
            row['timing_complete']=row['passed']
        report['runs'].append(row);write_json(output/'summary.json',report)
        print(json.dumps(row,ensure_ascii=False),flush=True)
        # Packet/result cleanup is outside all cycle measurements, as are
        # result decoding, report serialization and the original MORA audit.
        del result,trace
        server=None
        gc.collect()
    return 0 if all(r['passed'] and r['recorded_over_16ms']==0 for r in report['runs']) else 1


if __name__=='__main__':
    raise SystemExit(main())
