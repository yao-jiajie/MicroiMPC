#!/usr/bin/env python3
"""Capture a complete multi-goal run and compare identical geometry batches.

Only C++ provider calls are timed. Capture I/O, parsing and numerical comparison
are excluded. All original environment/self checks remain enabled.
"""
import argparse
import os
import sys
from pathlib import Path
import subprocess

from run_optimized_sequence import (REPO, PRODUCT, HPIPM, GEOMETRY_PYTHON, ensure_native,
                                    read_json, write_json, sha, ACCELERATED_QUERY_OPTIONS,
                                    SELF_QUERY_OPTIONS, RIGID_QUERY_OPTIONS, ENVIRONMENT_QUERY_OPTIONS, BASELINE_ENVIRONMENT_OPTIONS)
from profile_sequence_latency import system_snapshot
from tile_bspline_controls import verify

NATIVE = REPO / 'build-deps/query-acceleration/reproduce-native'

BASELINE={**BASELINE_ENVIRONMENT_OPTIONS, 'prefetch_bounds':False,'lazy_supports':False,'fixed_query_selection':False,
          'reuse_self_rows':True,'self_cache_admission':False,
          **{key:False for key in (*SELF_QUERY_OPTIONS, *RIGID_QUERY_OPTIONS)}}
ACCELERATED=ACCELERATED_QUERY_OPTIONS


def summarize(report):
    import math
    if (report['identity_mismatches']!=0 or report['max_clearance_error_m']!=0 or report['max_gradient_error']!=0):
        raise ValueError('distance/witness/gradient parity failed')
    rows=report['timings']
    if len(rows)<3 or len({r['repeat']for r in rows})!=len(rows):
        raise ValueError('at least three distinct full repetitions required')
    totals={p:sum(r[p]['total_ms']for r in rows)for p in ('baseline','optimized')}
    if any(not math.isfinite(v)or v<=0 for v in totals.values()):raise ValueError('invalid timing')
    return {'repeats':len(rows),'batches':report['batches'],'poses':report['poses'],
            'baseline_mean_batch_ms':totals['baseline']/report['batches'],
            'optimized_mean_batch_ms':totals['optimized']/report['batches'],
            'latency_reduction_fraction':1-totals['optimized']/totals['baseline'],
            'throughput_ratio':totals['baseline']/totals['optimized'],
            'per_repeat_reductions':[1-r['optimized']['total_ms']/r['baseline']['total_ms']for r in rows],
            'baseline_max_batch_ms':max(r['baseline']['max_batch_ms']for r in rows),
            'optimized_max_batch_ms':max(r['optimized']['max_batch_ms']for r in rows)}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--base-request',type=Path,default=REPO/'example/python/output/optimized_sequence/request.json')
    p.add_argument('--capture',type=Path,help='reuse a complete binary capture, with capture_request/result.json alongside')
    p.add_argument('--output-dir',type=Path,default=REPO/'build-deps/query-acceleration/reproduce')
    p.add_argument('--native-dir',type=Path,default=NATIVE)
    p.add_argument('--repeats',type=int,default=3)
    p.add_argument('--geometry-python',type=Path,default=GEOMETRY_PYTHON if GEOMETRY_PYTHON.is_file()else Path(sys.executable))
    args=p.parse_args()
    if args.repeats<3:p.error('at least three repetitions required')
    output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=True)
    native=args.native_dir.resolve();ensure_native(native,PRODUCT,HPIPM,False)
    subprocess.run(['cmake','--build',str(native),'--target','query_replay','-j3'],cwd=REPO,check=True)
    base=read_json(args.base_request);base.update(BASELINE)
    for key in ('tiled_controls','capture_query_batches'):base.pop(key,None)
    if base['horizon']!=32 or len(base['targets'])!=17:raise ValueError('expected the complete N=32, 17-goal workload')
    subprocess.run([str(args.geometry_python),'tools/compare_environment_bspline.py','prepare',
                    '--asset-dir',str(Path(base['manifest']).parent)],cwd=REPO,check=True)
    manifest=read_json(Path(base['manifest']));field=REPO/manifest['cache_directory']/'field.json'
    directory=field.parent/'tiled8';tiled=directory/'tiled_controls.json'
    subprocess.run([str(args.geometry_python),'tools/tile_bspline_controls.py',str(field),str(directory),'--ensure'],cwd=REPO,check=True)
    verify(tiled,field)
    env=os.environ.copy();env.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    env['LD_LIBRARY_PATH']=f'{PRODUCT}/lib:{HPIPM}/lib:'+env.get('LD_LIBRARY_PATH','')
    def execute(binary,request,name):
        path=output/(name+'_request.json');write_json(path,request)
        with (output/(name+'.log')).open('w')as log:
            subprocess.run(['bash','build-deps/run_microimpc.sh',str(native/binary),str(path)],cwd=REPO,env=env,
                           stdout=log,stderr=subprocess.STDOUT,check=True)
    capture=args.capture.resolve()if args.capture else output/'queries.bin'
    if not args.capture:
        execute('run_target_sequence',{**base,'capture_query_batches':str(capture),
                'output_json':str(output/'capture_result.json')},'capture')
        capture_request=read_json(output/'capture_request.json')
    else:capture_request=read_json(capture.parent/'capture_request.json')
    captured=read_json(capture.parent/'capture_result.json')
    if not captured['all_reached']or captured['cycles']!=len(captured['trace']):raise ValueError('incomplete capture run')
    normalized={k:v for k,v in capture_request.items()if k not in ('output_json','capture_query_batches','vector_gradients')}
    normalized.update(BASELINE);normalized.pop('tiled_controls',None)
    requested={k:v for k,v in base.items()if k!='output_json'}
    if normalized!=requested:raise ValueError('capture does not match requested baseline')
    identity={'capture_sha256':sha(capture),'capture_request_sha256':sha(capture.parent/'capture_request.json'),
              'capture_result_sha256':sha(capture.parent/'capture_result.json'),
              'native_executable_sha256':sha(native/'query_replay'),'native_build_inputs':read_json(native/'build_inputs.json'),
              'product_library_sha256':sha(PRODUCT/'lib/libmicroi_mpc.so'),
              'tiled_controls':verify(tiled,field),'tiled_metadata_sha256':sha(tiled)}
    request={'provider':base,'overrides':{**ACCELERATED,'tiled_controls':str(tiled)},'capture':str(capture),
             'repeats':args.repeats,'output_json':str(output/'replay.json')}
    before=system_snapshot();execute('query_replay',request,'replay');after=system_snapshot()
    ensure_native(native,PRODUCT,HPIPM,True)
    if sha(native/'query_replay')!=identity['native_executable_sha256']:raise ValueError('benchmark binary changed')
    report=read_json(output/'replay.json');summary=summarize(report)
    write_json(output/'summary.json',{'identity':identity,'before':before,'after':after,
        'scope':report['scope'],'request_sha256':sha(output/'replay_request.json'),'result_sha256':sha(output/'replay.json'),
        'summary':summary})
    print(summary,flush=True)
    if summary['latency_reduction_fraction']<.10:raise ValueError('measured complete query reduction below 10%')


if __name__=='__main__':main()
