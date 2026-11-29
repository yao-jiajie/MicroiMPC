#!/usr/bin/env python3
"""Bounded original-convex audit parts with exact command-state continuity."""
import argparse
from pathlib import Path
import subprocess
from run_c12b_tail_damping_tuning import ROOT,read,write,sha
from run_c12b_damping_latency import environment

def prepare(case):
    result=read(case/'result.json');assert not result['tcp_connection_attempted'] and result['passed']
    directory=case/'original_parts';directory.mkdir(exist_ok=True);ranges=[];begin=0
    trace=result['trace']
    while begin<len(trace):
        end=begin+1
        while end<len(trace) and trace[end]['target_index']==trace[begin]['target_index']:end+=1
        part=directory/f'part_{len(ranges):02d}';part.mkdir(exist_ok=True)
        previous=result['initial_state'] if begin==0 else trace[begin-1]
        seed={k:previous[k] for k in ['q','v','a']}
        payload={'passed':True,'tcp_connection_attempted':False,'initial_state':seed,'trace':trace[begin:end]}
        write(part/'command_interval.json',payload)
        ranges.append({'part':len(ranges),'target':trace[begin]['target_index']+1,'begin_cycle':begin,'end_cycle':end,
            'file':str((part/'command_interval.json').relative_to(case)),
            'sha256':sha(part/'command_interval.json')})
        begin=end
    binary=ROOT/'build-deps/c12b-tail-damping-20261125/native/original_audit'
    manifest={'source_result_sha256':sha(case/'result.json'),'request_sha256':sha(case/'request.json'),
        'binary':str(binary),'binary_sha256':sha(binary),'cycles':len(trace),'samples':16*len(trace),'ranges':ranges,
        'runtime_sha256':sha(case.parent/'overlay/libmicroi_mpc.so')}
    write(directory/'manifest.json',manifest)
    return manifest

def run(case,index):
    directory=case/'original_parts';m=read(directory/'manifest.json');entry=m['ranges'][index]
    binary=Path(m['binary']);assert sha(binary)==m['binary_sha256']
    assert sha(case/'result.json')==m['source_result_sha256'] and sha(case/'request.json')==m['request_sha256']
    source=case/entry['file'];assert sha(source)==entry['sha256']
    assert sha(case.parent/'overlay/libmicroi_mpc.so')==m['runtime_sha256']
    env=environment(case.parent/'overlay');loaded=subprocess.check_output(['ldd',str(binary)],env=env,text=True)
    assert str(case.parent/'overlay/libmicroi_mpc.so') in loaded
    part=source.parent
    with (part/'audit.log').open('w') as log:
        process=subprocess.run([str(binary),str(case/'request.json'),str(source),str(part/'audit.json')],
            cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=120)
    r=read(part/'audit.json');assert r['samples']==16*(entry['end_cycle']-entry['begin_cycle'])
    assert r['passed'] and process.returncode==0
    print('Original-convex audit passed:',entry['target'],r['samples'],flush=True)

def aggregate(case):
    directory=case/'original_parts';m=read(directory/'manifest.json');source=read(case/'result.json')
    assert sha(case/'result.json')==m['source_result_sha256'] and sha(case/'request.json')==m['request_sha256']
    total=0;end=0;mins={'minimum_environment_h_m':None,'minimum_self_h_m':None};parts=[];targets={}
    for entry in m['ranges']:
        assert entry['begin_cycle']==end;end=entry['end_cycle'];path=case/entry['file'];payload=read(path)
        assert sha(path)==entry['sha256'] and payload['trace']==source['trace'][entry['begin_cycle']:end]
        prev=source['initial_state'] if entry['begin_cycle']==0 else source['trace'][entry['begin_cycle']-1]
        assert payload['initial_state']=={k:prev[k] for k in ['q','v','a']}
        r=read(path.parent/'audit.json');assert r['passed'] and r['samples']==16*len(payload['trace'])
        total+=r['samples'];targets.update(r['targets'])
        for k in mins:
            if r[k] is not None:mins[k]=r[k] if mins[k] is None else min(mins[k],r[k])
        parts.append({'target':entry['target'],'samples':r['samples'],'audit_sha256':sha(path.parent/'audit.json'),
            'command_interval_sha256':entry['sha256'],'begin_cycle':entry['begin_cycle'],'end_cycle':end})
    assert end==m['cycles']==len(source['trace']) and total==m['samples']==16*end
    r={'passed':True,'samples':total,**mins,'parts':parts,'targets':targets,'manifest_sha256':sha(directory/'manifest.json'),
        'source_result_sha256':m['source_result_sha256'],'request_sha256':m['request_sha256'],
        'binary_sha256':m['binary_sha256'],'runtime_sha256':m['runtime_sha256'],
        'scope':'Every 1 ms sample in the MPC execution trace, excluding the two static startup packets; contiguous target partitions with exact prior q/v/a. Original virtual convex proxies, no continuous-collision or physical geometry certificate.',
        'environment_activation_m':.06,'self_activation_m':.02,'null_scope':'No returned pair within the activation distance.',
        'hardware_actions':False}
    write(case/'original_audit.json',r);print('Full original-convex audit passed:',total,'samples')
    return r

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path)
    p.add_argument('--prepare',action='store_true');p.add_argument('--part',type=int);p.add_argument('--aggregate',action='store_true')
    a=p.parse_args();case=a.case.resolve()
    if a.prepare:prepare(case)
    if a.part is not None:run(case,a.part)
    if a.aggregate:aggregate(case)
