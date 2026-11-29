#!/usr/bin/env python3
"""Offline-only damping trials using the cabinet driver and its frozen runtime.

The original request, targets and hard gates remain sealed. Only the damping
tuple and the last-ten start state are separate experimental session inputs.
Recording runs have no TCP/NNG. A three-packet local playback clock retains
16 ms releases; CT is command time and solver work keeps the 32 ms cap.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import c12b_dangerous_hardware as hardware
from run_c12b_damping_latency import environment

BUILD=ROOT/'build-deps/c12b-tail-damping-20261125'
CASE=ROOT/'example/python/output/c12b_dangerous_goals/20261125_130306_715312'
def read(p):return json.loads(Path(p).read_text())
def write(p,v):Path(p).write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def replace(s,a,b):
    if s.count(a)!=1:raise ValueError('source anchor changed: '+a[:80])
    return s.replace(a,b)

def build():
    approval=hardware.approved();hardware.ensure_native(approval)
    source=(ROOT/'tools/c12b_dangerous_hardware/main.cpp').read_text()
    source=replace(source,'require(mode=="recording" || mode=="mock" || hardware,"unknown transport");',
        '''require(mode=="recording" && session.value("offline_tail_tuning",false) &&
            !session.contains("controller_ip") && !session.contains("tcp_port") && !session.contains("rpc_port"),
            "tail tuning is recording-only; hardware and loopback connections forbidden");
        const auto& tuning=session.at("tail_damping_cost");
        const double kw=tuning.at("weight"),ka=tuning.at("acceleration_gain"),kv=tuning.at("velocity_gain");
        require(std::isfinite(kw) && kw>=0 && kw<=.01 && std::isfinite(ka) && ka>0 && ka<=100 &&
            std::isfinite(kv) && kv>0 && kv<=1000,"invalid bounded damping trial");''')
    source=replace(source,'const auto task=read(task_path);const auto start=joint(task.at("start"));',
        'const auto task=read(task_path);const auto start=joint(session.at("initial_state").at("q"));')
    source=replace(source,'require(count==1 || count==17 || count==18 || count==27,"unsupported prefix");',
        'require(count==18 || count==27,"tail trial requires first danger or all ten");')
    source=replace(source,'jointMaxAbsDiff(joint(request.at("start")),start)==0,"wrong target configuration");',
        'jointMaxAbsDiff(joint(request.at("start")),joint(task.at("start")))==0,"wrong target configuration");')
    source=replace(source,'experiment::DampingFeedbackCostScope scope({.001,20,100})',
        'experiment::DampingFeedbackCostScope scope({kw,ka,kv})')
    source=replace(source,'experiment::exchangeDampingFeedbackCost({.001,20,100});',
        'experiment::exchangeDampingFeedbackCost({kw,ka,kv});')
    anchor='        require(safety::checkAnalyticState(limits,start,{},{},{}).valid,"invalid initial rest command");'
    source=replace(source,anchor,anchor+'''
        const auto seed_v=joint(session.at("initial_state").at("v")),seed_a=joint(session.at("initial_state").at("a"));
        controller.swap(danger);controller->estimator().setCommandState(start,seed_v,seed_a);
        experiment::exchangeDampingFeedbackCost({kw,ka,kv});
        checked(controller->updateTarget(joint(task.at("targets").at(17).at("position"))));
        require(safety::checkAnalyticState(limits,start,seed_v,seed_a,{}).valid,"invalid analytic tail seed");
        out["initial_state"]=session.at("initial_state");out["tail_damping_cost"]=tuning;
        out["simulation_scope"]="tail only; recorded command q/v/a; local three-packet playback clock; no network";
''')
    source=replace(source,'ClockedRecording recording(64);','ClockedRecording recording(3);')
    source=replace(source,'std::uint32_t seq=0;std::size_t target_index=0;',
        'std::uint32_t seq=0;std::size_t target_index=17;')
    generated=BUILD/'source';generated.mkdir(parents=True,exist_ok=True)
    (generated/'main.cpp').write_text(source)
    original=(ROOT/'tools/c12b_dangerous_hardware/CMakeLists.txt').read_text().split('enable_testing()')[0]
    original=original.replace('../environment_bspline',str(ROOT/'tools/environment_bspline')).replace(
        '../c12b_stop_regularization',str(ROOT/'tools/c12b_stop_regularization'))
    (generated/'CMakeLists.txt').write_text(original)
    identity=approval[2];overlay=ROOT/identity['runtime_overlay']
    with (BUILD/'build.log').open('w') as log:
        for command in [
            ['cmake','-S',str(generated),'-B',str(BUILD/'native'),'-DCMAKE_BUILD_TYPE=Release',
             f'-Dmicroi_mpc_DIR={hardware.entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
             f'-DMICROI_MPC_VERIFIED_NATIVE={hardware.entry.comm.PRODUCT_BUILD}/native',
             f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install',
             f'-DVERIFIED_OVERLAY={overlay}',f'-DGENERATED_SUPPORT={hardware.BUILD}/support'],
            ['cmake','--build',str(BUILD/'native'),'-j2']]:
            subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh')]+command,cwd=ROOT,
                stdout=log,stderr=subprocess.STDOUT,check=True)
    write(BUILD/'identity.json',{'hardware_build':read(hardware.BUILD/'identity.json'),
        'request_sha256':sha(CASE/'request.json'),'source_sha256':sha(generated/'main.cpp'),
        'runner_sha256':sha(Path(__file__)),'binary_sha256':sha(BUILD/'native/c12b_dangerous_hardware'),
        'overlay':str(overlay),'hardware_actions':False})

def run(label,weight,ka,kv,first_only=False):
    identity=read(BUILD/'identity.json');case=BUILD/label;case.mkdir(exist_ok=False)
    request=read(CASE/'request.json');write(case/'request.json',request)
    result=read(CASE/'result.json');last=next(s for s in result['segments'] if s['index']==16)
    seed=next(t for t in result['trace'] if t['seq']==last['seq'])
    session=read(CASE/'session.json')
    for key in ['controller_ip','tcp_port','rpc_port']:session.pop(key,None)
    session.update(transport='recording',offline_tail_tuning=True,target_count=18 if first_only else 27,
        initial_state={k:seed[k] for k in ['q','v','a']},
        tail_damping_cost={'weight':weight,'acceleration_gain':ka,'velocity_gain':kv})
    write(case/'session.json',session);write(case/'build_identity.json',identity)
    print('START',label,session['tail_damping_cost'],'first_only',first_only,flush=True)
    with (case/'native.log').open('w') as log:
        process=subprocess.run([str(BUILD/'native/c12b_dangerous_hardware'),str(case/'request.json'),
            str(case/'session.json'),str(case)],cwd=ROOT,env=environment(Path(identity['overlay'])),
            stdout=log,stderr=subprocess.STDOUT,timeout=1200)
    r=read(case/'result.json')
    summary={'label':label,'passed':r['passed'],'failure':r['failure'],
        'timing_mode':r.get('timing_mode','queued_32ms'),
        'realtime_validation_passed':r.get('realtime_validation_passed',r['passed']),'cycles':r.get('cycles',0),
        'ct_s':r.get('cycles',0)*.016,'accepted':len(r.get('segments',[])),
        'cost':session['tail_damping_cost'],'first_only':first_only,'returncode':process.returncode,
        'targets':[{'target':s['index']+1,'cycles':s['cycles'],'ct_s':s['cycles']*.016} for s in r.get('segments',[])],
        'maximum_work_ms':max((t['work_ms'] for t in r.get('trace',[])),default=0),
        'tcp_connection_attempted':r['tcp_connection_attempted']}
    write(case/'summary.json',summary);print(json.dumps(summary,ensure_ascii=False),flush=True)
    return summary

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--build',action='store_true')
    p.add_argument('--label');p.add_argument('--weight',type=float,default=.001)
    p.add_argument('--ka',type=float,default=20.);p.add_argument('--kv',type=float,default=100.)
    p.add_argument('--first-only',action='store_true');a=p.parse_args()
    if a.build:build()
    if a.label:run(a.label,a.weight,a.ka,a.kv,a.first_only)
if __name__=='__main__':main()
