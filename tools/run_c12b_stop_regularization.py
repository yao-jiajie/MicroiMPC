#!/usr/bin/env python3
"""Isolated physical v/a regularization experiment; no target or reference edits.

Only an ABI-compatible private HPIPM implementation is recompiled and relinked
against verified frozen objects. Public headers, product prefixes and cabinet
entries stay untouched. All original hard gates and offline audits remain.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
import c12b_dangerous_goals as entry


def replace_once(text,old,new):
    if text.count(old)!=1:raise ValueError('overlay source mismatch: '+old[:100])
    return text.replace(old,new)


def solver_source(source):
    source=replace_once(source,'#include "feedback_lqr.h"', '#include "feedback_lqr.h"\n#include "absolute_derivative_cost.h"')
    scope='''namespace microi_mpc::experiment
{
    namespace { thread_local AbsoluteDerivativeCost selected_cost; }
    AbsoluteDerivativeCost currentAbsoluteDerivativeCost() noexcept { return selected_cost; }
    AbsoluteDerivativeCost exchangeAbsoluteDerivativeCost(AbsoluteDerivativeCost cost)
    {
        if(!std::isfinite(cost.velocity)||!std::isfinite(cost.acceleration)||cost.velocity<0||cost.acceleration<0)
            throw std::invalid_argument("absolute derivative costs must be finite and nonnegative");
        const auto previous=selected_cost;selected_cost=cost;return previous;
    }
}
'''
    source=replace_once(source,'namespace microi_mpc::mpc\n{',scope+'\nnamespace microi_mpc::mpc\n{')
    source=replace_once(source,'        MpcConfig config;','        MpcConfig config;\n        const experiment::AbsoluteDerivativeCost absolute_cost=experiment::currentAbsoluteDerivativeCost();')
    needle='''                    wa[k] = 2 * ((track ? config.weight_track_acceleration : config.weight_acceleration) * T * T +
                                 ((k == N - 1 && !track) ? config.weight_terminal_acceleration * T * T : 0));'''
    source=replace_once(source,needle,needle+'''
                    if(track && absolute_cost.enabled())
                    {wv[k]+=2*absolute_cost.velocity;wa[k]+=2*absolute_cost.acceleration;}''')
    needle='''                                           wj * std::pow(jerk - (has_state ? ref.jerk[j] : 0), 2);'''
    source=replace_once(source,needle,needle+'''
                    if(track && absolute_cost.enabled())
                        out.objective_value+=absolute_cost.velocity*state[n+j]*state[n+j]+
                                             absolute_cost.acceleration*state[2*n+j]*state[2*n+j];''')
    needle='''                    if (feasibility_only)
                    {
                        // A strictly convex projection onto the unchanged hard'''
    source=replace_once(source,needle,'''                    if(track && p.absolute_cost.enabled())
                    {
                        s.Q(p.n+j,p.n+j)+=2*p.absolute_cost.velocity;
                        s.Q(2*p.n+j,2*p.n+j)+=2*p.absolute_cost.acceleration;
                        // Shifted state coordinates need the corresponding free-state gradient.
                        // The original -2*w*reference linear term is unchanged.
                        s.q[p.n+j]+=2*p.absolute_cost.velocity*p.free_states[k][p.n+j];
                        s.q[2*p.n+j]+=2*p.absolute_cost.acceleration*p.free_states[k][2*p.n+j];
                    }
'''+needle)
    return source


def driver_source(source):
    source=replace_once(source,'#include "safe_stop.h"','#include "safe_stop.h"\n#include "absolute_derivative_cost.h"')
    source=replace_once(source,'        MicroiMPC controller;checked(controller.loadRobotModel', '''        const experiment::AbsoluteDerivativeCost additional{request.value("absolute_velocity_weight",0.),
            request.value("absolute_acceleration_weight",0.)};
        require(!additional.enabled() || (targets.size()==1 && unsafe_policy=="direct"),
                "regularization experiment requires one direct target");
        experiment::AbsoluteDerivativeCostScope cost_scope(additional);
        report["absolute_regularization"]={{"velocity",additional.velocity},{"acceleration",additional.acceleration},
            {"position",0},{"jerk",0},{"reference_compensation",false}};
        MicroiMPC controller;checked(controller.loadRobotModel''')
    source=replace_once(source,'        if(request.value("inspect_only",false))', '''        if(additional.enabled())require(!endpoint_safe[0] && targets[0].value("acceptance_mode",std::string("reach"))=="safe_stop",
            "nonzero regularization is restricted to a geometrically unsafe endpoint");
        controller.capturePredictionForAudit(true);
        if(request.value("inspect_only",false))''')
    needle='''                report["trace"].back()["selection_plus_prepare_ms"]=cycle_selection_ms+elapsed;'''
    source=replace_once(source,needle,needle+'''
                const auto* plan=controller.lastPredictionForAudit();require(plan!=nullptr,"missing cost audit prediction");
                double position_cost=0,velocity_cost=0,acceleration_cost=0,jerk_cost=0,absolute_v_cost=0,absolute_a_cost=0,peak_ref_v=0,seed_error=0;
                reference::NominalState seed;require(controller.reference().getState(0,seed),"missing MIR anchor");
                seed_error=std::max({jointMaxAbsDiff(seed.position,q0),jointMaxAbsDiff(seed.velocity,v0),jointMaxAbsDiff(seed.acceleration,a0)});
                for(int k=0;k<config.mpc.horizon;++k)
                {
                    reference::NominalState r;require(controller.reference().getState(k+1,r),"missing MIR future state");
                    peak_ref_v=std::max(peak_ref_v,norm(r.velocity));
                    for(int j=0;j<6;++j)
                    {
                        const double pq=plan->predicted_knots[k][j],pv=plan->predicted_velocities[k][j],pa=plan->predicted_accelerations[k][j];
                        position_cost+=config.mpc.weight_tracking*std::pow(pq-r.position[j],2);
                        velocity_cost+=config.mpc.weight_track_velocity*dt*dt*std::pow(pv-r.velocity[j],2);
                        acceleration_cost+=config.mpc.weight_track_acceleration*dt*dt*std::pow(pa-r.acceleration[j],2);
                        jerk_cost+=config.mpc.weight_track_jerk*dt*dt*std::pow(plan->predicted_jerks[k][j]-r.jerk[j],2);
                        absolute_v_cost+=additional.velocity*pv*pv;absolute_a_cost+=additional.acceleration*pa*pa;
                    }
                }
                const double audit_cost=position_cost+velocity_cost+acceleration_cost+jerk_cost+absolute_v_cost+absolute_a_cost;
                require(std::abs(audit_cost-plan->objective_value)<=1e-8*std::max(1.,audit_cost),"objective differs from independent horizon audit");
                require(seed_error<=1e-9,"MIR seed differs from committed command");
                report["trace"].back()["cost_audit"]={{"position_tracking",position_cost},{"velocity_tracking",velocity_cost},
                    {"acceleration_tracking",acceleration_cost},{"jerk_tracking",jerk_cost},{"absolute_velocity",absolute_v_cost},
                    {"absolute_acceleration",absolute_a_cost},{"native_objective",plan->objective_value},
                    {"mir_seed_error",seed_error},{"mir_peak_velocity",peak_ref_v},{"solver_converged",plan->solver_converged}};
''')
    return source


def environment(overlay):
    env=entry.comm.runtime_environment()
    env['LD_LIBRARY_PATH']=str(overlay)+':'+env.get('LD_LIBRARY_PATH','')
    return env


def build(output):
    identity=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    base=entry.comm.PRODUCT_BUILD/'product-build';source=ROOT/'src/mpc/hpipm_solver.cpp'
    assert entry.comm.sha(source)==identity['product_sources']['src/mpc/hpipm_solver.cpp']
    generated=output/'source';generated.mkdir();overlay=output/'overlay';overlay.mkdir()
    (generated/'hpipm_solver.cpp').write_text(solver_source(source.read_text()))
    (generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    for name in ('safe_stop.h','nearest_safe_stop.h'):
        (generated/name).write_bytes((ROOT/'tools/c12b_dangerous_goals'/name).read_bytes())
    options=ROOT/'tools/c12b_stop_regularization'
    commands=json.loads((base/'compile_commands.json').read_text())
    command=next(c for c in commands if c['file']==str(source) and 'microi_mpc_shared.dir' in c['command'])
    argv=shlex.split(command['command']);argv[argv.index('-c')+1]=str(generated/'hpipm_solver.cpp')
    argv[argv.index('-o')+1]=str(overlay/'hpipm_solver.o')
    argv += ['-I'+str(source.parent),'-I'+str(options)]
    link=shlex.split((base/'CMakeFiles/microi_mpc_shared.dir/link.txt').read_text())
    old_object='CMakeFiles/microi_mpc_shared.dir/src/mpc/hpipm_solver.cpp.o';assert link.count(old_object)==1
    link[link.index(old_object)]=str(overlay/'hpipm_solver.o');link[link.index('-o')+1]=str(overlay/'libmicroi_mpc.so')
    with (output/'overlay_build.log').open('w') as log:
        subprocess.run(argv,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(link,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
    cmake=(ROOT/'tools/c12b_dangerous_goals/CMakeLists.txt').read_text().split('enable_testing()',1)[0]
    cmake=cmake.replace('${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline',str(ROOT/'tools/environment_bspline'))
    cmake=cmake.replace('find_package(nlohmann_json',f'set_target_properties(microi_mpc::microi_mpc_shared PROPERTIES IMPORTED_LOCATION_RELEASE "{overlay}/libmicroi_mpc.so" IMPORTED_LOCATION "{overlay}/libmicroi_mpc.so")\nfind_package(nlohmann_json')
    cmake+=f'\ntarget_include_directories(c12b_dangerous_goals PRIVATE "{options}")\nadd_executable(cost_checks "{options}/cost_checks.cpp")\ntarget_link_libraries(cost_checks PRIVATE microi_mpc::microi_mpc_shared)\n'
    (generated/'CMakeLists.txt').write_text(cmake)
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'driver_build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    with (output/'cost_checks.log').open('w') as log:
        subprocess.run([str(native/'cost_checks')],env=environment(overlay),stdout=log,stderr=subprocess.STDOUT,check=True)
    loaded=subprocess.check_output(['ldd',str(native/'c12b_dangerous_goals')],env=environment(overlay),text=True)
    assert str(overlay/'libmicroi_mpc.so') in loaded
    (output/'loaded_libraries.txt').write_text(loaded)
    assert entry.comm.verify(entry.comm.PRODUCT_BUILD)==identity
    files=[source,Path(__file__),*sorted(options.iterdir()),*sorted(generated.iterdir()),overlay/'libmicroi_mpc.so',native/'c12b_dangerous_goals',native/'cost_checks']
    manifest={'base_product_sha256':identity['product_sha256'],'public_headers_changed':False,'frozen_prefix_modified':False,
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files if p.is_file()]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')
    return native/'c12b_dangerous_goals'


def run_case(experiment,name,target,lv,la,maximum=1000):
    case=experiment/name;case.mkdir();task=entry.load_task()
    request=entry.prepare(case,task,tail_only=True,unsafe_policy='direct',original_geometry_policy='deferred')
    request.update(targets=[target],absolute_velocity_weight=lv,absolute_acceleration_weight=la,maximum_cycles_per_target=maximum)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',name,'lambda_v',lv,'lambda_a',la,flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(experiment/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(experiment/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text())
    record={'case':str(case.relative_to(ROOT)),'passed':data['passed'],'cycles':data['cycles'],'failure':data.get('failure',''),
        'weights':data['absolute_regularization'],'returncode':result.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(record,ensure_ascii=False),flush=True)
    return record


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--build-only',action='store_true')
    args=parser.parse_args();output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=False)
    build(output)
    if args.build_only:return
    task=entry.load_task();cases=[]
    for label,lv,la in [('baseline',0,0),('medium',.1,.01),('strong',1.,.1)]:
        for target in task['targets'][17:]:
            if target['name'] in ('danger_25','danger_27'):
                cases.append(run_case(output,label+'_'+target['name'],target,lv,la))
                (output/'progress.json').write_text(json.dumps(cases,ensure_ascii=False,indent=2)+'\n')
    (output/'summary.json').write_text(json.dumps({'scope':'two isolated failed direct targets; absolute physical v/a costs only; no hardware',
        'trials':cases},ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
