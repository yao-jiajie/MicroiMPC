#!/usr/bin/env python3
"""Uniform-QP40 replay with bounded observation of unchanged merit decisions."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import entry,environment,replace_once
import run_c12b_full27_damping_budget as budget


def record_code(values):
    body=['{ experiment::MeritEvent e;']
    body += [f'e.{key}={value};' for key,value in values.items()]
    body += ['experiment::recordMeritEvent(e); }']
    return '\n'.join(body)


def runtime_source(source):
    source=replace_once(source,'#include "nonlinear_restoration.h"','#include "nonlinear_restoration.h"\n#include "merit_observer.h"')
    source=replace_once(source,'namespace microi_mpc\n{', '''namespace microi_mpc::experiment
{
    namespace {thread_local MeritCycle observed_merit;}
    void resetMeritObserver() noexcept {observed_merit.count=observed_merit.dropped=0;}
    const MeritCycle& meritObserverSnapshot() noexcept {return observed_merit;}
    void recordMeritEvent(const MeritEvent& e) noexcept
    {if(observed_merit.count<observed_merit.events.size())observed_merit.events[observed_merit.count++]=e;else ++observed_merit.dropped;}
}
namespace microi_mpc
{''')
    common={'iteration':'iteration','anchor_cost':'anchor_cost','anchor_h':'anchored.value',
        'anchor_box':'anchor_box_violation','trust':'trust','geometry_tolerance':'options.tolerance_m',
        'step_tolerance':'options.step_tolerance_rad','cost_allowance':'options.near_stationary_cost_tolerance',
        'restoration_fraction':'options.restoration_cost_increase_fraction','feasibility_only':'feasibility_only',
        'correction_pending':'correction_pending'}
    regular=dict(common,phase='0',before='before',model='model',after='after',predicted_gain='predicted_gain',
        actual_gain='actual_gain',cost='candidate.value.objective_value',h='actual.value',
        model_h='candidate.value.min_predicted_h',box='candidate.value.max_box_violation',step='step',
        geometry_feasible='violation<=options.tolerance_m',
        ordinary='predicted_gain>1e-10 ? actual_gain>=.1*predicted_gain : after<=before+1e-8',
        small_step='near_stationary_feasible',restoration='bounded_restoration',merit_pass='improved',
        projected='candidate.value.projected_geometry_correction',native_status='candidate.value.solver_status',
        native_iterations='candidate.value.solver_iterations',native_converged='candidate.value.solver_converged')
    needle='            // The one-QP policy must retain the initial geometric anchors for'
    source=replace_once(source,needle,record_code(regular)+'\n'+needle)
    late=dict(common,phase='2',iteration='options.max_iterations',before='restoration_candidate->before',
        model='restoration_candidate->model',after='after',predicted_gain='model_gain',actual_gain='gain',
        cost='plan.objective_value',h='current_h',model_h='plan.min_predicted_h',box='plan.max_box_violation',step='-1',
        geometry_feasible='current_h>=-options.tolerance_m',ordinary='descent',small_step='false',restoration='restoration',
        merit_pass='descent || restoration',projected='plan.projected_geometry_correction',
        native_status='plan.solver_status',native_iterations='plan.solver_iterations',native_converged='plan.solver_converged')
    source=replace_once(source,'                if (!descent && !restoration) break;',record_code(late)+'\n                if (!descent && !restoration) break;')
    back=dict(common,phase='1',before='baseline',
        model='trial.value.objective_value+merit_penalty*(geometryViolation(trial.value.min_predicted_h)+trial.value.max_box_violation)',
        after='trial.value.objective_value+merit_penalty*(geometryViolation(clearance.value)+trial.value.max_box_violation)',
        predicted_gain='baseline-trial.value.objective_value-merit_penalty*(geometryViolation(trial.value.min_predicted_h)+trial.value.max_box_violation)',
        actual_gain='baseline-trial.value.objective_value-merit_penalty*(geometryViolation(clearance.value)+trial.value.max_box_violation)',
        cost='trial.value.objective_value',h='clearance.value',model_h='trial.value.min_predicted_h',
        box='trial.value.max_box_violation',step='-1',geometry_feasible='clearance.value>=-options.tolerance_m',
        ordinary='e.predicted_gain>1e-10 ? e.actual_gain>=.1*e.predicted_gain : e.actual_gain>=-1e-8',
        merit_pass='e.geometry_feasible && e.ordinary',projected='trial.value.projected_geometry_correction',
        native_status='trial.value.solver_status',native_iterations='trial.value.solver_iterations',native_converged='trial.value.solver_converged')
    needle='                    if (clearance.value < -options.tolerance_m) continue;'
    source=replace_once(source,needle,record_code(back)+'\n'+needle)
    return source


def driver_source(source):
    source=replace_once(source,'#include "damping_feedback_cost.h"','#include "damping_feedback_cost.h"\n#include "merit_observer.h"')
    position=source.index('    void run(const Json& request,')
    formatter='''    Json meritJson()
    {
        const auto& cycle=experiment::meritObserverSnapshot();Json events=Json::array();
        for(std::size_t i=0;i<cycle.count;++i)
        {
            const auto& e=cycle.events[i];
            events.push_back({{"phase",e.phase},{"iteration",e.iteration},{"before",e.before},{"model",e.model},{"after",e.after},
                {"predicted_gain",e.predicted_gain},{"actual_gain",e.actual_gain},{"anchor_cost",e.anchor_cost},{"cost",e.cost},
                {"anchor_h",finite(e.anchor_h)},{"h",finite(e.h)},{"model_h",finite(e.model_h)},
                {"anchor_box",e.anchor_box},{"box",e.box},{"step",e.step},{"trust",e.trust},
                {"geometry_tolerance",e.geometry_tolerance},{"step_tolerance",e.step_tolerance},
                {"cost_allowance",e.cost_allowance},{"restoration_fraction",e.restoration_fraction},
                {"geometry_feasible",e.geometry_feasible},{"ordinary",e.ordinary},{"small_step",e.small_step},
                {"restoration",e.restoration},{"merit_pass",e.merit_pass},{"feasibility_only",e.feasibility_only},
                {"projected",e.projected},{"native_status",e.native_status},{"native_iterations",e.native_iterations},
                {"native_converged",e.native_converged},{"correction_pending",e.correction_pending}});
        }
        require(cycle.dropped==0,"merit observation buffer overflow");
        return {{"dropped",cycle.dropped},{"events",events}};
    }

'''
    source=source[:position]+formatter+source[position:]
    source=replace_once(source,'                const auto hp_before=mpc::hpipmDiagnostics();',
        '                experiment::resetMeritObserver();\n                const auto hp_before=mpc::hpipmDiagnostics();')
    source=replace_once(source,'                    report["failure"]=step.message;',
        '                    report["failed_merit"]=meritJson();\n                    report["failure"]=step.message;')
    source=replace_once(source,'                report["trace"].back()["cost_audit"]=',
        '                report["trace"].back()["merit"]=meritJson();\n                report["trace"].back()["cost_audit"]=')
    return source


def build(output,parent):
    identity=budget.verify(parent);product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
    output.mkdir(parents=True,exist_ok=False);generated=output/'source';generated.mkdir();overlay=output/'overlay';overlay.mkdir()
    runtime=ROOT/'src/runtime/prediction_geometry.cpp'
    assert entry.comm.sha(runtime)==product['product_sources']['src/runtime/prediction_geometry.cpp']
    (generated/'prediction_geometry.cpp').write_text(runtime_source(runtime.read_text()))
    (generated/'main.cpp').write_text(driver_source((parent/'source/main.cpp').read_text()))
    for name in ('safe_stop.h','nearest_safe_stop.h'):(generated/name).write_bytes((parent/'source'/name).read_bytes())
    (output/'baseline_request.json').write_bytes((parent/'full_once/request.json').read_bytes())
    base=entry.comm.PRODUCT_BUILD/'product-build';options=ROOT/'tools/c12b_stop_regularization'
    commands=json.loads((base/'compile_commands.json').read_text())
    command=next(c for c in commands if c['file']==str(runtime) and 'microi_mpc_shared.dir' in c['command'])
    argv=shlex.split(command['command']);argv[argv.index('-c')+1]=str(generated/'prediction_geometry.cpp')
    argv[argv.index('-o')+1]=str(overlay/'prediction_geometry.o');argv += ['-I'+str(runtime.parent),'-I'+str(options)]
    link=shlex.split((base/'CMakeFiles/microi_mpc_shared.dir/link.txt').read_text())
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/runtime/prediction_geometry.cpp.o')]=str(overlay/'prediction_geometry.o')
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/mpc/hpipm_solver.cpp.o')]=str(ROOT/'build-deps/c12b-damping-cost/overlay/hpipm_solver.o')
    link[link.index('-o')+1]=str(overlay/'libmicroi_mpc.so')
    with (output/'overlay_build.log').open('w') as log:
        subprocess.run(argv,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(link,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
    cmake=(parent/'source/CMakeLists.txt').read_text().replace(str(ROOT/'build-deps/c12b-damping-cost/overlay/libmicroi_mpc.so'),str(overlay/'libmicroi_mpc.so'))
    (generated/'CMakeLists.txt').write_text(cmake)
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    loaded=subprocess.check_output(['ldd',str(native/'c12b_dangerous_goals')],env=environment(overlay),text=True)
    assert str(overlay/'libmicroi_mpc.so') in loaded
    (output/'loaded_libraries.txt').write_text(loaded)
    files=[Path(__file__),options/'merit_observer.h',runtime,*generated.iterdir(),overlay/'libmicroi_mpc.so',native/'c12b_dangerous_goals',output/'baseline_request.json']
    manifest={'base_product_sha256':product['product_sha256'],'parent_identity':{'path':str((parent/'identity.json').relative_to(ROOT)),
        'sha256':entry.comm.sha(parent/'identity.json')},'control_case':str((parent/'full_once').relative_to(ROOT)),
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files if p.is_file()]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output):
    case=output/'full_once';case.mkdir();request=json.loads((output/'baseline_request.json').read_text())
    request['output_json']=str(case/'result.json');assert request['max_solver_iterations']==request['dangerous_max_solver_iterations']==40
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start full_once: uniform QP40; bounded merit observation; unchanged acceptance rules',flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(output/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text())
    summary={'passed':data['passed'],'cycles':data['cycles'],'accepted_targets':sum(s['accepted'] for s in data.get('segments',[])),
        'failure':data.get('failure',''),'returncode':result.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-uniform40')
    args=p.parse_args();output,parent=args.output_dir.resolve(),args.parent.resolve();build(output,parent);run_case(output)


if __name__=='__main__':main()
