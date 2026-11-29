#!/usr/bin/env python3
"""Private merit line-search/incumbent experiment on the sealed QP40 task."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import entry,environment,replace_once
import run_c12b_uniform40_merit as observer
import run_c12b_full27_damping_budget as budget


def runtime_source(source):
    source=observer.runtime_source(source)
    source=replace_once(source,'#include "merit_observer.h"','#include "merit_observer.h"\n#include "merit_globalization.h"')
    source=replace_once(source,'    namespace {thread_local MeritCycle observed_merit;}', '''    namespace {thread_local MeritCycle observed_merit;thread_local GlobalizationCycle globalization;}
    void resetGlobalization(MeritPolicy policy) noexcept {globalization.count=globalization.dropped=0;globalization.policy=policy;}
    MeritPolicy meritPolicy() noexcept {return globalization.policy;}
    const GlobalizationCycle& globalizationSnapshot() noexcept {return globalization;}
    void recordGlobalization(const GlobalizationEvent& event) noexcept
    {if(globalization.count<globalization.events.size())globalization.events[globalization.count++]=event;else ++globalization.dropped;}''')
    needle='        double anchor_box_violation = initial.value.max_box_violation;'
    source=replace_once(source,needle,needle+'''
        const auto merit_policy=experiment::meritPolicy();
        const bool merit_line_search=merit_policy==experiment::MeritPolicy::kLineSearch || merit_policy==experiment::MeritPolicy::kCombined;
        const bool merit_incumbent=merit_policy==experiment::MeritPolicy::kIncumbent || merit_policy==experiment::MeritPolicy::kCombined;
        std::optional<mpc::MpcOutput> merit_anchor;
        if(merit_line_search)merit_anchor=initial.value;
        std::vector<mpc::GeometryKnot> incumbent_geometry;
        if(merit_incumbent)incumbent_geometry=prediction_anchors_;''')
    needle='            // Try a bounded line search before another QP.'
    source=replace_once(source,needle,'''            // A capped QP may increase even the exact quadratic objective.
            // Search only a descent direction, before paying for geometry.
            // This adds no merit allowance and retains every acceptance gate.
            if(merit_line_search && merit_anchor && !correction_pending && !feasibility_only &&
                anchor_violation==0 && anchor_box_violation<=1e-12 && actual.value>=-options.tolerance_m)
            {
                const double pre_before=anchor_cost+merit_penalty*(anchor_violation+anchor_box_violation);
                const double pre_model=candidate.value.objective_value+merit_penalty*(geometryViolation(candidate.value.min_predicted_h)+candidate.value.max_box_violation);
                const double pre_after=candidate.value.objective_value+merit_penalty*(geometryViolation(actual.value)+candidate.value.max_box_violation);
                const double pre_predicted=pre_before-pre_model;
                const bool pre_small=options.near_stationary_cost_tolerance>0 && step<=options.step_tolerance_rad &&
                    candidate.value.max_box_violation<=1e-12 && pre_after<=pre_before+options.near_stationary_cost_tolerance;
                const bool pre_restore=options.nonlinear_restoration_steps>0 && candidate.value.projected_geometry_correction &&
                    runtime_detail::restorationMeritAcceptable(pre_before,pre_after,anchored.value,actual.value,
                        candidate.value.max_box_violation,options.tolerance_m,options.restoration_cost_increase_fraction);
                const bool pre_pass=pre_small || pre_restore || (pre_predicted>1e-10 ? pre_before-pre_after>=.1*pre_predicted : pre_after<=pre_before+1e-8);
                if(!pre_pass)
                {
                    const auto line=experiment::trajectoryCostLine(*merit_anchor,candidate.value,config_.mpc,reference_,reference_index,
                        model_.jointLimit().dof,config_.control_period,q0,v0,a0);
                    if(!std::isfinite(line.constant+line.linear+line.quadratic) ||
                        std::abs(line.constant-anchor_cost)>1e-8*std::max(1.,std::abs(anchor_cost)) ||
                        std::abs(line.value(1)-candidate.value.objective_value)>1e-8*std::max(1.,std::abs(candidate.value.objective_value)))
                        return Out::failure(ErrorCode::kModelError,"merit cost-line mismatch");
                    experiment::GlobalizationEvent event;
                    event.iteration=iteration;event.trial=-1;event.before=pre_before;event.proposed=pre_after;
                    event.constant=line.constant;event.linear=line.linear;event.quadratic=line.quadratic;
                    double alpha=line.minimizer();event.alpha=alpha;
                    experiment::recordGlobalization(event);
                    if(alpha>=1)alpha=.5;
                    for(int trial_index=0;alpha>0 && trial_index<options.backtracking_steps;++trial_index,alpha*=.5)
                    {
                        if(expired())return Out::failure(ErrorCode::kSolverFailed,"merit line-search deadline");
                        event.trial=trial_index;event.alpha=alpha;event.cost=line.value(alpha);
                        event.affine=event.geometry=event.accepted=false;
                        auto trial=mpc_->dampPrediction(*merit_anchor,candidate.value,reference_,reference_index,prediction_anchors_,trust,alpha);
                        ++backtracks;
                        if(!trial){experiment::recordGlobalization(event);continue;}
                        event.affine=true;event.cost=trial.value.objective_value;event.box=trial.value.max_box_violation;
                        if(std::abs(event.cost-line.value(alpha))>1e-8*std::max(1.,std::abs(event.cost)))
                            return Out::failure(ErrorCode::kModelError,"merit trial cost mismatch");
                        // Armijo is an additional condition, not a replacement
                        // for the original model/actual merit ratio.
                        if(event.cost>anchor_cost+1e-4*alpha*line.linear)
                        {experiment::recordGlobalization(event);continue;}
                        auto clearance=evaluate(trial.value,prediction_correction_base_,false,false,clearance_only);
                        if(!clearance)return Out::failure(clearance.code,clearance.message);
                        event.h=clearance.value;event.geometry=clearance.value>=-options.tolerance_m;
                        const double trial_model=event.cost+merit_penalty*(geometryViolation(trial.value.min_predicted_h)+event.box);
                        const double trial_after=event.cost+merit_penalty*(geometryViolation(clearance.value)+event.box);
                        const double predicted=pre_before-trial_model;
                        event.accepted=event.geometry && (predicted>1e-10 ? pre_before-trial_after>=.1*predicted : trial_after<=pre_before+1e-8);
                        experiment::recordGlobalization(event);
                        if(!event.accepted)continue;
                        candidate=std::move(trial);actual=clearance;
                        prediction_candidate_.swap(prediction_correction_base_);
                        step=0;
                        for(int k=0;k<N;++k)step=std::max(step,jointMaxAbsDiff(candidate.value.predicted_knots[k],prediction_anchors_[k].anchor));
                        break;
                    }
                }
            }
''' + needle)
    source=replace_once(source,'            anchor_cost = candidate.value.objective_value;',
        '            if(merit_anchor)*merit_anchor=candidate.value;\n            anchor_cost = candidate.value.objective_value;')
    needle='        if (!accepted && options.reuse_feasible_seed && anchor_violation == 0 &&'
    source=replace_once(source,needle,'''        if(!accepted && merit_incumbent && anchored.value>=-options.tolerance_m && initial.value.max_box_violation<=1e-12)
        {
            if(expired())return Out::failure(ErrorCode::kSolverFailed,"merit incumbent deadline");
            experiment::GlobalizationEvent event;event.iteration=iterations;event.trial=-2;
            event.before=initial.value.objective_value+merit_penalty*(geometryViolation(anchored.value)+initial.value.max_box_violation);
            auto seed=mpc_->dampPrediction(initial.value,initial.value,reference_,reference_index,incumbent_geometry,options.trust_region_rad,.5);
            if(seed)
            {
                event.affine=true;event.cost=seed.value.objective_value;event.box=seed.value.max_box_violation;
                auto checked=evaluate(seed.value,prediction_candidate_,false,verify_original,true);
                if(!checked)return Out::failure(checked.code,checked.message);
                event.h=checked.value;event.geometry=checked.value>=-options.tolerance_m;
                const double score=event.cost+merit_penalty*(geometryViolation(checked.value)+event.box);
                event.accepted=event.geometry && score<=event.before+1e-8;
                if(event.accepted)
                {
                    seed.value.geometry_step_length=1;seed.value.reused_feasible_seed=true;
                    seed.value.solver_success=true;seed.value.solver_converged=false;seed.value.solver_status=-1;
                    seed.value.geometry_converged=false;seed.value.min_geometry_h=checked.value;
                    auto retained=mpc_->retainPrediction(seed.value);
                    if(!retained)return Out::failure(retained.code,retained.message);
                    accepted=std::move(seed.value);
                    if(verify_original)prediction_original_accepted_=prediction_original_candidate_;
                }
            }
            experiment::recordGlobalization(event);
        }
''' + needle)
    return source


def driver_source(source):
    source=observer.driver_source(source)
    source=replace_once(source,'#include "merit_observer.h"','#include "merit_observer.h"\n#include "merit_globalization.h"')
    needle='    void run(const Json& request,'
    point=source.index(needle)
    source=source[:point]+'''    Json globalizationJson()
    {
        const auto& c=experiment::globalizationSnapshot();Json events=Json::array();
        for(std::size_t i=0;i<c.count;++i)
        {
            const auto& e=c.events[i];events.push_back({{"iteration",e.iteration},{"trial",e.trial},{"before",e.before},
                {"proposed",e.proposed},{"constant",e.constant},{"linear",e.linear},{"quadratic",e.quadratic},
                {"alpha",e.alpha},{"cost",e.cost},{"h",finite(e.h)},{"box",e.box},{"affine",e.affine},
                {"geometry",e.geometry},{"accepted",e.accepted}});
        }
        require(c.dropped==0,"globalization observation overflow");return {{"policy",int(c.policy)},{"dropped",c.dropped},{"events",events}};
    }

''' +source[point:]
    needle='        constexpr double dt=.016;'
    source=replace_once(source,needle,needle+'''
        const auto policy_name=request.value("merit_globalization",std::string("legacy"));
        require(policy_name=="legacy" || policy_name=="line_search" || policy_name=="incumbent" || policy_name=="combined","unknown merit policy");
        const auto policy=policy_name=="combined"?experiment::MeritPolicy::kCombined:policy_name=="line_search"?experiment::MeritPolicy::kLineSearch:
            policy_name=="incumbent"?experiment::MeritPolicy::kIncumbent:experiment::MeritPolicy::kLegacy;
        report["merit_globalization"]={{"policy",policy_name},{"activation_cycle",request.value("merit_activate_cycle",0)},
            {"armijo",1e-4},{"no_new_cost_allowance",true}};''')
    source=replace_once(source,'                experiment::resetMeritObserver();',
        '''                experiment::resetGlobalization(report["trace"].size()>=request.value("merit_activate_cycle",0)?policy:experiment::MeritPolicy::kLegacy);
                experiment::resetMeritObserver();''')
    source=replace_once(source,'                    report["failed_merit"]=meritJson();',
        '                    report["failed_globalization"]=globalizationJson();\n                    report["failed_merit"]=meritJson();')
    source=replace_once(source,'                report["trace"].back()["merit"]=meritJson();',
        '                report["trace"].back()["globalization"]=globalizationJson();\n                report["trace"].back()["merit"]=meritJson();')
    return source


def build(output,parent):
    budget.verify(parent);product=entry.comm.verify(entry.comm.PRODUCT_BUILD)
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
    argv[argv.index('-o')+1]=str(overlay/'prediction_geometry.o');argv+=['-I'+str(runtime.parent),'-I'+str(options)]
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
    files=[Path(__file__),options/'merit_globalization.h',ROOT/'tools/run_c12b_uniform40_merit.py',options/'merit_observer.h',
        runtime,*generated.iterdir(),overlay/'libmicroi_mpc.so',native/'c12b_dangerous_goals',output/'baseline_request.json']
    manifest={'base_product_sha256':product['product_sha256'],'parent_identity':{'path':str((parent/'identity.json').relative_to(ROOT)),
        'sha256':entry.comm.sha(parent/'identity.json')},'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files if p.is_file()]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output,label,policy,activation=0):
    identity=json.loads((output/'identity.json').read_text())
    for f in identity['files']:assert entry.comm.sha(ROOT/f['path'])==f['sha256'],f['path']
    case=output/label;case.mkdir();request=json.loads((output/'baseline_request.json').read_text())
    request.update(output_json=str(case/'result.json'),merit_globalization=policy,merit_activate_cycle=activation)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,policy,'activation',activation,flush=True)
    with (case/'native.log').open('w') as log:
        completed=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(output/'overlay'),stdout=log,stderr=subprocess.STDOUT)
    result=json.loads((case/'result.json').read_text())
    record={'passed':result['passed'],'cycles':result['cycles'],'accepted_targets':sum(s['accepted'] for s in result.get('segments',[])),
        'failure':result.get('failure',''),'returncode':completed.returncode,'result_sha256':entry.comm.sha(case/'result.json')}
    (case/'summary.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n');print(json.dumps(record,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-uniform40');p.add_argument('--run-existing',action='store_true')
    p.add_argument('--build-only',action='store_true');p.add_argument('--label',default='full_once')
    p.add_argument('--policy',choices=('legacy','line_search','incumbent','combined'),default='combined');p.add_argument('--activation',type=int,default=0)
    args=p.parse_args();output=args.output_dir.resolve()
    if not args.run_existing:build(output,args.parent.resolve())
    if not args.build_only:run_case(output,args.label,args.policy,args.activation)


if __name__=='__main__':main()
