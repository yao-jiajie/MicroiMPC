#!/usr/bin/env python3
"""Recording-only terminal damping experiment; hardware entries stay unchanged."""
import argparse
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_tail_damping_tuning as fixed
from run_c12b_damping_latency import environment
import c12b_dangerous_hardware as hardware

BUILD=ROOT/'build-deps/c12b-terminal-release-20261125'
read,write,sha,replace=fixed.read,fixed.write,fixed.sha,fixed.replace

def solver_source(source):
    source=replace(source,'const experiment::DampingFeedbackCost damping_cost=',
        'experiment::DampingFeedbackCost damping_cost=')
    needle='        void buildOptimality(OptimalityModel& model, bool track)'
    source=replace(source,needle,'''        void refreshDamping()
        {
            const auto next=experiment::currentDampingFeedbackCost();
            if(next.weight==damping_cost.weight && next.acceleration_gain==damping_cost.acceleration_gain &&
               next.velocity_gain==damping_cost.velocity_gain)return;
            // All sixteen ramp levels are factored at setup. Exchange the
            // complete cost/metric bundle, retaining the same warm trajectory.
            for(auto& cached:damping_bank)
                if(cached.cost.weight==next.weight && cached.cost.acceleration_gain==next.acceleration_gain &&
                   cached.cost.velocity_gain==next.velocity_gain)
                {
                    std::swap(track_optimality,cached.track);std::swap(regulate_optimality,cached.regulate);
                    cached.cost=damping_cost;damping_cost=next;dual_valid=false;return;
                }
            damping_cost=next;
            // General replay tests also cover non-ramp changes. Their factors
            // are rebuilt rather than reusing a mismatched Hessian.
            if(!track_optimality.axes.empty())buildOptimality(track_optimality,true);
            if(!regulate_optimality.axes.empty())buildOptimality(regulate_optimality,false);
            dual_valid=false;
        }

''' +needle)
    needle='        OptimalityModel regulate_optimality, track_optimality;'
    source=replace(source,needle,needle+'''
        struct CachedDamping
        {
            experiment::DampingFeedbackCost cost;
            OptimalityModel track,regulate;
        };
        std::vector<CachedDamping> damping_bank;
''')
    needle='''                buildOptimality(track_optimality, true);
            }
            dim_memory.resize'''
    source=replace(source,needle,'''                buildOptimality(track_optimality, true);
                if(damping_cost.enabled())
                {
                    const auto original=damping_cost;damping_bank.reserve(16);
                    for(int level=0;level<16;++level)
                    {
                        damping_cost=original;damping_cost.weight=original.weight*level/16.;
                        CachedDamping cached;cached.cost=damping_cost;
                        buildOptimality(cached.track,true);buildOptimality(cached.regulate,false);
                        damping_bank.push_back(std::move(cached));
                    }
                    damping_cost=original;
                }
            }
            dim_memory.resize''')
    source=replace(source,'            if(p.damping_cost.enabled())stage.Q.setZero();',
        '            stage.Q.setZero(); // also clear cross terms when damping returns to zero')
    # The initial warm proposal is the merit anchor: refresh BEFORE its rollout,
    # and also cover direct replay/solve calls. Weight stays frozen during SCP.
    needle='''        auto& p = *impl_;
        if (!p.invalid.empty()) return Result<MpcOutput>::failure(ErrorCode::kInvalidArgument, p.invalid);
        if (!p.setInitial(estimator))'''
    source=replace(source,needle,needle.replace('        if (!p.invalid.empty())','        p.refreshDamping();\n        if (!p.invalid.empty())'))
    needle='''        auto& p = *impl_;
        const auto begin = std::chrono::steady_clock::now();
        p.seed_incumbent_valid=false;'''
    source=replace(source,needle,needle.replace('        p.seed_incumbent_valid=false;',
        '        p.refreshDamping();\n        p.seed_incumbent_valid=false;'))
    return source

def driver_source(source):
    source=replace(source,'#include "damping_feedback_cost.h"',
        '#include "damping_feedback_cost.h"\n#include "terminal_damping.h"')
    source=replace(source,'        auto config=experiment::targetSequenceConfig(request);',
        '''        const bool algorithm_only=session.value("algorithm_only",false);
        auto config=experiment::targetSequenceConfig(request);
        if(algorithm_only)config.cbf.prediction.wall_budget_s=2.;''')
    source=replace(source,'        future.mpc.hpipm_primal_check_after=future.mpc.hpipm_primal_check_interval=0;',
        '''        const int dangerous_checkpoint=session.value("dangerous_primal_checkpoint",0);
        require(dangerous_checkpoint==0 || dangerous_checkpoint==8 || dangerous_checkpoint==16,"unsupported dangerous checkpoint");
        future.mpc.hpipm_primal_check_after=dangerous_checkpoint;
        future.mpc.hpipm_primal_check_interval=dangerous_checkpoint?4:0;
        out["dangerous_primal_checkpoint"]=dangerous_checkpoint;''')
    source=replace(source,'require(count==18 || count==27,"tail trial requires first danger or all ten");',
        'require(count==18 || count==27 || (count==17 && session.value("initial_target_index",17)==0),"unsupported offline prefix");')
    source=replace(source,'''        controller.swap(danger);controller->estimator().setCommandState(start,seed_v,seed_a);
        experiment::exchangeDampingFeedbackCost({kw,ka,kv});
        checked(controller->updateTarget(joint(task.at("targets").at(17).at("position"))));''',
        '''        const std::size_t initial_target_index=session.value("initial_target_index",17);
        require(initial_target_index==0 || initial_target_index==17,"unsupported offline start index");
        if(initial_target_index==17)controller.swap(danger);
        controller->estimator().setCommandState(start,seed_v,seed_a);
        experiment::exchangeDampingFeedbackCost({initial_target_index==17?kw:0.,ka,kv});
        checked(controller->updateTarget(joint(task.at("targets").at(initial_target_index).at("position"))));''')
    source=replace(source,'std::uint32_t seq=0;std::size_t target_index=17;',
        'std::uint32_t seq=0;std::size_t target_index=initial_target_index;')
    source=replace(source,'out["simulation_scope"]="tail only; recorded command q/v/a; local three-packet playback clock; no network";',
        'out["initial_target_index"]=initial_target_index;out["simulation_scope"]=initial_target_index==17?"tail from recorded q/v/a; local playback clock; no network":"scene-start prefix regression; local playback clock; no network";')
    needle='        out["initial_state"]=session.at("initial_state");out["tail_damping_cost"]=tuning;'
    source=replace(source,needle,needle+'''
        const std::string policy=session.at("damping_policy");
        require(policy=="terminal" || policy=="fixed" || policy=="off","unknown damping policy");
        const double ratio_threshold=session.value("terminal_projection_ratio",.25);
        require(ratio_threshold>0 && ratio_threshold<=1,"invalid projection ratio");
        const double clearance_band=session.value("terminal_clearance_band_m",.005);
        require(std::isfinite(clearance_band) && clearance_band>0 && clearance_band<=.010,"invalid terminal clearance band");
        const bool release_on_progress=session.value("terminal_release_on_progress",true);
        experiment::TerminalDamping terminal(kw,ratio_threshold,clearance_band,release_on_progress);
        std::vector<experiment::TerminalDampingObservation> terminal_trace;terminal_trace.reserve(kMaximumCycles);
        std::unique_ptr<experiment::BsplineProvider> separate_terminal_provider;
        const bool independent_probe=session.value("independent_terminal_provider",true);
        if(independent_probe)
        {
            auto diagnostic_request=request;diagnostic_request["query_workers"]=1;
            diagnostic_request["query_caller_participates"]=false;
            diagnostic_request.erase("query_affinity_cpus");
            separate_terminal_provider=std::make_unique<experiment::BsplineProvider>(diagnostic_request);
        }
        auto& stopping_geometry=independent_probe?*separate_terminal_provider:*provider;
        collision::CollisionQuery probe;
        auto probe_scene=checked(collision::SceneLoader::load(request.at("scene_dir"),0,options));
        checked(probe.initialize(std::move(probe_scene),config.collision));
        std::vector<cbf::CbfRow> probe_rows;probe_rows.reserve(64);
        std::vector<double> goal_h;
        for(const auto& target:task.at("targets"))
            goal_h.push_back(checked(stopping_geometry.queryClearance(probe,joint(target.at("position")),probe_rows)));
        out["terminal_policy"]={{"policy",policy},{"maximum_weight",kw},{"projected_ratio",ratio_threshold},
            {"h_threshold_m",clearance_band},{"history_cycles",33},{"progress_threshold_rad",.0005},
            {"progress_absolute",true},{"projection_metric","retained_first_order_goal_decrease"},
            {"release_on_progress",release_on_progress},{"release_progress_rad",.002},
            {"release_drift_rad",.003},{"release_velocity_rad_s",.005},{"release_evidence_cycles",5},
            {"release_cooldown_cycles",33},
            {"release_metric","goal_error_decrease"},
            {"release_requires_new_best",true},{"release_new_best_improvement_rad",.002},
            {"release_minimum_hold_cycles",48},{"release_displacement_rad",.020},
            {"velocity_threshold_rad_s",.03},{"acceleration_threshold_rad_s2",.5},
            {"allow_small_position_oscillation",true},{"oscillation_drift_rad",.001},
            {"evidence_cycles",10},{"ramp_cycles",16},{"reset","each new target"},
            {"goal_h",goal_h},{"independent_provider",independent_probe},
            {"projection","20 mrad local affine diagnostic; not a command"}};
''')
    needle='''                    const auto solving=Clock::now();
                    stage="MPC";'''
    source=replace(source,needle,'''                    const auto selecting=Clock::now();
                    stage="terminal damping";
                    experiment::TerminalDampingObservation terminal_sample;
                    if(target_index>=17)
                    {
                        const double current_h=checked(stopping_geometry.query(probe,q0,{},probe_rows));
                        const auto current_goal=joint(task.at("targets").at(target_index).at("position"));
                        terminal_sample=terminal.update(q0,v0,a0,current_goal,current_h,goal_h[target_index],probe_rows,limits);
                        if(policy=="fixed")terminal_sample.weight=kw;
                        if(policy=="off")terminal_sample.weight=0;
                    }
                    else {terminal_sample.probe_performed=false;terminal_sample.goal_h=goal_h[target_index];}
                    experiment::exchangeDampingFeedbackCost({terminal_sample.weight,ka,kv});
                    const double selecting_ms=1000*elapsed(selecting);
''' +needle)
    needle='''                    ++seq;++target_cycles;'''
    source=replace(source,needle,'''                    terminal_trace.push_back(terminal_sample);
''' +needle)
    needle='''                            ++target_index;target_cycles=settled=0;history.clear();'''
    source=replace(source,needle,needle+'terminal.reset();')
    source=replace(source,'        ClockedRecording recording(3);',
        '''        ClockedRecording recording(algorithm_only?int(kMaximumCycles+2):3);
        // Recording-only storage: prevent vector copying at power-of-two
        // sample counts from becoming a simulated controller deadline miss.
        recording.sent.reserve((kMaximumCycles+2)*16);
        recording.segment_sizes.reserve(kMaximumCycles+2);recording.acks.reserve(kMaximumCycles+2);''')
    source=replace(source,'c12b_test::StreamObserver observed(tcp?static_cast<transport::RealtimeTransport&>(client):recording,0,2,true);',
        'c12b_test::StreamObserver observed(tcp?static_cast<transport::RealtimeTransport&>(client):recording,0,2,!algorithm_only);')
    source=replace(source,'const double budget=checked(observed.admitWorkBudget());cycle_budget=budget;',
        'const double budget=algorithm_only?2.:checked(observed.admitWorkBudget());cycle_budget=budget;')
    source=replace(source,'require(trace.back().work_ms<=32,"absolute work cap exceeded");',
        'require(algorithm_only || trace.back().work_ms<=32,"absolute work cap exceeded");')
    source=replace(source,'require(trace.back().work_ms<=32,"absolute work cap including target change exceeded");',
        'require(algorithm_only || trace.back().work_ms<=32,"absolute work cap including target change exceeded");')
    source=replace(source,'if(!queue.at("admissions").empty())',
        'if(queue.contains("admissions") && !queue.at("admissions").empty())')
    source=replace(source,'out["overrun_policy"]="32 ms absolute cap; every work/send admission backed by ACKed headroom; nominal counts diagnostic";',
        '''out["timing_mode"]=algorithm_only?"algorithm_only_no_queue_deadline":"queued_32ms";
        if(algorithm_only)out["simulation_scope"]="unpaced offline convergence diagnostics; no queue deadline or realtime claim";
        out["realtime_validation_passed"]=!algorithm_only && out["passed"]==true;
        out["overrun_policy"]=algorithm_only?"offline convergence only; 2 s diagnostic cutoff; not realtime validation":
            "32 ms absolute cap; every work/send admission backed by ACKed headroom; nominal counts diagnostic";''')
    needle='''        csv.close();require(csv.good(),"cannot write command evidence");observed.write(directory);'''
    source=replace(source,needle,'''        out["terminal_trace"]=Json::array();
        for(std::size_t i=0;i<terminal_trace.size();++i)
        {
            const auto& d=terminal_trace[i];
            out["terminal_trace"].push_back({{"seq",trace[i].seq},{"target_index",trace[i].target},
                {"weight",d.weight},{"h",d.probe_performed?Json(d.h):Json(nullptr)},
                {"probe_performed",d.probe_performed},{"goal_h",d.goal_h},{"error",d.error},{"progress",d.progress},
                {"projected_ratio",d.projected_ratio},{"projection_residual",d.projection_residual},
                {"velocity",d.velocity},{"acceleration",d.acceleration},{"evidence",d.evidence},
                {"evidence_cycles",d.evidence_cycles},{"latched",d.latched},
                {"window_drift",d.window_drift},{"release_qualifies",d.release_qualifies},
                {"released",d.released},{"release_evidence_cycles",d.release_evidence_cycles},
                {"cooldown_cycles",d.cooldown_cycles},{"release_count",d.release_count},
                {"latched_cycles",d.latched_cycles},{"activation_displacement",d.activation_displacement},
                {"best_error",d.best_error},{"best_error_at_activation",d.best_error_at_activation}});
        }
''' +needle)
    return source

def build(*,runtime_transform=None,driver_transform=None,reuse_runtime=None):
    approval=hardware.approved();hardware.ensure_native(approval)
    if (BUILD/'identity.json').exists():raise ValueError('refusing to replace a sealed build')
    BUILD.mkdir(exist_ok=True);generated=BUILD/'source';generated.mkdir(exist_ok=True);overlay=BUILD/'overlay';overlay.mkdir(exist_ok=True)
    frozen=ROOT/'build-deps/c12b-damping-cost/source/hpipm_solver.cpp'
    (generated/'hpipm_solver.cpp').write_text(solver_source(frozen.read_text()))
    driver=driver_source((fixed.BUILD/'source/main.cpp').read_text())
    (generated/'main.cpp').write_text(driver_transform(driver) if driver_transform else driver)
    product=hardware.entry.comm.PRODUCT_BUILD/'product-build'
    command=next(c for c in read(product/'compile_commands.json') if c['file']==str(ROOT/'src/mpc/hpipm_solver.cpp') and 'microi_mpc_shared.dir' in c['command'])
    argv=shlex.split(command['command']);argv[argv.index('-c')+1]=str(generated/'hpipm_solver.cpp')
    argv[argv.index('-o')+1]=str(overlay/'hpipm_solver.o')
    argv+=['-I'+str(ROOT/'src/mpc'),'-I'+str(ROOT/'tools/c12b_stop_regularization')]
    link=shlex.split((product/'CMakeFiles/microi_mpc_shared.dir/link.txt').read_text())
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/mpc/hpipm_solver.cpp.o')]=str(overlay/'hpipm_solver.o')
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/runtime/prediction_geometry.cpp.o')]=str(ROOT/'build-deps/c12b-qp20-combo-latency/overlay/prediction_geometry.o')
    link[link.index('-o')+1]=str(overlay/'libmicroi_mpc.so')
    with (BUILD/'overlay_build.log').open('w') as log:
        if not reuse_runtime:subprocess.run(argv,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
        if runtime_transform:
            frozen_runtime=ROOT/'build-deps/c12b-qp20-combo-latency/source/prediction_geometry.cpp'
            (generated/'prediction_geometry.cpp').write_text(runtime_transform(frozen_runtime.read_text()))
            command=next(c for c in read(product/'compile_commands.json') if c['file']==str(ROOT/'src/runtime/prediction_geometry.cpp') and 'microi_mpc_shared.dir' in c['command'])
            runtime_argv=shlex.split(command['command']);runtime_argv[runtime_argv.index('-c')+1]=str(generated/'prediction_geometry.cpp')
            runtime_argv[runtime_argv.index('-o')+1]=str(overlay/'prediction_geometry.o')
            runtime_argv+=['-I'+str(ROOT/'src/runtime'),'-I'+str(ROOT/'tools/c12b_stop_regularization'),
                '-I'+str(ROOT/'tools/c12b_tail_damping'),'-I'+str(ROOT/'tools/environment_bspline'),
                '-I/home/yjj/distance-query-method-comparison/methods/method_05_bspline/native']
            if not reuse_runtime:subprocess.run(runtime_argv,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
            link[link.index(str(ROOT/'build-deps/c12b-qp20-combo-latency/overlay/prediction_geometry.o'))]=str(overlay/'prediction_geometry.o')
        if reuse_runtime:
            parent=read(reuse_runtime/'identity.json')
            for name in ['hpipm_solver.cpp']+(['prediction_geometry.cpp'] if runtime_transform else []):
                path=reuse_runtime/'source'/name
                if sha(path)!=parent['files'][str(path.relative_to(ROOT))] or sha(path)!=sha(generated/name):
                    raise ValueError('compiled runtime source mismatch: '+name)
            library=reuse_runtime/'overlay/libmicroi_mpc.so'
            if sha(library)!=parent['files'][str(library.relative_to(ROOT))]:raise ValueError('parent runtime hash changed')
            shutil.copy2(library,overlay/'libmicroi_mpc.so')
            log.write('Reused hash-checked identical compiled runtime; driver rebuilt separately.\n')
        else:subprocess.run(link,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
    cmake=(fixed.BUILD/'source/CMakeLists.txt').read_text().split('add_executable(original_audit')[0]
    cmake+=f'\ntarget_include_directories(c12b_dangerous_hardware PRIVATE "{ROOT}/tools/c12b_tail_damping")\n'
    # Reuse one solver through 0 -> positive -> 0 and compare with dense algebra,
    # including all cross terms and the native objective after each switch.
    checks=(ROOT/'tools/c12b_stop_regularization/damping_cost_checks.cpp').read_text()
    checks=replace(checks,'void check(double weight', 'std::unique_ptr<mpc::HpipmSolver> reused;\nvoid check(double weight')
    checks=replace(checks,'    mpc::HpipmSolver solver(p.config,p.limits,p.cbf);',
        '    if(!reused)reused=std::make_unique<mpc::HpipmSolver>(p.config,p.limits,p.cbf);\n    auto& solver=*reused;')
    start=checks.index('        for(double weight:');end=checks.index('        require(!experiment::currentDampingFeedbackCost()',start)
    checks=checks[:start]+'''        for(double shift:{0.,.4})for(bool hints:{false,true})
        {
            reused.reset();
            for(double weight:{.0003,0.,.0003/16,.0003/2,.0003,0.,.001,0.})
            {check(weight,20,100,shift,hints);++comparisons;}
        }
        reused.reset();check(.001,10,25,.4,true);++comparisons;
''' +checks[end:]
    (generated/'dynamic_cost_checks.cpp').write_text(checks)
    cmake+='\nadd_executable(dynamic_cost_checks dynamic_cost_checks.cpp)\n'
    cmake+=f'target_include_directories(dynamic_cost_checks PRIVATE "{ROOT}/tools/c12b_stop_regularization")\ntarget_link_libraries(dynamic_cost_checks PRIVATE microi_mpc::microi_mpc_shared)\n'
    cmake+=f'\nadd_executable(terminal_checks "{ROOT}/tools/c12b_tail_damping/terminal_checks.cpp")\n'
    cmake+=f'target_include_directories(terminal_checks PRIVATE "{ROOT}/tools/c12b_tail_damping")\ntarget_link_libraries(terminal_checks PRIVATE microi_mpc::microi_mpc_shared)\n'
    (generated/'CMakeLists.txt').write_text(cmake)
    wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (BUILD/'build.log').open('w') as log:
        for command in [
            ['cmake','-S',str(generated),'-B',str(BUILD/'native'),'-DCMAKE_BUILD_TYPE=Release',
             f'-Dmicroi_mpc_DIR={hardware.entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
             f'-DMICROI_MPC_VERIFIED_NATIVE={hardware.entry.comm.PRODUCT_BUILD}/native',
             f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install',
             f'-DVERIFIED_OVERLAY={overlay}',f'-DGENERATED_SUPPORT={hardware.BUILD}/support'],
            ['cmake','--build',str(BUILD/'native'),'-j2']]:
            subprocess.run(wrapper+command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run([str(BUILD/'native/dynamic_cost_checks')],cwd=ROOT,env=environment(overlay),
            stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run([str(BUILD/'native/terminal_checks')],cwd=ROOT,env=environment(overlay),
            stdout=log,stderr=subprocess.STDOUT,check=True)
    files=[Path(__file__),ROOT/'tools/c12b_tail_damping/terminal_damping.h',*generated.iterdir(),overlay/'libmicroi_mpc.so',BUILD/'native/c12b_dangerous_hardware']
    write(BUILD/'identity.json',{'hardware_build':read(hardware.BUILD/'identity.json'),
        'overlay':str(overlay),'hardware_actions':False,
        'features':{'progress_release':True,'safe_prefix':True,'algorithm_only':True,'dangerous_checkpoint':True,'cycle_profile':bool(runtime_transform)},
        'files':{str(p.relative_to(ROOT)):sha(p) for p in files if p.is_file()}})

def run(label,policy,weight,ratio,first_only,*,independent_probe=True,include_safe_prefix=False,safe_prefix_only=False,clearance_band=.005,release_on_progress=True,algorithm_only=False,dangerous_checkpoint=0):
    identity=read(BUILD/'identity.json')
    if release_on_progress and not safe_prefix_only and not identity.get('features',{}).get('progress_release',False):
        raise ValueError('selected binary predates progress release; use the current build or explicit --no-release')
    if algorithm_only and not identity.get('features',{}).get('algorithm_only',False):
        raise ValueError('selected binary does not support isolated convergence diagnostics')
    if dangerous_checkpoint and not identity.get('features',{}).get('dangerous_checkpoint',False):
        raise ValueError('selected binary does not support dangerous-phase primal checkpoints')
    if algorithm_only:print('ALGORITHM ONLY: no queue deadline; 16 ms command knots and all physical/geometry hard gates retained; not realtime validation',flush=True)
    old=fixed.BUILD;fixed.BUILD=BUILD
    # Fixed runner writes the common sealed session. Add policy without editing
    # the hardware request or its approval hash.
    original_write=fixed.write
    def session_write(path,value):
        if Path(path).name=='session.json':value.update(damping_policy=policy,terminal_projection_ratio=ratio,
            independent_terminal_provider=independent_probe,terminal_clearance_band_m=clearance_band,
            terminal_release_on_progress=release_on_progress,algorithm_only=algorithm_only,
            dangerous_primal_checkpoint=dangerous_checkpoint)
        if Path(path).name=='session.json' and (include_safe_prefix or safe_prefix_only):
            if first_only:raise ValueError('first-only cannot include the safe prefix')
            task=read(value['task_file'])
            value.update(initial_target_index=0,target_count=17 if safe_prefix_only else 27,
                initial_state={'q':task['start'],'v':[0.]*6,'a':[0.]*6})
        original_write(path,value)
    fixed.write=session_write
    try:return fixed.run(label,weight,20.,100.,first_only)
    finally:fixed.BUILD=old;fixed.write=original_write

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--build',action='store_true')
    parser.add_argument('--label');parser.add_argument('--policy',choices=['terminal','fixed','off'],default='terminal')
    parser.add_argument('--weight',type=float,default=.0003);parser.add_argument('--ratio',type=float,default=.25)
    parser.add_argument('--first-only',action='store_true');args=parser.parse_args()
    if args.build:build()
    if args.label:run(args.label,args.policy,args.weight,args.ratio,args.first_only)
if __name__=='__main__':main()
