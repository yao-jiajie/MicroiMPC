#!/usr/bin/env python3
"""Offline damping-feedback cost trials; no goal/reference/hard-gate changes.

Builds an ABI-compatible private HPIPM overlay from verified frozen objects.
The physical residual is evaluated at segment START, not the future endpoint.
Cross terms are included in assembly, condensed curvature and all cost gates.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'example/python'))
import c12b_dangerous_goals as entry
from run_c12b_stop_regularization import replace_once, environment, driver_source as absolute_driver


def solver_source(source):
    source = replace_once(source, '#include "feedback_lqr.h"',
                          '#include "feedback_lqr.h"\n#include "damping_feedback_cost.h"')
    scope = '''namespace microi_mpc::experiment
{
    namespace { thread_local DampingFeedbackCost selected_damping; }
    DampingFeedbackCost currentDampingFeedbackCost() noexcept { return selected_damping; }
    DampingFeedbackCost exchangeDampingFeedbackCost(DampingFeedbackCost cost)
    {
        if(!std::isfinite(cost.weight) || cost.weight<0 ||
           !std::isfinite(cost.acceleration_gain) || cost.acceleration_gain<=0 ||
           !std::isfinite(cost.velocity_gain) || cost.velocity_gain<=0)
            throw std::invalid_argument("damping weight must be nonnegative and gains positive, all finite");
        const auto previous=selected_damping;selected_damping=cost;return previous;
    }
}
'''
    source = replace_once(source, 'namespace microi_mpc::mpc\n{', scope + '\nnamespace microi_mpc::mpc\n{')
    source = replace_once(source, '        MpcConfig config;', '''        MpcConfig config;
        const experiment::DampingFeedbackCost damping_cost=experiment::currentDampingFeedbackCost();''')
    # The original structured helper represents state/input-separable curvature.
    # Preserve its exact dense fallback when the new cross cost is active.
    source = source.replace('if (config.hpipm_riccati_metric)',
                            'if (config.hpipm_riccati_metric && !damping_cost.enabled())')
    source = source.replace('if(config.hpipm_riccati_metric)',
                            'if(config.hpipm_riccati_metric && !damping_cost.enabled())')
    needle = '                axis.factor.compute(axis.hessian);'
    source = replace_once(source, needle, '''                if(track && damping_cost.enabled())
                {
                    Eigen::MatrixXd response=scale[j]*Eigen::MatrixXd::Identity(N,N);
                    for(int k=1;k<N;++k)
                        response.row(k)+=damping_cost.acceleration_gain*axis.acceleration.row(k-1)+
                                         damping_cost.velocity_gain*axis.velocity.row(k-1);
                    axis.hessian.noalias()+=2*damping_cost.weight*response.transpose()*response;
                }
''' + needle)
    # Cost difference gates previously only needed the diagonal state Hessian.
    needle = '                if (k < N)\n                {\n                    for (int j = 0; j < n; ++j)'
    source = replace_once(source, needle, '''                if(k>0 && damping_cost.enabled())
                    for(int j=0;j<n;++j)
                    {
                        const double cv=seed_states[k][n+j]-free_states[k][n+j];
                        const double ca=seed_states[k][2*n+j]-free_states[k][2*n+j];
                        const double pv=state[n+j]-free_states[k][n+j];
                        const double pa=state[2*n+j]-free_states[k][2*n+j];
                        cost_change+=stage.Q(n+j,2*n+j)*(cv*ca-pv*pa);
                    }
''' + needle)
    needle = '''                scratch.noalias() = A * state + B * inputs[k];
                state = scratch;
                JointPosition q_ref{};'''
    source = replace_once(source, needle, '''                if(track && damping_cost.enabled())
                    for(int j=0;j<n;++j)
                        out.objective_value+=damping_cost.weight*std::pow(scale[j]*inputs[k][j]+
                            damping_cost.acceleration_gain*state[2*n+j]+damping_cost.velocity_gain*state[n+j],2);
''' + needle)
    # Clear off-diagonal state blocks on every assembly, including restoration.
    source = replace_once(source, '            stage.S.setZero();',
                          '            stage.S.setZero();\n            if(p.damping_cost.enabled())stage.Q.setZero();')
    # Install AFTER the original equivalent acceleration-cost redistribution.
    needle = '        for (size_t sample = p.N; sample < geometry.size(); ++sample)'
    point = source.index(needle, source.index('        if (!feasibility_only && !projection_only && p.config.hpipm_acceleration_cost_shift'))
    source = source[:point] + '''        if(track && !feasibility_only && p.damping_cost.enabled())
        {
            const auto& d=p.damping_cost;
            for(int k=0;k<p.N;++k)
                for(int j=0;j<p.n;++j)
                {
                    auto& stage=p.stages[k];
                    const double c=d.acceleration_gain*p.free_states[k][2*p.n+j]+
                                   d.velocity_gain*p.free_states[k][p.n+j];
                    stage.R(j,j)+=2*d.weight*p.scale[j]*p.scale[j];
                    stage.r[j]+=2*d.weight*p.scale[j]*c;
                    if(k>0)
                    {
                        const int v=p.n+j,a=2*p.n+j;
                        stage.Q(v,v)+=2*d.weight*d.velocity_gain*d.velocity_gain;
                        stage.Q(a,a)+=2*d.weight*d.acceleration_gain*d.acceleration_gain;
                        stage.Q(v,a)=stage.Q(a,v)=2*d.weight*d.velocity_gain*d.acceleration_gain;
                        stage.q[v]+=2*d.weight*d.velocity_gain*c;
                        stage.q[a]+=2*d.weight*d.acceleration_gain*c;
                        stage.S(j,v)+=2*d.weight*p.scale[j]*d.velocity_gain;
                        stage.S(j,a)+=2*d.weight*p.scale[j]*d.acceleration_gain;
                    }
                }
        }
''' + source[point:]
    # Full v/a Schur complement, rather than the former acceleration-only one.
    needle = '''            // Q/R are diagonal and S contains only same-axis acceleration'''
    begin = source.index(needle)
    end = source.index('\n        if (p.config.hpipm_riccati_algorithm == 1', begin)
    old = source[begin:end]
    source = replace_once(source, old, '''            // Per-axis state/input cross terms are part of the active cost.
            if(p.damping_cost.enabled())
            {
                if(stage.Q.rows() && stage.R.rows())
                    for(int j=0;j<p.n;++j)
                    {
                        const int v=p.n+j,a=2*p.n+j;
                        const double qv=stage.Q(v,v),qa=stage.Q(a,a),cross=stage.Q(v,a);
                        const double det=qv*qa-cross*cross,sv=stage.S(j,v),sa=stage.S(j,a);
                        const double correction=(qa*sv*sv-2*cross*sv*sa+qv*sa*sa)/det;
                        positive_cost &= det>0 && std::isfinite(correction) && stage.R(j,j)-correction>0;
                    }
            }
            else
            {
''' + old.rsplit('\n        }', 1)[0] + '''
            }
        }''')
    return source


def driver_source(source):
    source = absolute_driver(source)
    source = replace_once(source, '#include "absolute_derivative_cost.h"', '#include "damping_feedback_cost.h"')
    begin = source.index('        const experiment::AbsoluteDerivativeCost additional{')
    end = source.index('        MicroiMPC controller;', begin)
    source = source[:begin] + '''        const auto& damping=request.at("damping_feedback_cost");
        const experiment::DampingFeedbackCost d{damping.at("weight"),damping.at("acceleration_gain"),damping.at("velocity_gain")};
        require(targets.size()==1 && unsafe_policy=="direct","damping test requires one direct target");
        experiment::DampingFeedbackCostScope cost_scope(d);
        struct {const double velocity=0,acceleration=0;} additional;
        report["absolute_regularization"]={{"velocity",0},{"acceleration",0},{"position",0},{"jerk",0},{"reference_compensation",false}};
        report["damping_feedback_cost"]=damping;
        report["damping_feedback_cost"]["state_sample"]="segment_start";
        report["damping_feedback_cost"]["extra_time_scaling"]=false;
''' + source[end:]
    source = replace_once(source, '''        if(additional.enabled())require(!endpoint_safe[0] && targets[0].value("acceptance_mode",std::string("reach"))=="safe_stop",
            "nonzero regularization is restricted to a geometrically unsafe endpoint");''', '''        require(!endpoint_safe[0] && targets[0].value("acceptance_mode",std::string("reach"))=="safe_stop",
            "damping experiment requires a geometrically unsafe endpoint");''')
    source = replace_once(source, '                for(int k=0;k<config.mpc.horizon;++k)\n', '''                double damping_cost=0,jj=0,aa=0,vv=0,ja=0,jv=0,av=0;
                JointPosition prior_v=v0,prior_a=a0;
                for(int k=0;k<config.mpc.horizon;++k)
''')
    needle = '''                        absolute_v_cost+=additional.velocity*pv*pv;absolute_a_cost+=additional.acceleration*pa*pa;'''
    source = replace_once(source, needle, needle + '''
                        const double u=plan->predicted_jerks[k][j],v=prior_v[j],a=prior_a[j];
                        damping_cost+=d.weight*std::pow(u+d.acceleration_gain*a+d.velocity_gain*v,2);
                        jj+=u*u;aa+=a*a;vv+=v*v;ja+=u*a;jv+=u*v;av+=a*v;
                        prior_v[j]=pv;prior_a[j]=pa;''')
    source = replace_once(source, 'const double audit_cost=position_cost+velocity_cost+acceleration_cost+jerk_cost+absolute_v_cost+absolute_a_cost;',
                          'const double audit_cost=position_cost+velocity_cost+acceleration_cost+jerk_cost+damping_cost;')
    needle = '                report["trace"].back()["cost_audit"]='
    source = replace_once(source, needle, '''                report["trace"].back()["damping_moments"]={{"jj",jj},{"aa",aa},{"vv",vv},{"ja",ja},{"jv",jv},{"av",av}};
''' + needle)
    source = replace_once(source, '{"absolute_acceleration",absolute_a_cost},{"native_objective",plan->objective_value}',
                          '{"absolute_acceleration",absolute_a_cost},{"damping_feedback",damping_cost},{"native_objective",plan->objective_value}')
    return source


def build(output):
    identity = entry.comm.verify(entry.comm.PRODUCT_BUILD)
    base = entry.comm.PRODUCT_BUILD / 'product-build'
    source = ROOT / 'src/mpc/hpipm_solver.cpp'
    assert entry.comm.sha(source) == identity['product_sources']['src/mpc/hpipm_solver.cpp']
    generated = output / 'source'; generated.mkdir(exist_ok=True)
    overlay = output / 'overlay'; overlay.mkdir(exist_ok=True)
    (generated / 'hpipm_solver.cpp').write_text(solver_source(source.read_text()))
    (generated / 'main.cpp').write_text(driver_source((ROOT / 'tools/c12b_dangerous_goals/main.cpp').read_text()))
    for name in ('safe_stop.h', 'nearest_safe_stop.h'):
        (generated / name).write_bytes((ROOT / 'tools/c12b_dangerous_goals' / name).read_bytes())
    options = ROOT / 'tools/c12b_stop_regularization'
    commands = json.loads((base / 'compile_commands.json').read_text())
    command = next(c for c in commands if c['file'] == str(source) and 'microi_mpc_shared.dir' in c['command'])
    argv = shlex.split(command['command'])
    argv[argv.index('-c') + 1] = str(generated / 'hpipm_solver.cpp')
    argv[argv.index('-o') + 1] = str(overlay / 'hpipm_solver.o')
    argv += ['-I' + str(source.parent), '-I' + str(options)]
    link = shlex.split((base / 'CMakeFiles/microi_mpc_shared.dir/link.txt').read_text())
    old = 'CMakeFiles/microi_mpc_shared.dir/src/mpc/hpipm_solver.cpp.o'
    assert link.count(old) == 1
    link[link.index(old)] = str(overlay / 'hpipm_solver.o')
    link[link.index('-o') + 1] = str(overlay / 'libmicroi_mpc.so')
    with (output / 'overlay_build.log').open('w') as log:
        subprocess.run(argv, cwd=base, stdout=log, stderr=subprocess.STDOUT, check=True)
        subprocess.run(link, cwd=base, stdout=log, stderr=subprocess.STDOUT, check=True)
    cmake = (ROOT / 'tools/c12b_dangerous_goals/CMakeLists.txt').read_text().split('enable_testing()', 1)[0]
    cmake = cmake.replace('${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline', str(ROOT / 'tools/environment_bspline'))
    cmake = cmake.replace('find_package(nlohmann_json', f'set_target_properties(microi_mpc::microi_mpc_shared PROPERTIES IMPORTED_LOCATION_RELEASE "{overlay}/libmicroi_mpc.so" IMPORTED_LOCATION "{overlay}/libmicroi_mpc.so")\nfind_package(nlohmann_json')
    cmake += f'\ntarget_include_directories(c12b_dangerous_goals PRIVATE "{options}")\nadd_executable(cost_checks "{options}/damping_cost_checks.cpp")\ntarget_link_libraries(cost_checks PRIVATE microi_mpc::microi_mpc_shared)\n'
    (generated / 'CMakeLists.txt').write_text(cmake)
    native = output / 'native'; wrapper = ['bash', str(ROOT / 'build-deps/run_microimpc.sh')]
    with (output / 'driver_build.log').open('w') as log:
        subprocess.run(wrapper + ['cmake', '-S', str(generated), '-B', str(native), '-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
        subprocess.run(wrapper + ['cmake', '--build', str(native), '-j2'], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)
    with (output / 'cost_checks.log').open('w') as log:
        subprocess.run([str(native / 'cost_checks')], env=environment(overlay), stdout=log, stderr=subprocess.STDOUT, check=True)
    loaded = subprocess.check_output(['ldd', str(native / 'c12b_dangerous_goals')], env=environment(overlay), text=True)
    assert str(overlay / 'libmicroi_mpc.so') in loaded
    (output / 'loaded_libraries.txt').write_text(loaded)
    assert entry.comm.verify(entry.comm.PRODUCT_BUILD) == identity
    files = [source, Path(__file__), ROOT/'tools/run_c12b_stop_regularization.py',
             options/'damping_feedback_cost.h', options/'damping_cost_checks.cpp', *sorted(generated.iterdir()),
             overlay/'libmicroi_mpc.so', native/'c12b_dangerous_goals', native/'cost_checks']
    manifest = {'base_product_sha256': identity['product_sha256'], 'public_headers_changed': False,
        'frozen_prefix_modified': False, 'structured_diagonal_curvature_shortcut': 'dense exact fallback when damping is active',
        'files': [{'path': str(p.relative_to(ROOT)), 'sha256': entry.comm.sha(p)} for p in files if p.is_file()]}
    (output / 'identity.json').write_text(json.dumps(manifest, indent=2) + '\n')


def run_case(experiment, name, target, weight, maximum=1000, acceleration_gain=20., velocity_gain=100.):
    case = experiment / name; case.mkdir()
    request = entry.prepare(case, entry.load_task(), tail_only=True, unsafe_policy='direct', original_geometry_policy='deferred')
    request.update(targets=[target], absolute_velocity_weight=0, absolute_acceleration_weight=0,
                   damping_feedback_cost={'weight': weight, 'acceleration_gain': acceleration_gain, 'velocity_gain': velocity_gain},
                   maximum_cycles_per_target=maximum)
    (case / 'request.json').write_text(json.dumps(request, ensure_ascii=False, indent=2) + '\n')
    print('start', name, request['damping_feedback_cost'], 'max_cycles', maximum, flush=True)
    with (case / 'native.log').open('w') as log:
        p = subprocess.run([str(experiment/'native/c12b_dangerous_goals'), str(case/'request.json'), str(case)],
                           cwd=ROOT, env=environment(experiment/'overlay'), stdout=log, stderr=subprocess.STDOUT)
    data = json.loads((case/'result.json').read_text())
    record = {'case': str(case.relative_to(ROOT)), 'passed': data['passed'], 'cycles': data.get('cycles', 0),
              'failure': data.get('failure', ''), 'cost': data['damping_feedback_cost'],
              'returncode': p.returncode, 'result_sha256': entry.comm.sha(case/'result.json')}
    print(json.dumps(record, ensure_ascii=False), flush=True)
    return record


def run_trials(output):
    targets = [t for t in entry.load_task()['targets'] if t['name'] in ('danger_25', 'danger_27')]
    trials = []
    for label, weight in [('baseline', 0.), ('damping0001', .0001), ('damping001', .001), ('damping01', .01)]:
        group = [run_case(output, label+'_'+t['name'], t, weight) for t in targets]
        trials += group
        (output/'progress.json').write_text(json.dumps(trials, ensure_ascii=False, indent=2)+'\n')
        if weight and all(t['passed'] for t in group): break
    (output/'summary.json').write_text(json.dumps({'scope': 'two isolated original dangerous targets; damping-feedback quadratic only; no hardware',
        'trials': trials}, ensure_ascii=False, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--build-only', action='store_true')
    args = parser.parse_args(); output = args.output_dir.resolve(); output.mkdir(parents=True, exist_ok=False)
    build(output)
    if not args.build_only: run_trials(output)


if __name__ == '__main__': main()
