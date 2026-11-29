#!/usr/bin/env python3
"""Private QP20 correction scheduling and exact failed-row retention trial."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import run_c12b_qp20_latency as latency
from run_c12b_damping_latency import entry,environment,replace_once


def runtime_source(source):
    source=replace_once(source,'namespace microi_mpc::experiment\n{','''namespace microi_mpc::experiment
{
    namespace {thread_local bool eager_correction=false,retain_failed_rows=false;}
    void setQp20CorrectionPolicy(bool eager,bool retain) noexcept {eager_correction=eager;retain_failed_rows=retain;}''')
    source=replace_once(source,'        bool recovery_active = prediction_nonlinear_recovery_;',
        '        bool recovery_active = prediction_nonlinear_recovery_ || experiment::eager_correction;')
    source=replace_once(source,'                    auto checked = evaluate(corrected.value, prediction_candidate_, false, verify_original, true);',
        '''                    const bool retain=experiment::retain_failed_rows && !correction_pending;
                    auto& checked_geometry=retain?prediction_correction_base_:prediction_candidate_;
                    auto checked = evaluate(corrected.value, checked_geometry, false, verify_original, true);''')
    source=replace_once(source,'''                        auto restored = evaluate(candidate.value, prediction_candidate_, false);
                        if (!restored) return Out::failure(restored.code, restored.message);''',
        '''                        // The complete rows of the unchanged proposal
                        // still occupy prediction_candidate_ when the trial
                        // uses the other buffer. No geometry is approximated.
                        if(!retain)
                        {
                            auto restored = evaluate(candidate.value, prediction_candidate_, false);
                            if (!restored) return Out::failure(restored.code, restored.message);
                        }''')
    source=replace_once(source,'                    candidate = std::move(corrected);',
        '                    if(retain)prediction_candidate_.swap(prediction_correction_base_);\n                    candidate = std::move(corrected);')
    return source


def driver_source(source):
    source=latency.driver_source(source)
    source=replace_once(source,'using namespace microi_mpc;',
        'namespace microi_mpc::experiment {void setQp20CorrectionPolicy(bool,bool) noexcept;}\nusing namespace microi_mpc;')
    needle='                experiment::resetMeritObserver();'
    source=replace_once(source,needle,'''                experiment::setQp20CorrectionPolicy(request.value("latency_eager_correction",false),
                    request.value("latency_retain_failed_rows",false));
''' +needle)
    return source


def build(output,parent):
    identity=latency.base.verify(parent)
    output.mkdir(parents=True,exist_ok=False);generated=output/'source';generated.mkdir();overlay=output/'overlay';overlay.mkdir()
    frozen=ROOT/identity['runtime_overlay'];frozen_source=frozen.parent/'source/prediction_geometry.cpp'
    (generated/'prediction_geometry.cpp').write_text(runtime_source(frozen_source.read_text()))
    (generated/'main.cpp').write_text(driver_source((parent/'source/main.cpp').read_text()))
    for name in ('safe_stop.h','nearest_safe_stop.h'):(generated/name).write_bytes((parent/'source'/name).read_bytes())
    cmake=(parent/'source/CMakeLists.txt').read_text().replace(str(frozen/'libmicroi_mpc.so'),str(overlay/'libmicroi_mpc.so'))
    (generated/'CMakeLists.txt').write_text(cmake)
    (output/'baseline_request.json').write_bytes((parent/'full_once/request.json').read_bytes())
    product=entry.comm.PRODUCT_BUILD/'product-build';original=ROOT/'src/runtime/prediction_geometry.cpp'
    command=next(c for c in json.loads((product/'compile_commands.json').read_text()) if c['file']==str(original) and 'microi_mpc_shared.dir' in c['command'])
    argv=shlex.split(command['command']);argv[argv.index('-c')+1]=str(generated/'prediction_geometry.cpp')
    argv[argv.index('-o')+1]=str(overlay/'prediction_geometry.o')
    argv+=['-I'+str(ROOT/'src/runtime'),'-I'+str(ROOT/'tools/c12b_stop_regularization')]
    link=shlex.split((product/'CMakeFiles/microi_mpc_shared.dir/link.txt').read_text())
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/runtime/prediction_geometry.cpp.o')]=str(overlay/'prediction_geometry.o')
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/mpc/hpipm_solver.cpp.o')]=str(ROOT/'build-deps/c12b-damping-cost/overlay/hpipm_solver.o')
    link[link.index('-o')+1]=str(overlay/'libmicroi_mpc.so')
    with (output/'overlay_build.log').open('w') as log:
        subprocess.run(argv,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(link,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    files=[Path(__file__),ROOT/'tools/run_c12b_qp20_latency.py',*generated.iterdir(),overlay/'libmicroi_mpc.so',native/'c12b_dangerous_goals',output/'baseline_request.json']
    manifest={'parent_identity':{'path':str((parent/'identity.json').relative_to(ROOT)),'sha256':entry.comm.sha(parent/'identity.json')},
        'runtime_overlay':str(overlay.relative_to(ROOT)),'base_product_sha256':identity['base_product_sha256'],
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output,label,prebuild,metric,eager,retain,limit):
    identity=latency.base.verify(output);case=output/label;case.mkdir()
    request=json.loads((output/'baseline_request.json').read_text())
    request.update(output_json=str(case/'result.json'),latency_prebuild_phase=prebuild,latency_riccati_metric=metric,
        latency_eager_correction=eager,latency_retain_failed_rows=retain,latency_benchmark_commits=limit)
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'prebuild/metric/eager/retain',prebuild,metric,eager,retain,'limit',limit,flush=True)
    with (case/'native.log').open('w') as log:
        result=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],cwd=ROOT,
            env=environment(ROOT/identity['runtime_overlay']),stdout=log,stderr=subprocess.STDOUT)
    data=json.loads((case/'result.json').read_text());values=[t['full_online_ms'] for t in data['cycle_attempts']]
    summary={'passed':data['passed'],'cycles':data['cycles'],'accepted_targets':sum(s['accepted'] for s in data['segments']),
        'failure':data.get('failure',''),'returncode':result.returncode,'result_sha256':entry.comm.sha(case/'result.json'),
        'maximum_work_ms':max(values) if values else None,'mean_work_ms':sum(values)/len(values) if values else None}
    (case/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n');print(json.dumps(summary,ensure_ascii=False),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--parent',type=Path,default=ROOT/'build-deps/c12b-merit-qp20');p.add_argument('--run-existing',action='store_true')
    p.add_argument('--build-only',action='store_true');p.add_argument('--label',default='eager_a');p.add_argument('--limit',type=int,default=2050)
    for flag in ('prebuild','metric','eager','retain'):p.add_argument('--'+flag,action='store_true')
    a=p.parse_args();out=a.output_dir.resolve()
    if not a.run_existing:build(out,a.parent.resolve())
    if not a.build_only:run_case(out,a.label,a.prebuild,a.metric,a.eager,a.retain,a.limit)


if __name__=='__main__':main()
