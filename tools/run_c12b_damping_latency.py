#!/usr/bin/env python3
"""Same-cost offline latency trials for the isolated damping experiment.

No geometry probes or physical gates are removed. Optional first-segment
batching evaluates all 16 physical samples through the existing worker pool.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from run_c12b_damping_cost import entry, environment, replace_once, driver_source as damping_driver


def driver_source(source):
    source = damping_driver(source)
    source = replace_once(source, '#include "damping_feedback_cost.h"',
        '#include "damping_feedback_cost.h"\n#include <microi_mpc/mpc/hpipm_solver.h>')
    needle = '        const double tolerance=config.cbf.prediction.tolerance_m;'
    source = replace_once(source, needle, needle + '''
        const bool batch_execution=request.value("batch_execution_geometry",false);
        const bool shadow_execution=request.value("shadow_execution_geometry",false);
        require(!batch_execution || !inline_original_geometry,"batch execution requires deferred original audit");
        report["latency_options"]={{"batch_execution_geometry",batch_execution},
            {"shadow_execution_geometry",shadow_execution},{"hpipm_riccati_metric",config.mpc.hpipm_riccati_metric}};
        std::array<std::vector<cbf::CbfRow>,16> execution_rows;
        std::vector<collision::PredictionGeometryRequest> execution_requests;execution_requests.reserve(16);
        std::array<Geometry,16> execution_geometry;
''')
    needle = '                const auto begin=std::chrono::steady_clock::now();\n                const auto step=controller.prepareStep();'
    source = replace_once(source, needle, '''                const auto hp_before=mpc::hpipmDiagnostics();
                const auto pool_before=provider->timing();
''' + needle)
    needle = '                const auto& out=step.value;const auto analytic='
    source = replace_once(source, needle, '''                const auto hp_after=mpc::hpipmDiagnostics();
                const auto pool_after=provider->timing();
                double execution_geometry_ms=0,shadow_maximum_error=0;
''' + needle)
    needle = '                for(int ms=1;ms<=16;++ms)'
    source = replace_once(source, needle, '''                if(batch_execution)
                {
                    execution_requests.clear();
                    for(int ms=1;ms<=16;++ms)
                    {
                        const double t=ms*.001;auto q=q0;
                        for(int j=0;j<6;++j)q[j]+=v0[j]*t+a0[j]*t*t/2+out.jerk[j]*t*t*t/6;
                        execution_rows[ms-1].clear();
                        execution_requests.push_back({q,{},&execution_rows[ms-1],true,nullptr,0.});
                    }
                    const auto started=Clock::now();
                    const auto minima=checked(provider->queryBatch(auditor,execution_requests));
                    execution_geometry_ms=std::chrono::duration<double,std::milli>(Clock::now()-started).count();
                    require(minima.size()==16,"incomplete first-segment batch");
                    online_model_query_count+=16;
                    for(int i=0;i<16;++i)
                    {execution_geometry[i]=Geometry{};execution_geometry[i].model=minima[i];}
                }
''' + needle)
    needle = '                    const auto g=geometry(*provider,auditor,f.position);'
    source = replace_once(source, needle, '''                    const auto query_started=Clock::now();
                    const auto g=batch_execution?execution_geometry[ms-1]:geometry(*provider,auditor,f.position);
                    if(!batch_execution)execution_geometry_ms+=std::chrono::duration<double,std::milli>(Clock::now()-query_started).count();
                    if(batch_execution && shadow_execution)
                    {
                        const auto serial=geometry(*provider,auditor,f.position);
                        require(safe(serial,tolerance),"serial shadow geometry rejected");
                        shadow_maximum_error=std::max(shadow_maximum_error,std::abs(serial.model-g.model));
                        require(shadow_maximum_error<=1e-7,"batched clearance differs from serial shadow");
                    }''')
    needle = '                report["trace"].back()["selection_plus_prepare_ms"]=cycle_selection_ms+elapsed;'
    source = replace_once(source, needle, needle + '''
                report["trace"].back()["latency"]={
                    {"qp_assembly_ms",hp_after.assembly_ms-hp_before.assembly_ms},
                    {"qp_ipm_ms",hp_after.ipm_ms-hp_before.ipm_ms},
                    {"qp_polish_ms",hp_after.primal_polish_ms-hp_before.primal_polish_ms},
                    {"qp_scan_ms",hp_after.constraint_scan_ms-hp_before.constraint_scan_ms},
                    {"qp_optimality_ms",hp_after.optimality_ms-hp_before.optimality_ms},
                    {"qp_iterations",hp_after.ipm_iterations-hp_before.ipm_iterations},
                    {"dense_hint_solves",hp_after.dense_hint_solves-hp_before.dense_hint_solves},
                    {"riccati_hint_solves",hp_after.riccati_hint_solves-hp_before.riccati_hint_solves},
                    {"dense_metric_directions",hp_after.dense_metric_directions-hp_before.dense_metric_directions},
                    {"riccati_metric_directions",hp_after.riccati_metric_directions-hp_before.riccati_metric_directions},
                    {"pool_prepare_ms",1000*(pool_after.batch_wall-pool_before.batch_wall)},
                    {"critical_fk_ms",1000*(pool_after.critical_fk-pool_before.critical_fk)},
                    {"critical_environment_ms",1000*(pool_after.critical_environment-pool_before.critical_environment)},
                    {"critical_self_ms",1000*(pool_after.critical_self-pool_before.critical_self)},
                    {"execution_geometry_ms",execution_geometry_ms},{"shadow_maximum_clearance_error_m",shadow_maximum_error}};
''')
    return source


def verify_base(base):
    identity=json.loads((base/'identity.json').read_text())
    assert identity['base_product_sha256']==entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']
    for item in identity['files']: assert entry.comm.sha(ROOT/item['path'])==item['sha256']
    return identity


def build(output,base):
    identity=verify_base(base);generated=output/'source';generated.mkdir(exist_ok=True)
    (generated/'main.cpp').write_text(driver_source((ROOT/'tools/c12b_dangerous_goals/main.cpp').read_text()))
    for name in ('safe_stop.h','nearest_safe_stop.h'):
        (generated/name).write_bytes((ROOT/'tools/c12b_dangerous_goals'/name).read_bytes())
    cmake=(ROOT/'tools/c12b_dangerous_goals/CMakeLists.txt').read_text().split('enable_testing()',1)[0]
    cmake=cmake.replace('${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline',str(ROOT/'tools/environment_bspline'))
    overlay=base/'overlay'
    cmake=cmake.replace('find_package(nlohmann_json',f'set_target_properties(microi_mpc::microi_mpc_shared PROPERTIES IMPORTED_LOCATION_RELEASE "{overlay}/libmicroi_mpc.so" IMPORTED_LOCATION "{overlay}/libmicroi_mpc.so")\nfind_package(nlohmann_json')
    cmake+=f'\ntarget_include_directories(c12b_dangerous_goals PRIVATE "{ROOT}/tools/c12b_stop_regularization")\n'
    (generated/'CMakeLists.txt').write_text(cmake)
    native=output/'native';wrapper=['bash',str(ROOT/'build-deps/run_microimpc.sh')]
    with (output/'build.log').open('w') as log:
        subprocess.run(wrapper+['cmake','-S',str(generated),'-B',str(native),'-DCMAKE_BUILD_TYPE=Release',
            f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
            f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
            f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(wrapper+['cmake','--build',str(native),'-j2'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    files=[Path(__file__),*sorted(generated.iterdir()),native/'c12b_dangerous_goals']
    manifest={'base_identity_sha256':entry.comm.sha(base/'identity.json'),'base_directory':str(base.relative_to(ROOT)),
        'base_product_sha256':identity['base_product_sha256'],
        'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files if p.is_file()]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def run_case(output,base,label,target,*,batch=False,shadow=False,maximum=1000,dwell=20,options=None,overlay=None):
    case=output/label;case.mkdir()
    request=entry.prepare(case,entry.load_task(),tail_only=True,unsafe_policy='direct',original_geometry_policy='deferred')
    request.update(targets=[target],absolute_velocity_weight=0,absolute_acceleration_weight=0,
        damping_feedback_cost={'weight':.0001,'acceleration_gain':20.,'velocity_gain':100.},
        maximum_cycles_per_target=maximum,batch_execution_geometry=batch,shadow_execution_geometry=shadow,
        safe_stop_dwell_cycles=dwell,minimum_response_cycles=30 if dwell==20 else dwell)
    request.update(options or {})
    (case/'request.json').write_text(json.dumps(request,ensure_ascii=False,indent=2)+'\n')
    print('start',label,'batch',batch,'dwell',dwell,flush=True)
    selected_overlay=overlay or base/'overlay'
    with (case/'native.log').open('w') as log:
        completed=subprocess.run([str(output/'native/c12b_dangerous_goals'),str(case/'request.json'),str(case)],
            cwd=ROOT,env=environment(selected_overlay),stdout=log,stderr=subprocess.STDOUT)
    r=json.loads((case/'result.json').read_text())
    trial={'case':str(case.relative_to(ROOT)),'passed':r['passed'],'cycles':r.get('cycles',0),
        'failure':r.get('failure',''),'returncode':completed.returncode,'batch':batch,'shadow':shadow,'dwell':dwell,
        'overlay_sha256':entry.comm.sha(selected_overlay/'libmicroi_mpc.so'),
        'result_sha256':entry.comm.sha(case/'result.json')}
    print(json.dumps(trial,ensure_ascii=False),flush=True)
    return trial


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost');p.add_argument('--build-only',action='store_true')
    args=p.parse_args();output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=False)
    base=args.base.resolve();build(output,base)
    if args.build_only:return
    trials=[];targets=[t for t in entry.load_task()['targets'] if t['name'] in ('danger_25','danger_27')]
    for batch in (False,True):
        for target in targets:
            trials.append(run_case(output,base,('batch' if batch else 'serial')+'_'+target['name'],target,batch=batch))
            (output/'progress.json').write_text(json.dumps(trials,ensure_ascii=False,indent=2)+'\n')
    (output/'summary.json').write_text(json.dumps({'trials':trials},ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
