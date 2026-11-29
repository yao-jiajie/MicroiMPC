#!/usr/bin/env python3
"""Forecast damping with same-cycle exact geometry-request reuse."""
import argparse
import subprocess
from pathlib import Path
import run_c12b_prediction_damping as prediction
import run_c12b_terminal_damping as base
import run_c12b_terminal_profile as profile

def driver_source(source):
    source=prediction.driver_source(source)
    source=base.replace(source,'#include "prediction_damping.h"',
        '#include "prediction_damping.h"\n#include "cycle_geometry_cache.h"')
    needle='        auto provider=std::make_shared<experiment::BsplineProvider>(request);'
    source=base.replace(source,needle,needle+'''
        const std::string cache_mode=session.value("geometry_cache",std::string("off"));
        require(cache_mode=="off" || cache_mode=="shadow" || cache_mode=="exact","unknown cycle cache mode");
        auto cached_provider=std::make_shared<experiment::CycleGeometryCache>(provider,cache_mode!="off",cache_mode=="shadow");''')
    needle='setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider)'
    assert source.count(needle)==2
    source=source.replace(needle,'setPredictionGeometryProvider(cached_provider,collision::PredictionGeometryValidation::kProvider)')
    needle='                    const auto began=Clock::now();cycle_begin=began;cycle_active=true;cycle_committed=false;'
    source=base.replace(source,needle,needle+'\n                    cached_provider->beginCycle(seq,target_index,target_index>=17);')
    needle='                    require(trace.size()<kMaximumCycles,"bounded task capacity exhausted");'
    source=base.replace(source,needle,needle+'''
                    if(session.value("diagnostic_cycles",0)>0)
                        require(trace.size()<session.at("diagnostic_cycles").get<std::size_t>(),"bounded cycle cache diagnostic complete");''')
    needle='        out["terminal_trace"]=Json::array();'
    source=base.replace(source,needle,'''
        out["cycle_geometry_cache"]={{"mode",cache_mode},{"scope","identical requests within one static-scene cycle only"},
            {"capacity",512},{"full_rows_only",true},{"dangerous_phase_only",true},
            {"same_mode_only",true},{"all_hit_batch_live_scene_guard",true},
            {"cycle_trace",cached_provider->statistics()}};
''' +needle)
    return source

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--build',action='store_true')
    p.add_argument('--output-dir',type=Path,default=base.ROOT/'build-deps/c12b-forecast-cycle-cache-20261125')
    p.add_argument('--label');p.add_argument('--mode',choices=['off','shadow','exact'],default='shadow')
    p.add_argument('--cycles',type=int,default=0);p.add_argument('--algorithm-only',action='store_true')
    p.add_argument('--include-safe-prefix',action='store_true');p.add_argument('--eager-rows',action='store_true')
    a=p.parse_args();base.BUILD=a.output_dir.resolve()
    if a.build:
        base.build(runtime_transform=profile.runtime_source,driver_transform=driver_source,
            reuse_runtime=base.ROOT/'build-deps/c12b-terminal-new-best-20261125')
        cmake=base.BUILD/'source/CMakeLists.txt'
        with cmake.open('a') as f:
            f.write(f'\nadd_executable(cycle_cache_checks "{base.ROOT}/tools/c12b_tail_damping/cycle_cache_checks.cpp")\n')
            f.write(f'target_include_directories(cycle_cache_checks PRIVATE "{base.ROOT}/tools/c12b_tail_damping")\ntarget_link_libraries(cycle_cache_checks PRIVATE microi_mpc::microi_mpc_shared)\n')
        with (base.BUILD/'cache_checks.log').open('w') as log:
            for command in [['cmake','-S',str(cmake.parent),'-B',str(base.BUILD/'native')],
                ['cmake','--build',str(base.BUILD/'native'),'--target','cycle_cache_checks','-j2']]:
                subprocess.run(['bash',str(base.ROOT/'build-deps/run_microimpc.sh')]+command,stdout=log,stderr=subprocess.STDOUT,check=True)
            subprocess.run([str(base.BUILD/'native/cycle_cache_checks')],env=base.environment(base.BUILD/'overlay'),stdout=log,stderr=subprocess.STDOUT,check=True)
        path=base.BUILD/'identity.json';identity=base.read(path);identity['features']['cycle_geometry_cache']=True
        f=base.ROOT/'tools/c12b_tail_damping/cycle_geometry_cache.h';identity['files'][str(f.relative_to(base.ROOT))]=base.sha(f)
        for f in [cmake,base.ROOT/'tools/c12b_tail_damping/cycle_cache_checks.cpp',
            base.BUILD/'native/cycle_cache_checks',base.BUILD/'cache_checks.log']:
            identity['files'][str(f.relative_to(base.ROOT))]=base.sha(f)
        base.write(path,identity)
    if a.label:
        assert base.read(base.BUILD/'identity.json')['features'].get('cycle_geometry_cache')
        old=base.fixed.write
        def write(path,value):
            if Path(path).name=='session.json':value.update(geometry_cache=a.mode,diagnostic_cycles=a.cycles,forecast_eager_rows=a.eager_rows)
            old(path,value)
        base.fixed.write=write
        try:base.run(a.label,'terminal',.0002,.25,False,algorithm_only=a.algorithm_only,
            release_on_progress=False,include_safe_prefix=a.include_safe_prefix)
        finally:base.fixed.write=old

if __name__=='__main__':main()
