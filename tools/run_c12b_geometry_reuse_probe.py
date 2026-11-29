#!/usr/bin/env python3
"""Measure exact geometry-request repetition around the known expensive cycle."""
import argparse
from pathlib import Path
import run_c12b_prediction_damping as prediction
import run_c12b_terminal_damping as base
import run_c12b_terminal_profile as profile

def driver_source(source):
    source=prediction.driver_source(source)
    source=base.replace(source,'#include "prediction_damping.h"',
        '#include "prediction_damping.h"\n#include "geometry_reuse_probe.h"')
    needle='        auto provider=std::make_shared<experiment::BsplineProvider>(request);'
    source=base.replace(source,needle,needle+'\n        auto observed_provider=std::make_shared<experiment::GeometryReuseProbe>(provider);')
    needle='setPredictionGeometryProvider(provider,collision::PredictionGeometryValidation::kProvider)'
    assert source.count(needle)==2
    source=source.replace(needle,'setPredictionGeometryProvider(observed_provider,collision::PredictionGeometryValidation::kProvider)')
    needle='                    const auto began=Clock::now();cycle_begin=began;cycle_active=true;cycle_committed=false;'
    source=base.replace(source,needle,needle+'\n                    observed_provider->beginCycle(seq,target_index);')
    needle='                    require(trace.size()<kMaximumCycles,"bounded task capacity exhausted");'
    source=base.replace(source,needle,needle+'''
                    require(trace.size()<session.value("diagnostic_cycles",2152),"bounded geometry diagnostic complete");''')
    needle='        out["terminal_trace"]=Json::array();'
    source=base.replace(source,needle,'        out["geometry_request_observations"]=observed_provider->statistics();\n'+needle)
    return source

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--build',action='store_true')
    p.add_argument('--output-dir',type=Path,default=base.ROOT/'build-deps/c12b-forecast-geometry-probe-20261125')
    p.add_argument('--label');p.add_argument('--cycles',type=int,default=2152);p.add_argument('--eager-rows',action='store_true')
    a=p.parse_args();base.BUILD=a.output_dir.resolve()
    if a.build:
        base.build(runtime_transform=profile.runtime_source,driver_transform=driver_source,
            reuse_runtime=base.ROOT/'build-deps/c12b-terminal-new-best-20261125')
        path=base.BUILD/'identity.json';identity=base.read(path);identity['features']['geometry_reuse_probe']=True
        f=base.ROOT/'tools/c12b_tail_damping/geometry_reuse_probe.h';identity['files'][str(f.relative_to(base.ROOT))]=base.sha(f)
        base.write(path,identity)
    if a.label:
        assert base.read(base.BUILD/'identity.json')['features'].get('geometry_reuse_probe')
        old=base.fixed.write
        def write(path,value):
            if Path(path).name=='session.json':value.update(diagnostic_cycles=a.cycles,forecast_eager_rows=a.eager_rows)
            old(path,value)
        base.fixed.write=write
        try:base.run(a.label,'terminal',.0002,.25,False,algorithm_only=True,release_on_progress=False)
        finally:base.fixed.write=old

if __name__=='__main__':main()
