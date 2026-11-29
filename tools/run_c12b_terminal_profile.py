#!/usr/bin/env python3
"""Recording-only terminal damping with failed-cycle phase/CPU diagnostics."""
import argparse
from pathlib import Path
import run_c12b_terminal_damping as base

def runtime_source(source):
    source=base.replace(source,'#include "nonlinear_restoration.h"',
        '#include "nonlinear_restoration.h"\n#include "terminal_profile.h"')
    source=base.replace(source,'namespace microi_mpc::experiment\n{',
        '''namespace microi_mpc::experiment
{
    TerminalFlowTiming& terminalFlowTiming() noexcept {static thread_local TerminalFlowTiming value;return value;}''')
    source=base.replace(source,'        auto initial_clearance = queryAt(q0, cbf_rows_, {}, false);',
        '''        auto initial_clearance = [&](){
            experiment::TerminalPhaseTimer timer{experiment::terminalFlowTiming().current_geometry_ms};
            return queryAt(q0,cbf_rows_,{},false);
        }();''')
    source=base.replace(source,'        auto initial = mpc_->initialPrediction(estimator_, reference_, reference_index);',
        '''        auto initial = [&](){
            experiment::TerminalPhaseTimer timer{experiment::terminalFlowTiming().initial_rollout_ms};
            return mpc_->initialPrediction(estimator_,reference_,reference_index);
        }();''')
    needle='''                                  SampleValues* values = nullptr, int unchanged_prefix = 0) -> Result<double>
        {'''
    source=base.replace(source,needle,needle+'''
            experiment::TerminalPhaseTimer timer{experiment::terminalFlowTiming().prediction_geometry_ms};
            ++experiment::terminalFlowTiming().geometry_evaluations;''')
    source=base.replace(source,'            bool require_qp = true;',
        '''            {experiment::TerminalPhaseTimer timer{experiment::terminalFlowTiming().qp_chain_ms};
            ++experiment::terminalFlowTiming().qp_rounds;
            bool require_qp = true;''')
    source=base.replace(source,'            if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline after QP");',
        '            }\n            if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline after QP");')
    return source

def driver_source(source):
    source=base.replace(source,'#include "terminal_damping.h"','#include "terminal_damping.h"\n#include "terminal_profile.h"')
    source=base.replace(source,'        bool cycle_active=false,cycle_committed=false;const char* stage="startup";',
        '''        std::vector<experiment::TerminalCycleTiming> performance;performance.reserve(kMaximumCycles+1);
        bool cycle_active=false,cycle_committed=false;const char* stage="startup";''')
    needle='''                    const auto began=Clock::now();cycle_begin=began;cycle_active=true;cycle_committed=false;'''
    source=base.replace(source,needle,needle+'''
                    experiment::TerminalCycleTimer cycle_profile(performance,*provider,cycle_committed,began,seq,target_index);''')
    source=base.replace(source,'                    const double selecting_ms=1000*elapsed(selecting);',
        '                    cycle_profile.sample.selection_ms=1000*elapsed(selecting);')
    needle='''                    const double ack_ms=final?0:1000*elapsed(ack_begin);'''
    source=base.replace(source,needle,needle+'\n                    cycle_profile.sample.ack_ms=ack_ms;')
    needle='''        out["terminal_trace"]=Json::array();'''
    source=base.replace(source,needle,'''        out["performance_trace"]=Json::array();
        for(const auto& p:performance)out["performance_trace"].push_back(experiment::terminalTimingJson(p));
''' +needle)
    return source

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--build',action='store_true')
    p.add_argument('--output-dir',type=Path,default=base.ROOT/'build-deps/c12b-terminal-release-20261125')
    p.add_argument('--reuse-runtime-from',type=Path)
    p.add_argument('--label');p.add_argument('--policy',choices=['terminal','fixed','off'],default='terminal')
    p.add_argument('--weight',type=float,default=.0003);p.add_argument('--ratio',type=float,default=.25)
    p.add_argument('--shared-probe',action='store_true',help='diagnose the previous alternating-scene cache behavior')
    p.add_argument('--include-safe-prefix',action='store_true')
    p.add_argument('--safe-prefix-only',action='store_true')
    p.add_argument('--clearance-band-mm',type=float,default=5.)
    p.add_argument('--no-release',action='store_true')
    p.add_argument('--algorithm-only',action='store_true',help='offline convergence diagnostics, no queue admission; never realtime validation')
    p.add_argument('--dangerous-checkpoint',type=int,choices=[0,8],default=0)
    p.add_argument('--first-only',action='store_true');a=p.parse_args();base.BUILD=a.output_dir.resolve()
    if a.build:base.build(runtime_transform=runtime_source,driver_transform=driver_source,
        reuse_runtime=a.reuse_runtime_from.resolve() if a.reuse_runtime_from else None)
    if a.label:base.run(a.label,a.policy,a.weight,a.ratio,first_only=a.first_only,independent_probe=not a.shared_probe,
        include_safe_prefix=a.include_safe_prefix,safe_prefix_only=a.safe_prefix_only,clearance_band=a.clearance_band_mm/1000,
        release_on_progress=not a.no_release,algorithm_only=a.algorithm_only,dangerous_checkpoint=a.dangerous_checkpoint)

if __name__=='__main__':main()
