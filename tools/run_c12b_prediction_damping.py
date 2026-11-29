#!/usr/bin/env python3
"""Forecast-driven terminal damping, isolated from all hardware entries."""
import argparse
import subprocess
from pathlib import Path
import run_c12b_terminal_damping as base
import run_c12b_terminal_profile as profile
import run_c12b_prediction_capture as capture

def driver_source(source):
    source=capture.driver_source(source)
    source=base.replace(source,'#include "terminal_damping.h"',
        '#include "terminal_damping.h"\n#include "prediction_damping.h"')
    source=base.replace(source,'require((policy=="fixed" || policy=="off") && algorithm_only,"prediction capture requires offline fixed/off control");',
        'require(policy=="terminal","forecast damping requires terminal policy");\n        experiment::PredictionDamping forecast_damping(kw);')
    source=base.replace(source,'terminal_sample.weight=target_index>=17 && policy=="fixed"?kw:0.;',
        'terminal_sample.weight=target_index>=17?forecast_damping.weight():0.;')
    source=base.replace(source,'                    provider->setCandidateLinearization(row_countdown>0);',
        '''                    const bool keep_candidate_rows=row_countdown>0 ||
                        (target_index>=17 && session.value("forecast_eager_rows",false));
                    provider->setCandidateLinearization(keep_candidate_rows);''')
    source=base.replace(source,'accepted,row_countdown>0});','accepted,keep_candidate_rows});')
    source=base.replace(source,'std::vector<PredictionRow> predictions;predictions.reserve(kMaximumCycles);',
        '''std::vector<PredictionRow> predictions;predictions.reserve(kMaximumCycles);
        std::vector<experiment::PredictionDampingSample> forecast_metrics;forecast_metrics.reserve(kMaximumCycles);''')
    source=base.replace(source,'                    predictions.push_back(std::move(record));',
        '''                    auto forecast_sample=forecast_damping.observe(*forecast,
                        joint(task.at("targets").at(target_index).at("position")),goal_h[target_index]);
                    if(target_index<17)require(forecast_sample.next_weight==0,"safe prefix acquired damping");
                    forecast_metrics.push_back(forecast_sample);
                    predictions.push_back(std::move(record));''')
    source=base.replace(source,'terminal.reset();','terminal.reset();forecast_damping.reset();')
    needle='        out["terminal_trace"]=Json::array();'
    source=base.replace(source,needle,'''
        out["forecast_damping"]={{"evidence_source","previous successfully committed accepted MPC forecast"},
            {"horizon_span_rad",.030},{"tail_span_rad",.002},{"tail_goal_gain_rad",.0001},
            {"endpoint_drift_rad",.001},{"endpoint_history",9},{"consecutive_evidence",4},
            {"postponement_history",64},{"long_endpoint_span_rad",.010},{"mean_endpoint_shift_rad",.003},
            {"mean_endpoint_goal_gain_rad",.0005},{"endpoint_error_span_rad",.002},
            {"ramp_cycles",16},{"current_command_trend_used",false},{"additional_cycle_geometry_queries",0},
            {"release_horizon_span_rad",.060},{"release_endpoint_drift_rad",.003},
            {"release_tail_gain_rad",.0005},{"release_evidence",3},{"policy","whole-forecast final-motion detection"}};
        out["forecast_damping"]["release_policy"]="new_endpoint_best_after_hold";
        out["forecast_damping"]["release_hold_cycles"]=48;
        out["forecast_damping"]["release_goal_improvement_rad"]=.002;
        out["forecast_damping"]["release_mean_goal_gain_rad"]=.002;
        out["forecast_damping"]["release_mean_endpoint_shift_rad"]=.003;
        out["forecast_damping_trace"]=Json::array();
        for(std::size_t i=0;i<forecast_metrics.size();++i)
        {
            const auto& d=forecast_metrics[i];
            out["forecast_damping_trace"].push_back({{"seq",trace[i].seq},{"target_index",trace[i].target},
                {"weight",d.weight},{"next_weight",d.next_weight},{"horizon_span",d.horizon_span},
                {"tail_span",d.tail_span},{"tail_gain",d.tail_gain},{"endpoint_error",d.endpoint_error},
                {"endpoint_drift",d.endpoint_drift},{"endpoint",six(d.endpoint)},
                {"tail_velocity",d.tail_velocity},{"tail_acceleration",d.tail_acceleration},
                {"evidence",d.evidence},{"release_evidence",d.release_evidence},{"ramp",d.ramp},
                {"history_ready",d.endpoint_history_ready},{"terminal",d.terminal},
                {"restart",d.restart},{"latched",d.latched},{"postponed",d.postponed},
                {"long_endpoint_span",d.long_endpoint_span},{"mean_endpoint_shift",d.mean_endpoint_shift},
                {"mean_error_gain",d.mean_error_gain},{"endpoint_error_span",d.endpoint_error_span},
                {"best_endpoint_error",d.best_endpoint_error},{"activation_best_error",d.activation_best_error},
                {"latched_cycles",d.latched_cycles}});
        }
        out["prediction_capture"]["detector_enabled"]=true;
''' +needle)
    return source

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--build',action='store_true')
    p.add_argument('--output-dir',type=Path,default=base.ROOT/'build-deps/c12b-forecast-damping-20261125')
    p.add_argument('--label');p.add_argument('--weight',type=float,default=.0002)
    p.add_argument('--eager-rows',action='store_true')
    p.add_argument('--dangerous-checkpoint',type=int,choices=[0,8,16],default=0)
    p.add_argument('--algorithm-only',action='store_true');p.add_argument('--include-safe-prefix',action='store_true')
    a=p.parse_args();base.BUILD=a.output_dir.resolve()
    if a.build:
        base.build(runtime_transform=profile.runtime_source,driver_transform=driver_source,
            reuse_runtime=base.ROOT/'build-deps/c12b-terminal-new-best-20261125')
        cmake=base.BUILD/'source/CMakeLists.txt'
        with cmake.open('a') as f:
            f.write(f'\nadd_executable(prediction_checks "{base.ROOT}/tools/c12b_tail_damping/prediction_checks.cpp")\n')
            f.write(f'target_include_directories(prediction_checks PRIVATE "{base.ROOT}/tools/c12b_tail_damping")\ntarget_link_libraries(prediction_checks PRIVATE microi_mpc::microi_mpc_shared)\n')
        with (base.BUILD/'prediction_checks.log').open('w') as log:
            for command in [['cmake','-S',str(cmake.parent),'-B',str(base.BUILD/'native')],
                ['cmake','--build',str(base.BUILD/'native'),'--target','prediction_checks','-j2']]:
                subprocess.run(['bash',str(base.ROOT/'build-deps/run_microimpc.sh')]+command,stdout=log,stderr=subprocess.STDOUT,check=True)
            subprocess.run([str(base.BUILD/'native/prediction_checks')],env=base.environment(base.BUILD/'overlay'),stdout=log,stderr=subprocess.STDOUT,check=True)
        path=base.BUILD/'identity.json';identity=base.read(path);identity['features']['forecast_damping']=True
        identity['features']['forecast_eager_rows']=True
        for name in ['prediction_damping.h','terminal_profile.h']:
            f=base.ROOT/'tools/c12b_tail_damping'/name;identity['files'][str(f.relative_to(base.ROOT))]=base.sha(f)
        base.write(path,identity)
    if a.label:
        if not base.read(base.BUILD/'identity.json')['features'].get('forecast_damping'):
            raise ValueError('selected binary does not implement forecast-driven damping')
        if a.eager_rows and not base.read(base.BUILD/'identity.json')['features'].get('forecast_eager_rows'):
            raise ValueError('selected binary has no eager-row query schedule')
        previous_write=base.fixed.write
        def write(path,value):
            if Path(path).name=='session.json':value['forecast_eager_rows']=a.eager_rows
            previous_write(path,value)
        base.fixed.write=write
        try:base.run(a.label,'terminal',a.weight,.25,False,release_on_progress=False,
            include_safe_prefix=a.include_safe_prefix,algorithm_only=a.algorithm_only,
            dangerous_checkpoint=a.dangerous_checkpoint)
        finally:base.fixed.write=previous_write

if __name__=='__main__':main()
