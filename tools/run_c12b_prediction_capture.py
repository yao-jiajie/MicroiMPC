#!/usr/bin/env python3
"""Capture committed, accepted OCP forecasts for prediction-based damping design.

Recording only, with fixed/off damping controls. No current-pose detector, no
additional online geometry queries or QP solves. This is convergence diagnostics,
not queue or hardware validation.
"""
import argparse
from pathlib import Path
import run_c12b_terminal_damping as base
import run_c12b_terminal_profile as profile

def driver_source(source):
    source=profile.driver_source(source)
    source=base.replace(source,'require(policy=="terminal" || policy=="fixed" || policy=="off","unknown damping policy");',
        'require((policy=="fixed" || policy=="off") && algorithm_only,"prediction capture requires offline fixed/off control");')
    source=base.replace(source,'        controller->reset(start);',
        '        controller->capturePredictionForAudit(true);danger->capturePredictionForAudit(true);\n        controller->reset(start);')
    needle='        std::vector<Cycle> trace;trace.reserve(kMaximumCycles);'
    source=base.replace(source,needle,needle+'''
        using PredictionRow=std::array<double,32*4*6>;
        std::vector<PredictionRow> predictions;predictions.reserve(kMaximumCycles);
''')
    begin=source.index('                    experiment::TerminalDampingObservation terminal_sample;')
    end=source.index('                    experiment::exchangeDampingFeedbackCost',begin)
    source=source[:begin]+'''                    experiment::TerminalDampingObservation terminal_sample;
                    terminal_sample.probe_performed=false;terminal_sample.goal_h=goal_h[target_index];
                    terminal_sample.weight=target_index>=17 && policy=="fixed"?kw:0.;
''' +source[end:]
    needle='                    ++seq;++target_cycles;'
    source=base.replace(source,needle,'''
                    const auto* forecast=controller->lastPredictionForAudit();
                    require(forecast && forecast->predicted_knots.size()==32 &&
                        forecast->predicted_velocities.size()==32 && forecast->predicted_accelerations.size()==32 &&
                        forecast->predicted_jerks.size()==32,"missing accepted prediction");
                    require(jointMaxAbsDiff(forecast->predicted_knots[0],end.position)<1e-12 &&
                        jointMaxAbsDiff(forecast->predicted_velocities[0],end.velocity)<1e-12 &&
                        jointMaxAbsDiff(forecast->predicted_accelerations[0],end.acceleration)<1e-12 &&
                        jointMaxAbsDiff(forecast->predicted_jerks[0],step.jerk)<1e-12,"forecast/commit mismatch");
                    PredictionRow record;
                    const std::vector<JointPosition>* quantities[]={&forecast->predicted_knots,
                        &forecast->predicted_velocities,&forecast->predicted_accelerations,&forecast->predicted_jerks};
                    for(int k=0;k<32;++k)for(int quantity=0;quantity<4;++quantity)for(int j=0;j<6;++j)
                    {
                        const double value=(*quantities[quantity])[k][j];
                        require(std::isfinite(value),"nonfinite forecast capture");
                        record[(k*4+quantity)*6+j]=value;
                    }
                    predictions.push_back(std::move(record));
''' +needle)
    needle='        out["terminal_trace"]=Json::array();'
    source=base.replace(source,needle,'''
        static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559,"IEEE float64 required");
        const std::uint16_t byte_order=1;require(*reinterpret_cast<const unsigned char*>(&byte_order)==1,"little endian required");
        require(predictions.size()==trace.size(),"forecast trace count mismatch");
        std::ofstream prediction_file(directory/"prediction_qvaj.bin",std::ios::binary);
        prediction_file.write(reinterpret_cast<const char*>(predictions.data()),predictions.size()*sizeof(PredictionRow));
        prediction_file.close();require(prediction_file.good(),"forecast write failed");
        out["prediction_capture"]={{"data_file","prediction_qvaj.bin"},{"dtype","<f8"},
            {"shape",{predictions.size(),32,4,6}},{"quantity_order",{"q","v","a","jerk"}},
            {"source","accepted MPC prediction after successful command commit"},
            {"knot_indices","1..32"},{"alignment","row i matches trace[i]; anchor command time=(seq*16-1)*1ms"},
            {"detector_enabled",false},{"additional_online_geometry_queries",0},{"additional_qp_solves",0}};
''' +needle)
    return source

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,default=base.ROOT/'build-deps/c12b-prediction-capture-20261125')
    p.add_argument('--build',action='store_true');p.add_argument('--label');p.add_argument('--weight',type=float,default=0.)
    p.add_argument('--safe-prefix-only',action='store_true');p.add_argument('--first-only',action='store_true')
    a=p.parse_args();base.BUILD=a.output_dir.resolve()
    if a.build:
        base.build(runtime_transform=profile.runtime_source,driver_transform=driver_source,
            reuse_runtime=base.ROOT/'build-deps/c12b-terminal-new-best-20261125')
        path=base.BUILD/'identity.json';identity=base.read(path);identity['features']['prediction_capture']=True
        base.write(path,identity)
    if a.label:
        if not base.read(base.BUILD/'identity.json')['features'].get('prediction_capture'):
            raise ValueError('selected binary has no committed prediction capture')
        base.run(a.label,'fixed',a.weight,.25,a.first_only,safe_prefix_only=a.safe_prefix_only,
            release_on_progress=False,algorithm_only=True)

if __name__=='__main__':main()
