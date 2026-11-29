#pragma once
#include <microi_mpc/mpc/mpc_solver.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <limits>

namespace microi_mpc::experiment
{
    // Performance evidence from accepted forecasts only. No target replacement,
    // additional geometry query, or current-command trend enters this policy.
    struct PredictionDampingSample
    {
        double weight=0, next_weight=0, horizon_span=0, tail_span=0, tail_gain=0;
        double endpoint_error=0, endpoint_drift=0, tail_velocity=0, tail_acceleration=0;
        double long_endpoint_span=0, mean_endpoint_shift=0, mean_error_gain=0, endpoint_error_span=0;
        double best_endpoint_error=0, activation_best_error=0;
        int latched_cycles=0;
        int evidence=0, release_evidence=0, ramp=0;
        bool endpoint_history_ready=false, terminal=false, restart=false, latched=false, postponed=false;
        JointPosition endpoint{};
    };
    class PredictionDamping
    {
        std::deque<JointPosition> endpoints_;
        std::deque<double> errors_;
        double maximum_;
        int evidence_=0, release_=0, ramp_=0;
        int latched_cycles_=0;
        double best_error_=std::numeric_limits<double>::infinity(),activation_best_=std::numeric_limits<double>::infinity();
        bool latched_=false;
        static double distance(const JointPosition& a,const JointPosition& b)
        {double out=0;for(int j=0;j<6;++j)out+=std::pow(a[j]-b[j],2);return std::sqrt(out);}
    public:
        explicit PredictionDamping(double maximum):maximum_(maximum) {}
        void reset(){endpoints_.clear();errors_.clear();evidence_=release_=ramp_=latched_cycles_=0;latched_=false;best_error_=activation_best_=std::numeric_limits<double>::infinity();}
        double weight() const noexcept{return maximum_*ramp_/16.;}
        PredictionDampingSample observe(const mpc::MpcOutput& p,const JointPosition& goal,double goal_h)
        {
            if(p.predicted_knots.size()!=32 || p.predicted_velocities.size()!=32 ||
               p.predicted_accelerations.size()!=32 || !std::isfinite(p.min_geometry_h) || p.min_geometry_h < -1e-5)
                throw std::runtime_error("prediction damping requires a complete accepted forecast");
            PredictionDampingSample out;out.weight=weight();out.endpoint=p.predicted_knots.back();
            endpoints_.push_back(out.endpoint);if(endpoints_.size()>64)endpoints_.pop_front();
            out.endpoint_history_ready=endpoints_.size()>=9;
            for(std::size_t k=endpoints_.size()>9?endpoints_.size()-9:0;k<endpoints_.size();++k)for(int j=0;j<6;++j)
                out.endpoint_drift=std::max(out.endpoint_drift,std::abs(endpoints_[k][j]-out.endpoint[j]));
            out.endpoint_error=distance(out.endpoint,goal);
            best_error_=std::min(best_error_,out.endpoint_error);
            errors_.push_back(out.endpoint_error);if(errors_.size()>64)errors_.pop_front();
            if(endpoints_.size()==64)
            {
                for(int j=0;j<6;++j)
                {
                    double lo=endpoints_[0][j],hi=lo,before=0,after=0;
                    for(int k=0;k<64;++k)
                    {
                        lo=std::min(lo,endpoints_[k][j]);hi=std::max(hi,endpoints_[k][j]);
                        if(k<16)before+=endpoints_[k][j]/16.;if(k>=48)after+=endpoints_[k][j]/16.;
                    }
                    out.long_endpoint_span=std::max(out.long_endpoint_span,hi-lo);
                    out.mean_endpoint_shift=std::max(out.mean_endpoint_shift,std::abs(after-before));
                }
                double before=0,after=0,lo=errors_[0],hi=lo;
                for(int k=0;k<64;++k)
                {
                    lo=std::min(lo,errors_[k]);hi=std::max(hi,errors_[k]);
                    if(k<16)before+=errors_[k]/16.;if(k>=48)after+=errors_[k]/16.;
                }
                out.mean_error_gain=before-after;out.endpoint_error_span=hi-lo;
            }
            out.tail_gain=distance(p.predicted_knots[24],goal)-out.endpoint_error;
            for(int j=0;j<6;++j)
            {
                double lo=p.predicted_knots[0][j],hi=lo,tlo=p.predicted_knots[24][j],thi=tlo;
                for(int k=0;k<32;++k)
                {
                    const double q=p.predicted_knots[k][j],v=p.predicted_velocities[k][j],a=p.predicted_accelerations[k][j];
                    if(!std::isfinite(q+v+a))throw std::runtime_error("nonfinite accepted prediction");
                    lo=std::min(lo,q);hi=std::max(hi,q);
                    if(k>=24)
                    {
                        tlo=std::min(tlo,q);thi=std::max(thi,q);
                        out.tail_velocity=std::max(out.tail_velocity,std::abs(v));
                        out.tail_acceleration=std::max(out.tail_acceleration,std::abs(a));
                    }
                }
                out.horizon_span=std::max(out.horizon_span,hi-lo);
                out.tail_span=std::max(out.tail_span,thi-tlo);
            }
            // A collapsed full forecast and a settled endpoint trend are both
            // needed. A future zero velocity alone merely postpones stopping.
            out.postponed=endpoints_.size()==64 && out.long_endpoint_span<=.010 && out.mean_endpoint_shift<=.003 &&
                std::abs(out.mean_error_gain)<=.0005 && out.endpoint_error_span<=.002;
            out.terminal=goal_h < -1e-5 && out.endpoint_error>.0001 && ((out.endpoint_history_ready &&
                out.horizon_span<=.030 && out.tail_span<=.002 &&
                std::abs(out.tail_gain)<=.0001 && out.endpoint_drift<=.001) || out.postponed);
            if(latched_)++latched_cycles_;
            // Cost changes can expand the forecast temporarily. Release only
            // for genuinely NEW predicted goal progress after a settling hold,
            // never for an expanded span alone or for regaining lost progress.
            out.restart=latched_ && latched_cycles_>=48 && endpoints_.size()==64 &&
                out.endpoint_error<activation_best_-.002 && out.mean_error_gain>.002 && out.mean_endpoint_shift>.003;
            release_=out.restart?release_+1:0;
            if(release_>=3){latched_=false;latched_cycles_=0;evidence_=0;}
            else
            {
                evidence_=out.terminal?evidence_+1:0;
                if(evidence_>=4 && !latched_){latched_=true;latched_cycles_=0;activation_best_=best_error_;}
            }
            ramp_=latched_?std::min(16,ramp_+1):std::max(0,ramp_-1);
            out.evidence=evidence_;out.release_evidence=release_;out.latched=latched_;out.ramp=ramp_;
            out.next_weight=weight();out.best_endpoint_error=best_error_;out.activation_best_error=activation_best_;
            out.latched_cycles=latched_cycles_;return out;
        }
    };
}
