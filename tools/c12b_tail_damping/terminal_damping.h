#pragma once

#include <microi_mpc/cbf/cbf_row.h>
#include <microi_mpc/robot_model/joint_limit.h>
#include <Eigen/Dense>
#include <algorithm>
#include <deque>
#include <limits>

namespace microi_mpc::experiment
{
    // Experimental performance scheduler only. This projection is a local
    // diagnostic, never a goal, executable command, or safety certificate.
    struct TerminalDampingObservation
    {
        double weight=0, h=0, goal_h=0, error=0, progress=0, projected_ratio=1;
        double projection_residual=0, velocity=0, acceleration=0;
        double window_drift=0, activation_displacement=0;
        double best_error=std::numeric_limits<double>::infinity(), best_error_at_activation=std::numeric_limits<double>::infinity();
        int evidence_cycles=0, release_evidence_cycles=0, cooldown_cycles=0, release_count=0, latched_cycles=0;
        bool evidence=false, latched=false, probe_performed=true, release_qualifies=false, released=false;
    };
    class TerminalDamping
    {
        using Vector=Eigen::Matrix<double,6,1>;
        std::deque<double> errors_;
        std::deque<JointPosition> positions_;
        int evidence_=0, ramp_=0, release_evidence_=0, cooldown_=0, release_count_=0, latched_cycles_=0;
        JointPosition latch_anchor_{};
        double best_error_=std::numeric_limits<double>::infinity(), best_at_activation_=std::numeric_limits<double>::infinity();
        bool latched_=false;
        double maximum_, ratio_threshold_, clearance_band_;
        bool release_on_progress_;
    public:
        explicit TerminalDamping(double maximum=.0003,double ratio=.25,double clearance_band=.005,bool release_on_progress=true)
            :maximum_(maximum),ratio_threshold_(ratio),clearance_band_(clearance_band),release_on_progress_(release_on_progress) {}
        void reset()
        {errors_.clear();positions_.clear();evidence_=ramp_=release_evidence_=cooldown_=release_count_=latched_cycles_=0;latched_=false;latch_anchor_={};best_error_=best_at_activation_=std::numeric_limits<double>::infinity();}
        TerminalDampingObservation update(const JointPosition& q,const JointPosition& v,
            const JointPosition& a,const JointPosition& goal,double h,double goal_h,
            const std::vector<cbf::CbfRow>& rows,const robot_model::JointLimit& limits)
        {
            TerminalDampingObservation out;out.h=h;out.goal_h=goal_h;
            Vector e,lo,hi;
            for(int j=0;j<6;++j)
            {
                e[j]=goal[j]-q[j];lo[j]=std::max(-.02,limits.position_min[j]-q[j]);
                hi[j]=std::min(.02,limits.position_max[j]-q[j]);
                out.velocity=std::max(out.velocity,std::abs(v[j]));
                out.acceleration=std::max(out.acceleration,std::abs(a[j]));
            }
            out.error=e.norm();errors_.push_back(out.error);if(errors_.size()>33)errors_.pop_front();
            best_error_=std::min(best_error_,out.error);
            out.progress=errors_.front()-out.error;
            positions_.push_back(q);if(positions_.size()>33)positions_.pop_front();
            for(const auto& position:positions_)for(int j=0;j<6;++j)
                out.window_drift=std::max(out.window_drift,std::abs(position[j]-q[j]));
            const Vector desired=e*(.02/std::max(.02,e.cwiseAbs().maxCoeff()));
            // Dykstra projection: a fixed, bounded diagnostic of a 20 mrad
            // joint step against current affine clearances and joint boxes.
            // Admission requires a small measured residual, not just a sweep count.
            Vector x=desired,box_correction=Vector::Zero();
            std::vector<Vector> corrections(rows.size(),Vector::Zero());
            for(int sweep=0;sweep<80;++sweep)
            {
                const Vector before=x;
                Vector y=x+box_correction;x=y.cwiseMax(lo).cwiseMin(hi);box_correction=y-x;
                for(std::size_t i=0;i<rows.size();++i)
                {
                    const auto& row=rows[i];Vector g;
                    for(int j=0;j<6;++j)g[j]=row.grad[j];
                    const double norm=g.squaredNorm();if(norm<1e-20)continue;
                    y=x+corrections[i];const double gap=-std::max(0.,row.h)-g.dot(y);
                    x=y+std::max(0.,gap)/norm*g;corrections[i]=y-x;
                }
                if((before-x).cwiseAbs().maxCoeff()<1e-10)break;
            }
            out.projection_residual=std::max((lo-x).maxCoeff(),(x-hi).maxCoeff());
            for(const auto& row:rows)
            {
                double gd=0,gn=0;for(int j=0;j<6;++j){gd+=row.grad[j]*x[j];gn+=row.grad[j]*row.grad[j];}
                if(gn>1e-20)out.projection_residual=std::max(out.projection_residual,
                    (-std::max(0.,row.h)-gd)/std::sqrt(gn));
            }
            // Primal/dual gap of the Euclidean projection. A feasible iterate
            // alone could underestimate available progress. The gap bounds
            // its distance from the true local projection; use the upper norm.
            Vector dual_sum=box_correction;
            double support=0;
            for(int j=0;j<6;++j)support+=box_correction[j]*(box_correction[j]>0?hi[j]:lo[j]);
            for(std::size_t i=0;i<rows.size();++i)
            {
                Vector g;for(int j=0;j<6;++j)g[j]=rows[i].grad[j];
                const double gn=g.squaredNorm();if(gn<1e-20)continue;
                dual_sum+=corrections[i];
                const double multiplier=std::max(0.,-corrections[i].dot(g)/gn);
                support+=multiplier*std::max(0.,rows[i].h);
            }
            const double dual=-.5*dual_sum.squaredNorm()+desired.dot(dual_sum)-support;
            const double gap=std::max(0.,.5*(x-desired).squaredNorm()-dual);
            // Fraction of the desired FIRST-ORDER goal decrease that remains.
            // A tangent step's length alone can overstate useful goal progress.
            // Bound projection error in this directional diagnostic as well.
            out.projected_ratio=(desired.dot(x)+desired.norm()*std::sqrt(2*gap))/
                std::max(1e-24,desired.squaredNorm());
            // Unsafe endpoint alone, a zero horizon clearance alone, and a
            // temporary small velocity alone are all insufficient to latch.
            out.evidence=goal_h < -1e-5 && h<=clearance_band_ && h>=-1e-5 && out.error>.0001 &&
                errors_.size()==33 && std::abs(out.progress)<=.0005 && out.velocity<=.03 &&
                (out.acceleration<=.5 || (positions_.size()==33 && out.window_drift<=.001)) &&
                out.projected_ratio<=ratio_threshold_ &&
                out.projection_residual<=1e-6;
            if(cooldown_>0)--cooldown_;
            if(latched_)
            {
                ++latched_cycles_;
                for(int j=0;j<6;++j)out.activation_displacement=std::max(out.activation_displacement,std::abs(q[j]-latch_anchor_[j]));
            }
            out.release_qualifies=release_on_progress_ && latched_ && latched_cycles_>=48 &&
                out.activation_displacement>=.020 && errors_.size()==33 &&
                out.progress>.002 && out.velocity>.005 && out.error<best_at_activation_-.002;
            release_evidence_=out.release_qualifies?release_evidence_+1:0;
            if(release_evidence_>=5)
            {
                out.released=true;latched_=false;latched_cycles_=0;evidence_=0;cooldown_=33;++release_count_;
                release_evidence_=0;
            }
            else
            {
                evidence_=out.evidence && cooldown_==0?evidence_+1:0;
                if(evidence_>=10 && ramp_==0){latched_=true;latched_cycles_=0;latch_anchor_=q;best_at_activation_=best_error_;}
            }
            // Low velocity never releases the cost. Clear renewed progress
            // releases it smoothly; a new low-progress episode can rearm it.
            if(latched_)ramp_=std::min(16,ramp_+1);else ramp_=std::max(0,ramp_-1);
            out.weight=maximum_*ramp_/16.;out.evidence_cycles=evidence_;out.latched=latched_;
            out.release_evidence_cycles=release_evidence_;out.cooldown_cycles=cooldown_;
            out.release_count=release_count_;
            out.latched_cycles=latched_cycles_;
            out.best_error=best_error_;out.best_error_at_activation=best_at_activation_;
            return out;
        }
    };
}
