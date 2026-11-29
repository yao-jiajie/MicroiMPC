#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "damping_feedback_cost.h"
#include "microi_mpc/mpc/mpc_solver.h"

namespace microi_mpc::experiment
{
    // Private offline policy. No public configuration or hardware default changes.
    enum class MeritPolicy { kLegacy, kLineSearch, kIncumbent, kCombined };
    struct CostLine
    {
        double constant=0, linear=0, quadratic=0;
        void add(double weight,double residual,double direction) noexcept
        {constant+=weight*residual*residual;linear+=2*weight*residual*direction;quadratic+=weight*direction*direction;}
        double value(double alpha) const noexcept {return constant+alpha*(linear+alpha*quadratic);}
        double minimizer() const noexcept
        {
            if(!std::isfinite(constant+linear+quadratic) || linear>=0 || quadratic<0)return 0;
            return quadratic>0 ? std::min(1.,-linear/(2*quadratic)) : 1.;
        }
    };
    inline CostLine trajectoryCostLine(const mpc::MpcOutput& base,const mpc::MpcOutput& proposal,
        const mpc::MpcConfig& config,const reference::ReferenceBuffer& reference,std::size_t start,
        std::size_t dof,double period,const JointPosition& q0,const JointPosition& v0,const JointPosition& a0)
    {
        CostLine out;
        const bool track=config.reference_mode==mpc::ReferenceMode::kPSF && reference.hasStateReference();
        const auto damping=currentDampingFeedbackCost();
        for(int k=0;k<config.horizon;++k)
        {
            JointPosition qref{};reference::NominalState ref{};
            if(!reference.get(start+k,qref))qref=q0;
            const bool state=track && reference.getState(start+k,ref);
            const double wp=config.weight_tracking*((k==config.horizon-1 && !track)?config.terminal_weight_factor:1);
            const double wv=(track?config.weight_track_velocity:config.weight_velocity)*period*period+
                ((k==config.horizon-1 && !track)?config.weight_terminal_velocity:0);
            const double wa=(track?config.weight_track_acceleration:config.weight_acceleration)*period*period+
                ((k==config.horizon-1 && !track)?config.weight_terminal_acceleration*period*period:0);
            const double wj=(track?config.weight_track_jerk:config.weight_jerk)*period*period;
            for(std::size_t j=0;j<dof;++j)
            {
                out.add(wp,base.predicted_knots[k][j]-qref[j],proposal.predicted_knots[k][j]-base.predicted_knots[k][j]);
                out.add(wv,base.predicted_velocities[k][j]-(state?ref.velocity[j]:0),proposal.predicted_velocities[k][j]-base.predicted_velocities[k][j]);
                out.add(wa,base.predicted_accelerations[k][j]-(state?ref.acceleration[j]:0),proposal.predicted_accelerations[k][j]-base.predicted_accelerations[k][j]);
                out.add(wj,base.predicted_jerks[k][j]-(state?ref.jerk[j]:0),proposal.predicted_jerks[k][j]-base.predicted_jerks[k][j]);
                if(track && damping.enabled())
                {
                    const double bv=k?base.predicted_velocities[k-1][j]:v0[j],ba=k?base.predicted_accelerations[k-1][j]:a0[j];
                    const double dv=k?proposal.predicted_velocities[k-1][j]-bv:0,da=k?proposal.predicted_accelerations[k-1][j]-ba:0;
                    out.add(damping.weight,base.predicted_jerks[k][j]+damping.acceleration_gain*ba+damping.velocity_gain*bv,
                        proposal.predicted_jerks[k][j]-base.predicted_jerks[k][j]+damping.acceleration_gain*da+damping.velocity_gain*dv);
                }
            }
        }
        return out;
    }
    struct GlobalizationEvent
    {
        int iteration=0,trial=0; // trial=-1 direction, -2 incumbent, >=0 shortened proposal
        double before=0,proposed=0,constant=0,linear=0,quadratic=0,alpha=0,cost=0,h=0,box=0;
        bool affine=false,geometry=false,accepted=false;
    };
    struct GlobalizationCycle
    {std::array<GlobalizationEvent,64> events{};std::size_t count=0,dropped=0;MeritPolicy policy=MeritPolicy::kLegacy;};
    void resetGlobalization(MeritPolicy) noexcept;
    MeritPolicy meritPolicy() noexcept;
    void recordGlobalization(const GlobalizationEvent&) noexcept;
    const GlobalizationCycle& globalizationSnapshot() noexcept;
}
