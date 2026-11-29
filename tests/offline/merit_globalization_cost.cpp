#include "merit_globalization.h"
#include <iostream>
#include <random>
#include <stdexcept>

using namespace microi_mpc;
namespace
{
    void require(bool value,const char* message){if(!value)throw std::runtime_error(message);}
    mpc::MpcOutput propagate(const JointPosition& q0,const JointPosition& v0,const JointPosition& a0,
                            const std::vector<JointPosition>& jerk,double dt)
    {
        mpc::MpcOutput p;auto q=q0,v=v0,a=a0;
        for(const auto& u:jerk)
        {
            for(int j=0;j<6;++j){q[j]+=v[j]*dt+a[j]*dt*dt/2+u[j]*dt*dt*dt/6;v[j]+=a[j]*dt+u[j]*dt*dt/2;a[j]+=u[j]*dt;}
            p.predicted_knots.push_back(q);p.predicted_velocities.push_back(v);p.predicted_accelerations.push_back(a);p.predicted_jerks.push_back(u);
        }
        return p;
    }
    double directCost(const mpc::MpcOutput& p,const mpc::MpcConfig& c,
                      const std::vector<reference::NominalState>& refs,bool track,
                      JointPosition prior_v,JointPosition prior_a,double dt)
    {
        double cost=0;const auto d=experiment::currentDampingFeedbackCost();
        for(int k=0;k<c.horizon;++k)
        {
            const auto& r=refs[k+1];
            for(int j=0;j<6;++j)
            {
                const double q=p.predicted_knots[k][j]-r.position[j];
                const double v=p.predicted_velocities[k][j]-(track?r.velocity[j]:0);
                const double a=p.predicted_accelerations[k][j]-(track?r.acceleration[j]:0);
                const double u=p.predicted_jerks[k][j]-(track?r.jerk[j]:0);
                cost+=c.weight_tracking*q*q*((!track && k+1==c.horizon)?c.terminal_weight_factor:1);
                cost+=dt*dt*((track?c.weight_track_velocity:c.weight_velocity)*v*v+
                    (track?c.weight_track_acceleration:c.weight_acceleration)*a*a+(track?c.weight_track_jerk:c.weight_jerk)*u*u);
                if(!track && k+1==c.horizon)cost+=c.weight_terminal_velocity*v*v+c.weight_terminal_acceleration*dt*dt*a*a;
                if(track && d.enabled())
                {const double e=p.predicted_jerks[k][j]+d.acceleration_gain*prior_a[j]+d.velocity_gain*prior_v[j];cost+=d.weight*e*e;}
            }
            prior_v=p.predicted_velocities[k];prior_a=p.predicted_accelerations[k];
        }
        return cost;
    }
}

int main()
{
    const experiment::CostLine interior{1,-2,4},ascent{1,2,4},flat{1,0,0},linear{1,-2,0};
    require(interior.minimizer()==.25,"interior quadratic minimum");
    require(ascent.minimizer()==0 && flat.minimizer()==0,"no positive descending step");
    require(linear.minimizer()==1,"linear descent");
    require(experiment::CostLine{1,-2,-1}.minimizer()==0,"negative curvature rejected");
    require(experiment::CostLine{NAN,-2,1}.minimizer()==0,"nonfinite rejected");
    std::mt19937 rng(4781);std::uniform_real_distribution<double> random(-1,1);
    int comparisons=0;
    for(bool track:{false,true})for(double damping:{0.,.001})for(int repeat=0;repeat<40;++repeat)
    {
        experiment::DampingFeedbackCostScope scope({damping,20,100});
        mpc::MpcConfig c;c.horizon=7;c.reference_mode=track?mpc::ReferenceMode::kPSF:mpc::ReferenceMode::kRegulate;
        c.weight_tracking=2;c.weight_track_velocity=.7;c.weight_track_acceleration=.3;c.weight_track_jerk=.001;
        c.weight_velocity=.4;c.weight_acceleration=.2;c.weight_jerk=.002;c.terminal_weight_factor=3;
        c.weight_terminal_velocity=.1;c.weight_terminal_acceleration=.5;
        JointPosition q{},v{},a{};for(int j=0;j<6;++j){q[j]=random(rng);v[j]=random(rng);a[j]=random(rng);}
        std::vector<JointPosition> first(c.horizon),second(c.horizon);
        for(int k=0;k<c.horizon;++k)for(int j=0;j<6;++j){first[k][j]=20*random(rng);second[k][j]=20*random(rng);}
        std::vector<reference::NominalState> refs(c.horizon+1);
        for(auto& r:refs)for(int j=0;j<6;++j){r.position[j]=random(rng);r.velocity[j]=random(rng);r.acceleration[j]=random(rng);r.jerk[j]=random(rng);}
        reference::ReferenceBuffer reference;
        if(track)reference.setStateReference(refs);
        else{std::vector<JointPosition> positions;for(const auto& r:refs)positions.push_back(r.position);reference.setReference(positions);}
        const auto base=propagate(q,v,a,first,.016),proposal=propagate(q,v,a,second,.016);
        const auto line=experiment::trajectoryCostLine(base,proposal,c,reference,1,6,.016,q,v,a);
        for(double alpha:{0.,.001,.125,.5,.875,1.,line.minimizer()})
        {
            auto jerks=first;for(int k=0;k<c.horizon;++k)for(int j=0;j<6;++j)jerks[k][j]+=alpha*(second[k][j]-first[k][j]);
            const double actual=directCost(propagate(q,v,a,jerks,.016),c,refs,track,v,a,.016);
            require(std::abs(line.value(alpha)-actual)<1e-10*std::max(1.,std::abs(actual)),"cost-line differs from fresh jerk propagation");
            ++comparisons;
        }
    }
    std::cout<<"Passed "<<comparisons<<" quadratic/analytic-rollout comparisons and scalar direction guards\n";
}
