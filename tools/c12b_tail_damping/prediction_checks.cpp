#include "prediction_damping.h"
#include <iostream>
#include <stdexcept>
using namespace microi_mpc;
void require(bool p,const char* text){if(!p)throw std::runtime_error(text);}
mpc::MpcOutput line(double speed,double offset=0)
{
    mpc::MpcOutput p;p.min_geometry_h=0;
    p.predicted_knots.resize(32);p.predicted_velocities.resize(32);p.predicted_accelerations.resize(32);
    for(int k=0;k<32;++k){p.predicted_knots[k][0]=offset+speed*.016*(k+1);p.predicted_velocities[k][0]=speed;}
    return p;
}
int main()
{
    try
    {
        experiment::PredictionDamping d(.0002);JointPosition goal{};goal[0]=1;
        experiment::PredictionDampingSample s;
        for(int i=0;i<80;++i)s=d.observe(line(0),goal,.01);
        require(d.weight()==0,"safe endpoint acquired damping");
        d.reset();
        for(int i=0;i<80;++i)s=d.observe(line(.5,.008*i),goal,-.01);
        require(d.weight()==0,"moving forecast acquired damping");
        // Artificial endpoint rest at the final knot must not turn a long
        // prediction into a terminal forecast.
        auto long_plan=line(.5);long_plan.predicted_velocities.back()={};
        for(int i=0;i<80;++i)
        {
            auto plan=long_plan;for(auto& q:plan.predicted_knots)q[0]+=.008*i;
            s=d.observe(plan,goal,-.01);
        }
        require(d.weight()==0,"zero endpoint speed hid ongoing horizon motion");
        d.reset();
        for(int i=0;i<80;++i)s=d.observe(line(0,.002*i),goal,-.01);
        require(d.weight()==0,"advancing endpoint was classified as stopped");
        d.reset();auto still=line(0);
        for(int i=0;i<11;++i)s=d.observe(still,goal,-.01);
        require(d.weight()==0,"insufficient endpoint history triggered damping");
        s=d.observe(still,goal,-.01);
        require(d.weight()>0 && d.weight()<.0002,"terminal ramp did not start");
        for(int i=0;i<20;++i)s=d.observe(still,goal,-.01);
        require(d.weight()==.0002,"terminal ramp did not complete");
        for(int i=0;i<100;++i)s=d.observe(line(.5,.004*i),goal,-.01);
        require(!s.latched && d.weight()==0,"new endpoint progress did not release damping");
        d.reset();require(d.weight()==0,"goal change retained damping");
        // Repeated optimistic motion with no new forecast endpoint progress
        // is the explicit postponed-progress branch, not an advancing motion.
        for(int i=0;i<90;++i)s=d.observe(line(.5),goal,-.01);
        require(s.postponed && d.weight()==.0002,"repeated future progress was postponed indefinitely");
        d.reset();
        auto invalid=still;invalid.min_geometry_h=-.001;bool rejected=false;
        try{d.observe(invalid,goal,-.01);}catch(const std::runtime_error&){rejected=true;}
        require(rejected,"invalid candidate used as accepted forecast");
        std::cout<<"Safe target, moving/timed-rest horizon, advancing endpoint, history/ramp, restart/reset and rejected geometry checks passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
