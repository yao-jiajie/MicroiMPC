#include "safe_stop.h"
#include <iostream>
#include <limits>
#include <stdexcept>

using microi_mpc::experiment::SafeStopAcceptance;
using microi_mpc::experiment::SafeStopObservation;
namespace
{
    void check(bool value,const char* message) {if(!value)throw std::runtime_error(message);}
    SafeStopAcceptance counter() {return {30,20,.0001,.0002,.001,1e-5};}
    SafeStopObservation rest()
    {
        SafeStopObservation o;o.complete_dense_audit=true;o.physical_limits_verified=true;o.minimum_model_h=.002;
        o.minimum_original_environment_h=.005;o.minimum_original_self_h=std::numeric_limits<double>::infinity();
        return o;
    }
}
int main()
{
    try
    {
        auto stop=counter();auto o=rest();
        for(int i=0;i<29;++i)check(!stop.observe(o),"initial rest cannot bypass response observation");
        check(stop.observe(o),"sustained audited stop should pass without a target-distance input");
        for(int kind=0;kind<8;++kind)
        {
            stop=counter();for(int i=0;i<30;++i)stop.observe(o);
            auto bad=o;
            if(kind==0)bad.maximum_velocity=.00021;
            if(kind==1)bad.maximum_acceleration=.0011;
            if(kind==2)bad.physical_limits_verified=false;
            if(kind==3)bad.position_drift=.00011;
            if(kind==4)bad.minimum_model_h=-.00002;
            if(kind==5)bad.minimum_original_environment_h=-.00002;
            if(kind==6)bad.minimum_original_self_h=-.00002;
            if(kind==7)bad.complete_dense_audit=false;
            check(!stop.observe(bad)&&stop.stableCycles()==0,"moving, unsafe or incomplete observation must reset dwell");
            for(int i=0;i<19;++i)check(!stop.observe(o),"must observe an entire new stable window after a violation");
            check(stop.observe(o),"fresh stable window should pass");
        }
        for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()})
        {
            stop=counter();auto bad=o;bad.maximum_velocity=invalid;
            for(int i=0;i<35;++i)check(!stop.observe(bad),"nonfinite motion cannot pass");
        }
        bool rejected=false;
        try {SafeStopAcceptance invalid{30,2,.0001,.0002,.001,1e-5};}
        catch(const std::invalid_argument&) {rejected=true;}
        check(rejected,"short dwell must be rejected");
        stop=counter();o.maximum_jerk=.08;
        for(int i=0;i<30;++i)stop.observe(o);
        check(stop.stableCycles()==30,"a physically bounded jerk is not a separate stop-distance or low-jerk veto");
        std::cout<<"Safe-stop observation, full dwell, safety and finite-value checks passed\n";
        return 0;
    }
    catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
