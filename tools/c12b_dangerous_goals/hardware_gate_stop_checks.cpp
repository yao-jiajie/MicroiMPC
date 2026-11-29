// Independent hardware-gate experiment: physical dwell + accepted 4N geometry.
#include <safe_stop.h>
#include <limits>
#include <stdexcept>
#include <iostream>

int main()
{
    using namespace microi_mpc::experiment;
    const auto require=[](bool ok){if(!ok)throw std::runtime_error("stop acceptance invariant failed");};
    SafeStopObservation good;
    good.complete_physical_samples=true;
    good.physical_limits_verified=true;
    good.minimum_prediction_h=0;
    SafeStopAcceptance stop(200,200,.0001,.0002,.001,.00001);
    for(int i=0;i<199;++i)require(!stop.observe(good));
    require(stop.observe(good));
    auto invalid=good;invalid.maximum_acceleration=.002;
    require(!stop.observe(invalid) && stop.stableCycles()==0);
    for(int i=0;i<199;++i)require(!stop.observe(good));
    require(stop.observe(good));
    invalid=good;invalid.complete_physical_samples=false;
    require(!stop.observe(invalid) && stop.stableCycles()==0);
    invalid=good;invalid.physical_limits_verified=false;
    require(!stop.observe(invalid));
    invalid=good;invalid.minimum_prediction_h=-.00002;
    require(!stop.observe(invalid));
    invalid=good;invalid.minimum_prediction_h=std::numeric_limits<double>::quiet_NaN();
    require(!stop.observe(invalid));
    auto tolerated=good;tolerated.minimum_prediction_h=-.000005;
    for(int i=0;i<199;++i)require(!stop.observe(tolerated));
    require(stop.observe(tolerated));
    std::cout<<"native physical-dwell, 4N clearance, invalid-input and reset checks passed\n";
}
