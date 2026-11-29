#include "execution_clearance_cache.h"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace microi_mpc;
void require(bool value,const char* message) {if(!value)throw std::runtime_error(message);}
int main()
{
    try
    {
        experiment::ExactClearanceMemo memo;
        JointPosition pose{};pose[0]=.1;
        std::vector<cbf::CbfRow> rows;
        std::vector<collision::PredictionGeometryRequest> r{{pose,{},&rows,true,nullptr,0}};
        require(memo.remember(r,{.003},7),"cannot remember complete minimum");
        require(memo.lookup(pose,7)==.003,"exact-pose hit lost");
        auto other=pose;other[0]=std::nextafter(other[0],1.);
        require(!memo.lookup(other,7),"inexact-pose reuse");
        require(!memo.lookup(pose,8),"stale revision reuse");
        memo.clear();require(!memo.lookup(pose,7),"cache crossed cycle boundary");
        r[0].environment_clearance_reduction_m=.001;memo.remember(r,{.003},7);
        require(!memo.lookup(pose,7),"scheduled threshold reused as uniform threshold");
        r[0].environment_clearance_reduction_m=0;r[0].clearance_only=false;memo.remember(r,{.003},7);
        require(!memo.lookup(pose,7),"linearization rows used as complete candidate clearance");
        r[0].clearance_only=true;memo.remember(r,{-.00002},7);
        require(memo.lookup(pose,7)==-.00002,"negative clearance hidden");
        require(!memo.remember(r,{},7) && !memo.lookup(pose,7),"incomplete batch retained old values");
        require(!memo.remember(r,{std::numeric_limits<double>::quiet_NaN()},7),"nonfinite minimum cached");
        std::cout<<"Exact-pose/revision/cycle/threshold/completeness/negative-value cache checks passed\n";
    }
    catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
