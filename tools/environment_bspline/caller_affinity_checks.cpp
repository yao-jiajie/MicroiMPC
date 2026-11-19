#include "caller_affinity.h"
#include <iostream>

using namespace microi_mpc::experiment;
using Json=nlohmann::json;
cpu_set_t mask()
{
    cpu_set_t out;
    if(sched_getaffinity(0,sizeof(out),&out))throw std::runtime_error("read affinity");
    return out;
}
int main()
{
    try
    {
        const auto original=mask();int selected=-1;
        for(int i=0;i<CPU_SETSIZE;++i)if(CPU_ISSET(i,&original))selected=i;
        if(selected<0)throw std::runtime_error("no permitted CPU");
        Json request{{"query_workers",1},{"query_caller_participates",true},{"query_affinity_cpus",{selected}}};
        try
        {
            CallerAffinity guard(request);
            const auto pinned=mask();
            if(CPU_COUNT(&pinned)!=1 || !CPU_ISSET(selected,&pinned))throw std::logic_error("caller was not pinned");
            throw 91;
        }
        catch(int) {}
        const auto restored=mask();
        if(!CPU_EQUAL(&restored,&original))throw std::runtime_error("caller mask was not restored after exception");
        for(const auto& cpus: {std::vector<int>{selected,selected},std::vector<int>{-1},std::vector<int>{CPU_SETSIZE}})
        {
            auto bad=request;bad["query_workers"]=cpus.size();bad["query_affinity_cpus"]=cpus;
            bool rejected=false;
            try { requestedQueryCpus(bad); } catch(const std::invalid_argument&){rejected=true;}
            if(!rejected)throw std::runtime_error("duplicate or unavailable CPU map accepted");
        }
        {CallerAffinity disabled(Json::object());}
        const auto unchanged=mask();
        if(!CPU_EQUAL(&unchanged,&original))throw std::runtime_error("disabled CPU pinning changed the mask");
        std::cout<<"Caller affinity, exceptional restoration and invalid CPU map rejection passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
