#pragma once

#include <sched.h>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>

namespace microi_mpc::experiment
{
    inline std::vector<int> requestedQueryCpus(const nlohmann::json& request)
    {
        if(!request.contains("query_affinity_cpus"))return {};
        if(!request.value("query_caller_participates",false) || request.value("pin_query_workers",false))
            throw std::invalid_argument("explicit CPU map requires caller participation and no legacy pinning");
        auto cpus=request.at("query_affinity_cpus").get<std::vector<int>>();
        if(cpus.empty() || cpus.size()!=request.value("query_workers",std::size_t(1)))
            throw std::invalid_argument("query CPU map must assign every lane including the caller");
        cpu_set_t available,seen;CPU_ZERO(&seen);
        if(sched_getaffinity(0,sizeof(available),&available))throw std::runtime_error("cannot read permitted CPUs");
        for(int cpu:cpus)
        {
            if(cpu<0 || cpu>=CPU_SETSIZE || !CPU_ISSET(cpu,&available) || CPU_ISSET(cpu,&seen))
                throw std::invalid_argument("query CPU map contains duplicate or unavailable CPU");
            CPU_SET(cpu,&seen);
        }
        return cpus;
    }
    // Native single-caller drivers only. Background lanes are configured by
    // the provider; the final map entry is reserved for this caller and QP.
    // The original thread mask is restored on normal or exceptional return.
    class CallerAffinity
    {
       public:
        explicit CallerAffinity(const nlohmann::json& request)
        {
            if(!request.contains("query_affinity_cpus"))return;
            const auto cpus=requestedQueryCpus(request);
            if(sched_getaffinity(0,sizeof(original_),&original_))
                throw std::runtime_error("cannot read caller CPU affinity");
            const int cpu=cpus.back();
            if(cpu<0 || cpu>=CPU_SETSIZE || !CPU_ISSET(cpu,&original_))
                throw std::invalid_argument("caller CPU is outside the permitted mask");
            cpu_set_t mask;CPU_ZERO(&mask);CPU_SET(cpu,&mask);
            if(sched_setaffinity(0,sizeof(mask),&mask))
                throw std::runtime_error("cannot pin native caller");
            applied_=true;
        }
        ~CallerAffinity() { if(applied_)static_cast<void>(sched_setaffinity(0,sizeof(original_),&original_)); }
        CallerAffinity(const CallerAffinity&)=delete;
        CallerAffinity& operator=(const CallerAffinity&)=delete;
       private:
        cpu_set_t original_{};
        bool applied_=false;
    };
}
