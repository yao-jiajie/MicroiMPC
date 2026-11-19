#include "cpu_residency.h"
#include <filesystem>
#include <fstream>
#include <iostream>

using microi_mpc::experiment::CpuResidency;
int idleThreads()
{
    int count = 0;
    for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task"))
    {
        std::ifstream stream(entry.path()/"comm");std::string name;std::getline(stream,name);
        count += name == "mmpc_idle";
    }
    return count;
}
int main()
{
    try
    {
        cpu_set_t available;
        if(sched_getaffinity(0,sizeof(available),&available))throw std::runtime_error("affinity read");
        int cpu=0;while(cpu<CPU_SETSIZE && !CPU_ISSET(cpu,&available))++cpu;
        {CpuResidency off(false,{},0);if(off.finish().at("enabled")!=false)throw std::runtime_error("disabled residency");}
        {
            CpuResidency active(true,{cpu},2);
            if(idleThreads()!=1)throw std::runtime_error("residency did not start");
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            const auto report=active.finish();
            if(report.at("threads_joined")!=true || report.at("expired")!=false ||
               report.at("workers").at(0).at("timing_valid")!=true || idleThreads()!=0 || report!=active.finish())
                throw std::runtime_error("normal residency accounting/cleanup");
        }
        try {CpuResidency active(true,{cpu},2);throw 17;} catch(int) {}
        if(idleThreads()!=0)throw std::runtime_error("exception left residency threads");
        {
            CpuResidency duty(true,{cpu},2,nullptr,25);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            const auto report=duty.finish();
            if(report.at("duty_percent")!=25 || report.at("period_us")!=1000 ||
               report.at("threads_joined")!=true || idleThreads()!=0)
                throw std::runtime_error("duty residency accounting/cleanup");
        }
        for(int duty : {-1,0,101})
        {
            bool failed=false;
            try {CpuResidency bad(true,{cpu},2,nullptr,duty);} catch(const std::invalid_argument&){failed=true;}
            if(!failed || idleThreads()!=0)throw std::runtime_error("invalid residency duty cleanup");
        }
        for(const auto& cpus:std::vector<std::vector<int>>{{cpu,cpu},{-1},{CPU_SETSIZE}})
        {
            bool failed=false;
            try {CpuResidency bad(true,cpus,2);} catch(const std::invalid_argument&){failed=true;}
            if(!failed || idleThreads()!=0)throw std::runtime_error("invalid CPU map cleanup");
        }
        if(!std::filesystem::exists("/sys/devices/system/cpu/cpu"+std::to_string(CPU_SETSIZE-1)))
        {
            bool failed=false;
            try {CpuResidency bad(true,{cpu,CPU_SETSIZE-1},2);} catch(const std::runtime_error&){failed=true;}
            if(!failed || idleThreads()!=0)throw std::runtime_error("partial startup failure cleanup");
        }
        std::atomic<bool> cancel{false};
        CpuResidency bounded(true,{cpu},.02,&cancel);
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(!cancel.load() && std::chrono::steady_clock::now()<deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const auto report=bounded.finish();
        if(!cancel.load() || report.at("expired")!=true || idleThreads()!=0)
            throw std::runtime_error("absolute lifetime cancellation/cleanup");
        std::cout<<"Disabled, normal, exceptional, invalid/partial startup and bounded-expiry residency checks passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
