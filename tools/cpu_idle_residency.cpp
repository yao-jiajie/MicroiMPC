// Bounded Linux-only diagnostic. Low-priority work keeps the selected CPUs
// runnable during an experiment; it is not part of the controller or free work.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

namespace
{
    double cpuSeconds()
    {
        timespec t{};
        if(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t))throw std::runtime_error("CPU clock unavailable");
        return t.tv_sec+t.tv_nsec*1e-9;
    }
}
int main(int argc,char** argv)
{
    if(argc!=4){std::cerr<<"usage: cpu_idle_residency CPU_CSV MAX_SECONDS REPORT_JSON\n";return 2;}
    try
    {
        const double duration=std::stod(argv[2]);
        if(!(duration>0 && duration<=600))throw std::runtime_error("maximum duration must be in (0,600]");
        cpu_set_t permitted;CPU_ZERO(&permitted);
        if(sched_getaffinity(0,sizeof(permitted),&permitted))throw std::runtime_error("cannot read permitted CPUs");
        std::vector<int> cpus;std::stringstream input(argv[1]);std::string value;
        while(std::getline(input,value,','))
        {
            std::size_t end=0;const int cpu=std::stoi(value,&end);
            if(end!=value.size() || cpu<0 || cpu>=CPU_SETSIZE || !CPU_ISSET(cpu,&permitted))
                throw std::runtime_error("CPU is not permitted");
            for(int previous:cpus)if(previous==cpu)throw std::runtime_error("duplicate CPU");
            cpus.push_back(cpu);
        }
        if(cpus.empty() || cpus.size()>8)throw std::runtime_error("select 1..8 permitted CPUs");
        std::atomic<bool> stop{false};
        std::mutex mutex;std::condition_variable ready;
        std::size_t started=0;bool failed=false;
        std::vector<double> cpu_time(cpus.size());
        std::vector<unsigned long long> checksums(cpus.size());
        std::vector<std::thread> threads;
        const auto begin=std::chrono::steady_clock::now();
        const auto finish=begin+std::chrono::duration<double>(duration);
        try
        {
            for(std::size_t lane=0;lane<cpus.size();++lane)
                threads.emplace_back([&,lane] {
                    cpu_set_t mask;CPU_ZERO(&mask);CPU_SET(cpus[lane],&mask);
                    sched_param parameter{};
                    const bool valid=sched_setaffinity(0,sizeof(mask),&mask)==0 &&
                        sched_setscheduler(0,SCHED_IDLE,&parameter)==0 && sched_getscheduler(0)==SCHED_IDLE;
                    {
                        std::lock_guard<std::mutex> lock(mutex);failed|=!valid;++started;
                    }
                    ready.notify_one();
                    if(!valid)return;
                    const double cpu_begin=cpuSeconds();
                    unsigned long long sum=lane+1;
                    while(!stop.load(std::memory_order_relaxed))
                    {
                        // Integer work avoids allocating or touching the field.
                        // It may increase package power and reduce turbo bins.
                        for(int i=0;i<256;++i)sum=sum*6364136223846793005ULL+1442695040888963407ULL;
                        std::atomic_signal_fence(std::memory_order_seq_cst);
                    }
                    checksums[lane]=sum;cpu_time[lane]=cpuSeconds()-cpu_begin;
                });
            {
                std::unique_lock<std::mutex> lock(mutex);
                ready.wait(lock,[&]{return started==cpus.size();});
            }
            if(failed)throw std::runtime_error("idle policy or CPU affinity setup failed");
            std::cout<<"READY SCHED_IDLE "<<cpus.size()<<std::endl;
            // Parent closes this pipe on normal exit or failure. An absolute
            // limit also handles an abandoned descriptor in another process.
            while(std::chrono::steady_clock::now()<finish)
            {
                pollfd descriptor{0,POLLIN|POLLHUP,0};
                const int result=poll(&descriptor,1,25);
                if(result<0 || (result>0 && descriptor.revents))break;
            }
        }
        catch(...)
        {
            stop.store(true,std::memory_order_relaxed);
            for(auto& thread:threads)thread.join();
            throw;
        }
        stop.store(true,std::memory_order_relaxed);
        for(auto& thread:threads)thread.join();
        const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
        std::ofstream out(argv[3]);
        if(!out)throw std::runtime_error("cannot write residency report");
        out<<"{\"policy\":\"SCHED_IDLE\",\"wall_seconds\":"<<wall<<",\"workers\":[";
        double total=0;
        for(std::size_t i=0;i<cpus.size();++i)
        {
            if(i)out<<',';
            out<<"{\"cpu\":"<<cpus[i]<<",\"cpu_seconds\":"<<cpu_time[i]<<",\"checksum\":"<<checksums[i]<<'}';
            total+=cpu_time[i];
        }
        out<<"],\"total_cpu_seconds\":"<<total<<",\"mean_additional_cores\":"<<total/wall<<"}\n";
        if(!out)throw std::runtime_error("residency report write failed");
        return 0;
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
