#pragma once

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sched.h>
#include <spawn.h>
#include <stdexcept>
#include <string>
#include <sys/resource.h>
#include <sys/wait.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>
#include <vector>

extern char** environ;
namespace microi_mpc::experiment
{
    // Startup-only authorization for this exact named receiver thread. No
    // caller-supplied PID/TID is accepted. The two private modes use only
    // RR1 (dedicated CPU) or RR7 (above the mock RR6 query lane).
    inline void authorizeFeedbackReceiverRealtime(bool shared_query_cpu=false)
    {
        const auto tid=static_cast<pid_t>(syscall(SYS_gettid));
        std::ifstream comm("/proc/self/task/"+std::to_string(tid)+"/comm");
        std::string name; std::getline(comm,name);
        if(tid==getpid() || name!="mmpc_feedback")
            throw std::runtime_error("receiver authorization requires the current named receiver thread");
        std::vector<std::string> args{"busctl","--system","--timeout=2","call",
            "org.freedesktop.RealtimeKit1","/org/freedesktop/RealtimeKit1","org.freedesktop.RealtimeKit1",
            "MakeThreadRealtimeWithPID","ttu",std::to_string(getpid()),std::to_string(tid),shared_query_cpu ? "7" : "1"};
        std::vector<char*> argv; for(auto& arg:args) argv.push_back(arg.data()); argv.push_back(nullptr);
        pid_t child=0;
        if(posix_spawnp(&child,"busctl",nullptr,nullptr,argv.data(),::environ))
            throw std::runtime_error("cannot invoke receiver RealtimeKit client");
        int status=0; pid_t waited;
        do {waited=waitpid(child,&status,0);} while(waited<0 && errno==EINTR);
        if(waited<0 || !WIFEXITED(status) || WEXITSTATUS(status)!=0)
            throw std::runtime_error("RealtimeKit rejected own receiver request");
    }
    // Standalone virtual-scene sender. The installed RealtimeKit service decides
    // authorization. Only this process's caller and named geometry threads
    // are requested, once at startup; no RPC occurs in a control cycle.
    class QueryRealtimeSchedule
    {
        struct Thread {pid_t id;int policy;sched_param parameters;};
        std::vector<Thread> threads_;
        bool enabled_ = false, restored_ = false;
        unsigned restore_errors_ = 0;
        rlim_t rttime_limit_us_ = 0;
        int priority_ = 0;
        nlohmann::json initial_;
        std::string mode_;
        nlohmann::json snapshot() const
        {
            auto values=nlohmann::json::array();
            for (const auto& t:threads_)
            {
                sched_param p{};const int policy=sched_getscheduler(t.id);
                if (policy < 0 || sched_getparam(t.id,&p)) throw std::runtime_error("cannot verify own query scheduler");
                values.push_back({{"tid",t.id},{"policy",policy},{"priority",p.sched_priority}});
            }
            return values;
        }
        void restore() noexcept
        {
            if (restored_) return;
            for (auto t=threads_.rbegin();t!=threads_.rend();++t)
                if (sched_setscheduler(t->id,t->policy|SCHED_RESET_ON_FORK,&t->parameters)) ++restore_errors_;
            restored_=true;
        }
       public:
        QueryRealtimeSchedule(const nlohmann::json& request,int expected_background, std::string mode)
            : mode_(std::move(mode))
        {
            const int priority=request.value("query_realtime_priority",0);
            if (!priority) return;
            const bool feedback_rr6 = priority == 6 && mode_ == "mock" &&
                request.value("runtime_profile", std::string()) == "feedback_low_latency" &&
                request.contains("feedback_control") &&
                request.at("feedback_control").value("mode", std::string()) == "closed_loop";
            if ((priority != 1 && !feedback_rr6) || expected_background < 0 || expected_background > 8)
                throw std::invalid_argument("query RR6 is restricted to explicit mock closed_loop; otherwise only RR1");
            priority_ = priority;
            const auto began=std::chrono::steady_clock::now();
            std::vector<pid_t> ids;
            do
            {
                ids={getpid()};
                for (const auto& entry:std::filesystem::directory_iterator("/proc/self/task"))
                {
                    std::ifstream f(entry.path()/"comm");std::string name;std::getline(f,name);
                    if (name=="mmpc_geo") ids.push_back(std::stoi(entry.path().filename().string()));
                }
                if (ids.size()==std::size_t(expected_background+1)) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            } while (std::chrono::steady_clock::now()-began<std::chrono::seconds(1));
            if (ids.size()!=std::size_t(expected_background+1)) throw std::runtime_error("query thread startup identity incomplete");
            for (auto id:ids)
            {
                Thread t{id,sched_getscheduler(id),{}};
                if (t.policy<0 || sched_getparam(id,&t.parameters) ||
                    (t.policy&~SCHED_RESET_ON_FORK)!=SCHED_OTHER || t.parameters.sched_priority!=0)
                    throw std::runtime_error("query realtime setup requires ordinary own threads");
                threads_.push_back(t);
            }
            initial_=snapshot();
            rlimit limit{};
            if (getrlimit(RLIMIT_RTTIME,&limit)) throw std::runtime_error("cannot read RTTIME limit");
            limit.rlim_cur=std::min<rlim_t>(limit.rlim_cur,200000);
            limit.rlim_max=std::min<rlim_t>(limit.rlim_max,200000);
            if (setrlimit(RLIMIT_RTTIME,&limit)) throw std::runtime_error("cannot set bounded RTTIME limit");
            rttime_limit_us_=limit.rlim_cur;
            try
            {
                for (const auto& thread:threads_)
                {
                    std::vector<std::string> args{"busctl","--system","--timeout=2","call",
                        "org.freedesktop.RealtimeKit1","/org/freedesktop/RealtimeKit1","org.freedesktop.RealtimeKit1",
                        "MakeThreadRealtimeWithPID","ttu",std::to_string(getpid()),std::to_string(thread.id),std::to_string(priority_)};
                    std::vector<char*> argv;for(auto& arg:args)argv.push_back(arg.data());argv.push_back(nullptr);
                    pid_t child=0;
                    if (posix_spawnp(&child,"busctl",nullptr,nullptr,argv.data(),::environ))
                        throw std::runtime_error("cannot invoke RealtimeKit client");
                    int status=0;pid_t waited;
                    do {waited=waitpid(child,&status,0);} while(waited<0 && errno==EINTR);
                    if (waited<0 || !WIFEXITED(status) || WEXITSTATUS(status)!=0)
                        throw std::runtime_error("RealtimeKit rejected own query thread request");
                }
                for (const auto& t:snapshot())
                    if ((t.at("policy").get<int>()&~SCHED_RESET_ON_FORK)!=SCHED_RR || t.at("priority")!=priority_)
                        throw std::runtime_error("RealtimeKit request was not effective");
                enabled_=true;
            }
            catch (...) {restore();throw;}
        }
        ~QueryRealtimeSchedule() {restore();}
        nlohmann::json finish()
        {
            if (!enabled_) return {{"enabled",false}};
            const auto before=snapshot();bool effective=true;
            for (const auto& t:before) effective &= (t.at("policy").get<int>()&~SCHED_RESET_ON_FORK)==SCHED_RR && t.at("priority")==priority_;
            restore();
            return {{"enabled",true},{"requested_priority",priority_},{"effective_before_restore",effective},
                {"initial",initial_},{"before_restore",before},{"after_restore",snapshot()},
                {"restore_errors",restore_errors_},{"rttime_limit_us",rttime_limit_us_},
                {"transport", mode_},
                {"scope","own sender caller/geometry threads; RESET_ON_FORK retained until process exit; scheduling restored before offline audit"}};
        }
    };
}
