#pragma once
#include <nlohmann/json.hpp>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

namespace microi_mpc::experiment
{
    // Mock-only resource experiment. Existing profiles retain a receiver CPU
    // outside the query map unless this separate option is explicitly set.
    inline bool validateFeedbackSchedule(const nlohmann::json& request,
        const nlohmann::json& session, const std::string& mode, const std::vector<int>& query_cpus)
    {
        if(session.contains("feedback_receiver_realtime_priority") &&
           !session.at("feedback_receiver_realtime_priority").is_number_integer())
            throw std::invalid_argument("feedback receiver priority must be an integer");
        const int priority=session.value("feedback_receiver_realtime_priority",0);
        if(priority!=0 && priority!=1 && priority!=7)
            throw std::invalid_argument("feedback receiver priority must be 0 or 1 or 7");
        if(session.contains("feedback_receiver_shared_cpu") &&
           !session.at("feedback_receiver_shared_cpu").is_boolean())
            throw std::invalid_argument("feedback shared CPU option must be boolean");
        const bool shared=session.value("feedback_receiver_shared_cpu",false);
        const bool feedback=mode=="mock" &&
            request.value("runtime_profile",std::string())=="feedback_low_latency" &&
            request.contains("feedback_control") &&
            request.at("feedback_control").value("mode",std::string())=="closed_loop";
        if(priority && !feedback)
            throw std::invalid_argument(priority==1 ?
                "receiver RR1 requires the mock feedback_low_latency closed_loop profile" :
                "receiver RR7 requires the mock feedback_low_latency closed_loop profile");
        const int cpu=session.value("feedback_receiver_cpu",-1);
        const bool overlaps=std::find(query_cpus.begin(),query_cpus.end(),cpu)!=query_cpus.end();
        if(shared)
        {
            if(!feedback || priority!=7 || request.value("query_realtime_priority",0)!=6 ||
               request.value("query_workers",0)!=8 || query_cpus.size()!=8 || !overlaps ||
               cpu==query_cpus.back())
                throw std::invalid_argument("shared feedback CPU requires mock closed_loop, eight RR6 query lanes, RR7 receiver on a background query CPU");
        }
        else
        {
            if(priority==7) throw std::invalid_argument("receiver RR7 requires explicit shared feedback CPU mode");
            if(request.value("runtime_profile",std::string())=="feedback_low_latency" && (cpu<0 || overlaps))
                throw std::invalid_argument("feedback_low_latency must reserve the UDP receiver CPU outside the query lanes");
        }
        return shared;
    }
}
