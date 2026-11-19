#include "realtime_profile.h"
#include "feedback_schedule.h"
#include <iostream>

using Json = nlohmann::json;
int main()
{
    try
    {
        using microi_mpc::experiment::lowLatencyProfile;
        Json low{{"runtime_profile","low_latency"},{"query_workers",4},{"query_realtime_priority",1},
            {"cpu_residency",true},{"query_caller_participates",true},{"query_dynamic_schedule",true},
            {"query_task_completion",true},{"hpipm_primal_check_after",4},{"correction_projection_iterations",16},
            {"max_solver_iterations",8},{"hpipm_primal_polish_iterations",32},{"self_motion_certificate",true},
            {"environment_motion_certificate",true},{"hpipm_column_repair_scan",true},{"query_affinity_cpus",{0,1,2,3}}};
        for (const auto* mode : {"recording","mock","agilebot"})
        {
            if (!lowLatencyProfile(low, mode) || lowLatencyProfile(Json::object(), mode))
                throw std::runtime_error("profile dispatch mismatch");
        }
        for (int samples : {8,16})
        {
            auto dense = low; dense["segment_samples"] = samples;
            if (!lowLatencyProfile(dense,"mock") || !lowLatencyProfile(dense,"recording"))
                throw std::runtime_error("dense sampling lost the complete virtual profile");
            bool failed = false;
            try {lowLatencyProfile(dense,"agilebot");} catch(const std::invalid_argument&){failed=true;}
            if (!failed) throw std::runtime_error("unvalidated dense sampling admitted on hardware");
        }
        int rejected = 0;
        for (const auto& mutation : std::vector<Json>{
            {{"runtime_profile","unknown"}},{{"query_workers",7}},{{"query_realtime_priority",0}},
            {{"cpu_residency",false}},{{"query_caller_participates",false}},{{"query_dynamic_schedule",false}},
            {{"query_task_completion",false}},{{"hpipm_primal_check_after",3}},{{"correction_projection_iterations",0}},
            {{"max_solver_iterations",7}},{{"hpipm_primal_polish_iterations",64}},{{"self_motion_certificate",false}},
            {{"environment_motion_certificate",false}},{{"hpipm_column_repair_scan",false}},{{"query_hedge_us",250}},
            {{"hpipm_capped_hessian_repair",true}},{{"hpipm_geometry_backoff_m",.0001}},{{"clearance_validation",false}},
            {{"candidate_rows_below_m",.001}},{{"query_affinity_cpus",{0,0,1,2}}},{{"query_affinity_cpus",{-1,0,1,2}}}})
        {
            auto bad = low; bad.update(mutation);
            bool failed = false;
            try {lowLatencyProfile(bad,"agilebot");} catch(const std::invalid_argument&){failed=true;}
            if (!failed) throw std::runtime_error("incomplete low-latency profile accepted");
            ++rejected;
        }
        for (const auto& request : std::vector<Json>{{{"cpu_residency",true}},{{"query_realtime_priority",1}}})
        {
            bool failed = false;
            try {lowLatencyProfile(request,"agilebot");} catch(const std::invalid_argument&){failed=true;}
            if (!failed) throw std::runtime_error("implicit hardware scheduling accepted");
            ++rejected;
        }
        std::cout << "Profile dispatch and " << rejected << " incompatible profile cases passed\n";
        for (int lanes = 4; lanes <= 8; ++lanes)
        {
            auto feedback = low;
            feedback["runtime_profile"] = "feedback_low_latency";
            feedback["feedback_control"] = {{"mode", "closed_loop"}};
            feedback["query_workers"] = lanes;
            feedback["query_affinity_cpus"] = Json::array();
            for (int cpu = 1; cpu <= lanes; ++cpu) feedback["query_affinity_cpus"].push_back(cpu);
            if (!lowLatencyProfile(feedback, "mock")) throw std::runtime_error("feedback profile dispatch mismatch");
            feedback["query_realtime_priority"] = 6;
            if (!lowLatencyProfile(feedback, "mock")) throw std::runtime_error("feedback RR6 dispatch mismatch");
            auto guarded=feedback; guarded["hpipm_geometry_backoff_m"]=.0001;
            if(!lowLatencyProfile(guarded,"mock")) throw std::runtime_error("feedback inner clearance guard rejected");
            for(double value : {-.0001,.0011})
            {
                guarded["hpipm_geometry_backoff_m"]=value;
                bool failed=false;
                try {lowLatencyProfile(guarded,"mock");} catch(const std::invalid_argument&) {failed=true;}
                if(!failed) throw std::runtime_error("unbounded feedback clearance guard accepted");
            }
            for (int priority : {2,5,7,20})
            {
                auto bad = feedback; bad["query_realtime_priority"] = priority;
                bool failed = false;
                try {lowLatencyProfile(bad, "mock");} catch (const std::invalid_argument&) {failed = true;}
                if (!failed) throw std::runtime_error("unlisted realtime priority admitted");
            }
            for (const auto* mode : {"agilebot", "recording"})
            {
                bool failed = false;
                try {lowLatencyProfile(feedback, mode);} catch (const std::invalid_argument&) {failed = true;}
                if (!failed) throw std::runtime_error("feedback profile admitted outside mock");
            }
            for (const auto* mode : {"disabled", "observe"})
            {
                feedback["feedback_control"]["mode"] = mode;
                bool failed = false;
                try {lowLatencyProfile(feedback, "mock");} catch (const std::invalid_argument&) {failed = true;}
                if (!failed) throw std::runtime_error("feedback profile admitted outside closed loop");
            }
        }
        for (const char* profile : {"baseline", "low_latency"})
        {
            auto bad = low; bad["runtime_profile"] = profile; bad["query_realtime_priority"] = 6;
            for (const char* mode : {"mock", "recording", "agilebot"})
            {
                bool failed = false;
                try {lowLatencyProfile(bad, mode);} catch (const std::invalid_argument&) {failed = true;}
                if (!failed) throw std::runtime_error("RR6 admitted outside mock feedback profile");
            }
        }
        std::cout << "Feedback profile 4..8 lanes and non-mock/non-closed-loop rejection passed\n";
        auto shared=low;
        shared.update(Json{{"runtime_profile","feedback_low_latency"},{"query_workers",8},
            {"query_realtime_priority",6},{"feedback_control",{{"mode","closed_loop"}}}});
        shared["query_affinity_cpus"]={0,1,2,3,4,5,6,7};
        const std::vector<int> cpus{0,1,2,3,4,5,6,7};
        Json session{{"feedback_receiver_cpu",0},{"feedback_receiver_realtime_priority",7},
                     {"feedback_receiver_shared_cpu",true}};
        using microi_mpc::experiment::validateFeedbackSchedule;
        if(!lowLatencyProfile(shared,"mock") || !validateFeedbackSchedule(shared,session,"mock",cpus))
            throw std::runtime_error("explicit shared receiver CPU rejected");
        for(const auto& mutation:std::vector<Json>{
            {{"feedback_receiver_realtime_priority",0}},{{"feedback_receiver_realtime_priority",1}},
            {{"feedback_receiver_realtime_priority",6}},{{"feedback_receiver_realtime_priority",8}},
            {{"feedback_receiver_realtime_priority",.5}},{{"feedback_receiver_shared_cpu",false}},
            {{"feedback_receiver_shared_cpu",1}},{{"feedback_receiver_cpu",-1}},{{"feedback_receiver_cpu",7}}})
        {
            auto bad=session;bad.update(mutation);
            bool rejected=false;
            try {validateFeedbackSchedule(shared,bad,"mock",cpus);} catch(const std::exception&) {rejected=true;}
            if(!rejected)throw std::runtime_error("incompatible shared receiver scheduling accepted");
        }
        for(const auto& mutation:std::vector<Json>{
            {{"runtime_profile","baseline"}},{{"query_workers",7}},{{"query_realtime_priority",1}},
            {{"feedback_control",{{"mode","observe"}}}},{{"feedback_control",{{"mode","disabled"}}}}})
        {
            auto bad=shared;bad.update(mutation);
            bool rejected=false;
            try {validateFeedbackSchedule(bad,session,"mock",cpus);} catch(const std::exception&) {rejected=true;}
            if(!rejected)throw std::runtime_error("shared receiver accepted outside explicit profile");
        }
        for(const auto* mode:{"agilebot","recording"})
        {
            bool rejected=false;
            try {validateFeedbackSchedule(shared,session,mode,cpus);} catch(const std::exception&) {rejected=true;}
            if(!rejected)throw std::runtime_error("shared receiver admitted outside mock");
        }
        auto reserved=session;reserved["feedback_receiver_shared_cpu"]=false;
        reserved["feedback_receiver_realtime_priority"]=1;reserved["feedback_receiver_cpu"]=8;
        if(validateFeedbackSchedule(shared,reserved,"mock",cpus))
            throw std::runtime_error("dedicated receiver changed to shared mode");
        std::cout<<"Shared background CPU: explicit RR7 receiver/RR6 queries and incompatible-case rejection passed\n";
    }
    catch (const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
