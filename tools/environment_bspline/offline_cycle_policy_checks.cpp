#include "offline_cycle_policy.h"
#include "realtime_profile.h"
#include <iostream>

using Json = nlohmann::json;
using namespace microi_mpc::experiment;
int main()
{
    try
    {
        const OfflineCyclePolicy original(Json::object());
        if (original.deferred_audit || original.capture_scheduler || original.period_s != 0)
            throw std::runtime_error("ordinary offline defaults changed");
        const OfflineCyclePolicy paced(Json{{"original_audit_mode","deferred"},{"offline_period_s",.016}});
        if (!paced.deferred_audit || paced.period_s != .016) throw std::runtime_error("paced policy lost full audit");
        for (const auto& bad : std::vector<Json>{{{"original_audit_mode","disabled"}},
            {{"offline_period_s",.020}},{{"offline_period_s",-.016}},{{"offline_period_s",.016}}})
        {
            bool rejected = false;
            try { const OfflineCyclePolicy policy(bad); } catch (const std::exception&) { rejected = true; }
            if (!rejected) throw std::runtime_error("invalid or slower offline policy accepted");
        }
        AbsoluteCycleRelease releases(.016);
        const auto first = releases.wait();
        const auto period = std::chrono::duration_cast<AbsoluteCycleRelease::Clock::duration>(std::chrono::duration<double>(.016));
        if (releases.next() != first+period) throw std::runtime_error("first absolute release differs");
        std::this_thread::sleep_until(first+std::chrono::milliseconds(20));
        const auto second = releases.wait();
        if (second != first+period || releases.next() != first+2*period)
            throw std::runtime_error("late work skipped or reanchored an absolute release");
        const auto sample = CycleScheduleProbe::parse("123 456 7\n");
        if (!sample.valid || sample.runtime_ns != 123 || sample.runqueue_ns != 456 || sample.slices != 7)
            throw std::runtime_error("scheduler counters parsed incorrectly");
        for (const char* bad : {"", "1 2", "1 2 3 4", "x 2 3", "-1 2 3", "99999999999999999999999 2 3"})
            if (CycleScheduleProbe::parse(bad).valid) throw std::runtime_error("invalid scheduler counters accepted");
        CycleScheduleProbe disabled(false);
        if (disabled.read().valid) throw std::runtime_error("disabled diagnostics performed a read");
        Json own{{"runtime_profile","openloop_low_latency"},{"query_workers",7},{"query_affinity_cpus",{1,2,3,4,5,6,7}},
            {"query_realtime_priority",1},{"query_caller_participates",true},{"query_dynamic_schedule",true},
            {"query_task_completion",true},{"original_audit_mode","deferred"},{"offline_period_s",.016}};
        if (!lowLatencyProfile(own,"offline")) throw std::runtime_error("own offline RR1 profile rejected");
        own["cpu_residency"]=true;
        if (!lowLatencyProfile(own,"offline")) throw std::runtime_error("explicit residency profile rejected");
        for (const auto* mode : {"agilebot","mock","recording"})
        {
            bool rejected=false;
            try {lowLatencyProfile(own,mode);} catch(const std::exception&) {rejected=true;}
            if(!rejected)throw std::runtime_error("offline profile admitted in a sender");
        }
        for(const auto& mutation:std::vector<Json>{{{"query_realtime_priority",6}},{{"offline_period_s",0}},
            {{"original_audit_mode","interleaved"}},{{"query_affinity_cpus",{1,2,3,4,5,6,6}}},
            {{"query_workers",8}},{{"feedback_control",{{"mode","closed_loop"}}}},{{"clearance_validation",false}}})
        {
            auto bad=own;bad.update(mutation);bool rejected=false;
            try {lowLatencyProfile(bad,"offline");} catch(const std::exception&) {rejected=true;}
            if(!rejected)throw std::runtime_error("incomplete offline profile accepted");
        }
        std::cout << "Offline defaults, full-audit policy, fixed releases, scheduler parsing and sender rejection passed\n";
    }
    catch (const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
