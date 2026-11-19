#pragma once

#include "prediction_sampling.h"
#include <algorithm>
#include <nlohmann/json.hpp>
#include <set>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace microi_mpc::experiment
{
    // An explicit profile enables the measured combination on the virtual
    // scene sender. It never bypasses model, command, geometry or send gates.
    inline bool lowLatencyProfile(const nlohmann::json& request, const std::string& mode)
    {
        const int samples = predictionSamplesPerSegment(request);
        if (mode == "agilebot" && samples != 4)
            throw std::invalid_argument("dense prediction sampling requires offline, recording or mock mode");
        const auto profile = request.value("runtime_profile", std::string("baseline"));
        if (profile == "openloop_low_latency")
        {
            const int workers = request.value("query_workers", 0);
            const auto cpus = request.value("query_affinity_cpus", std::vector<int>{});
            if (mode != "offline" || request.contains("feedback_control") || workers < 1 || workers > 8 ||
                request.value("query_realtime_priority", 0) != 1 ||
                !request.value("query_caller_participates", false) ||
                !request.value("query_dynamic_schedule", false) || !request.value("query_task_completion", false) ||
                request.value("pin_query_workers", false) || !request.value("clearance_validation", true) ||
                request.value("offline_period_s", 0.0) != .016 ||
                request.value("original_audit_mode", std::string()) != "deferred" ||
                cpus.size() != std::size_t(workers) ||
                std::set<int>(cpus.begin(), cpus.end()).size() != cpus.size() ||
                std::any_of(cpus.begin(), cpus.end(), [](int cpu) { return cpu < 0; }))
                throw std::invalid_argument("openloop_low_latency requires offline-only 16 ms releases, deferred complete audit, own RR1 lanes and a complete CPU map");
            return true;
        }
        const bool feedback = profile == "feedback_low_latency";
        if (profile != "baseline" && profile != "low_latency" && !feedback)
            throw std::invalid_argument("unknown runtime_profile");
        const bool low = profile == "low_latency" || feedback;
        const int priority = request.value("query_realtime_priority", 0);
        const bool feedback_rr6 = priority == 6 && feedback && mode == "mock" &&
            request.contains("feedback_control") &&
            request.at("feedback_control").value("mode", std::string()) == "closed_loop";
        if (!(priority == 0 || (priority == 1 && (mode == "mock" || low)) || feedback_rr6))
            throw std::invalid_argument("RR6 requires explicit mock feedback_low_latency closed_loop; other scheduling uses RR1");
        if (!low)
        {
            if (request.value("cpu_residency", false))
                throw std::invalid_argument("CPU residency requires the low_latency profile");
            return false;
        }
        const auto check = [&](bool value) {
            if (!value) throw std::invalid_argument("low_latency requires the complete validated four-lane profile");
        };
        const int workers = request.value("query_workers", 0);
        if (feedback)
        {
            if (mode != "mock" || !request.contains("feedback_control") ||
                request.at("feedback_control").value("mode", std::string()) != "closed_loop" || workers < 4 || workers > 8)
                throw std::invalid_argument("feedback_low_latency requires mock closed_loop and 4..8 query lanes");
        }
        check((feedback || workers == 4) && (priority == 1 || feedback_rr6) && request.value("cpu_residency", false));
        check(request.value("query_caller_participates", false) && request.value("query_dynamic_schedule", false) &&
              request.value("query_task_completion", false) && !request.value("pin_query_workers", false));
        check(request.value("hpipm_primal_check_after", 0) == 4 &&
              request.value("correction_projection_iterations", 0) == 16 &&
              request.value("max_solver_iterations", 0) == 8 && request.value("hpipm_primal_polish_iterations", 0) == 32);
        check(request.value("self_motion_certificate", false) && request.value("environment_motion_certificate", false) &&
              request.value("hpipm_column_repair_scan", false));
        const double backoff=request.value("hpipm_geometry_backoff_m",0.);
        check(request.value("query_hedge_us", 0) == 0 && !request.value("hpipm_capped_hessian_repair", false) &&
              (feedback ? std::isfinite(backoff) && backoff>=0 && backoff<=.001 : backoff==0) &&
              request.value("clearance_validation", true) &&
              request.value("candidate_rows_below_m", -1.0) == -1.0);
        check(request.contains("query_affinity_cpus") && request.at("query_affinity_cpus").is_array());
        const auto cpus = request.at("query_affinity_cpus").get<std::vector<int>>();
        check(cpus.size() == std::size_t(workers) && std::set<int>(cpus.begin(), cpus.end()).size() == std::size_t(workers));
        for (int cpu : cpus) check(cpu >= 0);
        return true;
    }
}
