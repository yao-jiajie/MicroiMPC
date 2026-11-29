#pragma once

#include <microi_mpc/reference/mir_p2p.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace microi_mpc::experiment
{
    struct NearestStopConfig
    {
        double sample_period_s = .001;
        double endpoint_reserve_m = .0005;
        double geometry_tolerance_m = 1e-5;
        std::size_t maximum_profile_samples = 60001;
        std::size_t maximum_candidates = 256;
    };

    struct NearestStopResult
    {
        JointPosition position{};
        std::vector<reference::MirFrame> raw_profile, stop_profile;
        std::vector<double> raw_prefix_clearances, stop_clearances;
        std::size_t first_blocked_index = 0, selected_index = 0, candidates_tested = 0;
        std::vector<std::string> rejected_candidates;
    };

    inline bool validStopProfile(const std::vector<reference::MirFrame>& profile,
                                 const reference::MirFrame& initial, const JointPosition& goal,
                                 const robot_model::JointLimit& limits, const NearestStopConfig& config)
    {
        if (profile.empty() || profile.size() > config.maximum_profile_samples) return false;
        constexpr double numerical = 1e-9;
        for (std::size_t k=0; k<profile.size(); ++k)
        {
            const auto& f=profile[k];
            if (!std::isfinite(f.time_s) || (k==0 && std::abs(f.time_s)>numerical) ||
                (k>0 && (!(f.time_s>profile[k-1].time_s) ||
                          f.time_s-profile[k-1].time_s>config.sample_period_s+numerical))) return false;
            for (std::size_t j=0; j<limits.dof; ++j)
            {
                if (!std::isfinite(f.position[j]) || !std::isfinite(f.velocity[j]) ||
                    !std::isfinite(f.acceleration[j]) || !std::isfinite(f.jerk[j]) ||
                    f.position[j]<limits.position_min[j]-numerical || f.position[j]>limits.position_max[j]+numerical ||
                    std::abs(f.velocity[j])>limits.velocity_max[j]+numerical ||
                    std::abs(f.acceleration[j])>limits.acceleration_max[j]+numerical ||
                    std::abs(f.jerk[j])>limits.jerk_max[j]+numerical) return false;
                if (k==0 && (std::abs(f.position[j]-initial.position[j])>numerical ||
                             std::abs(f.velocity[j]-initial.velocity[j])>numerical ||
                             std::abs(f.acceleration[j]-initial.acceleration[j])>numerical)) return false;
                if (k+1==profile.size() && (std::abs(f.position[j]-goal[j])>numerical ||
                    std::abs(f.velocity[j])>numerical || std::abs(f.acceleration[j])>numerical)) return false;
            }
        }
        return true;
    }

    // Search only the first connected safe prefix. Each candidate is replanned
    // from the actual q/v/a to rest and independently checked; it is not a
    // truncated moving sample. Unknown queries propagate instead of falling back.
    // Clearance and all interval claims here have the declared sample-grid scope.
    template<class Plan, class Clearance>
    NearestStopResult selectNearestSafeStop(const reference::MirFrame& initial,
        const JointPosition& requested_goal, const robot_model::JointLimit& limits,
        const NearestStopConfig& config, Plan&& plan, Clearance&& clearance)
    {
        if (!(config.sample_period_s>0 && config.sample_period_s<=.001) ||
            !std::isfinite(config.sample_period_s) || !std::isfinite(config.endpoint_reserve_m) ||
            config.endpoint_reserve_m<=0 || !std::isfinite(config.geometry_tolerance_m) ||
            config.geometry_tolerance_m<0 || config.geometry_tolerance_m>1e-5 ||
            config.maximum_candidates==0 || config.maximum_profile_samples<2)
            throw std::invalid_argument("invalid nearest-safe-stop configuration");
        NearestStopResult result;
        auto raw=plan(requested_goal);
        if (!raw) throw std::runtime_error("nearest stop raw MIR: "+raw.message);
        result.raw_profile=std::move(raw.value);
        if (!validStopProfile(result.raw_profile,initial,requested_goal,limits,config))
            throw std::runtime_error("nearest stop raw MIR changed initial state, omitted arrival, or violated sampled bounds");
        bool blocked=false;
        for (std::size_t k=0; k<result.raw_profile.size(); ++k)
        {
            const double h=clearance(result.raw_profile[k].position);
            if (!std::isfinite(h)) throw std::runtime_error("nearest stop has unknown raw geometry");
            result.raw_prefix_clearances.push_back(h);
            if (h < -config.geometry_tolerance_m)
            {
                if (k==0) throw std::runtime_error("nearest stop starts outside the hard geometric threshold");
                result.first_blocked_index=k;blocked=true;break;
            }
        }
        if (!blocked) throw std::runtime_error("nearest stop expected a blocked dangerous-target MIR prefix");
        for (std::size_t candidate=result.first_blocked_index; candidate>0 &&
             result.candidates_tested<config.maximum_candidates;)
        {
            --candidate;++result.candidates_tested;
            const auto& goal=result.raw_profile[candidate].position;
            if (result.raw_prefix_clearances[candidate]<config.endpoint_reserve_m)
            { result.rejected_candidates.push_back("endpoint reserve not met"); continue; }
            auto stopped=plan(goal);
            if (!stopped)
            { result.rejected_candidates.push_back("MIR: "+stopped.message); continue; }
            if (!validStopProfile(stopped.value,initial,goal,limits,config))
            { result.rejected_candidates.push_back("MIR changed state, omitted rest, or violated sampled bounds"); continue; }
            std::vector<double> clearances;
            bool admissible=true;
            for (const auto& frame:stopped.value)
            {
                const double h=clearance(frame.position);
                if (!std::isfinite(h)) throw std::runtime_error("nearest stop has unknown parking geometry");
                clearances.push_back(h);
                if (h < -config.geometry_tolerance_m) {admissible=false;break;}
            }
            if (!admissible || clearances.back()<config.endpoint_reserve_m)
            { result.rejected_candidates.push_back("replanned parking geometry rejected"); continue; }
            result.position=goal;result.selected_index=candidate;
            result.stop_profile=std::move(stopped.value);result.stop_clearances=std::move(clearances);
            return result;
        }
        throw std::runtime_error("nearest stop found no validated parking trajectory within the bounded prefix search");
    }
}
