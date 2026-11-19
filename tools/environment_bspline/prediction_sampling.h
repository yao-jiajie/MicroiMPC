#pragma once

#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstddef>
#include <stdexcept>

namespace microi_mpc::experiment
{
    inline int predictionSamplesPerSegment(const nlohmann::json& request)
    {
        const int samples = request.value("segment_samples", 4);
        if (samples != 4 && samples != 8 && samples != 16)
            throw std::invalid_argument("segment_samples must be 4, 8 or 16");
        return samples;
    }

    inline nlohmann::json predictionSamplingSummary(int horizon, int samples, double period = .016,
                                                   int execution_samples = 0, int roles = 1)
    {
        nlohmann::json result={{"segment_samples", samples}, {"future_geometry_poses", horizon * samples},
                {"geometry_spacing_s", period / samples}, {"horizon_s", horizon * period},
                {"control_period_s", period}, {"scope", "future knots and interior geometry samples; initial pose separate"}};
        if(execution_samples || roles!=1)
        {
            const int first=std::max(samples,execution_samples);
            result["first_segment_samples"]=first;
            result["first_segment_geometry_spacing_s"]=period/first;
            result["future_geometry_poses"]=(horizon-1)*samples+first;
            result["roles"]=roles;
            result["total_future_geometry_poses"]=((horizon-1)*samples+first)*roles;
            result["scope"]="tail spacing reported by geometry_spacing_s; first segment separately reported; initial pose separate";
        }
        return result;
    }

    inline std::size_t predictionMotionCacheSlots(const nlohmann::json& request)
    {
        // Closed loop queries both analytic command and predicted actual poses.
        // Reserve by logical sample, independently of worker assignment. This
        // changes reuse capacity only; no sample or geometry check is omitted.
        const auto feedback = request.value("feedback_control", nlohmann::json::object());
        const int roles = feedback.value("mode", std::string{}) == "closed_loop" ? 2 : 1;
        const int samples=predictionSamplesPerSegment(request);
        const int first=roles==2 ? std::max(samples,feedback.value("execution_segment_samples",0)) : samples;
        return (std::size_t(std::clamp(request.value("horizon", 32), 1, 1024)-1)*samples+first)*roles+1;
    }
}
