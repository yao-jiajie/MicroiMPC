#include "shua_group_query.h"
#include "execution/context.hpp"
#include "geometry/geometry.hpp"

namespace shua::detail
{
    void geometryRange(Context&, Scratch&, const shua_config_v1&, shua_result_v1&,
                       shua_contact_v1*, size_t, size_t, bool);
    void minimumRange(Context&, Scratch&, shua_result_v1&, size_t, size_t, bool);
}

namespace microi_mpc::experiment
{
    void shuaQueryGroups(void* pointer, const std::vector<float>& centers,
                         std::vector<shua_result_v1>& results,
                         std::vector<std::array<int, 3>>& seeds, bool minimum_kernel, bool paired_bounds)
    {
        using namespace shua::detail;
        require(pointer, "null grouped SHUA context");
        auto& context = *static_cast<Context*>(pointer);
        if (context.busy.test_and_set()) throw std::logic_error("grouped SHUA context busy");
        struct Release { Context& c; ~Release() { c.busy.clear(); } } release{context};
        require(context.maps.empty() && context.model->pairs.size() == results.size() &&
                    results.size() == seeds.size() && centers.size() == 3 * context.model->spheres.size(),
                "grouped SHUA inventory mismatch");
        if(minimum_kernel)
        {
            require(context.model->max_radius<=1,"minimum SHUA radius exceeds 1 m");
            for(float v:centers)require(std::isfinite(v) && std::abs(v)<=2,"minimum SHUA center outside +/-2 m");
        }
        else for (float value : centers) require(std::isfinite(value), "nonfinite grouped SHUA center");
        for (const auto& pair : context.model->pairs)
            require(pair.kind == 0 && pair.category == 1, "group extension requires sphere self pairs");
        auto& scratch = context.scratch.front();
        std::copy(centers.begin(), centers.end(), scratch.centers.begin());
        refit(*context.model, scratch);
        const std::array<int, 3> saved{scratch.seed_pair, scratch.seed_a, scratch.seed_b};
        shua_config_v1 config{};
        config.abi_version = 1;
        config.struct_size = sizeof(config);
        config.calculate_collision = config.calculate_self_collision = config.calculate_distance = 1;
        config.self_distance_threshold = .001;
        for (std::size_t group = 0; group < results.size(); ++group)
        {
            scratch.seed_pair = seeds[group][0];
            scratch.seed_a = seeds[group][1];
            scratch.seed_b = seeds[group][2];
            if (minimum_kernel) minimumRange(context, scratch, results[group], group, group + 1,paired_bounds);
            else geometryRange(context, scratch, config, results[group], nullptr, group, group + 1, false);
            seeds[group] = {scratch.seed_pair, scratch.seed_a, scratch.seed_b};
        }
        scratch.seed_pair = saved[0];
        scratch.seed_a = saved[1];
        scratch.seed_b = saved[2];
    }
}
