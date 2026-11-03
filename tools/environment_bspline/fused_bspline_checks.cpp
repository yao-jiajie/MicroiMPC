#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <thread>

#include "fused_bspline_query.h"

using namespace method05;
namespace
{
    void require(bool ok, const char* message)
    {
        if (!ok) throw std::runtime_error(message);
    }
    void check(bool all_cap, bool reuse_supports, bool seeded_selection, bool vector_supports)
    {
        Policy policy(.01, .2, true);
        Box box{{-12, -12, -12}, {12, 12, 12}};
        std::mt19937 rng(42);
        std::uniform_real_distribution<double> random(-.04, .04), radius(.001, .04);
        std::vector<double> coefficients(cells(box));
        for (auto& value : coefficients) value = all_cap ? policy.cap : random(rng);
        Field field(policy, box, std::move(coefficients));
        field.prepare_query_bounds(1);
        PrunedCache cache;
        experiment::FusedWorkspace workspace;
        workspace.reuse_supports = reuse_supports;
        workspace.seeded_selection = seeded_selection;
        workspace.vector_supports = vector_supports;
        for (int trial = 0; trial < 80; ++trial)
        {
            std::vector<Point> points;
            std::vector<double> radii;
            std::vector<std::int64_t> ids;
            const int count = 1 + trial % 67;
            for (int i = 0; i < count; ++i)
            {
                points.push_back({random(rng), random(rng), random(rng)});
                radii.push_back(radius(rng));
                ids.push_back(count - i);
            }
            if (trial % 3 == 0 && count > 1)
            {
                points[1] = points[0];
                radii[1] = radii[0];
            }
            std::vector<Minimum> exact;
            for (int i = 0; i < count; ++i)
            {
                const auto sample = field.sample(points[i]);
                exact.push_back(
                    {sample.value - radii[i], sample.value, std::size_t(i), ids[i], sample.gradient, false});
            }
            std::sort(exact.begin(), exact.end(),
                      [](const auto& a, const auto& b)
                      {
                          return a.clearance != b.clearance
                                     ? a.clearance < b.clearance
                                     : (a.sphere_id != b.sphere_id ? a.sphere_id < b.sphere_id : a.index < b.index);
                      });
            for (int k = 1; k <= 3; ++k)
            {
                for (int pinned = 0; pinned <= std::min(k, count); ++pinned)
                {
                    std::vector<std::size_t> required;
                    for (int at=0; at<pinned; ++at) required.push_back(exact[exact.size()-1-at].index);
                    const auto result = experiment::nearest(field, points, radii, ids, cache, workspace, k, required);
                    require(std::abs(result.minimum.clearance - exact.front().clearance) < 1e-12,
                            "global minimum changed");
                    require(result.size == std::min<std::size_t>(k, points.size()), "nearest count changed");
                    std::vector<std::size_t> expected = required;
                    for (const auto& value : exact)
                        if (expected.size() < std::size_t(k) &&
                            std::find(expected.begin(), expected.end(), value.index) == expected.end())
                            expected.push_back(value.index);
                    for (std::size_t i = 0; i < result.size; ++i)
                    {
                        require(result.selected[i].index == expected[i],
                                "nearest identity or required selection changed");
                        const auto sample = field.sample(points[expected[i]]);
                        require(std::abs(result.selected[i].clearance - (sample.value - radii[expected[i]])) < 1e-12,
                                "selected value changed");
                        for (int a = 0; a < 3; ++a)
                            require(std::abs(result.selected[i].gradient[a] - sample.gradient[a]) < 1e-12,
                                    "selected gradient changed");
                    }
                }
            }
            if (count > 3)
            {
                std::vector<std::size_t> required;
                for (int i = 0; i < 3; ++i) required.push_back(exact[count - 1 - i].index);
                const auto pinned = experiment::nearest(field, points, radii, ids, cache, workspace, 3, required);
                require(pinned.size == 3 && std::abs(pinned.minimum.clearance - exact.front().clearance) < 1e-12,
                        "fully occupied required set hid the global minimum");
                for (int i = 0; i < 3; ++i)
                    require(pinned.selected[i].index == required[i], "fully occupied required set changed");
            }
            const auto gradients = cache.statistics.gradient_queries;
            const auto result = experiment::valueMinimum(field, points, radii, ids, cache);
            require(std::abs(result.clearance - exact.front().clearance) < 1e-12, "value-only minimum changed");
            require(gradients == cache.statistics.gradient_queries, "value-only query evaluated gradient");
            // Dispatch lifetime must not suppress gradients on an ordinary query.
            minimum_pruned_fast(field, points, radii, ids, cache, true, true, false);
            require(cache.statistics.gradient_queries == gradients + 1, "ordinary query dispatch leaked");
        }
        bool rejected = false;
        try
        {
            experiment::nearest(field, {{0, 0, 0}}, {.01}, {0}, cache, workspace, 1, {1});
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        require(rejected, "invalid required sphere accepted");
    }
    void checkTemporal()
    {
        Policy policy(.01, .2, true);
        Box box{{-12, -12, -12}, {12, 12, 12}};
        std::mt19937 rng(91);
        std::uniform_real_distribution<double> random(-.04, .04);
        std::vector<double> coefficients(cells(box));
        for (auto& value : coefficients) value = random(rng);
        Field field(policy, box, coefficients);
        field.prepare_query_bounds(1);
        PrunedCache cache;
        experiment::FusedWorkspace workspace;
        experiment::FusedWorkspace::TemporalCache history;
        workspace.temporal = &history;
        std::vector<Point> points(67);
        std::vector<double> radii(67, .01);
        std::vector<std::int64_t> ids(67);
        for (std::size_t i = 0; i < points.size(); ++i)
        {
            points[i] = {random(rng), random(rng), random(rng)};
            ids[i] = i;
        }
        for (int step = 0; step < 100; ++step)
        {
            if (step > 0)
                for (std::size_t i = 0; i < points.size(); ++i)
                    for (int a = 0; a < 3; ++a) points[i][a] += .0001 * std::sin(step * .1 + i + a);
            if (step == 50) radii[3] += .001;
            std::vector<Minimum> exact;
            for (std::size_t i = 0; i < points.size(); ++i)
            {
                const auto s = field.sample(points[i]);
                exact.push_back({s.value - radii[i], s.value, i, ids[i], s.gradient, false});
            }
            std::sort(exact.begin(), exact.end(),
                      [](const auto& a, const auto& b)
                      { return a.clearance != b.clearance ? a.clearance < b.clearance : a.index < b.index; });
            const auto found = experiment::nearest(field, points, radii, ids, cache, workspace, 3);
            for (int k = 0; k < 3; ++k)
            {
                require(found.selected[k].index == exact[k].index, "temporal nearest identity changed");
                require(std::abs(found.selected[k].clearance - exact[k].clearance) < 1e-12, "temporal value changed");
                for (int a = 0; a < 3; ++a)
                    require(std::abs(found.selected[k].gradient[a] - exact[k].gradient[a]) < 1e-12,
                            "temporal gradient changed");
            }
            const auto minimum = experiment::valueMinimum(field, points, radii, ids, cache, &workspace);
            require(std::abs(minimum.clearance - exact[0].clearance) < 1e-12, "temporal global minimum changed");
        }
        require(history.improved_bounds > 0, "temporal bound was never used");
        for (auto& value : coefficients) value += .03;
        Field replacement(policy, box, coefficients);
        replacement.prepare_query_bounds(1);
        const auto replaced = experiment::valueMinimum(replacement, points, radii, ids, cache, &workspace);
        double exact = INFINITY;
        for (std::size_t i = 0; i < points.size(); ++i)
            exact = std::min(exact, replacement.value(points[i]) - radii[i]);
        require(std::abs(replaced.clearance - exact) < 1e-12, "foreign field history reused");
        bool outside = false;
        points[0] = {2, 0, 0};
        try
        {
            experiment::valueMinimum(field, points, radii, ids, cache, &workspace);
        }
        catch (const std::exception&)
        {
            outside = true;
        }
        require(outside, "temporal history hid unknown field domain");
    }
}  // namespace
int main()
{
    try
    {
        for (bool seeded : {false, true})
            for (bool all_cap : {false, true})
                for (bool supports : {false, true})
                    for (bool vector : {false, true}) check(all_cap, supports, seeded, vector);
        checkTemporal();
        std::exception_ptr errors[2];
        std::thread workers[2];
        for (int i = 0; i < 2; ++i)
            workers[i] = std::thread(
                [&, i]
                {
                    try
                    {
                        check(i != 0, i == 0, i == 0, i == 0);
                    }
                    catch (...)
                    {
                        errors[i] = std::current_exception();
                    }
                });
        for (auto& worker : workers) worker.join();
        for (const auto& error : errors)
            if (error) std::rethrow_exception(error);
        std::cout << "Fused nearest-k, required identities, ties, all-cap, values, gradients and thread-local dispatch "
                     "passed\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
