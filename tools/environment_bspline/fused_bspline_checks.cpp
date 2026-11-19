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
    void check(bool all_cap, bool reuse_supports, bool seeded_selection, bool vector_supports, bool lazy_supports = false,
               bool prefetch_bounds = false, bool tiled = false,bool fast=false,bool affine=false,bool ordered=false,bool timing=true,
               bool witness_seed=false,bool single_minimum_seed=false,bool cell_cache=false)
    {
        Policy policy(.01, .2, true);
        Box box{{-12, -12, -12}, {12, 12, 12}};
        std::mt19937 rng(42);
        std::uniform_real_distribution<double> random(-.04, .04), radius(.001, .04);
        std::vector<double> coefficients(cells(box));
        for (auto& value : coefficients) value = all_cap ? policy.cap : random(rng);
        if(fast && !all_cap)for(std::size_t z=0;z<24;++z)for(std::size_t y=0;y<24;++y)for(std::size_t x=8;x<24;++x)
            coefficients[x+24*(y+24*z)]=policy.cap;
        Field field(policy, box, coefficients);
        std::vector<double> tiled_data(coefficients.size());
        for(std::size_t z=0;z<24;++z)for(std::size_t y=0;y<24;++y)for(std::size_t x=0;x<24;++x)
            tiled_data[512*((x>>3)+3*((y>>3)+3*(z>>3)))+(x&7)+8*((y&7)+8*(z&7))]=coefficients[x+24*(y+24*z)];
        experiment::FusedWorkspace::TiledControls view{tiled_data.data(),3,3};
        std::vector<unsigned char> cap_tiles(27,1);
        if(fast){for(std::size_t i=0;i<tiled_data.size();++i)if(tiled_data[i]!=policy.cap)cap_tiles[i/512]=0;view.cap_tiles=cap_tiles.data();}
        field.prepare_query_bounds(1);
        experiment::AffineFieldBounds affine_bounds;
        if(affine)affine_bounds=experiment::buildAffineFieldBounds(tiled_data.data(),3,3,cap_tiles.data(),box,policy.cap,field.query_bounds().arithmetic_guard,policy.h);
        PrunedCache cache;
        experiment::FusedWorkspace workspace;
        experiment::CellSupportCache supports_cache(32);
        workspace.cell_supports = cell_cache ? &supports_cache : nullptr;
        workspace.affine=affine?&affine_bounds:nullptr;
        workspace.compact_keys=affine;workspace.ordered_minimum=ordered;workspace.detail_timing=timing;
        workspace.reuse_supports = reuse_supports;
        workspace.seeded_selection = seeded_selection;
        workspace.witness_seed = witness_seed;
        workspace.single_minimum_seed = single_minimum_seed;
        workspace.vector_supports = vector_supports;
        workspace.lazy_supports = lazy_supports;
        workspace.prefetch_bounds = prefetch_bounds;
        workspace.dense_evaluation=fast;workspace.vector_gradient=fast;
        workspace.cap_value=policy.cap;
        workspace.vector_weights=fast;workspace.prefetch_supports=fast;workspace.aligned_support_rows=fast;
        if(tiled)workspace.tiled=&view;
        std::vector<Point> previous;
        for (int trial = 0; trial < 80; ++trial)
        {
            std::vector<Point> points;
            std::vector<double> radii;
            std::vector<std::int64_t> ids;
            const int count = 1 + trial % 67;
            for (int i = 0; i < count; ++i)
            {
                points.push_back({random(rng), random(rng), random(rng)});
                if(affine && previous.size()==std::size_t(count) && trial%9)
                    for(int axis=0;axis<3;++axis)points.back()[axis]=std::clamp(previous[i][axis]+.00001*std::sin(trial+axis),-.104,.104);
                radii.push_back(radius(rng));
                ids.push_back(count - i);
            }
            if (trial % 3 == 0 && count > 1)
            {
                points[1] = points[0];
                radii[1] = radii[0];
            }
            // Exercise supports crossing every tile face and original domain
            // edge. Ordinary field.sample stays the untiled reference path.
            if(tiled && trial%4==0)
                for(std::size_t i=0;i<points.size();++i)for(int a=0;a<3;++a)
                    points[i][a]=(double(box.lower[a])+double((i+7*a)%21)+1.5)*policy.h;
            previous=points;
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
            const auto result = experiment::valueMinimum(field, points, radii, ids, cache, &workspace);
            if(affine)for(std::size_t i=0;i<points.size();++i)
                require(cache.lower[i] <= field.value(points[i])-radii[i]+1e-14,"affine coarse bound exceeds original field value");
            require(result.sphere_id == exact.front().sphere_id,"value-only witness identity changed");
            require(std::abs(result.clearance - exact.front().clearance) < 1e-12, "value-only minimum changed");
            require(experiment::detail::clock_enabled,"query clock dispatch leaked");
            require(gradients == cache.statistics.gradient_queries, "value-only query evaluated gradient");
            // Dispatch lifetime must not suppress gradients on an ordinary query.
            minimum_pruned_fast(field, points, radii, ids, cache, true, true, false);
            require(cache.statistics.gradient_queries == gradients + 1, "ordinary query dispatch leaked");
        }
        if(!timing)require(cache.statistics.bound_seconds>0,"ordinary query failed to restore its clock");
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
        for(const Point bad : {Point{2,0,0},Point{NAN,0,0},Point{0,INFINITY,0}}) {
            bool outside=false;
            try {experiment::valueMinimum(field, {{0,0,0},bad}, {.01,.01}, {0,1}, cache, &workspace);}
            catch(const std::exception&){outside=true;}
            require(outside,"coarse pruning hid an invalid or outside-domain sphere");
            experiment::valueMinimum(field, {{0,0,0}}, {.01}, {0}, cache, &workspace);
        }
        if (cell_cache) require(supports_cache.hits > 0 && supports_cache.misses > 0,
                                "cell support cache was not exercised");
    }
    void checkCellCacheReplacement()
    {
        for (std::size_t invalid : {0U, 31U, 33U, 2048U})
        {
            bool rejected = false;
            try { experiment::CellSupportCache bad(invalid); }
            catch (const std::invalid_argument&) { rejected = true; }
            require(rejected, "invalid cell cache capacity accepted");
        }
        Policy policy(.01, .2, true);
        Box box{{-12,-12,-12},{12,12,12}};
        Field first(policy, box, std::vector<double>(cells(box), .01));
        Field second(policy, box, std::vector<double>(cells(box), .03));
        first.prepare_query_bounds(1); second.prepare_query_bounds(1);
        experiment::CellSupportCache supports(32);
        experiment::FusedWorkspace work; work.cell_supports = &supports;
        work.ordered_minimum = work.seeded_selection = true;
        PrunedCache cache;
        const std::vector<Point> points{{0,0,0},{.001,.001,.001}};
        const std::vector<double> radii{.001,.001};
        const std::vector<std::int64_t> ids{0,1};
        for (const Field* field : {&first, &first, &second, &second, &first})
        {
            const auto value = experiment::valueMinimum(*field, points, radii, ids, cache, &work);
            require(std::abs(value.clearance - (field->value(points[0]) - .001)) < 1e-12,
                    "cell cache reused another field's coefficients");
        }
        require(supports.invalidations == 2, "cell cache did not bind unique field identity");
        std::vector<double> tiles(cells(box), .01);
        experiment::FusedWorkspace::TiledControls view{tiles.data(),3,3};
        work.tiled = &view;
        require(std::abs(experiment::valueMinimum(first, points, radii, ids, cache, &work).clearance -
                         (first.value(points[0]) - .001)) < 1e-12, "tiled cell cache changed value");
        require(supports.invalidations == 3, "cell cache did not invalidate a changed layout");
        const auto before = supports.hits;
        supports.resetStatistics();
        require(before > 0 && supports.hits == 0, "cell cache counters did not reset");
        experiment::valueMinimum(first, points, radii, ids, cache, &work);
        require(supports.hits > 0, "counter reset discarded warm immutable coefficients");
    }
    void checkValidationBounds()
    {
        Policy policy(.01,.2,true);
        Box box{{-12,-12,-12},{12,12,12}};
        const std::vector<Point> points{{0,0,0},{.02,-.01,.03},{-.02,.01,0}};
        const std::vector<std::int64_t> ids{0,1,2};
        for(double coefficient:{-.01,.005,.03,.2})
        {
            Field field(policy,box,std::vector<double>(cells(box),coefficient));
            field.prepare_query_bounds(1);
            experiment::FusedWorkspace work;work.ordered_minimum=work.seeded_selection=true;
            PrunedCache cache;
            for(double radius:{.001,.005,.015,.03})
            {
                const std::vector<double> radii(points.size(),radius);
                const auto exact=experiment::valueMinimum(field,points,radii,ids,cache,&work).clearance;
                const double bounded=experiment::validationClearance(field,points,radii,ids,cache,work,1e-6);
                require(bounded<=exact+1e-12,"environment certificate overestimated clearance");
                require((bounded>=-1e-5)==(exact>=-1e-5),"environment certificate changed acceptance");
                if(exact<=0)require(bounded==exact,"uncertain or unsafe geometry skipped exact reduction");
            }
            auto outside=points;outside[1]={2,0,0};bool rejected=false;
            try {experiment::validationClearance(field,outside,std::vector<double>(3,.001),ids,cache,work,1e-6);}
            catch(const std::exception&){rejected=true;}
            require(rejected,"positive threshold hid an outside-domain sphere");
        }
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
                    for (bool vector : {false, true})
                        for (bool lazy : {false,true})
                            for (bool prefetch : {false,true})
                                for(bool tiled : {false,true}) check(all_cap, supports, seeded, vector, lazy, prefetch,tiled);
        for(bool cap : {false,true})for(bool supports : {false,true})
            for(bool ordered : {false,true})check(cap,supports,true,true,true,true,true,true,true,ordered);
        for(bool cap : {false,true})check(cap,true,true,true,true,true,true,true,true,true,false);
        for(bool cap : {false,true})for(bool ordered : {false,true})
            check(cap,true,true,true,true,true,true,true,true,ordered,false,true);
        for(bool cap : {false,true})for(bool ordered : {false,true})
            check(cap,true,true,true,true,true,true,true,true,ordered,false,false,true);
        for (bool cap : {false,true}) for (bool tiled : {false,true}) for (bool vector : {false,true})
            check(cap,true,true,vector,true,false,tiled,true,false,true,false,true,false,true);
        checkCellCacheReplacement();
        checkTemporal();
        checkValidationBounds();
        std::exception_ptr errors[2];
        std::thread workers[2];
        for (int i = 0; i < 2; ++i)
            workers[i] = std::thread(
                [&, i]
                {
                    try
                    {
                        check(i != 0, i == 0, i == 0, i == 0, true, true, true,false,false,false,true,false,false,true);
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
