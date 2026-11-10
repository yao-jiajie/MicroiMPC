// Included inside Field::finish_minimum; coarse keys/bounds and sphere offsets
// are produced by the pinned upstream scalar/SIMD code before this dispatch.
if (auto* request = experiment::detail::active_request; request && request->count > 0)
{
    auto& work = *request->workspace;
    auto& result = *request->result;
    work.order.resize(points.size());
    work.values.assign(points.size(), std::numeric_limits<double>::quiet_NaN());

    const auto bound_less = [&](auto a, auto b) {
        return cache.lower[a] != cache.lower[b] ? cache.lower[a] < cache.lower[b] :
            (ids[a] != ids[b] ? ids[a] < ids[b] : a < b);
    };
    std::iota(work.order.begin(), work.order.end(), 0);
    bool fresh_witness_seed = work.witness_seed && work.seeded_selection &&
        work.previous_witness_count >= static_cast<std::size_t>(request->count);
    for (std::size_t j=0;j<work.previous_witness_count && fresh_witness_seed;++j)
        fresh_witness_seed = work.previous_witnesses[j] < points.size();
    const auto seeds=fresh_witness_seed ? 0 : std::min<std::size_t>(
        work.single_minimum_seed && request->count==1 ? 1 : 4,work.order.size());
    if(work.seeded_selection && !fresh_witness_seed)std::partial_sort(work.order.begin(),work.order.begin()+seeds,work.order.end(),bound_less);
    else if (!work.seeded_selection) std::sort(work.order.begin(),work.order.end(),bound_less);
    std::array<Minimum, 3> best{};
    // At most three required plus three nearest supports. Keep only these
    // already loaded stencils; never grow a full per-sphere support cache.
    std::optional<std::array<Stencil, 6>> saved_supports;
    if (!work.lazy_supports || (work.reuse_supports && request->gradients)) saved_supports.emplace();
    std::array<std::size_t, 6> saved_indices;
    saved_indices.fill(std::numeric_limits<std::size_t>::max());
    std::size_t size = 0, evaluated = 0;
    const auto needed = [&](std::size_t i) {
        for (std::size_t b=0;b<size;++b) if (best[b].index==i) return true;
        return std::find(request->required->begin(),request->required->end(),i)!=request->required->end();
    };
    const auto support_slot = [&](std::size_t i) {
        if (!work.reuse_supports || !request->gradients || !needed(i)) return saved_indices.size();
        for (std::size_t s=0;s<saved_indices.size();++s) if (saved_indices[s]==i) return s;
        for (std::size_t s=0;s<saved_indices.size();++s)
            if (saved_indices[s]==std::numeric_limits<std::size_t>::max() || !needed(saved_indices[s]))
            { saved_indices[s]=i; return s; }
        throw std::runtime_error("fused support cache invariant failed");
    };
    const auto less = [](const Minimum& a, const Minimum& b) {
        return a.clearance != b.clearance ? a.clearance < b.clearance :
            (a.sphere_id != b.sphere_id ? a.sphere_id < b.sphere_id : a.index < b.index);
    };
    const auto accept = [&](std::size_t i, double raw, bool all_cap) {
        if (!std::isfinite(raw)) throw std::overflow_error("Nonfinite fused B-spline value");
        temporal.record(i, raw);
        work.values[i] = raw;

        Minimum value{raw-radii[i], raw, i, ids[i], {}, all_cap};
        if (size < static_cast<std::size_t>(request->count)) best[size++] = value;
        else if (less(value, best[size-1])) best[size-1] = value;
        else return;
        std::sort(best.begin(), best.begin()+size, less);
    };
    const auto scalar = [&](std::size_t i) {
        auto t = Clock::now();
        const auto stencil = field.stencil(compact?field.first(points[i]):cache.keys[i]);
        cache.statistics.support_seconds += elapsed(t);
        t = Clock::now();
        const auto raw = evaluate(field.policy_, points[i], stencil, false).value;
        cache.statistics.value_seconds += elapsed(t);
        accept(i, raw, stencil.active == 0);
        const auto slot=support_slot(i);
        if(slot<saved_indices.size()) (*saved_supports)[slot]=stencil;
        ++evaluated;
    };
    // Required identities participate in the same value cache. They remain
    // installed even when they fall outside the newly nearest three.
    for (const auto i : *request->required)
        if (std::isnan(work.values[i])) scalar(i);
    // Old identities supply only a starting upper bound: values and supports
    // are evaluated again at this pose. Every other sphere still participates
    // in the fresh coarse-bound scan, including equality for stable ties.
    if (fresh_witness_seed)
        for (std::size_t j=0;j<work.previous_witness_count;++j)
        {
            const auto i=work.previous_witnesses[j];
            if (std::isnan(work.values[i])) scalar(i);
        }
    std::size_t cursor = 0;
    bool compacted = !work.seeded_selection;
    while (cursor < work.order.size())
    {
        if (!compacted && cursor >= seeds)
        {
            // Four freshly evaluated supports supply an upper bound for K<=3.
            // Equality stays eligible for stable sphere-ID ties. Only sort the
            // remaining candidates whose coarse bounds can improve that set.
            std::size_t end = cursor;
            for (std::size_t at=cursor; at<work.order.size(); ++at)
                if (std::isnan(work.values[work.order[at]]) &&
                    (size < static_cast<std::size_t>(request->count) ||
                     cache.lower[work.order[at]] <= best[size-1].clearance + 1e-12))
                    work.order[end++] = work.order[at];
            work.order.resize(end);
            std::sort(work.order.begin()+cursor, work.order.end(), bound_less);
            compacted = true;
            if (cursor == end) break;
        }
        const auto i = work.order[cursor];
        if (size == static_cast<std::size_t>(request->count) && cache.lower[i] > best[size-1].clearance + 1e-12) break;
        ++cursor;
        if (!std::isnan(work.values[i])) continue;
        // A value-only minimum needs one fresh upper bound, rather than four
        // initial stencil evaluations. The remaining eligible candidates are
        // still scanned/sorted and evaluated, retaining all equal-value ties.
        if(work.single_minimum_seed && request->count==1 && evaluated==0)
        {scalar(i);continue;}
#ifdef METHOD05_AVX2
        if (simd && Field::simd_available())
        {
            std::size_t indices[4]{i};
            unsigned lanes = 1;
            while (cursor < work.order.size() && lanes < 4)
            {
                const auto next = work.order[cursor];
                if (size == static_cast<std::size_t>(request->count) && cache.lower[next] > best[size-1].clearance + 1e-12) break;
                ++cursor;
                if (std::isnan(work.values[next])) indices[lanes++] = next;
            }
            if (lanes == 4)
            {
                Key keys[4]; Point p[4];
                for (unsigned lane=0; lane<4; ++lane) { keys[lane]=compact?field.first(points[indices[lane]]):cache.keys[indices[lane]]; p[lane]=points[indices[lane]]; }
                auto t = Clock::now();
                PackedStencil packed;
                pack_supports(field.data_,field.bounds_,field.nx_,field.ny_,field.policy_.cap,keys,packed,true);
                cache.statistics.support_seconds += elapsed(t);
                t = Clock::now(); double values[4];
                packed_values(field.policy_,p,packed,values);
                cache.statistics.value_seconds += elapsed(t);
                for (unsigned lane=0;lane<lanes;++lane)
                {
                    accept(indices[lane],values[lane],packed.active[lane]==0);
                    const auto slot=support_slot(indices[lane]);
                    if(slot<saved_indices.size())
                    {
                        auto& s=(*saved_supports)[slot]; s.first=keys[lane]; s.active=packed.active[lane];
                        for(unsigned c=0;c<64;++c) s.deficits[c]=packed.deficits[c][lane];
                    }
                }
                evaluated += lanes;
                cache.statistics.simd_points += lanes;
            }
            else for (unsigned lane=0;lane<lanes;++lane) scalar(indices[lane]);
            continue;
        }
#endif
        scalar(i);
    }
    if (size == 0) throw std::runtime_error("empty fused B-spline reduction");

    result.minimum = best[0];
    result.size = 0;
    for (const auto i : *request->required)
    {
        bool duplicate = false;
        for (std::size_t j=0;j<result.size;++j) duplicate |= result.selected[j].index == i;
        if (duplicate) continue;
        result.selected[result.size++] = {work.values[i]-radii[i],work.values[i],i,ids[i],{},false};
    }
    for (std::size_t b=0;b<size && result.size<static_cast<std::size_t>(request->count);++b)
    {
        bool duplicate = false;
        for (std::size_t j=0;j<result.size;++j) duplicate |= result.selected[j].index == best[b].index;
        if (!duplicate) result.selected[result.size++] = best[b];
    }
    if (request->gradients)
        for (std::size_t j=0;j<result.size;++j)
        {
            auto& value = result.selected[j];
            const auto t = Clock::now();
            if(work.reuse_supports)
            {
                const auto found=std::find(saved_indices.begin(),saved_indices.end(),value.index);
                if(found==saved_indices.end()) throw std::runtime_error("selected support missing");
                const auto& support=(*saved_supports)[found-saved_indices.begin()];
                value.gradient=work.vector_gradient ? vector_gradient_sample(field.policy_,points[value.index],support,false).gradient :
                    evaluate(field.policy_,points[value.index],support,true).gradient;
                value.active_support_all_cap=support.active==0;
                ++cache.statistics.reused_stencils;
            }
            else if(work.vector_gradient)value.gradient=vector_gradient_sample(field.policy_,points[value.index],field.stencil(compact?field.first(points[value.index]):cache.keys[value.index]),false).gradient;
            else value.gradient = field.sample(points[value.index]).gradient;
            cache.statistics.gradient_seconds += elapsed(t);
            ++cache.statistics.gradient_queries;
        }

    cache.statistics.evaluated_spheres += evaluated;
    cache.statistics.pruned_spheres += points.size()-evaluated;
    cache.statistics.refreshed_stencils += evaluated;
    cache.statistics.coefficient_reads += 64*evaluated;
    if (work.witness_seed)
    {
        work.previous_witness_count=size;
        for (std::size_t j=0;j<size;++j) work.previous_witnesses[j]=best[j].index;
    }
    return result.minimum;
}
