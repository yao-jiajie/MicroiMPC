#include "fused_bspline_query.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

namespace method05::experiment
{
    thread_local detail::Request* detail::active_request = nullptr;
    thread_local bool detail::clock_enabled = true;
    detail::TemporalQuery::TemporalQuery(const Field& field, const std::vector<Point>& points,
                                         const std::vector<double>& radii, PrunedCache& cache, FusedWorkspace* work)
    {
        if (!work || !work->temporal) return;
        temporal_ = work->temporal;
        radii_ = &radii;
        exceptions_ = std::uncaught_exceptions();
        const auto& bound = field.query_bounds();
        // Additional engineering allowance on top of the restored coefficient
        // audit. This is not an interval-arithmetic certificate.
        guard_ = 1e-9 + 8 * bound.arithmetic_guard;
        if (temporal_->valid && temporal_->field_identity == cache.offset_field_identity &&
            temporal_->points.size() == points.size() && temporal_->radii == radii)
        {
            ++temporal_->queries;
            for (std::size_t i = 0; i < points.size(); ++i)
            {
                double movement = 0;
                for (int a = 0; a < 3; ++a)
                    movement += bound.adjacent_difference[a] / field.policy().h *
                                std::abs(points[i][a] - temporal_->points[i][a]);
                const double lower = temporal_->lower[i] - movement - guard_;
                if (std::isfinite(lower) && lower > cache.lower[i])
                {
                    cache.lower[i] = lower;
                    ++temporal_->improved_bounds;
                }
            }
        }
        temporal_->points = points;
        temporal_->radii = radii;
        temporal_->lower = cache.lower;
        temporal_->field_identity = cache.offset_field_identity;
        temporal_->valid = true;
    }
    detail::TemporalQuery::~TemporalQuery()
    {
        if (temporal_ && std::uncaught_exceptions() != exceptions_) temporal_->valid = false;
    }
    void detail::TemporalQuery::record(std::size_t index, double value)
    {
        if (temporal_ && std::isfinite(value))
            temporal_->lower[index] = std::max(temporal_->lower[index], value - (*radii_)[index] - guard_);
    }
    namespace
    {
        struct Dispatch
        {
            detail::Request* previous;
            bool previous_clock;
            explicit Dispatch(detail::Request& r) : previous(detail::active_request),previous_clock(detail::clock_enabled) {
                detail::active_request=&r;detail::clock_enabled=!r.workspace || r.workspace->detail_timing;
            }
            ~Dispatch() { detail::active_request = previous;detail::clock_enabled=previous_clock; }
        };
    }  // namespace
    NearestResult nearest(const Field& f, const std::vector<Point>& p, const std::vector<double>& radii,
                          const std::vector<std::int64_t>& ids, PrunedCache& cache, FusedWorkspace& workspace,
                          int count, const std::vector<std::size_t>& required, bool gradients)
    {
        if (count < 1 || count > 3 || required.size() > static_cast<std::size_t>(count))
            throw std::invalid_argument("fused nearest query requires 1..3 rows and bounded required identities");
        for (const auto i : required)
            if (i >= p.size()) throw std::invalid_argument("required sphere index outside query");
        NearestResult result;
        detail::Request request{&workspace, &required, &result, count, gradients};
        Dispatch dispatch(request);
        result.minimum = minimum_pruned_fast(f, p, radii, ids, cache, true, true, workspace.compact_keys);
        return result;
    }
    Minimum valueMinimum(const Field& f, const std::vector<Point>& p, const std::vector<double>& radii,
                         const std::vector<std::int64_t>& ids, PrunedCache& cache, FusedWorkspace* work)
    {
        detail::Request request;
        request.workspace = work;
        NearestResult result;const std::vector<std::size_t> required;
        if(work && work->ordered_minimum){request.count=1;request.result=&result;request.required=&required;}
        Dispatch dispatch(request);
        return minimum_pruned_fast(f, p, radii, ids, cache, true, true, work && work->compact_keys);
    }
    double validationClearance(const Field& f, const std::vector<Point>& p, const std::vector<double>& radii,
                              const std::vector<std::int64_t>& ids, PrunedCache& cache, FusedWorkspace& work,
                              double threshold)
    {
        if(!std::isfinite(threshold) || threshold<0)throw std::invalid_argument("invalid validation clearance threshold");
        detail::Request request;
        NearestResult result; const std::vector<std::size_t> required;
        request.workspace=&work;request.validation_threshold=threshold;
        if(work.ordered_minimum){request.count=1;request.result=&result;request.required=&required;}
        ++work.validation_bound_queries;
        Dispatch dispatch(request);
        return minimum_pruned_fast(f,p,radii,ids,cache,true,true,work.compact_keys).clearance;
    }
}  // namespace method05::experiment
