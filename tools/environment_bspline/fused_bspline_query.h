#pragma once
#include <array>

#include "bspline.h"

namespace method05::experiment
{
    struct NearestResult
    {
        Minimum minimum;
        std::array<Minimum, 3> selected{};
        std::size_t size = 0;
    };
    struct FusedWorkspace
    {
        std::vector<std::size_t> order;
        std::vector<double> values;
        bool reuse_supports = false;
        bool seeded_selection = false;
        bool vector_supports = false;
        struct TemporalCache
        {
            std::vector<Point> points;
            std::vector<double> radii, lower;
            std::uint64_t field_identity = 0;
            std::uint64_t queries = 0, improved_bounds = 0;
            bool valid = false;
        };
        TemporalCache* temporal = nullptr;
    };
    // Local dispatch into the hash-pinned upstream coarse-bound pass. Each
    // worker owns its workspace. Only selected constraints request derivatives.
    NearestResult nearest(const Field&, const std::vector<Point>&, const std::vector<double>&,
                          const std::vector<std::int64_t>&, PrunedCache&, FusedWorkspace&, int count,
                          const std::vector<std::size_t>& required = {}, bool gradients = true);
    Minimum valueMinimum(const Field&, const std::vector<Point>&, const std::vector<double>&,
                         const std::vector<std::int64_t>&, PrunedCache&, FusedWorkspace* = nullptr);
    namespace detail
    {
        struct Request
        {
            FusedWorkspace* workspace = nullptr;
            const std::vector<std::size_t>* required = nullptr;
            NearestResult* result = nullptr;
            int count = 0;
            bool gradients = false;
        };
        extern thread_local Request* active_request;
        /// Strengthens fresh coarse bounds using global coefficient-difference
        /// derivative bounds. Only exact fresh evaluations may set the winner.
        class TemporalQuery
        {
           public:
            TemporalQuery(const Field&, const std::vector<Point>&, const std::vector<double>&, PrunedCache&,
                          FusedWorkspace*);
            ~TemporalQuery();
            void record(std::size_t, double);

           private:
            FusedWorkspace::TemporalCache* temporal_ = nullptr;
            const std::vector<double>* radii_ = nullptr;
            double guard_ = 0;
            int exceptions_ = 0;
        };
    }  // namespace detail
}  // namespace method05::experiment
