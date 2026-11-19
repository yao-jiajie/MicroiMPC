#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "bspline.h"
#include "affine_field_bounds.h"

namespace method05::experiment
{
    class CellSupportCache;
    struct NearestResult
    {
        Minimum minimum;
        std::array<Minimum, 3> selected{};
        std::size_t size = 0;
    };
    struct FusedWorkspace
    {
        struct TiledControls { const double* data=nullptr; std::size_t blocks_x=0,blocks_y=0; const unsigned char* cap_tiles=nullptr; };
        const TiledControls* tiled = nullptr;
        const AffineFieldBounds* affine=nullptr;
        // One worker-owned exact coefficient cache, shared by its link queries.
        CellSupportCache* cell_supports = nullptr;
        double cap_value=0;
        std::vector<std::size_t> order;
        std::vector<double> values;
        bool reuse_supports = false;
        bool seeded_selection = false;
        bool witness_seed = false;
        bool single_minimum_seed = false;
        std::array<std::size_t, 3> previous_witnesses{};
        std::size_t previous_witness_count = 0;
        bool vector_supports = false;
        bool prefetch_bounds = false;
        bool lazy_supports = false;
        bool dense_evaluation=false;
        bool vector_gradient=false;
        bool vector_weights=false,prefetch_supports=false,aligned_support_rows=false;
        bool compact_keys=false,ordered_minimum=false;
        bool detail_timing=true;
        std::uint64_t validation_bound_queries=0, validation_bound_certificates=0;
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

    // Immutable coefficients depend on field/view identity and support cell,
    // never on pose, radius or reference. Values/gradients are still evaluated
    // with fresh coordinates. Bounded direct mapping allocates only at setup.
    class CellSupportCache
    {
       public:
        explicit CellSupportCache(std::size_t capacity)
        {
            if (capacity < 32 || capacity > 1024 || (capacity & (capacity - 1)))
                throw std::invalid_argument("cell support cache capacity must be a power of two in 32..1024");
            entries_.resize(capacity);
            valid_.resize(capacity, false);
        }
        void bind(std::uint64_t field, const void* tiled, const void* capped, std::size_t bx, std::size_t by)
        {
            if (field_ == field && tiled_ == tiled && capped_ == capped && bx_ == bx && by_ == by) return;
            if (field_) ++invalidations;
            std::fill(valid_.begin(), valid_.end(), false);
            field_ = field; tiled_ = tiled; capped_ = capped; bx_ = bx; by_ = by;
        }
        const Stencil* find(const Key& key)
        {
            const auto slot = index(key);
            if (valid_[slot] && entries_[slot].first == key) { ++hits; return &entries_[slot]; }
            ++misses;
            return nullptr;
        }
        void store(const Stencil& stencil)
        {
            const auto slot = index(stencil.first);
            entries_[slot] = stencil;
            valid_[slot] = true;
            ++stores;
        }
        std::size_t capacity() const { return entries_.size(); }
        void resetStatistics() { hits = misses = stores = invalidations = 0; }
        std::uint64_t hits = 0, misses = 0, stores = 0, invalidations = 0;
       private:
        std::size_t index(const Key& key) const
        {
            std::uint64_t h = 1469598103934665603ULL;
            for (auto coordinate : key) { h ^= std::uint64_t(coordinate); h *= 1099511628211ULL; }
            h ^= h >> 32;
            return std::size_t(h) & (entries_.size() - 1);
        }
        std::vector<Stencil> entries_;
        std::vector<bool> valid_;
        std::uint64_t field_ = 0;
        const void* tiled_ = nullptr;
        const void* capped_ = nullptr;
        std::size_t bx_ = 0, by_ = 0;
    };
    // Local dispatch into the hash-pinned upstream coarse-bound pass. Each
    // worker owns its workspace. Only selected constraints request derivatives.
    NearestResult nearest(const Field&, const std::vector<Point>&, const std::vector<double>&,
                          const std::vector<std::int64_t>&, PrunedCache&, FusedWorkspace&, int count,
                          const std::vector<std::size_t>& required = {}, bool gradients = true);
    Minimum valueMinimum(const Field&, const std::vector<Point>&, const std::vector<double>&,
                         const std::vector<std::int64_t>&, PrunedCache&, FusedWorkspace* = nullptr);
    // A successful coarse certificate covers every current sphere. Otherwise
    // this returns the original complete, freshly evaluated global minimum.
    double validationClearance(const Field&, const std::vector<Point>&, const std::vector<double>&,
                              const std::vector<std::int64_t>&, PrunedCache&, FusedWorkspace&, double threshold);
    namespace detail
    {
        struct Request
        {
            FusedWorkspace* workspace = nullptr;
            const std::vector<std::size_t>* required = nullptr;
            NearestResult* result = nullptr;
            int count = 0;
            bool gradients = false;
            double validation_threshold = INFINITY;
        };
        extern thread_local Request* active_request;
        extern thread_local bool clock_enabled;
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
