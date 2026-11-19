#pragma once

#include <microi_mpc/collision/scene_loader.h>

#include <array>
#include <memory>
#include <nlohmann/json.hpp>
#include <shua/core.hpp>
#include <vector>
#include "shua_sphere_bounds.h"

namespace microi_mpc::experiment
{
    /// Isolated CPU experiment: one complete SHUA reduction per enabled link pair.
    class ShuaSelfCollision
    {
       public:
        // Engineering allowance for FP32 centers/radii, arithmetic and witness
        // selection within the explicitly bounded coordinate range. Audited
        // against double enumeration; not an interval arithmetic certificate.
        static constexpr double kDistanceGuardM = 1e-5;
        struct Witness
        {
            int link_a = -1, link_b = -1, sphere_a = -1, sphere_b = -1;
            double distance = 0;
            Eigen::Vector3d center_a, center_b, normal;
        };
        explicit ShuaSelfCollision(const nlohmann::json& model, bool shared = true, bool minimum_kernel = false,
                                   bool paired_bounds = false, bool scalar_refit = false,
                                   bool sah_bvh = false, bool sphere_bounds=false);
        void initialize(const collision::Scene&);
        const std::vector<Witness>& query(const std::array<mora::SE3, 7>&,
                                          const std::vector<Eigen::Vector3d>* moving_centers = nullptr);
        double minimum(const std::array<mora::SE3, 7>&,
                         const std::vector<Eigen::Vector3d>* moving_centers = nullptr,
                         bool validation_bound = false);
        std::size_t pairCount() const noexcept { return pairs_.size(); }
        bool sharesGeometry() const noexcept { return shared_; }
        nlohmann::json pairInventory() const;
        std::uint64_t queries = 0, checks = 0, witness_changes = 0;
        std::uint64_t global_queries = 0;
        std::uint64_t validation_bound_queries = 0, validation_bound_certificates = 0;
        std::uint64_t tree_refits = 0, group_batches = 0;
        double placement_seconds = 0, packing_seconds = 0, kernel_seconds = 0;
        SelfSphereBounds sphere_bounds;
        bool fused_centers = false;

       private:
        struct Sphere
        {
            int id, link;
            double radius;
            Eigen::Vector3d local, world;
        };
        struct Pair
        {
            int a, b;
            shua::core::CompiledModel model;
            std::shared_ptr<void> context;
            std::vector<int> indices;
            std::vector<float> centers;
            int previous_a = -1, previous_b = -1;
        };
        std::vector<Sphere> spheres_;
        std::vector<Pair> pairs_;
        std::vector<Witness> witnesses_;
        shua::core::CompiledModel global_model_;
        std::shared_ptr<void> global_context_;
        std::vector<float> global_centers_;
        const std::vector<Eigen::Vector3d>* borrowed_centers_ = nullptr;
        const Eigen::Vector3d& worldCenter(std::size_t id) const;
        void place(const std::array<mora::SE3, 7>&, const std::vector<Eigen::Vector3d>*);
        void pack();
        bool shared_;
        bool minimum_kernel_;
        bool paired_bounds_;
        bool scalar_refit_;
        bool sah_bvh_;
        bool sphere_bounds_;
        std::array<RigidFrame,7> queryFrames(const std::array<mora::SE3,7>&) const;
        std::size_t fixed_count_ = 0;
        std::vector<shua_result_v1> group_results_;
        std::vector<std::array<int, 3>> group_seeds_;
        const mora::PlanEnvironment* environment_ = nullptr;
    };
}  // namespace microi_mpc::experiment
