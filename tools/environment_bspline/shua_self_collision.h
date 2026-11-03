#pragma once

#include <microi_mpc/collision/scene_loader.h>

#include <array>
#include <memory>
#include <nlohmann/json.hpp>
#include <shua/core.hpp>
#include <vector>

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
        explicit ShuaSelfCollision(const nlohmann::json& model, bool shared = true);
        void initialize(const collision::Scene&);
        const std::vector<Witness>& query(const std::array<mora::SE3, 7>&,
                                          const std::vector<Eigen::Vector3d>* moving_centers = nullptr);
        double minimum(const std::array<mora::SE3, 7>&,
                         const std::vector<Eigen::Vector3d>* moving_centers = nullptr);
        std::size_t pairCount() const noexcept { return pairs_.size(); }
        bool sharesGeometry() const noexcept { return shared_; }
        nlohmann::json pairInventory() const;
        std::uint64_t queries = 0, checks = 0, witness_changes = 0;
        std::uint64_t global_queries = 0;
        std::uint64_t tree_refits = 0, group_batches = 0;
        double placement_seconds = 0, packing_seconds = 0, kernel_seconds = 0;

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
        void place(const std::array<mora::SE3, 7>&, const std::vector<Eigen::Vector3d>*);
        void pack();
        bool shared_;
        std::size_t fixed_count_ = 0;
        std::vector<shua_result_v1> group_results_;
        std::vector<std::array<int, 3>> group_seeds_;
        const mora::PlanEnvironment* environment_ = nullptr;
    };
}  // namespace microi_mpc::experiment
