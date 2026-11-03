#include "shua_self_collision.h"
#include "shua_group_query.h"
#include <algorithm>
#include <chrono>

#include <mora/collision/collision_utils.h>

#include <cmath>
#include <set>

namespace microi_mpc::experiment
{
    ShuaSelfCollision::ShuaSelfCollision(const nlohmann::json& model, bool shared) : shared_(shared)
    {
        if (model.at("bodies").size() != 7) throw std::runtime_error("SHUA requires bare C12A plus base");
        for (int link = 0; link < 7; ++link)
        {
            const auto& body = model.at("bodies")[link];
            const std::string name = link ? "link" + std::to_string(link) : "base_link";
            if (body.at("id") != name || body.at("spheres").empty())
                throw std::runtime_error("SHUA sphere link inventory mismatch");
            for (const auto& ball : body.at("spheres"))
            {
                const auto c = ball.at("center_m").get<std::array<double, 3>>();
                Sphere sphere{ball.at("id"), link, ball.at("radius_m"), {c[0], c[1], c[2]}, {}};
                if (sphere.id != static_cast<int>(spheres_.size()) || !sphere.local.allFinite() ||
                    !std::isfinite(sphere.radius) || sphere.radius <= 0 || sphere.radius > 1)
                    throw std::runtime_error("invalid SHUA sphere descriptor");
                spheres_.push_back(sphere);
                if (link == 0) ++fixed_count_;
            }
        }
        if (spheres_.size() != model.at("sphere_count").get<std::size_t>())
            throw std::runtime_error("SHUA sphere count mismatch");
    }

    void ShuaSelfCollision::initialize(const collision::Scene& scene)
    {
        if (environment_ == scene.env.get()) return;
        if (scene.robots.size() != 1 || scene.robot->GetDOF() != 6 || !scene.flange_tools.empty())
            throw std::runtime_error("SHUA requires a bare single six-axis robot");
        std::array<std::vector<mora::ObjectsBaseSharedPtr>, 7> objects;
        for (const auto& object : scene.robot->GetAllColObjectsSharedPtr())
        {
            const auto link = scene.robot->GetLinkIndexFromObject(object.get());
            if (!link || *link >= objects.size()) throw std::runtime_error("unmapped SHUA source collision object");
            objects[*link].push_back(object);
        }
        mora::CollisionConfig config;
        config.calculate_collision = config.calculate_self_collision = true;
        pairs_.clear();
        for (int a = 0; a < 7; ++a)
            for (int b = a + 1; b < 7; ++b)
            {
                std::size_t enabled = 0, total = 0;
                for (const auto& oa : objects[a])
                    for (const auto& ob : objects[b])
                        for (auto* ca : oa->GetCollisionObjects())
                            for (auto* cb : ob->GetCollisionObjects())
                            {
                                ++total;
                                enabled += mora::CanCollide(ca, cb, config);
                            }
                if (!total) throw std::runtime_error("missing SHUA source link geometry");
                if (enabled && enabled != total)
                    throw std::runtime_error("mixed convex-piece responses require finer SHUA grouping");
                if (!enabled) continue;
                Pair pair;
                pair.a = a;
                pair.b = b;
                if (shared_)
                {
                    pairs_.push_back(std::move(pair));
                    continue;
                }
                shua::core::CollisionDescription description;
                description.model_id = 100 * a + b;
                for (int link : {a, b})
                {
                    shua_body_v1 body{};
                    body.id = body.link_id = link;
                    body.node = -1;
                    for (int j = 0; j < 4; ++j) body.transform[5 * j] = 1;
                    description.bodies.push_back(body);
                }
                for (const auto& sphere : spheres_)
                    if (sphere.link == a || sphere.link == b)
                    {
                        shua_sphere_v1 s{};
                        s.id = sphere.id;
                        s.body = sphere.link == a ? 0 : 1;
                        s.radius = static_cast<float>(sphere.radius);
                        for (int d = 0; d < 3; ++d) s.center[d] = sphere.local[d];
                        description.spheres.push_back(s);
                        pair.indices.push_back(sphere.id);
                    }
                shua_pair_v1 p{};
                p.id = description.model_id;
                p.map_id = -1;
                p.body_b = 1;
                p.category = 1;
                description.pairs.push_back(p);
                pair.model = shua::core::CompiledModel({}, description);
                void* context = nullptr;
                shua::core::Check(shua_v1_context_create(pair.model.NativeHandle(), nullptr, 0, 1, &context));
                pair.context = {context, shua_v1_context_destroy};
                pair.centers.resize(3 * pair.indices.size());
                pairs_.push_back(std::move(pair));
            }
        if (pairs_.empty()) throw std::runtime_error("SHUA self-collision response matrix has no enabled pairs");
        shua::core::CollisionDescription all;
        all.model_id = 606;
        for (int link = 0; link < 7; ++link)
        {
            shua_body_v1 body{};
            body.id = body.link_id = link;
            body.node = -1;
            for (int j = 0; j < 4; ++j) body.transform[5 * j] = 1;
            all.bodies.push_back(body);
        }
        for (const auto& sphere : spheres_)
        {
            shua_sphere_v1 ball{};
            ball.id = sphere.id;
            ball.body = sphere.link;
            ball.radius = static_cast<float>(sphere.radius);
            for (int j = 0; j < 3; ++j) ball.center[j] = sphere.local[j];
            all.spheres.push_back(ball);
        }
        for (const auto& pair : pairs_)
        {
            shua_pair_v1 p{};
            p.id = 100 * pair.a + pair.b;
            p.map_id = -1;
            p.body_a = pair.a;
            p.body_b = pair.b;
            p.category = 1;
            all.pairs.push_back(p);
        }
        global_model_ = shua::core::CompiledModel({}, all);
        void* global = nullptr;
        shua::core::Check(shua_v1_context_create(global_model_.NativeHandle(), nullptr, 0, 1, &global));
        global_context_ = {global, shua_v1_context_destroy};
        global_centers_.resize(3 * spheres_.size());
        witnesses_.resize(pairs_.size());
        group_results_.resize(pairs_.size());
        group_seeds_.assign(pairs_.size(), {-1, -1, -1});
        environment_ = scene.env.get();
    }

    void ShuaSelfCollision::place(const std::array<mora::SE3, 7>& poses,
                                   const std::vector<Eigen::Vector3d>* moving_centers)
    {
        const auto started = std::chrono::steady_clock::now();
        if (!environment_) throw std::runtime_error("SHUA self geometry is not initialized");
        if (moving_centers && moving_centers->size() + fixed_count_ != spheres_.size())
            throw std::runtime_error("shared SHUA world center inventory mismatch");
        for (auto& sphere : spheres_)
        {
            sphere.world = moving_centers && sphere.link ? (*moving_centers)[sphere.id - fixed_count_]
                                                         : poses[sphere.link] * sphere.local;
            // Bound the FP32 conversion and distance arithmetic scope. Unknown
            // coordinates fail rather than enlarging the numeric allowance.
            if (!sphere.world.allFinite() || sphere.world.cwiseAbs().maxCoeff() > 2)
                throw std::runtime_error("SHUA center exceeds the audited +/-2 m numeric domain");
        }
        placement_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    }

    void ShuaSelfCollision::pack()
    {
        const auto started = std::chrono::steady_clock::now();
        for (const auto& sphere : spheres_)
            for (int d = 0; d < 3; ++d) global_centers_[3 * sphere.id + d] = static_cast<float>(sphere.world[d]);
        packing_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    }

    double ShuaSelfCollision::minimum(const std::array<mora::SE3, 7>& poses,
                                      const std::vector<Eigen::Vector3d>* moving_centers)
    {
        place(poses, moving_centers);
        pack();
        shua_config_v1 config{};
        config.abi_version = 1;
        config.struct_size = sizeof(config);
        config.calculate_collision = config.calculate_self_collision = config.calculate_distance = 1;
        config.self_distance_threshold = .001;
        shua_result_v1 result{};
        const auto started = std::chrono::steady_clock::now();
        shua::core::Check(shua_v1_query_centers(global_context_.get(), global_centers_.data(), spheres_.size(),
                                               &config, &result, nullptr, 0));
        kernel_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        ++global_queries;
        ++tree_refits;
        checks += result.checks;
        if (!result.coverage_complete || !result.distance_complete || result.status == 2 ||
            !std::isfinite(result.minimum_distance)) throw std::runtime_error("incomplete SHUA global distance");
        const auto a = result.distance_witness.sphere_a, b = result.distance_witness.sphere_b;
        if (a < 0 || b < 0 || a >= static_cast<int64_t>(spheres_.size()) || b >= static_cast<int64_t>(spheres_.size()))
            throw std::runtime_error("invalid SHUA global witness");
        const auto enabled = std::find_if(pairs_.begin(), pairs_.end(), [&](const auto& p) {
            return p.a == spheres_[a].link && p.b == spheres_[b].link;
        });
        const double norm = (spheres_[a].world - spheres_[b].world).norm();
        const double distance = norm - spheres_[a].radius - spheres_[b].radius;
        if (enabled == pairs_.end() || !std::isfinite(norm) || norm < 1e-12 ||
            std::abs(distance - result.minimum_distance) > kDistanceGuardM / 2)
            throw std::runtime_error("unusable SHUA global witness or FP32 discrepancy");
        return distance - kDistanceGuardM;
    }

    const std::vector<ShuaSelfCollision::Witness>& ShuaSelfCollision::query(const std::array<mora::SE3, 7>& poses,
                                                                           const std::vector<Eigen::Vector3d>* moving_centers)
    {
        place(poses, moving_centers);
        if (shared_)
        {
            pack();
            const auto started = std::chrono::steady_clock::now();
            shuaQueryGroups(global_context_.get(), global_centers_, group_results_, group_seeds_);
            kernel_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            ++tree_refits;
            ++group_batches;
        }
        shua_config_v1 config{};
        config.abi_version = 1;
        config.struct_size = sizeof(config);
        config.calculate_collision = config.calculate_self_collision = config.calculate_distance = 1;
        config.self_distance_threshold = .001;
        // Full minimum reductions, no contact truncation and no early exit.
        for (std::size_t k = 0; k < pairs_.size(); ++k)
        {
            auto& pair = pairs_[k];
            shua_result_v1 result{};
            if (shared_) result = group_results_[k];
            else
            {
                const auto packing = std::chrono::steady_clock::now();
                for (std::size_t i = 0; i < pair.indices.size(); ++i)
                    for (int d = 0; d < 3; ++d)
                        pair.centers[3 * i + d] = static_cast<float>(spheres_[pair.indices[i]].world[d]);
                packing_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - packing).count();
                const auto started = std::chrono::steady_clock::now();
                shua::core::Check(shua_v1_query_centers(pair.context.get(), pair.centers.data(), pair.indices.size(),
                                                        &config, &result, nullptr, 0));
                kernel_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
                ++tree_refits;
            }
            ++queries;
            checks += result.checks;
            if (!result.coverage_complete || !result.distance_complete || result.status == 2 ||
                !std::isfinite(result.minimum_distance))
                throw std::runtime_error("SHUA returned incomplete self distance");
            const auto a = result.distance_witness.sphere_a, b = result.distance_witness.sphere_b;
            if (a < 0 || b < 0 || a >= static_cast<int64_t>(spheres_.size()) ||
                b >= static_cast<int64_t>(spheres_.size()) || spheres_[a].link != pair.a || spheres_[b].link != pair.b)
                throw std::runtime_error("SHUA returned an invalid link-pair witness");
            const auto& sa = spheres_[a];
            const auto& sb = spheres_[b];
            const Eigen::Vector3d delta = sa.world - sb.world;
            const double norm = delta.norm(), distance = norm - sa.radius - sb.radius;
            if (!std::isfinite(norm) || norm < 1e-12 ||
                std::abs(distance - result.minimum_distance) > kDistanceGuardM / 2)
                throw std::runtime_error("unusable SHUA direction or FP32 distance discrepancy");
            if (pair.previous_a >= 0 && (pair.previous_a != a || pair.previous_b != b)) ++witness_changes;
            pair.previous_a = a;
            pair.previous_b = b;
            witnesses_[k] = {pair.a,   pair.b,   static_cast<int>(a), static_cast<int>(b), distance - kDistanceGuardM,
                             sa.world, sb.world, delta / norm};
        }
        return witnesses_;
    }

    nlohmann::json ShuaSelfCollision::pairInventory() const
    {
        auto result = nlohmann::json::array();
        for (const auto& pair : pairs_) result.push_back({{"link_a", pair.a}, {"link_b", pair.b}});
        return result;
    }
}  // namespace microi_mpc::experiment
