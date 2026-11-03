#include <microi_mpc/collision/collision_query.h>
#include <mora/collision/collision_utils.h>
#include <shua/core.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <set>
#include <vector>
using namespace microi_mpc;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
template <class T>
T checked(Result<T> r)
{
    if (!r) throw std::runtime_error(r.message);
    return std::move(r.value);
}
void checked(Result<void> r)
{
    if (!r) throw std::runtime_error(r.message);
}
void shua(int rc)
{
    if (rc) throw std::runtime_error(shua_v1_error());
}
Json read(const std::string& p)
{
    Json j;
    std::ifstream(p) >> j;
    return j;
}
double us(Clock::time_point t) { return std::chrono::duration<double, std::micro>(Clock::now() - t).count(); }
Json timing(std::vector<double> t)
{
    std::sort(t.begin(), t.end());
    double sum = 0;
    for (double x : t) sum += x;
    return {{"samples", t.size()},
            {"mean_us", sum / t.size()},
            {"p50_us", t[t.size() / 2]},
            {"p99_us", t[std::size_t(.99 * (t.size() - 1))]},
            {"maximum_us", t.back()}};
}
int main(int argc, char** argv)
{
    try
    {
        if (argc != 3) throw std::runtime_error("Usage: shua_self_probe OUTPUT_JSON BINDING_MANIFEST");
        const auto binding = read(argv[2]);
        const auto asset = read(binding.at("sphere_model"));
        const auto states =
            read((std::filesystem::path(binding.at("query_cache_directory").get<std::string>()) / "q_states.json")
                     .string())
                .at("q_rad");
        if (asset.at("bodies").size() != 7) throw std::runtime_error("probe requires the bare C12A plus base");
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        auto scene = checked(collision::SceneLoader::load(
            std::filesystem::path(binding.at("scene").get<std::string>()).parent_path().string(), 0, options));
        collision::CollisionQuery query;
        collision::CollisionQuery::Config cfg;
        cfg.max_rows = cfg.max_rows_per_group = 4096;
        cfg.self_activation_distance_m = .020;
        checked(query.initialize(std::move(scene), cfg));
        checked(query.enableKinematicsReuse(true));
        const auto robot = query.scene().robot;
        std::vector<mora::ObjectsBaseSharedPtr> objects[7];
        for (const auto& object : robot->GetAllColObjectsSharedPtr())
        {
            auto index = robot->GetLinkIndexFromObject(object.get());
            if (index && *index < 7) objects[*index].push_back(object);
        }
        mora::CollisionConfig mc;
        mc.calculate_collision = true;
        mc.calculate_self_collision = true;
        std::vector<shua_pair_v1> pairs;
        Json pair_info = Json::array();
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
                                enabled += mora::CanCollide(ca, cb, mc);
                            }
                if (!total) throw std::runtime_error("missing link collision geometry");
                if (enabled && enabled != total)
                    throw std::runtime_error("mixed per-piece response requires finer SHUA body groups");
                pair_info.push_back(
                    {{"link_a", a}, {"link_b", b}, {"enabled_piece_pairs", enabled}, {"total_piece_pairs", total}});
                if (enabled)
                {
                    shua_pair_v1 p{};
                    p.id = 100 * a + b;
                    p.map_id = -1;
                    p.body_a = a;
                    p.body_b = b;
                    p.kind = 0;
                    p.category = 1;
                    pairs.push_back(p);
                }
            }
        std::vector<shua_body_v1> bodies;
        std::vector<shua_sphere_v1> spheres;
        std::vector<int> links;
        std::vector<Eigen::Vector3d> local;
        std::vector<double> radius;
        for (std::size_t b = 0; b < asset.at("bodies").size(); ++b)
        {
            const std::string expected = b == 0 ? "base_link" : "link" + std::to_string(b);
            if (asset.at("bodies")[b].at("id") != expected)
                throw std::runtime_error("sphere-body order differs from MORA link indices");
            shua_body_v1 body{};
            body.id = body.link_id = b;
            body.robot_id = 0;
            body.node = -1;
            for (int k = 0; k < 4; ++k) body.transform[5 * k] = 1;
            bodies.push_back(body);
            for (const auto& ball : asset.at("bodies")[b].at("spheres"))
            {
                shua_sphere_v1 s{};
                s.id = spheres.size();
                s.body = b;
                s.radius = ball.at("radius_m");
                Eigen::Vector3d center;
                for (int k = 0; k < 3; ++k) s.center[k] = center[k] = ball.at("center_m")[k];
                spheres.push_back(s);
                links.push_back(b);
                local.push_back(center);
                radius.push_back(ball.at("radius_m"));
            }
        }
        shua_model_desc_v1 desc{};
        desc.abi_version = 1;
        desc.struct_size = sizeof(desc);
        desc.model_id = asset.at("sphere_count");
        desc.revision = 1;
        for (int k = 0; k < 4; ++k) desc.base[5 * k] = 1;
        desc.bodies = bodies.data();
        desc.body_count = bodies.size();
        desc.spheres = spheres.data();
        desc.sphere_count = spheres.size();
        desc.pairs = pairs.data();
        desc.pair_count = pairs.size();
        void* model = nullptr;
        void* context = nullptr;
        shua(shua_v1_compile(&desc, &model));
        shua(shua_v1_context_create(model, nullptr, 0, 1, &context));
        shua_config_v1 sc{};
        sc.abi_version = 1;
        sc.struct_size = sizeof(sc);
        sc.calculate_collision = sc.calculate_self_collision = sc.calculate_distance = 1;
        sc.self_distance_threshold = .001;
        sc.compute_distance_early_exit = 0;
        std::vector<std::vector<float>> points;
        std::vector<JointPosition> poses;
        Json cases = Json::array();
        double maximum_error = 0;
        std::uint64_t violations = 0;
        std::vector<cbf::CbfRow> rows;
        for (std::size_t k = 0; k < states.size(); ++k)
        {
            JointPosition q{};
            for (int a = 0; a < 6; ++a) q[a] = states[k][a];
            poses.push_back(q);
            checked(query.setJointPosition(q));
            mora::SE3 frames[7];
            for (int a = 0; a < 7; ++a) frames[a] = checked(query.linkPose(q, a));
            std::vector<float> xyz(3 * spheres.size());
            for (std::size_t i = 0; i < spheres.size(); ++i)
            {
                const Eigen::Vector3d p = frames[links[i]] * local[i];
                for (int a = 0; a < 3; ++a) xyz[3 * i + a] = p[a];
            }
            points.push_back(std::move(xyz));
            shua_result_v1 result{};
            shua(shua_v1_query_centers(context, points.back().data(), spheres.size(), &sc, &result, nullptr, 0));
            if (!result.distance_complete || !result.coverage_complete || result.status == 2)
                throw std::runtime_error("incomplete SHUA distance");
            double exact = INFINITY;
            std::int64_t winner_a = -1, winner_b = -1;
            std::uint64_t nearby_count = 0;
            for (const auto& pair : pairs)
                for (std::size_t a = 0; a < spheres.size(); ++a)
                    if (links[a] == pair.body_a)
                        for (std::size_t b = 0; b < spheres.size(); ++b)
                            if (links[b] == pair.body_b)
                            {
                                double squared = 0;
                                for (int d = 0; d < 3; ++d)
                                {
                                    const double delta = double(points.back()[3 * a + d]) - points.back()[3 * b + d];
                                    squared += delta * delta;
                                }
                                const double distance = std::sqrt(squared) - spheres[a].radius - spheres[b].radius;
                                nearby_count += distance <= .020;
                                if (distance < exact)
                                {
                                    exact = distance;
                                    winner_a = a;
                                    winner_b = b;
                                }
                            }
            maximum_error = std::max(maximum_error, std::abs(result.minimum_distance - exact));
            std::vector<shua_contact_v1> near_contacts(8192);
            auto near_cfg = sc;
            near_cfg.calculate_contacts = 1;
            near_cfg.self_distance_threshold = .020;
            near_cfg.num_max_contacts = near_contacts.size();
            shua_result_v1 near_result{};
            shua(shua_v1_query_centers(context, points.back().data(), spheres.size(), &near_cfg, &near_result,
                                       near_contacts.data(), near_contacts.size()));
            if (!near_result.contacts_complete || !near_result.coverage_complete || !near_result.distance_complete ||
                near_result.contact_count != nearby_count)
                throw std::runtime_error("proximity contact count disagrees with exhaustive enumeration");
            std::set<std::pair<std::int64_t, std::int64_t>> near_body_pairs;
            for (std::size_t i = 0; i < near_result.contact_count; ++i)
                near_body_pairs.emplace(near_contacts[i].witness.body_a, near_contacts[i].witness.body_b);
            checked(query.queryCbfRows(q, rows, false, collision::QueryScope::kSelfOnly));
            double mora_minimum = INFINITY;
            for (const auto& row : rows) mora_minimum = std::min(mora_minimum, row.h + .001);
            violations += result.minimum_distance < .001;
            cases.push_back(
                {{"state_index", k},
                 {"shua_distance_m", result.minimum_distance},
                 {"double_enumeration_m", exact},
                 {"mora_minimum_within_20mm_m", std::isfinite(mora_minimum) ? Json(mora_minimum) : Json(nullptr)},
                 {"shua_witness_a", result.distance_witness.sphere_a},
                 {"shua_witness_b", result.distance_witness.sphere_b},
                 {"body_a", result.distance_witness.body_a},
                 {"body_b", result.distance_witness.body_b},
                 {"checks", result.checks},
                 {"contacts_within_20mm", near_result.contact_count},
                 {"contact_body_pairs", near_body_pairs}});
        }
        if (maximum_error > 2e-6) throw std::runtime_error("SHUA/enumeration disagreement");
        std::vector<double> shua_times, mora_times, contacts_times;
        std::uint64_t sum_checks = 0, sum_contacts = 0, max_contacts = 0;
        std::vector<shua_contact_v1> contacts(8192);
        auto contact_cfg = sc;
        contact_cfg.calculate_contacts = 1;
        contact_cfg.self_distance_threshold = .020;
        contact_cfg.num_max_contacts = contacts.size();
        for (int repeat = 0; repeat < 100; ++repeat)
            for (std::size_t k = 0; k < poses.size(); ++k)
            {
                shua_result_v1 result{};
                auto a = Clock::now();
                shua(shua_v1_query_centers(context, points[k].data(), spheres.size(), &sc, &result, nullptr, 0));
                shua_times.push_back(us(a));
                sum_checks += result.checks;
                a = Clock::now();
                shua(shua_v1_query_centers(context, points[k].data(), spheres.size(), &contact_cfg, &result,
                                           contacts.data(), contacts.size()));
                contacts_times.push_back(us(a));
                sum_contacts += result.contact_count;
                max_contacts = std::max(max_contacts, result.contact_count);
                if (!result.contacts_complete || !result.distance_complete || !result.coverage_complete ||
                    result.status == 2)
                    throw std::runtime_error("incomplete SHUA proximity contacts");
                a = Clock::now();
                checked(query.queryCbfRows(poses[k], rows, false, collision::QueryScope::kSelfOnly));
                mora_times.push_back(us(a));
            }
        Json out = {{"scope",
                     "offline serial probe on 65 synthetic interpolated poses; precomputed MORA centers; no controller "
                     "changes or hardware sends"},
                    {"sphere_count", spheres.size()},
                    {"enabled_body_pair_count", pairs.size()},
                    {"mora_pair_rules", pair_info},
                    {"shua_timing", timing(shua_times)},
                    {"shua_20mm_contacts_timing", timing(contacts_times)},
                    {"mean_contacts_within_20mm", double(sum_contacts) / shua_times.size()},
                    {"maximum_contacts_within_20mm", max_contacts},
                    {"mora_cbf_timing", timing(mora_times)},
                    {"timing_comparability",
                     "Both SHUA modes exclude FK/Jacobians/CBF rows; MORA includes pose update and self CBF rows; not "
                     "an end-to-end speedup"},
                    {"fp32_against_double_enumeration_max_error_m", maximum_error},
                    {"poses_below_1mm_self_clearance", violations},
                    {"mean_shua_sphere_checks", double(sum_checks) / shua_times.size()},
                    {"cases", cases}};
        std::ofstream(argv[1]) << out.dump(2) << '\n';
        std::cout << out.at("shua_timing") << '\n' << out.at("mora_cbf_timing") << '\n';
        shua_v1_context_destroy(context);
        shua_v1_model_destroy(model);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
