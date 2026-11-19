#include "hpipm_initialization_variants.h"
#include <microi_mpc/mpc/hpipm_solver.h>
#include <microi_mpc/reference/mir_p2p.h>
#include <microi_mpc/runtime/microi_mpc_runtime.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <mora/common/logger_helper.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <unordered_map>
#include <time.h>

#include "experimental_bspline_provider.h"
#include "self_pair_key.h"
#include "hpipm_replay_json.h"
#include "shua_self_collision.h"
#include "query_thread_stats.h"

using namespace microi_mpc;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
namespace
{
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
    JointPosition joint(const Json& j)
    {
        JointPosition q{};
        for (int a = 0; a < 6; ++a) q[a] = j[a];
        return q;
    }
    Json array(const JointPosition& q) { return std::vector<double>(q.begin(), q.begin() + 6); }
    double milliseconds(Clock::time_point t)
    {
        return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
    }
    double threadCpuSeconds()
    {
        timespec value{};
        if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value)) throw std::runtime_error("thread CPU clock failed");
        return value.tv_sec + value.tv_nsec * 1e-9;
    }
    Json stats(std::vector<double> v)
    {
        if (v.empty()) return nullptr;
        std::sort(v.begin(), v.end());
        double sum = 0;
        for (auto x : v) sum += x;
        auto p = [&](double q) { return v[std::size_t(q * (v.size() - 1))]; };
        return {{"samples", v.size()}, {"mean_ms", sum / v.size()}, {"p50_ms", p(.5)},
                {"p95_ms", p(.95)},    {"p99_ms", p(.99)},          {"max_ms", v.back()}};
    }
    collision::CollisionQuery::Config collisionConfig(const Json& request)
    {
        collision::CollisionQuery::Config c;
        c.safe_distance_m = request.at("safe_distance_m");
        c.activation_distance_m = .060;
        c.self_activation_distance_m = .020;
        c.max_rows = c.max_rows_per_group = 4096;
        return c;
    }
    std::unique_ptr<MicroiMPC> stream(const Json& r, int horizon, std::shared_ptr<experiment::BsplineProvider> provider)
    {
        auto s = std::make_unique<MicroiMPC>();
        checked(s->loadRobotModel(r.at("arm_urdf")));
        MicroiMPCConfig c;
        c.control_period = c.mpc.dt = .016;
        c.reference_strategy = reference::ReferenceStrategy::kMir;
        c.mir.mode = reference::MirTrackingMode::kDirect;
        c.mpc.qp_backend = mpc::QpBackend::kHpipm;
        c.mpc.horizon = horizon;
        c.mpc.weight_tracking = 20;
        c.mpc.weight_track_velocity = 2;
        c.mpc.weight_track_acceleration = .5;
        c.mpc.weight_track_jerk = .1;
        c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1e-6;
        c.mpc.max_solver_iterations = 30;
        c.mpc.hpipm_riccati_algorithm = r.value("hpipm_riccati_algorithm", -1);
        c.mpc.hpipm_condensed_horizon = r.value("hpipm_condensed_horizon", 0);
        c.mpc.hpipm_mu0 = r.value("hpipm_mu0", 0.);
        c.mpc.hpipm_split_step = r.value("hpipm_split_step", -1);
        c.mpc.hpipm_dual_warm_start = r.value("hpipm_dual_warm_start", false);
        c.mpc.hpipm_hot_start = r.value("hpipm_hot_start", false);
        c.mpc.hpipm_state_scaling = r.value("hpipm_state_scaling", false);
        c.mpc.hpipm_reachable_screening = r.value("hpipm_reachable_screening", false);
        c.mpc.hpipm_constraint_generation = provider && r.value("hpipm_constraint_generation", false);
        c.mpc.hpipm_reference_row_hint = provider && r.value("hpipm_reference_row_hint", false);
        c.mpc.hpipm_constraint_margin_m = r.value("hpipm_constraint_margin_m", .005);
        c.mpc.hpipm_lqr_row_hint = provider && r.value("hpipm_lqr_row_hint", false);
        c.mpc.hpipm_constraint_max_refinements = r.value("hpipm_constraint_max_refinements", 1);
        c.mpc.hpipm_optimality_screening = provider && r.value("hpipm_optimality_screening", false);
        c.cbf.enabled = c.cbf.prediction.enabled = true;
        c.cbf.max_rows = provider ? r.value("bspline_row_capacity", 64) : r.value("baseline_row_capacity", 200);
        c.cbf.prediction.segment_samples = 4;
        c.cbf.prediction.early_accept = provider && r.value("early_accept", false);
        c.cbf.prediction.compact_qp = provider && r.value("compact_qp", false);
        c.cbf.prediction.feasibility_recovery = provider && r.value("feasibility_recovery", false);
        c.collision = collisionConfig(r);
        checked(s->configure(c));
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        checked(s->loadScene(r.at("scene_dir"), options));
        if (provider)
            checked(s->setPredictionGeometryProvider(provider, collision::PredictionGeometryValidation::kProvider));
        s->reset(joint(r.at("start")));
        checked(s->updateTarget(joint(r.at("goal"))));
        return s;
    }
    Json audit(const Json& r)
    {
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        collision::CollisionQuery original;
        checked(original.initialize(checked(collision::SceneLoader::load(r.at("scene_dir"), 0, options)),
                                    collisionConfig(r)));
        experiment::BsplineProvider filtered(r, true), full(r, false);
        std::vector<cbf::CbfRow> a, b;
        const auto start = joint(r.at("start")), goal = joint(r.at("goal"));
        Json manifest, model;
        std::ifstream(r.at("manifest").get<std::string>()) >> manifest;
        std::ifstream(std::filesystem::path(r.at("repo_root").get<std::string>()) /
                      manifest.at("sphere_model").get<std::string>()) >>
            model;
        const auto sphere_count = model.at("sphere_count").get<std::size_t>();
        std::vector<std::size_t> moving_indices;
        std::size_t sphere_index = 0;
        for (const auto& body : model.at("bodies"))
            for (const auto& sphere : body.at("spheres"))
            {
                if (body.at("id") != "base_link") moving_indices.push_back(sphere_index);
                ++sphere_index;
            }
        if (sphere_index != sphere_count || moving_indices.size() != full.centers().size() ||
            manifest.at("synthetic_q_states") != 65 || manifest.at("sphere_query_points") != 65 * sphere_count)
            throw std::runtime_error("reference world-point inventory disagrees with the sphere binding");
        std::vector<double> reference_points(65 * sphere_count * 3);
        std::ifstream reference_file(r.at("reference_points_binary").get<std::string>(), std::ios::binary);
        if (!reference_file.read(reinterpret_cast<char*>(reference_points.data()),
                                 reference_points.size() * sizeof(double)))
            throw std::runtime_error("reference world-point input failed");
        double frame_error = 0;
        std::uint64_t inspected = 0, omitted = 0;
        double max_lower_error = 0, minimum_redundancy = INFINITY, proxy_goal = INFINITY;
        Json configuration_clearances = Json::array();
        for (int k = 0; k < 65; ++k)
        {
            JointPosition q{};
            for (int j = 0; j < 6; ++j) q[j] = start[j] + (goal[j] - start[j]) * k / 64.;
            for (double radius : {0., .001, .01, .1})
            {
                JointPosition extent{};
                for (int j = 0; j < 6; ++j) extent[j] = radius * (1 + j * .1);
                checked(filtered.query(original, q, extent, a));
                const double lower = filtered.statistics().at("last_environment_lower_m");
                checked(full.query(original, q, extent, b));
                const double exact = full.statistics().at("last_environment_lower_m");
                if (radius == 0)
                    configuration_clearances.push_back({{"fraction", k / 64.}, {"environment_h_m", exact}});
                for (std::size_t i = 0; i < full.centers().size(); ++i)
                    for (int axis = 0; axis < 3; ++axis)
                        frame_error = std::max(
                            frame_error, std::abs(full.centers()[i][axis] -
                                                  reference_points[(k * sphere_count + moving_indices[i]) * 3 + axis]));
                if (k == 64) proxy_goal = exact;
                max_lower_error = std::max(max_lower_error, lower - exact);
                std::unordered_map<std::string, const cbf::CbfRow*> kept;
                for (const auto& row : a) kept[row.pair_key] = &row;
                for (const auto& row : b)
                {
                    if (row.is_self_collision) continue;
                    ++inspected;
                    if (kept.count(row.pair_key)) continue;
                    double margin = row.h;
                    for (int j = 0; j < 6; ++j) margin -= std::abs(row.grad[j]) * extent[j];
                    minimum_redundancy = std::min(minimum_redundancy, margin);
                    ++omitted;
                    if (margin < 1e-5 - 1e-8) throw std::runtime_error("filter omitted a nonredundant affine row");
                }
            }
        }
        if (max_lower_error > 1e-8) throw std::runtime_error("filter clearance bound overestimated the exact minimum");
        if (frame_error > 1e-10) throw std::runtime_error("sphere world frames disagree with audited URDF point data");
        double self_value_error = 0, self_lower_overestimate = 0, clearance_error = 0;
        std::size_t self_groups_checked = 0;
        const bool shua = r.value("self_backend", std::string("shua")) == "shua";
        if (shua)
        {
            std::array<std::vector<std::pair<int, double>>, 7> spheres_by_link;
            for (int link = 0; link < 7; ++link)
                for (const auto& sphere : model.at("bodies")[link].at("spheres"))
                    spheres_by_link[link].push_back({sphere.at("id"), sphere.at("radius_m")});
            for (int k = 0; k < 65; ++k)
            {
                JointPosition pose{};
                for (int j = 0; j < 6; ++j) pose[j] = start[j] + (goal[j] - start[j]) * k / 64.;
                const auto lower = checked(full.query(original, pose, {}, b));
                std::vector<cbf::CbfRow> clearance_rows;
                const double validation = checked(full.queryClearance(original, pose, clearance_rows));
                if (validation >= -1e-5 && !clearance_rows.empty())
                    throw std::runtime_error("feasible clearance-only query constructed rows");
                for (const auto& witness : clearance_rows)
                {
                    auto exact = std::find_if(b.begin(), b.end(),
                                              [&](const auto& row) { return row.pair_key == witness.pair_key; });
                    if (exact == b.end() || witness.is_self_collision || witness.h >= -1e-5 ||
                        std::abs(exact->h - witness.h) > 1e-7)
                        throw std::runtime_error("invalid rejected-candidate sphere identity/value");
                }
                clearance_error = std::max(clearance_error, std::abs(validation - lower));
                const auto pairs = full.statistics().at("self_pair_inventory");
                if (pairs.size() != 12)
                    throw std::runtime_error("C12A self-response fixture must have 12 enabled pairs");
                std::size_t emitted = 0;
                double self_minimum = INFINITY;
                for (const auto& pair : pairs)
                {
                    const int la = pair.at("link_a"), lb = pair.at("link_b");
                    const auto key = experiment::selfPairKey(la, lb, r.value("compact_self_keys",false));
                    const auto found =
                        std::find_if(b.begin(), b.end(), [&](const auto& row) { return row.pair_key == key; });
                    if (found == b.end()) throw std::runtime_error("missing SHUA pair row: " + key);
                    double minimum = INFINITY;
                    for (const auto& sa : spheres_by_link[la])
                        for (const auto& sb : spheres_by_link[lb])
                        {
                            double squared = 0;
                            for (int d = 0; d < 3; ++d)
                            {
                                const double difference = reference_points[(k * sphere_count + sa.first) * 3 + d] -
                                                          reference_points[(k * sphere_count + sb.first) * 3 + d];
                                squared += difference * difference;
                            }
                            minimum = std::min(minimum, std::sqrt(squared) - sa.second - sb.second - .001);
                        }
                    self_value_error =
                        std::max(self_value_error,
                                 std::abs(found->h + experiment::ShuaSelfCollision::kDistanceGuardM - minimum));
                    self_lower_overestimate = std::max(self_lower_overestimate, found->h - minimum);
                    self_minimum = std::min(self_minimum, found->h);
                    ++self_groups_checked;
                }
                for (const auto& row : b) emitted += row.is_self_collision;
                if (emitted != pairs.size() || lower > self_minimum + 1e-12)
                    throw std::runtime_error("SHUA candidate minimum omitted an enabled pair");
            }
            if (self_value_error > 5e-6 || self_lower_overestimate > 1e-12 || clearance_error > 2e-8)
                throw std::runtime_error("SHUA full-pair enumeration audit failed");
        }
        if (shua)
        {
            auto legacy_request = r;
            legacy_request["shared_shua"] = false;
            experiment::BsplineProvider legacy(legacy_request, false);
            for (int k = 0; k < 65; ++k)
            {
                JointPosition pose{};
                for (int j = 0; j < 6; ++j) pose[j] = start[j] + (goal[j] - start[j]) * k / 64.;
                std::vector<cbf::CbfRow> old_rows, shared_rows;
                checked(legacy.query(original, pose, {}, old_rows));
                checked(full.query(original, pose, {}, shared_rows));
                for (const auto& row : shared_rows)
                    if (row.is_self_collision)
                    {
                        const auto found = std::find_if(old_rows.begin(), old_rows.end(),
                                                        [&](const auto& old) { return old.pair_key == row.pair_key; });
                        if (found == old_rows.end() || std::abs(found->h - row.h) > 1e-12 ||
                            jointMaxAbsDiff(found->grad, row.grad) > 1e-10)
                            throw std::runtime_error("shared SHUA group reduction differs from isolated contexts");
                    }
            }
        }
        double derivative_error = 0;
        double self_derivative_error = 0;
        std::size_t derivative_components = 0;
        for (int k : {0, 16, 32, 48, 64})
        {
            JointPosition q{}, extent{};
            for (int j = 0; j < 6; ++j) q[j] = start[j] + (goal[j] - start[j]) * k / 64.;
            checked(full.query(original, q, extent, a));
            for (int j = 0; j < 6; ++j)
            {
                auto plus = q, minus = q;
                plus[j] += 1e-6;
                minus[j] -= 1e-6;
                std::vector<cbf::CbfRow> p, m;
                checked(full.query(original, plus, extent, p));
                checked(full.query(original, minus, extent, m));
                std::unordered_map<std::string, double> pv, mv;
                for (const auto& x : p) pv[x.pair_key] = x.h;
                for (const auto& x : m) mv[x.pair_key] = x.h;
                for (const auto& row : a)
                    if (!row.is_self_collision || shua)
                    {
                        const double fd = (pv.at(row.pair_key) - mv.at(row.pair_key)) / 2e-6;
                        if (row.is_self_collision)
                            self_derivative_error = std::max(self_derivative_error, std::abs(fd - row.grad[j]));
                        else
                            derivative_error = std::max(derivative_error, std::abs(fd - row.grad[j]));
                        ++derivative_components;
                    }
            }
        }
        if (derivative_error > 5e-6) throw std::runtime_error("sphere joint-gradient finite-difference audit failed");
        if (self_derivative_error > 5e-6)
            throw std::runtime_error("SHUA self joint-gradient finite-difference audit failed: " +
                                     std::to_string(self_derivative_error));
        auto grouped_request = r;
        grouped_request["group_minima"] = true;
        grouped_request["rows_per_link"] = 1;
        experiment::BsplineProvider grouped(grouped_request, true);
        double group_value_error = 0, group_gradient_error = 0;
        for (int k = 0; k < 65; ++k)
        {
            JointPosition q{};
            for (int j = 0; j < 6; ++j) q[j] = start[j] + (goal[j] - start[j]) * k / 64.;
            checked(full.query(original, q, {}, b));
            checked(grouped.query(original, q, {}, a));
            for (const auto& g : a)
            {
                if (g.is_self_collision) continue;
                double expected = INFINITY;
                for (const auto& row : b)
                    if (!row.is_self_collision && row.link_index == g.link_index) expected = std::min(expected, row.h);
                group_value_error = std::max(group_value_error, std::abs(expected - g.h));
                double gradient_error = INFINITY;
                for (const auto& row : b)
                    if (!row.is_self_collision && row.link_index == g.link_index && std::abs(row.h - expected) < 1e-9)
                        gradient_error = std::min(gradient_error, jointMaxAbsDiff(row.grad, g.grad));
                group_gradient_error = std::max(group_gradient_error, gradient_error);
            }
        }
        if (group_value_error > 1e-7 || group_gradient_error > 1e-7)
            throw std::runtime_error("link minimum disagrees with full sphere value/active gradient");
        auto nearest_request = r;
        nearest_request["group_minima"] = true;
        const int nearest_k = r.value("rows_per_link", 3);
        nearest_request["rows_per_link"] = nearest_k;
        experiment::BsplineProvider nearest(nearest_request);
        double topk_error = 0, parallel_error = 0, parallel_self_gradient_error = 0, parallel_self_value_error = 0,
               parallel_minimum_error = 0;
        std::vector<JointPosition> poses(65);
        std::vector<std::vector<cbf::CbfRow>> serial_rows(65), parallel_rows(65);
        std::vector<double> serial_minima;
        std::vector<collision::PredictionGeometryRequest> batch;
        std::size_t changed_selections = 0;
        std::vector<std::string> previous;
        for (int k = 0; k < 65; ++k)
        {
            for (int j = 0; j < 6; ++j) poses[k][j] = start[j] + (goal[j] - start[j]) * k / 64.;
            serial_minima.push_back(checked(nearest.query(original, poses[k], {}, serial_rows[k])));
            checked(full.query(original, poses[k], {}, b));
            std::vector<std::string> current;
            for (int link = 1; link <= 6; ++link)
            {
                std::vector<const cbf::CbfRow*> expected, actual;
                for (const auto& row : b)
                    if (!row.is_self_collision && row.link_index == link) expected.push_back(&row);
                for (const auto& row : serial_rows[k])
                    if (!row.is_self_collision && row.link_index == link) actual.push_back(&row);
                // Sorting uses physical clearance; exact ties have stable sphere ids.
                const auto less = [](const auto* a, const auto* b)
                {
                    if (a->h != b->h) return a->h < b->h;
                    return std::stoi(a->pair_key.substr(7)) < std::stoi(b->pair_key.substr(7));
                };
                std::sort(expected.begin(), expected.end(), less);
                if (actual.size() != std::min(static_cast<std::size_t>(nearest_k), expected.size()))
                    throw std::runtime_error("nearest-k count mismatch");
                for (std::size_t i = 0; i < actual.size(); ++i)
                {
                    topk_error = std::max(topk_error, std::abs(actual[i]->h - expected[i]->h));
                    const auto match =
                        std::find_if(expected.begin(), expected.end(),
                                     [&](const auto* row) { return row->pair_key == actual[i]->pair_key; });
                    if (match == expected.end() || jointMaxAbsDiff((*match)->grad, actual[i]->grad) > 1e-7)
                        throw std::runtime_error("nearest-k gradient mismatch");
                    if (std::abs((*match)->h - expected[i]->h) > 1e-12)
                        throw std::runtime_error("nearest-k rank mismatch at pose " + std::to_string(k) + " link " +
                                                 std::to_string(link) + " rank " + std::to_string(i));
                    current.push_back(actual[i]->pair_key);
                }
            }
            if (k && current != previous) ++changed_selections;
            previous = std::move(current);
            batch.push_back({poses[k], {}, &parallel_rows[k]});
        }
        const auto minima = checked(nearest.queryBatch(original, batch));
        for (std::size_t k = 0; k < batch.size(); ++k)
        {
            parallel_minimum_error = std::max(parallel_minimum_error, std::abs(minima[k] - serial_minima[k]));
            if (parallel_rows[k].size() != serial_rows[k].size()) throw std::runtime_error("parallel row count");
            for (std::size_t i = 0; i < serial_rows[k].size(); ++i)
            {
                const auto& a = serial_rows[k][i];
                const auto& b = parallel_rows[k][i];
                if (a.pair_key != b.pair_key)
                    throw std::runtime_error("parallel row identity pose " + std::to_string(k) + ": " + a.pair_key +
                                             " versus " + b.pair_key);
                if (a.is_self_collision)
                {
                    parallel_self_value_error = std::max(parallel_self_value_error, std::abs(a.h - b.h));
                    parallel_self_gradient_error =
                        std::max(parallel_self_gradient_error, jointMaxAbsDiff(a.grad, b.grad));
                }
                else
                {
                    parallel_error = std::max(parallel_error, std::abs(a.h - b.h));
                    parallel_error = std::max(parallel_error, jointMaxAbsDiff(a.grad, b.grad));
                }
            }
        }
        if (topk_error > 1e-7 || parallel_error > 1e-7 || !changed_selections ||
            (shua && (parallel_self_value_error > 1e-10 || parallel_self_gradient_error > 1e-10 ||
                      parallel_minimum_error > 1e-10)))
            throw std::runtime_error("nearest-k/parallel audit failed: value=" + std::to_string(topk_error) +
                                     " parallel=" + std::to_string(parallel_error) +
                                     " self_value=" + std::to_string(parallel_self_value_error) +
                                     " self_gradient=" + std::to_string(parallel_self_gradient_error) +
                                     " minimum=" + std::to_string(parallel_minimum_error) +
                                     " changes=" + std::to_string(changed_selections));
        // Required identities can deliberately differ from nearest-k. Compare
        // their values/Jacobians against the independent all-sphere inventory.
        checked(full.query(original, start, {}, b));
        std::vector<std::string> required;
        for (const auto& row : b)
            if (!row.is_self_collision && row.link_index == 1) required.push_back(row.pair_key);
        if (required.size() < 4) throw std::runtime_error("working-set audit needs four link-1 spheres");
        std::vector<std::string> pinned{required.back()};
        checked(nearest.queryWorkingSet(original, start, {}, pinned, a));
        const auto pinned_row =
            std::find_if(a.begin(), a.end(), [&](const auto& row) { return row.pair_key == pinned.front(); });
        const auto exact_row =
            std::find_if(b.begin(), b.end(), [&](const auto& row) { return row.pair_key == pinned.front(); });
        if (pinned_row == a.end() || exact_row == b.end() || std::abs(pinned_row->h - exact_row->h) > 1e-7 ||
            jointMaxAbsDiff(pinned_row->grad, exact_row->grad) > 1e-7)
            throw std::runtime_error("required sphere was omitted or not relinearized");
        std::vector<cbf::CbfRow> pinned_parallel;
        std::vector<collision::PredictionGeometryRequest> pinned_batch{{start, {}, &pinned_parallel, false, &pinned},
                                                                       {poses[1], {}, &parallel_rows[1]}};
        checked(nearest.queryBatch(original, pinned_batch));
        if (std::none_of(pinned_parallel.begin(), pinned_parallel.end(),
                         [&](const auto& row) { return row.pair_key == pinned.front(); }))
            throw std::runtime_error("parallel worker omitted required sphere");
        required.resize(nearest_k + 1);
        const auto overflow = nearest.queryWorkingSet(original, start, {}, required, a);
        if (overflow || overflow.message.find("capacity") == std::string::npos)
            throw std::runtime_error("working-set capacity overflow silently discarded a required row");
        if (nearest.queryWorkingSet(original, start, {}, {"sphere/unknown"}, a))
            throw std::runtime_error("unknown required sphere was accepted");
        auto invalid_batch = batch;
        invalid_batch.back().maximum_deviation[0] = -1;
        if (nearest.queryBatch(original, invalid_batch))
            throw std::runtime_error("parallel query accepted an invalid extent");
        // A rejected job must leave the persistent pool reusable, with all
        // other jobs completed before their output buffers leave scope.
        checked(nearest.queryBatch(original, batch));
        auto legacy_request = nearest_request;
        legacy_request["reuse_kinematics"] = false;
        legacy_request["reuse_self_rows"] = false;
        legacy_request["self_cache_admission"] = false;
        legacy_request["prefix_jacobians"] = false;
        experiment::BsplineProvider legacy(legacy_request);
        double shared_environment_error = 0, shared_self_error = 0;
        for (const auto& pose : poses)
        {
            checked(legacy.query(original, pose, {}, a));
            checked(nearest.query(original, pose, {}, b));
            if (a.size() != b.size()) throw std::runtime_error("shared kinematics changed contact count");
            for (const auto& row : a)
            {
                const auto match =
                    std::find_if(b.begin(), b.end(), [&](const auto& x) { return x.pair_key == row.pair_key; });
                if (match == b.end()) throw std::runtime_error("shared kinematics changed contact identity");
                if (row.is_self_collision)
                    shared_self_error = std::max(shared_self_error, std::abs(row.h - match->h));
                else
                    shared_environment_error = std::max(
                        {shared_environment_error, std::abs(row.h - match->h), jointMaxAbsDiff(row.grad, match->grad)});
            }
        }
        if (shared_environment_error > 1e-7 || shared_self_error > 5e-5)
            throw std::runtime_error("shared kinematics comparison: " +
                                     Json{{"environment_component_error", shared_environment_error},
                                          {"self_distance_difference_m", shared_self_error}}
                                         .dump());
        auto toggle_request = nearest_request;
        toggle_request["fused_queries"] = !nearest_request.value("fused_queries", false);
        experiment::BsplineProvider toggled(toggle_request);
        double fusion_error = 0;
        for (const auto& pose : poses)
        {
            const double first = checked(nearest.query(original, pose, {}, a));
            const double second = checked(toggled.query(original, pose, {}, b));
            fusion_error = std::max(fusion_error, std::abs(first - second));
            if (a.size() != b.size()) throw std::runtime_error("fused query changed row count");
            for (const auto& row : a)
            {
                const auto match =
                    std::find_if(b.begin(), b.end(), [&](const auto& other) { return other.pair_key == row.pair_key; });
                if (match == b.end()) throw std::runtime_error("fused query changed selected identity");
                fusion_error =
                    std::max({fusion_error, std::abs(row.h - match->h), jointMaxAbsDiff(row.grad, match->grad)});
            }
        }
        if (fusion_error > 1e-7) throw std::runtime_error("fused query differs from original kernel/selection");
        if (nearest.workerQueryCounts().full_scene != 0)
            throw std::runtime_error("parallel audit used original environment geometry");
        if (shua && nearest.workerQueryCounts().self_only != 0)
            throw std::runtime_error("SHUA audit queried MORA self geometry");
        if (shua)
        {
            auto too_small = nearest_request;
            too_small["self_row_capacity"] = 11;
            experiment::BsplineProvider insufficient(too_small);
            if (insufficient.query(original, start, {}, a))
                throw std::runtime_error("SHUA pair count was silently truncated");
        }
        // Deliberately leave the bounded field. Pure replacement must reject
        // without querying original environment geometry.
        const auto before = original.queryCounts().full_scene;
        JointPosition outside{0, -.4, .8, 0, .6, 0};
        const auto rejected = filtered.query(original, outside, {}, a);
        if (rejected || rejected.message.find("query domain") == std::string::npos ||
            original.queryCounts().full_scene != before)
            throw std::runtime_error("domain fixture must reject without querying MORA environment");
        checked(original.queryCbfRows(goal, b, false));
        double original_goal = INFINITY;
        for (const auto& row : b) original_goal = std::min(original_goal, row.h);
        return {{"passed", true},
                {"query_fusion_toggle_checked", true},
                {"maximum_query_fusion_component_error", fusion_error},
                {"self_backend", shua ? "shua" : "mora"},
                {"self_groups_checked_against_exhaustive_pairs", self_groups_checked},
                {"maximum_clearance_only_difference_m", clearance_error},
                {"maximum_self_minimum_value_error_m", self_value_error},
                {"maximum_self_clearance_lower_bound_overestimate_m", self_lower_overestimate},
                {"maximum_self_joint_gradient_error_m_per_rad", self_derivative_error},
                {"shared_kinematics_environment_component_error", shared_environment_error},
                {"shared_kinematics_self_distance_difference_m", shared_self_error},
                {"sphere_count", sphere_count},
                {"moving_spheres", moving_indices.size()},
                {"configurations", 65},
                {"radius_cases_per_configuration", 4},
                {"inspected_rows", inspected},
                {"omitted_rows", omitted},
                {"minimum_omitted_affine_margin_m", minimum_redundancy},
                {"maximum_clearance_lower_bound_overestimate_m", max_lower_error},
                {"joint_gradient_components", derivative_components},
                {"maximum_joint_gradient_error_m_per_rad", derivative_error},
                {"maximum_world_frame_component_error_m", frame_error},
                {"domain_rejection_checked", true},
                {"working_set_serial_parallel_checked", true},
                {"working_set_capacity_rejection_checked", true},
                {"maximum_group_minimum_error_m", group_value_error},
                {"maximum_group_active_gradient_error_m_per_rad", group_gradient_error},
                {"rows_per_link", nearest_k},
                {"maximum_nearest_k_value_error_m", topk_error},
                {"maximum_serial_parallel_component_error", parallel_error},
                {"maximum_independent_minimum_difference_m", parallel_minimum_error},
                {"maximum_independent_self_value_difference_m", parallel_self_value_error},
                {"maximum_independent_self_gradient_difference_m_per_rad", parallel_self_gradient_error},
                {"nearest_k_selection_changes", changed_selections},
                {"parallel_failure_recovery_checked", true},
                {"nearest_k", nearest.statistics()},
                {"grouped", grouped.statistics()},
                {"configuration_clearances", configuration_clearances},
                {"proxy_goal_environment_h_m", proxy_goal},
                {"original_goal_h_m", std::isfinite(original_goal) ? Json(original_goal) : Json(nullptr)},
                {"filtered", filtered.statistics()},
                {"unfiltered", full.statistics()}};
    }
    struct State
    {
        JointPosition q, v, a;
    };
    // Offline witnesses only: these MIR rest-at-the-same-position plans are
    // never sent and do not model the cabinet's unspecified stop command.
    Json continuationAudit(MicroiMPC& stream, const State& initial, const mpc::MpcOutput& plan,
                           collision::CollisionQuery& auditor, experiment::BsplineProvider& provider)
    {
        std::vector<cbf::CbfRow> rows;
        const auto limits = stream.model().jointLimit();
        const auto check = [&](const std::vector<reference::MirFrame>& frames) -> Json
        {
            double model_min = INFINITY, original_min = INFINITY;
            std::string error;
            for (const auto& f : frames)
            {
                for (size_t j = 0; j < limits.dof; ++j)
                    if (!std::isfinite(f.position[j] + f.velocity[j] + f.acceleration[j] + f.jerk[j]) ||
                        f.position[j] < limits.position_min[j] - 1e-8 ||
                        f.position[j] > limits.position_max[j] + 1e-8 ||
                        std::abs(f.velocity[j]) > limits.velocity_max[j] + 1e-8 ||
                        std::abs(f.acceleration[j]) > limits.acceleration_max[j] + 1e-8 ||
                        std::abs(f.jerk[j]) > limits.jerk_max[j] + 1e-8)
                        error = "sampled analytic state violates physical limits";
                auto h = provider.queryClearance(auditor, f.position, rows);
                if (!h)
                {
                    error = h.message;
                    break;
                }
                model_min = std::min(model_min, h.value);
                auto original = auditor.queryCbfRows(f.position, rows, false);
                if (!original || auditor.coverageTruncated())
                {
                    error = "incomplete original geometry audit";
                    break;
                }
                for (const auto& row : rows) original_min = std::min(original_min, row.h);
            }
            return {{"passed", error.empty() && model_min >= -1e-5 && original_min >= -1e-5},
                    {"error", error},
                    {"samples", frames.size()},
                    {"minimum_model_h_m", std::isfinite(model_min) ? Json(model_min) : Json(nullptr)},
                    {"minimum_original_h_m", std::isfinite(original_min) ? Json(original_min) : Json(nullptr)}};
        };
        const auto rest = [&](const State& state) -> Json
        {
            reference::MirPlanOptions options;
            options.dt = .001;
            options.speed_scale = 1;
            options.hold_seconds = .002;
            options.max_frames = 10001;
            options.start_velocity = state.v;
            options.start_acceleration = state.a;
            auto frames = reference::mirPlanStates({state.q, state.q}, limits, options);
            if (!frames) return {{"passed", false}, {"error", frames.message}, {"samples", 0}};
            auto result = check(frames.value);
            const bool stopped = !frames.value.empty() && jointMaxAbsValue(frames.value.back().velocity) < 1e-8 &&
                                 jointMaxAbsValue(frames.value.back().acceleration) < 1e-8 &&
                                 jointMaxAbsDiff(frames.value.back().position, state.q) < 1e-8;
            result["reached_rest"] = stopped;
            result["passed"] = result.at("passed").get<bool>() && stopped;
            result["duration_s"] = frames.value.empty() ? 0 : frames.value.back().time_s;
            return result;
        };
        std::vector<reference::MirFrame> tail;
        State state = initial;
        bool analytic = true;
        for (size_t k = 0; k < plan.predicted_jerks.size(); ++k)
        {
            analytic &=
                safety::checkCubicSegment(limits, state.q, state.v, state.a, plan.predicted_jerks[k], .016).valid;
            if (k > 0)
                for (int ms = 0; ms <= 16; ++ms)
                {
                    const double t = ms * .001;
                    reference::MirFrame f;
                    f.jerk = plan.predicted_jerks[k];
                    for (size_t j = 0; j < limits.dof; ++j)
                    {
                        f.position[j] =
                            state.q[j] + state.v[j] * t + state.a[j] * t * t / 2 + f.jerk[j] * t * t * t / 6;
                        f.velocity[j] = state.v[j] + state.a[j] * t + f.jerk[j] * t * t / 2;
                        f.acceleration[j] = state.a[j] + f.jerk[j] * t;
                    }
                    tail.push_back(f);
                }
            state = {plan.predicted_knots[k], plan.predicted_velocities[k], plan.predicted_accelerations[k]};
        }
        const State first{plan.predicted_knots.front(), plan.predicted_velocities.front(),
                          plan.predicted_accelerations.front()};
        auto shifted = check(tail);
        shifted["analytic_segments_valid"] = analytic;
        shifted["passed"] = shifted.at("passed").get<bool>() && analytic;
        auto terminal = rest(state), immediate = rest(first);
        return {
            {"scope",
             "offline sampled continuation and MIR same-position rest witnesses; no execution gate or cabinet-stop "
             "equivalence"},
            {"shifted_tail", shifted},
            {"terminal_rest", terminal},
            {"immediate_rest", immediate},
            {"terminal_continuation_passed", shifted.at("passed").get<bool>() && terminal.at("passed").get<bool>()}};
    }
    Json loop(const Json& r, MicroiMPC& s, int maximum, std::vector<State>* saved, bool pure,
              experiment::BsplineProvider* provider = nullptr)
    {
        // Independent MORA objects/index: the offline audit must not mutate
        // or depend on the provider's self-collision query workspace.
        collision::SceneLoaderOptions audit_options;
        audit_options.load_flange_tools = false;
        collision::CollisionQuery auditor;
        checked(auditor.initialize(checked(collision::SceneLoader::load(r.at("scene_dir"), 0, audit_options)),
                                   collisionConfig(r)));
        std::vector<collision::ContactRow> audit_rows;
        Json trace = Json::array(), continuation = Json::array();
        const bool audit_continuation = provider && r.value("continuation_audit", false);
        s.capturePredictionForAudit(audit_continuation);
        std::unique_ptr<experiment::BsplineProvider> continuation_provider;
        if (audit_continuation) continuation_provider = std::make_unique<experiment::BsplineProvider>(r);
        std::vector<double> times;
        std::string failure;
        double minimum = INFINITY;
        Json worst = nullptr;
        const auto goal = joint(r.at("goal"));
        int deficient_cycles = 0;
        bool reached = false;
        std::uint64_t online_full = 0, online_self = 0;
        for (int k = 0; k < maximum; ++k)
        {
            const State before{s.estimator().commandPosition(), s.estimator().commandVelocity(),
                               s.estimator().commandAcceleration()};
            if (saved) saved->push_back(before);
            const auto counts_before = s.collisionQueryCounts();
            const auto workers_before =
                provider ? provider->workerQueryCounts() : collision::CollisionQuery::QueryCounts{};
            const auto qp_before = mpc::hpipmDiagnostics();
            const auto geometry_before = provider ? provider->timing() : experiment::BsplineProvider::Timing{};
            const bool thread_timing = r.value("query_thread_timing", false);
            const auto usage_before = thread_timing ? experiment::QueryThreadStats::read() : experiment::QueryThreadStats{};
            const double cpu_before = thread_timing ? threadCpuSeconds() : 0;
            const auto begin = Clock::now();
            auto out = s.computeStep();
            const auto elapsed = milliseconds(begin);
            const double main_cpu_ms = thread_timing ? (threadCpuSeconds() - cpu_before) * 1000 : 0;
            const auto usage = thread_timing ? experiment::QueryThreadStats::read()-usage_before : experiment::QueryThreadStats{};
            const auto geometry_after = provider ? provider->timing() : experiment::BsplineProvider::Timing{};
            const auto qp_after = mpc::hpipmDiagnostics();
            const auto counts_after = s.collisionQueryCounts();
            const auto workers_after =
                provider ? provider->workerQueryCounts() : collision::CollisionQuery::QueryCounts{};
            const auto full_calls = counts_after.full_scene - counts_before.full_scene + workers_after.full_scene -
                                    workers_before.full_scene;
            const auto self_calls =
                counts_after.self_only - counts_before.self_only + workers_after.self_only - workers_before.self_only;
            online_full += full_calls;
            online_self += self_calls;
            if (pure && full_calls) throw std::runtime_error("pure online cycle queried MORA environment");
            if (pure && r.value("self_backend", std::string("shua")) == "shua" && self_calls)
                throw std::runtime_error("SHUA online cycle queried MORA self geometry");
            times.push_back(elapsed);
            if (!out)
            {
                failure = out.message;
                trace.push_back({{"cycle", k},
                                 {"elapsed_ms", elapsed},
                                 {"error", failure},
                                 {"online_full_scene_queries", full_calls},
                                 {"online_self_queries", self_calls}});
                break;
            }
            const auto analytic =
                safety::checkCubicSegment(s.model().jointLimit(), before.q, before.v, before.a, out.value.jerk, .016);
            if (!analytic.valid)
                throw std::runtime_error("committed analytic state violates joint limits: " + analytic.message());
            double cycle_min = INFINITY;
            for (int ms = 1; ms <= 16; ++ms)
            {
                const double t = ms * .001;
                auto q = before.q;
                for (int j = 0; j < 6; ++j)
                    q[j] += before.v[j] * t + before.a[j] * t * t / 2 + out.value.jerk[j] * t * t * t / 6;
                checked(auditor.query(q, audit_rows, false));
                if (auditor.coverageTruncated()) throw std::runtime_error("offline original audit truncated");
                BarrierClearance clearance;
                for (const auto& row : audit_rows)
                {
                    if (row.h < clearance.h)
                    {
                        clearance.h = row.h;
                        clearance.closest_pair = row.pair_key;
                    }
                    clearance.signed_distance_m =
                        std::min(clearance.signed_distance_m,
                                 row.h + auditor.config().deductedSafeDistanceM(row.is_self_collision));
                }
                cycle_min = std::min(cycle_min, clearance.h);
                if (clearance.h < minimum)
                    worst = {{"cycle", k},
                             {"sample_ms", ms},
                             {"q", array(q)},
                             {"h_m", clearance.h},
                             // h and physical distance have different minima
                             // when environment/self safety gaps differ.
                             {"minimum_signed_distance_m", clearance.signed_distance_m},
                             {"minimum_h_pair", clearance.closest_pair}};
                minimum = std::min(minimum, clearance.h);
            }
            minimum = std::min(minimum, cycle_min);
            if (cycle_min < -.00001) ++deficient_cycles;
            trace.push_back(
                {{"cycle", k},
                 {"elapsed_ms", elapsed},
                 {"main_thread_cpu_ms", main_cpu_ms},
                 {"main_thread_minor_faults", usage.minor_faults},
                 {"main_thread_major_faults", usage.major_faults},
                 {"main_thread_voluntary_switches", usage.voluntary},
                 {"main_thread_involuntary_switches", usage.involuntary},
                 {"geometry_batch_ms", (geometry_after.batch_wall - geometry_before.batch_wall) * 1000},
                 {"geometry_finish_spread_ms", (geometry_after.finish_spread - geometry_before.finish_spread) * 1000},
                 {"geometry_critical_fk_ms", (geometry_after.critical_fk - geometry_before.critical_fk) * 1000},
                 {"geometry_critical_environment_ms", (geometry_after.critical_environment - geometry_before.critical_environment) * 1000},
                 {"geometry_critical_self_ms", (geometry_after.critical_self - geometry_before.critical_self) * 1000},
                 {"geometry_critical_cpu_ms", (geometry_after.critical_cpu - geometry_before.critical_cpu) * 1000},
                 {"geometry_critical_work_ms", (geometry_after.critical_work - geometry_before.critical_work) * 1000},
                 {"geometry_critical_wake_ms", (geometry_after.critical_wake - geometry_before.critical_wake) * 1000},
                 {"geometry_skipped_workers", geometry_after.skipped_workers - geometry_before.skipped_workers},
                 {"geometry_caller_jobs", geometry_after.caller_jobs - geometry_before.caller_jobs},
                 {"geometry_caller_work_ms", (geometry_after.caller_work - geometry_before.caller_work) * 1000},
                 {"geometry_caller_cpu_ms", (geometry_after.caller_cpu - geometry_before.caller_cpu) * 1000},
                 {"geometry_idle_barrier_batches", geometry_after.idle_barrier_batches - geometry_before.idle_barrier_batches},
                 {"geometry_minor_faults", geometry_after.minor_faults - geometry_before.minor_faults},
                 {"geometry_major_faults", geometry_after.major_faults - geometry_before.major_faults},
                 {"geometry_voluntary_switches", geometry_after.voluntary_switches - geometry_before.voluntary_switches},
                 {"geometry_involuntary_switches", geometry_after.involuntary_switches - geometry_before.involuntary_switches},
                 {"q", array(out.value.command_rad)},
                 {"v", array(out.value.velocity)},
                 {"a", array(out.value.acceleration)},
                 {"jerk", array(out.value.jerk)},
                 {"geometry_queries", out.value.geometry_queries},
                 {"outer_iterations", out.value.geometry_iterations},
                 {"feasibility_restorations", out.value.feasibility_restorations},
                 {"working_set_updates", out.value.working_set_updates},
                 {"geometry_converged", out.value.geometry_converged},
                 {"qp_iterations", out.value.solver_iterations},
                 {"qp_rows", out.value.active_cbf_rows},
                 {"qp_row_slots", qp_after.row_slots},
                 {"qp_assembly_ms", qp_after.assembly_ms - qp_before.assembly_ms},
                 {"qp_condensing_ms", qp_after.condensing_ms - qp_before.condensing_ms},
                 {"qp_expansion_ms", qp_after.expansion_ms - qp_before.expansion_ms},
                 {"qp_riccati_algorithm", qp_after.riccati_algorithm},
                 {"qp_condensed_horizon", qp_after.condensed_horizon},
                 {"qp_warm_start_level", qp_after.warm_start_level},
                 {"qp_dual_matches", qp_after.dual_matches - qp_before.dual_matches},
                 {"qp_reachable_rows_removed", qp_after.reachable_rows_removed - qp_before.reachable_rows_removed},
                 {"qp_ipm_calls", qp_after.ipm_calls - qp_before.ipm_calls},
                 {"qp_constraint_refinements", qp_after.constraint_refinements - qp_before.constraint_refinements},
                 {"qp_full_fallbacks", qp_after.constraint_full_fallbacks - qp_before.constraint_full_fallbacks},
                 {"qp_optimality_removed", qp_after.optimality_rows_removed - qp_before.optimality_rows_removed},
                 {"qp_optimality_seeds", qp_after.optimality_feasible_seeds - qp_before.optimality_feasible_seeds},
                 {"qp_constraint_scan_ms", qp_after.constraint_scan_ms - qp_before.constraint_scan_ms},
                 {"qp_constraint_selection_ms", qp_after.constraint_selection_ms - qp_before.constraint_selection_ms},
                 {"qp_ipm_ms", qp_after.ipm_ms - qp_before.ipm_ms},
                 {"qp_calls", qp_after.calls - qp_before.calls},
                 {"qp_dimension_updates", qp_after.dimension_updates - qp_before.dimension_updates},
                 {"online_full_scene_queries", full_calls},
                 {"online_self_queries", self_calls},
                 {"min_model_h_m", out.value.min_geometry_h},
                 {"min_original_sample_h_m", std::isfinite(cycle_min) ? Json(cycle_min) : Json(nullptr)},
                 {"max_slack", out.value.max_slack}});
            if (audit_continuation && k % r.value("continuation_audit_stride", 64) == 0)
            {
                const auto* plan = s.lastPredictionForAudit();
                if (!plan) throw std::runtime_error("missing accepted prediction audit snapshot");
                auto result = continuationAudit(s, before, *plan, auditor, *continuation_provider);
                result["cycle"] = k;
                continuation.push_back(std::move(result));
            }
            // Match the current realtime.py PSF arrival criterion.
            if (jointMaxAbsDiff(out.value.command_rad, goal) < .01 && jointMaxAbsDiff(out.value.velocity, {}) < .02 &&
                k + 1 > s.config().mpc.horizon)
            {
                reached = true;
                break;
            }
        }
        return {{"continuation_audits", continuation},
                {"reached", reached},
                {"failure", failure},
                {"cycles", times.size()},
                {"qp_row_capacity", s.config().cbf.max_rows},
                {"timing", stats(times)},
                {"online_full_scene_queries", online_full},
                {"online_self_queries", online_self},
                {"min_original_1ms_h_m", std::isfinite(minimum) ? Json(minimum) : Json(nullptr)},
                {"cycles_below_1ms_h_tolerance", deficient_cycles},
                {"sample_h_tolerance_m", 1e-5},
                {"worst_1ms_clearance", worst},
                {"final_goal_error_rad", jointMaxAbsDiff(s.estimator().commandPosition(), goal)},
                {"final_velocity_rad_s", array(s.estimator().commandVelocity())},
                {"final_acceleration_rad_s2", array(s.estimator().commandAcceleration())},
                {"trace", trace}};
    }
    Json run(const Json& request)
    {
        Json results = Json::array();
        for (const auto& workload : request.at("workloads"))
            for (int horizon : request.at("horizons"))
            {
                auto r = request;
                r["goal"] = workload.at("goal");
                if (workload.contains("start")) r["start"] = workload.at("start");
                auto provider = std::make_shared<experiment::BsplineProvider>(r, true);
                auto baseline = stream(r, horizon, nullptr), candidate = stream(r, horizon, provider);
                Json warmup = Json::array();
                for (int k = 0; k < 2; ++k)
                {
                    auto b = baseline->prepareStep(), c = candidate->prepareStep();
                    warmup.push_back({{"mora_success", b.ok()},
                                      {"bspline_success", c.ok()},
                                      {"mora_error", b.message},
                                      {"bspline_error", c.message}});
                }
                provider->resetStatistics();
                std::vector<State> common;
                auto b = loop(r, *baseline, r.value("maximum_cycles", 250), &common, false);
                auto c = loop(r, *candidate, r.value("maximum_cycles", 250), nullptr, true, provider.get());
                const auto closed_stats = provider->statistics();
                auto matched_request = r;
                matched_request["baseline_row_capacity"] = r.value("bspline_row_capacity", 64);
                auto matched = stream(matched_request, horizon, nullptr);
                auto matched_warmup = matched->prepareStep();
                auto matched_result = loop(r, *matched, r.value("maximum_cycles", 250), nullptr, false);
                provider->resetStatistics();
                std::vector<double> bt, ct, all_bt, all_ct;
                int baseline_failures = 0, candidate_failures = 0;
                Json paired = Json::array();
                double max_command_difference = 0;
                const std::size_t stride = std::max(std::size_t(1), common.size() / 8);
                for (std::size_t i = 0; i < common.size(); i += stride)
                {
                    checked(baseline->configure(baseline->config()));
                    checked(candidate->configure(candidate->config()));
                    checked(candidate->setPredictionGeometryProvider(
                        provider, collision::PredictionGeometryValidation::kProvider));
                    baseline->reset(common[i].q);
                    candidate->reset(common[i].q);
                    baseline->estimator().setCommandState(common[i].q, common[i].v, common[i].a);
                    candidate->estimator().setCommandState(common[i].q, common[i].v, common[i].a);
                    checked(baseline->updateTarget(joint(r.at("goal"))));
                    checked(candidate->updateTarget(joint(r.at("goal"))));
                    auto bw = baseline->prepareStep(), cw = candidate->prepareStep();
                    for (int repeat = 0; repeat < r.value("paired_repeats", 3); ++repeat)
                    {
                        const auto tb = Clock::now();
                        auto br = baseline->prepareStep();
                        double bm = milliseconds(tb);
                        const auto tc = Clock::now();
                        const auto counts_before = candidate->collisionQueryCounts();
                        const auto workers_before = provider->workerQueryCounts();
                        auto cr = candidate->prepareStep();
                        double cm = milliseconds(tc);
                        const auto full_calls = candidate->collisionQueryCounts().full_scene -
                                                counts_before.full_scene + provider->workerQueryCounts().full_scene -
                                                workers_before.full_scene;
                        if (full_calls) throw std::runtime_error("pure paired attempt queried MORA environment");
                        all_bt.push_back(bm);
                        all_ct.push_back(cm);
                        baseline_failures += !br;
                        candidate_failures += !cr;
                        if (br && cr)
                        {
                            bt.push_back(bm);
                            ct.push_back(cm);
                            max_command_difference = std::max(
                                max_command_difference, jointMaxAbsDiff(br.value.command_rad, cr.value.command_rad));
                        }
                        paired.push_back({{"baseline_cycle", i},
                                          {"repeat", repeat},
                                          {"mora_ms", bm},
                                          {"bspline_ms", cm},
                                          {"mora_success", br.ok()},
                                          {"bspline_success", cr.ok()},
                                          {"bspline_online_full_scene_queries", full_calls},
                                          {"mora_warmup_success", bw.ok()},
                                          {"bspline_warmup_success", cw.ok()},
                                          {"mora_error", br.message},
                                          {"bspline_error", cr.message}});
                    }
                }
                results.push_back({{"workload", workload.at("name")},
                                   {"goal", r.at("goal")},
                                   {"horizon", horizon},
                                   {"segment_samples", 4},
                                   {"baseline", b},
                                   {"mora_matched_capacity", matched_result},
                                   {"matched_capacity_warmup_success", matched_warmup.ok()},
                                   {"bspline", c},
                                   {"warmup", warmup},
                                   {"provider_closed_loop", closed_stats},
                                   {"provider_paired", provider->statistics()},
                                   {"paired_mora_timing", stats(bt)},
                                   {"paired_bspline_timing", stats(ct)},
                                   {"paired_mora_all_attempt_timing", stats(all_bt)},
                                   {"paired_bspline_all_attempt_timing", stats(all_ct)},
                                   {"paired_mora_failures", baseline_failures},
                                   {"paired_bspline_failures", candidate_failures},
                                   {"paired_timing_scope",
                                    "primary paired timing requires both attempts to succeed; all-attempt timing "
                                    "includes rejections"},
                                   {"maximum_paired_command_difference_rad", max_command_difference},
                                   {"paired", paired}});
                std::ofstream(r.at("output_json").get<std::string>()) << results.dump(2) << '\n';
                std::cout << "Completed " << workload.at("name") << " horizon " << horizon
                          << " baseline=" << b.at("reached") << " bspline=" << c.at("reached")
                          << " baseline_failure=" << b.at("failure") << " bspline_failure=" << c.at("failure") << '\n'
                          << std::flush;
            }
        return results;
    }

    Json profile(const Json& request)
    {
        Json results = Json::array();
        for (const auto& workload : request.at("workloads"))
            for (int horizon : request.at("horizons"))
                for (int repeat = 0; repeat < 2; ++repeat)
                    for (int order = 0; order < 2; ++order)
                    {
                        const bool shared = (repeat + order) % 2 != 0;
                        auto r = request;
                        r["goal"] = workload.at("goal");
                        if (workload.contains("start")) r["start"] = workload.at("start");
                        r["group_minima"] = true;
                        r["reuse_kinematics"] = shared;
                        r["reuse_self_rows"] = shared;
                        auto provider = std::make_shared<experiment::BsplineProvider>(r);
                        auto controller = stream(r, horizon, provider);
                        Json warmup = Json::array();
                        for (int k = 0; k < 2; ++k)
                        {
                            auto step = controller->prepareStep();
                            warmup.push_back({{"success", step.ok()}, {"error", step.message}});
                        }
                        provider->resetStatistics();
                        auto result =
                            loop(r, *controller, r.value("maximum_cycles", 200), nullptr, true, provider.get());
                        results.push_back({{"workload", workload.at("name")},
                                           {"horizon", horizon},
                                           {"repeat", repeat},
                                           {"execution_order", order},
                                           {"reuse_kinematics", shared},
                                           {"reuse_self_rows", shared},
                                           {"warmup", warmup},
                                           {"run", result},
                                           {"provider", provider->statistics()}});
                        std::ofstream(r.at("output_json").get<std::string>()) << results.dump(2) << '\n';
                        std::cout << "Profile " << workload.at("name") << " N=" << horizon << " shared=" << shared
                                  << " repeat=" << repeat << " reached=" << result.at("reached") << '\n'
                                  << std::flush;
                    }
        return results;
    }

    Json selfProfile(const Json& request)
    {
        Json results = Json::array();
        for (const auto& workload : request.at("workloads"))
            for (int horizon : request.at("horizons"))
                for (int repeat = 0; repeat < 2; ++repeat)
                    for (int order = 0; order < 2; ++order)
                    {
                        const bool shua = (repeat + order) % 2 != 0;
                        auto r = request;
                        r["goal"] = workload.at("goal");
                        if (workload.contains("start")) r["start"] = workload.at("start");
                        r["group_minima"] = r["reuse_kinematics"] = r["reuse_self_rows"] = true;
                        r["self_backend"] = shua ? "shua" : "mora";
                        auto provider = std::make_shared<experiment::BsplineProvider>(r);
                        auto controller = stream(r, horizon, provider);
                        Json warmup = Json::array();
                        for (int k = 0; k < 2; ++k)
                        {
                            auto step = controller->prepareStep();
                            warmup.push_back({{"success", step.ok()}, {"error", step.message}});
                        }
                        provider->resetStatistics();
                        auto result =
                            loop(r, *controller, r.value("maximum_cycles", 200), nullptr, true, provider.get());
                        results.push_back({{"workload", workload.at("name")},
                                           {"horizon", horizon},
                                           {"repeat", repeat},
                                           {"execution_order", order},
                                           {"self_backend", r.at("self_backend")},
                                           {"warmup", warmup},
                                           {"run", result},
                                           {"provider", provider->statistics()},
                                           {"comparison_scope",
                                            "same environment field and QP capacity; self geometry differs (SHUA "
                                            "spheres vs MORA convex pieces)"}});
                        std::ofstream(r.at("output_json").get<std::string>()) << results.dump(2) << '\n';
                        std::cout << "Self profile " << workload.at("name") << " N=" << horizon << " shua=" << shua
                                  << " repeat=" << repeat << " reached=" << result.at("reached") << '\n'
                                  << std::flush;
                    }
        return results;
    }
    Json accelerationProfile(const Json& request)
    {
        Json results = Json::array();
        const auto stages = request.value("acceleration_stages", std::vector<int>{0, 1, 2, 3, 4});
        for (const auto& workload : request.at("workloads"))
            for (int horizon : request.at("horizons"))
                for (int repeat = 0; repeat < request.value("acceleration_repeats", 2); ++repeat)
                    for (std::size_t order = 0; order < stages.size(); ++order)
                    {
                        const int stage = stages[repeat % 2 ? stages.size() - 1 - order : order];
                        if (stage < 0 || stage > 4) throw std::runtime_error("invalid acceleration stage");
                        auto r = request;
                        r["goal"] = workload.at("goal");
                        if (workload.contains("start")) r["start"] = workload.at("start");
                        r["group_minima"] = r["reuse_kinematics"] = r["reuse_self_rows"] = true;
                        r["self_backend"] = "shua";
                        r["clearance_validation"] = stage >= 1;
                        r["shared_shua"] = stage >= 2;
                        r["early_accept"] = stage >= 3;
                        r["compact_qp"] = stage >= 4;
                        auto provider = std::make_shared<experiment::BsplineProvider>(r);
                        auto controller = stream(r, horizon, provider);
                        Json warmup = Json::array();
                        for (int k = 0; k < 2; ++k)
                        {
                            auto step = controller->prepareStep();
                            warmup.push_back({{"success", step.ok()}, {"error", step.message}});
                        }
                        provider->resetStatistics();
                        auto result =
                            loop(r, *controller, r.value("maximum_cycles", 200), nullptr, true, provider.get());
                        results.push_back({{"workload", workload.at("name")},
                                           {"horizon", horizon},
                                           {"repeat", repeat},
                                           {"execution_order", order},
                                           {"stage", stage},
                                           {"warmup", warmup},
                                           {"run", result},
                                           {"provider", provider->statistics()}});
                        std::ofstream(r.at("output_json").get<std::string>()) << results.dump(2) << '\n';
                        std::cout << "Acceleration " << workload.at("name") << " N=" << horizon << " stage=" << stage
                                  << " repeat=" << repeat << " reached=" << result.at("reached") << '\n'
                                  << std::flush;
                    }
        return results;
    }

    Json solverProfile(const Json& request)
    {
        Json results = Json::array();
        Json captures = Json::array();
        const auto variants = request.at("solver_variants").get<std::vector<std::string>>();
        for (const auto& workload : request.at("workloads"))
            for (int horizon : request.at("horizons"))
                for (int repeat = 0; repeat < request.value("acceleration_repeats", 2); ++repeat)
                    for (std::size_t order = 0; order < variants.size(); ++order)
                    {
                        const auto& label = variants[repeat % 2 ? variants.size() - 1 - order : order];
                        const bool initialization = label.rfind("init_", 0) == 0;
                        const auto variant = initialization ? std::string("latency_prefix_lqr") : label;
                        auto r = request;
                        if (label != "working")
                        {
                            const auto settings = initialization ? experiment::initializationVariant(label)
                                                                 : std::pair<double, int>{0, -1};
                            r["hpipm_mu0"] = settings.first;
                            r["hpipm_split_step"] = settings.second;
                        }
                        const bool tail_variant = variant.rfind("tail_", 0) == 0;
                        const bool latency_variant = variant.rfind("latency_", 0) == 0;
                        const bool query_variant = variant.rfind("query_", 0) == 0 || tail_variant || latency_variant;
                        if (latency_variant)
                        {
                            if (variant != "latency_baseline" && variant != "latency_completion" &&
                                variant != "latency_caller" && variant != "latency_fixed" &&
                                variant != "latency_combined" && variant != "latency_reference" &&
                                variant != "latency_uncached" && variant != "latency_caller_uncached" &&
                                variant != "latency_combined_uncached" && variant != "latency_admission" &&
                                variant != "latency_admission_combined" && variant != "latency_lqr" &&
                                variant != "latency_lqr_admission" && variant != "latency_prefix" && variant != "latency_prefix_lqr")
                                throw std::invalid_argument("unknown latency profile variant");
                            r["seeded_selection"] = r["vector_supports"] = true;
                            r["pin_query_workers"] = false;
                            r["query_workers"] = 8;
                            r["query_task_completion"] = variant != "latency_baseline" &&
                                variant != "latency_fixed" && variant != "latency_uncached" && variant != "latency_admission";
                            if (variant == "latency_lqr" || variant == "latency_lqr_admission" ||
                                variant == "latency_prefix" || variant == "latency_prefix_lqr")
                                r["query_task_completion"] = false;
                            r["query_caller_participates"] = variant == "latency_caller" ||
                                variant == "latency_combined" || variant == "latency_reference" ||
                                variant == "latency_caller_uncached" || variant == "latency_combined_uncached" ||
                                variant == "latency_admission_combined";
                            r["fixed_query_selection"] = variant == "latency_fixed" ||
                                variant == "latency_combined" || variant == "latency_reference" ||
                                variant == "latency_combined_uncached" || variant == "latency_admission_combined";
                            r["reuse_self_rows"] = variant.find("uncached") == std::string::npos;
                            r["self_cache_admission"] = variant == "latency_admission" || variant == "latency_admission_combined";
                            if (variant == "latency_lqr_admission") r["self_cache_admission"] = true;
                            r["hpipm_lqr_row_hint"] = variant == "latency_lqr" || variant == "latency_lqr_admission" ||
                                variant == "latency_prefix_lqr";
                            r["prefix_jacobians"] = variant == "latency_prefix" || variant == "latency_prefix_lqr";
                            r["hpipm_reference_row_hint"] = variant == "latency_reference";
                            r["hpipm_constraint_margin_m"] = variant == "latency_reference" ? .001 : .005;
                        }
                        else if (tail_variant)
                        {
                            if (variant != "tail_baseline" && variant != "tail_completion" &&
                                variant != "tail_seven" && variant != "tail_six" &&
                                variant != "tail_wide10" && variant != "tail_wide15" && variant != "tail_full" &&
                                variant != "tail_reference")
                                throw std::invalid_argument("unknown tail profile variant");
                            r["seeded_selection"] = r["vector_supports"] = true;
                            r["pin_query_workers"] = false;
                            r["query_task_completion"] = variant != "tail_baseline";
                            r["query_workers"] = variant == "tail_seven" ? 7 : variant == "tail_six" ? 6 : 8;
                            r["hpipm_constraint_margin_m"] = variant == "tail_wide10" ? .010 :
                                                              variant == "tail_wide15" ? .015 : .005;
                            r["hpipm_reference_row_hint"] = variant == "tail_reference";
                        }
                        else if (query_variant)
                        {
                            if (variant != "query_baseline" && variant != "query_seeded" &&
                                variant != "query_vector" && variant != "query_combined" &&
                                variant != "query_affinity" && variant != "query_all")
                                throw std::invalid_argument("unknown query profile variant");
                            r["seeded_selection"] = variant == "query_seeded" || variant == "query_combined" ||
                                                    variant == "query_all";
                            r["vector_supports"] = variant == "query_vector" || variant == "query_combined" ||
                                                  variant == "query_all";
                            r["pin_query_workers"] = variant == "query_affinity" || variant == "query_all";
                        }
                        r["goal"] = workload.at("goal");
                        if (workload.contains("start")) r["start"] = workload.at("start");
                        r["group_minima"] = true;
                        r["hpipm_riccati_algorithm"] = variant == "baseline" ? 0 : -1;
                        r["fused_queries"] = variant != "baseline" && variant != "riccati";
                        r["reuse_supports"] =
                            variant == "support" || variant == "combined" || variant == "screen_support";
                        r["hpipm_dual_warm_start"] =
                            variant == "dual" || variant == "half_dual" || variant == "hot" || variant == "combined";
                        r["hpipm_hot_start"] = variant == "hot" || variant == "combined";
                        r["hpipm_state_scaling"] = variant == "scaled" || variant == "combined";
                        r["hpipm_reachable_screening"] = variant == "reachable" || variant == "combined" ||
                                                         variant == "screen_support" || variant == "working" ||
                                                         variant == "optimal" || variant == "working_optimal" || query_variant;
                        r["hpipm_constraint_generation"] = variant == "working" || variant == "working_optimal" || query_variant;
                        if (variant == "tail_full") r["hpipm_constraint_generation"] = false;
                        r["hpipm_optimality_screening"] = variant == "optimal" || variant == "working_optimal";
                        int condensed = 0;
                        if (variant == "half" || variant == "half_dual")
                            condensed = std::max(1, horizon / 2);
                        else if (variant == "quarter")
                            condensed = std::max(1, horizon / 4);
                        else if (variant == "four")
                            condensed = std::min(horizon, 4);
                        else if (variant != "baseline" && variant != "riccati" && variant != "fused" &&
                                 variant != "dual" && variant != "hot" && variant != "scaled" &&
                                 variant != "reachable" && variant != "combined" && variant != "support" &&
                                 variant != "screen_support" && variant != "working" && variant != "optimal" &&
                                 variant != "working_optimal" && !query_variant)
                            throw std::invalid_argument("unknown solver profile variant");
                        r["hpipm_condensed_horizon"] = condensed;
                        auto provider = std::make_shared<experiment::BsplineProvider>(r);
                        auto controller = stream(r, horizon, provider);
                        if (request.contains("capture_qps"))
                            mpc::captureHpipmReplay(request.value("capture_capacity", 512));
                        Json warmup = Json::array();
                        for (int k = 0; k < 2; ++k)
                        {
                            const auto step = controller->prepareStep();
                            warmup.push_back({{"success", step.ok()}, {"error", step.message}});
                        }
                        provider->resetStatistics();
                        auto run = loop(r, *controller, r.value("maximum_cycles", 200), nullptr, true, provider.get());
                        if (request.contains("capture_qps"))
                        {
                            Json problems = Json::array();
                            for (const auto& p : mpc::takeHpipmReplay()) problems.push_back(experiment::replayJson(p));
                            if (problems.size() >= request.value("capture_capacity", 512u))
                                throw std::runtime_error(
                                    "QP capture reached its bound; increase capture_capacity before replaying");
                            captures.push_back({{"name", workload.at("name")}, {"problems", problems}});
                            const auto bytes =
                                Json::to_msgpack(Json{{"schema", "microimpc-hpipm-replay-v1"}, {"cases", captures}});
                            std::ofstream file(request.at("capture_qps").get<std::string>(), std::ios::binary);
                            file.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
                            if (!file) throw std::runtime_error("failed to write QP replay dataset");
                        }
                        results.push_back({{"workload", workload.at("name")},
                                           {"horizon", horizon},
                                           {"repeat", repeat},
                                           {"execution_order", order},
                                           {"variant", label},
                                           {"warmup", warmup},
                                           {"configuration",
                                            {{"riccati", r["hpipm_riccati_algorithm"]},
                                             {"condensed_horizon", condensed},
                                             {"fused_queries", r["fused_queries"]},
                                             {"dual_warm_start", r["hpipm_dual_warm_start"]},
                                             {"hot_start", r["hpipm_hot_start"]},
                                             {"mu0", r.value("hpipm_mu0", 0.)},
                                             {"split_step", r.value("hpipm_split_step", -1)},
                                             {"state_scaling", r["hpipm_state_scaling"]},
                                             {"reachable_screening", r["hpipm_reachable_screening"]},
                                             {"constraint_generation", r["hpipm_constraint_generation"]},
                                             {"reference_row_hint", r.value("hpipm_reference_row_hint", false)},
                                             {"lqr_row_hint", r.value("hpipm_lqr_row_hint", false)},
                                             {"constraint_margin_m", r.value("hpipm_constraint_margin_m", .005)},
                                             {"optimality_screening", r["hpipm_optimality_screening"]},
                                             {"seeded_selection", r.value("seeded_selection", false)},
                                             {"vector_supports", r.value("vector_supports", false)},
                                             {"pin_query_workers", r.value("pin_query_workers", false)},
                                             {"query_task_completion", r.value("query_task_completion", false)},
                                             {"query_caller_participates", r.value("query_caller_participates", false)},
                                             {"fixed_query_selection", r.value("fixed_query_selection", false)},
                                             {"reuse_self_rows", r.value("reuse_self_rows", true)},
                                             {"self_cache_admission", r.value("self_cache_admission", false)},
                                             {"prefix_jacobians", r.value("prefix_jacobians", false)},
                                             {"query_workers", r.value("query_workers", 8)},
                                             {"reuse_supports", r["reuse_supports"]}}},
                                           {"run", run},
                                           {"provider", provider->statistics()}});
                        std::ofstream(r.at("output_json").get<std::string>()) << results.dump(2) << '\n';
                        std::cout << "Solver " << workload.at("name") << " N=" << horizon << " variant=" << label
                                  << " repeat=" << repeat << " reached=" << run.at("reached") << '\n'
                                  << std::flush;
                    }
        return results;
    }

}  // namespace
int main(int argc, char** argv)
{
    try
    {
        mora::SetLoggerLevel(mora::LogLevel::kSilence);
        if (argc != 2) throw std::runtime_error("usage: compare_bspline request.json");
        Json request;
        std::ifstream(argv[1]) >> request;
        const std::string action = request.at("action");
        if (action != "audit" && action != "run" && action != "profile" && action != "self_profile" &&
            action != "acceleration_profile" && action != "continuation_audit" && action != "solver_profile")
            throw std::runtime_error("unsupported comparison action");
        const auto result = action == "audit" ? audit(request) : action == "profile" ? profile(request) :
                            action == "self_profile" ? selfProfile(request) :
                            action == "solver_profile" ? solverProfile(request) :
                            action == "acceleration_profile" ? accelerationProfile(request) :
                            action == "continuation_audit" ? [&] {
                                request["continuation_audit"]=true;
                                request["acceleration_stages"]=Json::array({4});
                                request["acceleration_repeats"]=1;
                                return accelerationProfile(request);
                            }() : run(request);
        std::ofstream(request.at("output_json").get<std::string>()) << result.dump(2) << '\n';
        std::cout << "Wrote " << request.at("output_json") << '\n';
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
