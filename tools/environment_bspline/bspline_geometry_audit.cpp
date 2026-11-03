// Offline level-set sampling and numerical solid-cover check. Geometry remains
// the exported MORA snapshot; this program never participates in online control.
#include "bspline.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace {
using Point = method05::Point;
using Json = nlohmann::json;
struct Bounds { Point lower, upper; };
struct Piece { std::string name; Bounds bounds; std::vector<std::array<double, 4>> planes; };
Point center(const Bounds& b) {
    Point p{};
    for (int a = 0; a < 3; ++a) p[a] = (b.lower[a] + b.upper[a]) / 2;
    return p;
}
double radius(const Bounds& b) {
    double sum = 0;
    for (int a = 0; a < 3; ++a) sum += std::pow((b.upper[a] - b.lower[a]) / 2, 2);
    return std::sqrt(sum);
}
int longest(const Bounds& b) {
    int axis = 0;
    for (int a = 1; a < 3; ++a)
        if (b.upper[a] - b.lower[a] > b.upper[axis] - b.lower[axis]) axis = a;
    return axis;
}
void split(const Bounds& b, std::vector<Bounds>& stack) {
    const int axis = longest(b);
    auto low = b, high = b;
    low.upper[axis] = high.lower[axis] = (b.lower[axis] + b.upper[axis]) / 2;
    stack.push_back(high);
    stack.push_back(low);
}
bool disjoint(const Bounds& b, const Piece& piece) {
    for (const auto& plane : piece.planes) {
        double minimum = plane[3];
        for (int a = 0; a < 3; ++a) minimum += plane[a] * (plane[a] >= 0 ? b.lower[a] : b.upper[a]);
        if (minimum > 1e-10) return true;
    }
    return false;
}
bool inside(const Point& p, const Piece& piece) {
    for (const auto& plane : piece.planes)
        if (plane[0]*p[0] + plane[1]*p[1] + plane[2]*p[2] + plane[3] > 1e-10) return false;
    return true;
}
struct Evaluator {
    const method05::Field& field;
    double shift, lipschitz, guard;
    double operator()(const Point& p) const { return field.value(p) - shift; }
    double variation(const Bounds& b) const { return lipschitz * radius(b) + guard; }
};

double local_variation(const Bounds& b, const method05::QueryCache& cache, const Evaluator& f) {
    // A box shorter than h crosses at most two polynomial cells per axis.
    // The corner stencils then contain every tensor cell intersecting the box.
    // Cubic derivatives are convex combinations of adjacent coefficient
    // differences divided by h; these bounds retain zero tangential variation
    // near a planar surface, unlike a global Euclidean Lipschitz constant.
    for (int a = 0; a < 3; ++a) {
        auto low = cache.stencils[0].first[a], high = low;
        for (const auto& s : cache.stencils) { low = std::min(low, s.first[a]); high = std::max(high, s.first[a]); }
        if (high-low > 1) return f.variation(b);
    }
    Point difference{};
    for (const auto& s : cache.stencils)
        for (int x = 0; x < 4; ++x) for (int y = 0; y < 4; ++y) for (int z = 0; z < 4; ++z) {
            const int slot = x*16 + y*4 + z;
            if (x < 3) difference[0] = std::max(difference[0], std::abs(s.deficits[slot+16]-s.deficits[slot]));
            if (y < 3) difference[1] = std::max(difference[1], std::abs(s.deficits[slot+4]-s.deficits[slot]));
            if (z < 3) difference[2] = std::max(difference[2], std::abs(s.deficits[slot+1]-s.deficits[slot]));
        }
    double variation = f.guard;
    for (int a = 0; a < 3; ++a) variation += difference[a]/f.field.policy().h*(b.upper[a]-b.lower[a])/2;
    return std::min(f.variation(b), variation);
}

Json cover(const Evaluator& f, const Piece& piece, double minimum_extent) {
    std::vector<Bounds> stack{piece.bounds};
    std::size_t visited = 0, excluded = 0, covered = 0, unresolved = 0;
    double maximum_upper = -INFINITY;
    Json leak = nullptr;
    while (!stack.empty()) {
        auto b = stack.back(); stack.pop_back();
        if (++visited > 100000000) throw std::runtime_error("solid-cover node budget exceeded");
        if (disjoint(b, piece)) { ++excluded; continue; }
        const auto p = center(b);
        const auto value = f(p), upper = value + f.variation(b);
        if (upper <= 0) { ++covered; maximum_upper = std::max(maximum_upper, upper); continue; }
        if (inside(p, piece) && value > f.guard) {
            leak = {{"point_world_m", p}, {"shifted_field_m", value}};
            break;
        }
        const int axis = longest(b);
        if (b.upper[axis] - b.lower[axis] <= minimum_extent) { ++unresolved; continue; }
        split(b, stack);
    }
    return {{"name", piece.name}, {"visited_boxes", visited}, {"plane_excluded_boxes", excluded},
        {"covered_boxes", covered}, {"unresolved_boxes", unresolved}, {"uncovered_witness", leak},
        {"maximum_accepted_field_upper_m", std::isfinite(maximum_upper) ? Json(maximum_upper) : Json(nullptr)},
        {"passed", unresolved == 0 && leak.is_null()}};
}

struct Edge {
    std::array<std::int64_t, 6> key;
    bool operator==(const Edge& other) const { return key == other.key; }
};
struct EdgeHash {
    std::size_t operator()(const Edge& edge) const {
        std::size_t hash = 0;
        for (auto n : edge.key) hash ^= std::hash<std::int64_t>{}(n) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
        return hash;
    }
};
Json surface(const Evaluator& f, const std::vector<Bounds>& regions, double extent,
             double hidden_extent, const std::string& output_path) {
    std::ofstream output(output_path, std::ios::binary);
    if (!output) throw std::runtime_error("cannot open level-set output");
    std::unordered_set<Edge, EdgeHash> seen;
    std::size_t visited = 0, excluded = 0, crossing_boxes = 0, unresolved = 0, roots = 0;
    double residual = 0, final_width = 0;
    std::vector<Point> corners(8);
    std::vector<double> values;
    method05::QueryCache cache;
    for (const auto& region : regions) {
        std::vector<Bounds> stack{region};
        while (!stack.empty()) {
            const auto b = stack.back(); stack.pop_back();
            if (++visited > 100000000) throw std::runtime_error("level-set node budget exceeded");
            const double mid_value = f(center(b));
            if (std::abs(mid_value) > f.variation(b)) { ++excluded; continue; }
            const int axis = longest(b);
            if (b.upper[axis] - b.lower[axis] > extent) { split(b, stack); continue; }
            bool crossing = false;
            for (int corner = 0; corner < 8; ++corner) {
                for (int a = 0; a < 3; ++a) corners[corner][a] = corner & (1 << a) ? b.upper[a] : b.lower[a];
            }
            f.field.values(corners, values, cache, false);
            for (auto& v : values) v -= f.shift;
            for (int a = 0; a < 3; ++a) for (int i = 0; i < 8; ++i) {
                if (i & (1 << a)) continue;
                const int j = i | (1 << a);
                if ((values[i] <= 0) == (values[j] <= 0)) continue;
                crossing = true;
                Edge edge{};
                for (int d = 0; d < 3; ++d) {
                    edge.key[d] = std::llround(corners[i][d] * 1e10);
                    edge.key[d+3] = std::llround(corners[j][d] * 1e10);
                }
                if (!seen.insert(edge).second) continue;
                auto low = corners[i], high = corners[j];
                const bool low_positive = values[i] > 0;
                while (high[a] - low[a] > 1e-9) {
                    Point p = low; p[a] = (low[a] + high[a]) / 2;
                    if ((f(p) > 0) == low_positive) low = p; else high = p;
                }
                Point point = low; point[a] = (low[a] + high[a]) / 2;
                residual = std::max(residual, std::abs(f(point)));
                final_width = std::max(final_width, high[a] - low[a]);
                output.write(reinterpret_cast<const char*>(point.data()), sizeof(point));
                ++roots;
            }
            if (crossing) ++crossing_boxes;
            else if (std::abs(mid_value) > local_variation(b, cache, f)) ++excluded;
            else if (b.upper[axis] - b.lower[axis] > hidden_extent) split(b, stack);
            else ++unresolved;
        }
    }
    output.close();
    if (!output) throw std::runtime_error("level-set output failed");
    return {{"visited_boxes", visited}, {"excluded_boxes", excluded}, {"crossing_boxes", crossing_boxes},
        {"unresolved_same_sign_boxes", unresolved}, {"root_points", roots},
        {"maximum_root_field_residual_m", residual}, {"maximum_root_bracket_width_m", final_width},
        {"crossing_box_max_extent_m", extent}, {"same_sign_min_extent_m", hidden_extent},
        {"complete_surface_certificate", false}};
}

void self_test() {
    method05::Policy policy(.25, 2, true);
    method05::Box controls{{-4,-4,-4}, {4,4,4}};
    Piece cube{"cube", {{-.4,-.4,-.4}, {.4,.4,.4}},
        {{1,0,0,-.4},{-1,0,0,-.4},{0,1,0,-.4},{0,-1,0,-.4},{0,0,1,-.4},{0,0,-1,-.4}}};
    method05::Field solid(policy, controls, std::vector<double>(512, -.1));
    if (!cover({solid,0,0,1e-8},cube,.01).at("passed").get<bool>())
        throw std::runtime_error("constant solid was not covered");
    auto data = std::vector<double>(512, -.1);
    for (int z = 3; z <= 4; ++z) for (int y = 3; y <= 4; ++y) for (int x = 3; x <= 4; ++x)
        data[x + 8*(y + 8*z)] = .4;
    method05::Field hollow(policy, controls, data);
    // This hole is internal; checking only the cube's boundary would miss it.
    const auto leak = cover({hollow,0,4,1e-8},cube,.01);
    if (leak.at("uncovered_witness").is_null()) throw std::runtime_error("internal hole was missed");
    Piece outside = cube; outside.planes = {{1,0,0,2}};
    if (!disjoint(outside.bounds, outside)) throw std::runtime_error("plane exclusion failed");
    std::vector<double> planar(512);
    for (int z = 0; z < 8; ++z) for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x)
        planar[x+8*(y+8*z)] = (z-4+.5)*policy.h;
    method05::Field plane(policy, controls, planar);
    Bounds box{{-.1,-.1,.04}, {.1,.1,.06}};
    std::vector<Point> corners(8); std::vector<double> values; method05::QueryCache cache;
    for (int i = 0; i < 8; ++i) for (int a = 0; a < 3; ++a)
        corners[i][a] = i & (1 << a) ? box.upper[a] : box.lower[a];
    plane.values(corners, values, cache, false);
    const auto variation = local_variation(box, cache, {plane,0,2,1e-8});
    if (std::abs(variation-.01000001) > 1e-12 || std::abs(plane.value(center(box))-.05) > 1e-12)
        throw std::runtime_error("planar local derivative bound failed");
    std::cout << "constant cover, internal-hole detection, plane exclusion and local derivative bound: PASS\n";
}
}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--self-test") { self_test(); return 0; }
        if (argc != 2) throw std::invalid_argument("usage: bspline_geometry_audit request.json");
        Json request, metadata;
        std::ifstream(argv[1]) >> request;
        const auto path = std::filesystem::path(request.at("field_metadata").get<std::string>());
        std::ifstream(path) >> metadata;
        if (!metadata.at("complete").get<bool>() || metadata.at("field_kind") != "static_signed_distance_bspline" ||
            metadata.at("interpolation_correction_m") != 0 || metadata.at("cover_radius_m") != 0)
            throw std::invalid_argument("expected raw signed field");
        method05::Field field({metadata.at("resolution_m"), metadata.at("cap_m"), true},
            {metadata.at("control_lower").get<method05::Key>(), metadata.at("control_upper_exclusive").get<method05::Key>()},
            path.parent_path() / metadata.at("data_file").get<std::string>());
        const auto started = std::chrono::steady_clock::now();
        const auto& bound = field.prepare_query_bounds(1);
        double square = 0;
        for (auto d : bound.adjacent_difference) square += std::pow(d / field.policy().h, 2);
        const double lipschitz = std::nextafter(std::sqrt(square), INFINITY);
        Evaluator f{field, request.at("shift_m"), lipschitz, bound.arithmetic_guard};
        Bounds domain{metadata.at("query_lower_m").get<Point>(), metadata.at("query_upper_m").get<Point>()};
        Json result{{"adjacent_control_difference_m", bound.adjacent_difference},
            {"spatial_lipschitz_bound", lipschitz}, {"field_arithmetic_guard_m", bound.arithmetic_guard},
            {"controls_scanned", bound.controls_scanned}, {"formal_interval_certificate", false}};
        const auto mode = request.at("mode").get<std::string>();
        if (mode == "surface") {
            std::vector<Bounds> regions;
            if (request.contains("regions")) for (const auto& r : request.at("regions")) {
                Bounds b{r.at("lower_m").get<Point>(),r.at("upper_m").get<Point>()};
                for (int a = 0; a < 3; ++a)
                    if (b.lower[a] < domain.lower[a] || b.upper[a] > domain.upper[a] || b.upper[a] <= b.lower[a])
                        throw std::invalid_argument("invalid sampling region");
                regions.push_back(b);
            } else regions.push_back(domain);
            result["surface"] = surface(f, regions, request.value("extent_m", .002),
                request.value("hidden_extent_m", .00025), request.at("points_binary"));
        } else if (mode == "volume") {
            result["pieces"] = Json::array();
            for (const auto& item : request.at("pieces")) {
                Piece p{item.at("name"), {item.at("lower_m").get<Point>(),item.at("upper_m").get<Point>()},
                    item.at("planes").get<std::vector<std::array<double,4>>>()};
                bool empty = false;
                for (int a = 0; a < 3; ++a) {
                    p.bounds.lower[a] = std::max(p.bounds.lower[a], domain.lower[a]);
                    p.bounds.upper[a] = std::min(p.bounds.upper[a], domain.upper[a]);
                    empty |= p.bounds.upper[a] <= p.bounds.lower[a];
                }
                if (empty) continue;
                const auto checked = cover(f, p, request.value("minimum_extent_m", .000125));
                result["pieces"].push_back(checked);
                std::cout << checked.dump() << '\n' << std::flush;
            }
        } else throw std::invalid_argument("unknown audit mode");
        result["elapsed_seconds"] = std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
        std::ofstream(request.at("report_json").get<std::string>()) << result.dump(2) << '\n';
        std::cout << "Audit completed in " << result["elapsed_seconds"] << " seconds\n";
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
