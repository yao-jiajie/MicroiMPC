// Offline point-query and single-thread latency probe for the external kernel.
#include "bspline.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::invalid_argument("usage: bspline_point_probe request.json");
        nlohmann::json request, metadata;
        std::ifstream(argv[1]) >> request;
        const std::filesystem::path path = request.at("field_metadata").get<std::string>();
        std::ifstream(path) >> metadata;
        if (metadata.at("field_kind") != "static_signed_distance_bspline" || !metadata.at("complete").get<bool>() ||
            metadata.at("cover_radius_m") != 0 || metadata.at("interpolation_correction_m") != 0)
            throw std::invalid_argument("expected unshifted signed controls");
        method05::Policy policy(metadata.at("resolution_m"), metadata.at("cap_m"), true);
        method05::Box bounds{metadata.at("control_lower").get<method05::Key>(),
                             metadata.at("control_upper_exclusive").get<method05::Key>()};
        method05::Field field(policy, bounds, path.parent_path() / "controls.float64.bin");
        const auto input = request.at("points_binary").get<std::string>();
        const auto bytes = std::filesystem::file_size(input);
        if (!bytes || bytes % sizeof(method05::Point)) throw std::invalid_argument("invalid FP64 xyz data");
        std::vector<method05::Point> points(bytes / sizeof(method05::Point));
        std::ifstream data(input, std::ios::binary);
        if (!data.read(reinterpret_cast<char*>(points.data()), bytes)) throw std::runtime_error("point input failed");
        std::vector<std::array<double, 4>> samples(points.size());
        const auto domain_lower = metadata.at("query_lower_m").get<method05::Point>();
        const auto domain_upper = metadata.at("query_upper_m").get<method05::Point>();
        const auto started = std::chrono::steady_clock::now();
        for (std::size_t i = 0; i < points.size(); ++i) {
            for (int axis = 0; axis < 3; ++axis)
                if (points[i][axis] < domain_lower[axis] || points[i][axis] > domain_upper[axis])
                    throw std::out_of_range("point exceeds declared query box");
            const auto value = field.sample(points[i]);
            samples[i] = {value.value, value.gradient[0], value.gradient[1], value.gradient[2]};
        }
        const double first_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        std::ofstream output(request.at("samples_binary").get<std::string>(), std::ios::binary);
        output.write(reinterpret_cast<const char*>(samples.data()), samples.size() * sizeof(samples[0]));
        output.close();
        const std::size_t batch = request.value("sphere_batch", std::size_t{667});
        const int repeats = request.value("repeats", 20);
        if (!batch || batch > points.size() || repeats < 1 || repeats > 1000)
            throw std::invalid_argument("invalid benchmark scope");
        const std::size_t benchmark_points = request.value("benchmark_point_count", points.size());
        if (!benchmark_points || benchmark_points > points.size() || benchmark_points % batch)
            throw std::invalid_argument("benchmark points must be complete sphere batches");
        const std::size_t groups = benchmark_points / batch;
        std::vector<double> timings;
        volatile double checksum = 0;
        for (int repeat = -1; repeat < repeats; ++repeat) {
            for (std::size_t group = 0; group < groups; ++group) {
                const auto begin = std::chrono::steady_clock::now();
                double sum = 0;
                for (std::size_t i = 0; i < batch; ++i) {
                    const auto s = field.sample(points[group * batch + i]);
                    sum += s.value + s.gradient[0] + s.gradient[1] + s.gradient[2];
                }
                checksum = sum;
                const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
                if (repeat >= 0) timings.push_back(seconds);
            }
        }
        std::sort(timings.begin(), timings.end());
        auto percentile = [&](double p) { return timings[std::size_t(p * (timings.size() - 1))]; };
        double mean = 0; for (const auto t : timings) mean += t; mean /= timings.size();
        nlohmann::json report{{"threads", 1}, {"points", points.size()}, {"first_pass_seconds", first_seconds},
            {"batch_points", batch}, {"timed_batches", timings.size()}, {"batch_mean_seconds", mean},
            {"batch_p50_seconds", percentile(.5)}, {"batch_p95_seconds", percentile(.95)},
            {"batch_p99_seconds", percentile(.99)}, {"batch_max_seconds", timings.back()},
            {"scope", "single-thread field value and spatial gradient, all spheres; excludes FK, QP and MORA"}};
        std::ofstream(request.at("timing_json").get<std::string>()) << report.dump(2) << '\n';
        std::cout << report.dump() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
