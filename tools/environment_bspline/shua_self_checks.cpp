#include "shua_self_collision.h"

#include <iostream>
#include <limits>

using namespace microi_mpc;
using experiment::ShuaSelfCollision;
using Json = nlohmann::json;

int main(int argc, char** argv)
{
    try
    {
        if (argc != 2) throw std::runtime_error("usage: shua_self_checks SCENE_DIRECTORY");
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        auto loaded = collision::SceneLoader::load(argv[1], 0, options);
        if (!loaded) throw std::runtime_error(loaded.message);
        Json model{{"bodies", Json::array()}};
        int id = 0;
        for (int link = 0; link < 7; ++link)
        {
            Json body{{"id", link ? "link" + std::to_string(link) : "base_link"}, {"spheres", Json::array()}};
            body["spheres"].push_back({{"id", id++}, {"center_m", {0., 0., 0.}}, {"radius_m", .01}});
            if (link == 3)
                body["spheres"].push_back({{"id", id++}, {"center_m", {0., .05, 0.}}, {"radius_m", .01}});
            model["bodies"].push_back(body);
        }
        model["sphere_count"] = id;
        for (bool shared : {false, true})
        {
        ShuaSelfCollision query(model, shared);
        query.initialize(loaded.value);
        if (query.pairCount() != 12) throw std::runtime_error("source pair rules changed");
        std::array<mora::SE3, 7> poses;
        for (int link = 0; link < 7; ++link)
        {
            poses[link] = mora::SE3::Identity();
            poses[link].translation()[0] = .2 * link;
        }
        poses[3].translation()[0] = .1;
        const auto find = [&](const auto& results) -> ShuaSelfCollision::Witness {
            if (results.size() != 12) throw std::runtime_error("a link-pair minimum disappeared");
            for (const auto& result : results) if (result.link_a == 0 && result.link_b == 3) return result;
            throw std::runtime_error("base/link3 pair missing");
        };
        auto first = find(query.query(poses));
        if (first.sphere_b != 3 || std::abs(first.distance - (.08 - ShuaSelfCollision::kDistanceGuardM)) > 1e-12)
            throw std::runtime_error("separated sphere distance or witness incorrect");
        poses[3].translation()[1] = -.05;
        auto second = find(query.query(poses));
        if (second.sphere_b != 4 || std::abs(first.distance - second.distance) > 1e-12)
            throw std::runtime_error("nearest sphere did not update at the new pose");
        poses[3].translation() = Eigen::Vector3d(.015, 0, 0);
        auto penetrating = find(query.query(poses));
        if (std::abs(penetrating.distance - (-.005 - ShuaSelfCollision::kDistanceGuardM)) > 1e-12 ||
            (penetrating.normal - Eigen::Vector3d(-1, 0, 0)).norm() > 1e-12)
            throw std::runtime_error("overlap distance or separating direction incorrect");
        const auto must_reject = [&] {
            bool rejected = false;
            try { query.query(poses); } catch (const std::exception&) { rejected = true; }
            if (!rejected) throw std::runtime_error("invalid geometry was accepted");
        };
        poses[3].translation().setZero();
        must_reject();
        poses[3].translation()[0] = std::numeric_limits<double>::quiet_NaN();
        must_reject();
        poses[3].translation()[0] = 2.1;
        must_reject();
        }
        std::cout << Json{{"passed", true}, {"checks", 14}, {"enabled_pairs", 12},
                          {"scope", "pair coverage, signed overlap, changing witnesses, degenerate/nonfinite/out-of-range rejection"}}.dump(2) << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
