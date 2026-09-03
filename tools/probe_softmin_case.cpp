// Find poses where one link carries two close collision pairs (near-ties):
// the scenario soft-min row aggregation is for. Sweeps the deep-reach line
// (park -> inside the machine) with small axis jitter and reports every pose
// where a link has >= 2 pairs within `tie_mm` of each other.
//
//   cmake --build build -j$(nproc) --target microi_mpc_shared
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_softmin_case.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_softmin_case
//   ./build/probe_softmin_case [scene_dir] [tie_mm]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"

using namespace microi_mpc;
using microi_mpc::collision::CollisionQuery;
using microi_mpc::collision::ContactRow;
using microi_mpc::collision::SceneLoader;

namespace
{
    const JointPosition kStart{2.28517646, 1.42961299, -2.49365042, 1.09394666, -0.15733236, -1.56964306};
    const JointPosition kGoal{1.56411421, 0.93841741, -1.41958045, -0.04423401, 1.55078545, -0.02808721};
    constexpr double kSafe = 0.015;

    JointPosition lerp(const JointPosition &a, const JointPosition &b, double t)
    {
        JointPosition out{};
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            out[j] = a[j] + (b[j] - a[j]) * t;
        }
        return out;
    }
}  // namespace

int main(int argc, char **argv)
{
    const std::string scene = (argc > 1 && argv[1][0] != '\0') ? argv[1] : SceneLoader::resolveSceneDir();
    const double tie_mm = argc > 2 ? std::atof(argv[2]) : 3.0;

    auto limit = robot_model::getJbtC12aDefaultLimits();
    MicroiMPC stream;
    stream.model().setJointLimit(limit);
    MicroiMPCConfig cfg;
    cfg.cbf.enabled = true;
    cfg.collision.safe_distance_m = kSafe;
    if (auto r = stream.configure(cfg); !r)
    {
        std::printf("configure failed: %s\n", r.message.c_str());
        return 1;
    }
    if (auto r = stream.loadScene(scene); !r)
    {
        std::printf("loadScene failed: %s\n", r.message.c_str());
        return 1;
    }

    // Raw rows come from a shadow CollisionQuery (the runtime does not expose
    // them); poses are converted through the same model the runtime uses.
    CollisionQuery shadow;
    {
        auto loaded = SceneLoader::load(scene);
        if (!loaded)
        {
            std::printf("SceneLoader::load failed: %s\n", loaded.message.c_str());
            return 1;
        }
        if (auto r = shadow.initialize(std::move(loaded.value), cfg.collision); !r)
        {
            std::printf("shadow init failed: %s\n", r.message.c_str());
            return 1;
        }
    }
    const std::vector<double> jitters = {0.0, 0.03, -0.03, 0.06};
    int ties = 0;
    int poses = 0;
    const int n = 100;
    for (int i = 0; i <= n; ++i)
    {
        const double t = static_cast<double>(i) / n;
        for (const double jit : jitters)
        {
            JointPosition q = lerp(kStart, kGoal, t);
            if (jit != 0.0)
            {
                q[1] += jit;
                q[2] -= jit;
            }
            const JointPosition q_model = stream.model().commandToModel(q);
            std::vector<ContactRow> rows;
            if (auto got = shadow.query(q_model, rows); !got)
            {
                continue;
            }
            ++poses;
            // group rows by group_id, keep the two closest per group
            std::vector<ContactRow> top = rows;
            std::sort(top.begin(), top.end(), [](const ContactRow &a, const ContactRow &b) { return a.h < b.h; });
            std::vector<ContactRow> per_group_first;
            std::vector<ContactRow> per_group_second;
            std::vector<bool> seen_first(4096, false);
            for (const auto &r : top)
            {
                const int g = r.group_id;
                if (g < 0 || g >= static_cast<int>(seen_first.size()))
                {
                    continue;
                }
                if (!seen_first[static_cast<size_t>(g)])
                {
                    seen_first[static_cast<size_t>(g)] = true;
                    per_group_first.push_back(r);
                }
                else if (per_group_second.size() == per_group_first.size() - 1)
                {
                    per_group_second.push_back(r);
                }
            }
            for (size_t k = 0; k < per_group_first.size(); ++k)
            {
                if (k < per_group_second.size())
                {
                    const double gap_mm = (per_group_second[k].h - per_group_first[k].h) * 1000.0;
                    if (gap_mm < tie_mm)
                    {
                        ++ties;
                        std::printf(
                            "tie t=%.2f jit=%+.2f  group=%d  h=[%+.2f, %+.2f] mm  gap=%.2f mm\\n  %s\\n  %s\\n", t,
                            jit, per_group_first[k].group_id, per_group_first[k].h * 1000.0,
                            per_group_second[k].h * 1000.0, gap_mm, per_group_first[k].pair_key.c_str(),
                            per_group_second[k].pair_key.c_str());
                    }
                }
            }
        }
    }
    std::printf("scanned %d poses, %d same-link near-ties (gap < %.1f mm)\n", poses, ties, tie_mm);
    return 0;
}
