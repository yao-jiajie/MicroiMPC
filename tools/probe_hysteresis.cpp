// Sweep CollisionQuery::witness_hysteresis_m on the realtime.py regulate configuration
// (park→load, SPEED=0.05, SAFE=15 mm, 32 ms window, CBF on).
//
//   cmake --build build -j$(nproc) --target microi_mpc_shared
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_hysteresis.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_hysteresis
//   ./build/probe_hysteresis [scene_dir]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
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
using microi_mpc::collision::SceneLoaderOptions;

namespace
{

    // Same joints / knobs as example/python/realtime.py --strategy regulate
    const JointPosition kParkStart{2.03518, 1.07961, -0.84365, 0.693947, -1.15733, -1.56964};
    const JointPosition kParkGoal{1.63518, 0.929613, -1.59365, 2.84395, 1.64267, -1.56964};
    // direct_p2p_cbf: straight line through the machine frame.
    const JointPosition kDeepStart{2.28517646, 1.42961299, -2.49365042, 1.09394666, -0.15733236, -1.56964306};
    const JointPosition kDeepGoal{1.56411421, 0.93841741, -1.41958045, -0.04423401, 1.55078545, -0.02808721};

    JointPosition kStart = kParkStart;
    JointPosition kGoal = kParkGoal;
    constexpr double kSpeed = 0.05;
    constexpr double kSafe = 0.015;
    constexpr double kWeightJerk = 0.5;
    constexpr double kPeriod = 0.032;
    constexpr double kMaxS = 8.0;

    struct Stats
    {
        bool ok = true;
        std::string error;
        int windows = 0;
        int top_switches = 0;
        int set_switches = 0;
        int slack_1mm = 0;
        int opposing = 0;
        double max_slack = 0.0;
        double min_h = 1e9;
        double max_sticky_extra_m = 0.0;
        double path_vs_zero = 0.0;
        std::set<std::string> unique_top;
        std::set<std::string> unique_any;
        std::vector<JointPosition> path;
        std::string last_top;
    };

    std::string setKey(const std::vector<ContactRow>& rows)
    {
        std::vector<std::string> keys;
        keys.reserve(rows.size());
        for (const auto& r : rows)
        {
            keys.push_back(r.pair_key);
        }
        std::sort(keys.begin(), keys.end());
        std::string out;
        for (const auto& k : keys)
        {
            if (!out.empty())
            {
                out += ";";
            }
            out += k;
        }
        return out;
    }

    int g_per_group = 2;

    Stats runOnce(double hyst_m, const std::string& scene_dir, const std::vector<JointPosition>* ref_path)
    {
        Stats out;
        auto limit = robot_model::getJbtC12aDefaultLimits();
        for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
        {
            limit.velocity_max[j] *= kSpeed;
            limit.acceleration_max[j] *= kSpeed;
            limit.jerk_max[j] *= kSpeed;
        }

        MicroiMPC stream;
        stream.model().setJointLimit(limit);
        MicroiMPCConfig cfg;
        cfg.control_period = kPeriod;
        cfg.mpc.dt = kPeriod;
        cfg.mpc.horizon = 16;
        cfg.mpc.weight_tracking = 100.0;
        cfg.mpc.weight_jerk = kWeightJerk;
        cfg.mpc.polish = false;
        cfg.cbf.enabled = true;
        cfg.cbf.slack.weight_quadratic = 1.0e6;
        cfg.collision.safe_distance_m = kSafe;
        cfg.collision.witness_hysteresis_m = hyst_m;
        cfg.collision.max_rows_per_group = g_per_group;
        if (auto r = stream.configure(cfg); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }
        SceneLoaderOptions opt;
        if (auto r = stream.loadScene(scene_dir, opt); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }
        stream.reset(kStart);
        if (auto r = stream.setGoal(kGoal); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }

        CollisionQuery shadow;
        CollisionQuery::Config qc = cfg.collision;
        auto loaded = SceneLoader::load(scene_dir);
        if (!loaded)
        {
            out.ok = false;
            out.error = loaded.message;
            return out;
        }
        if (auto r = shadow.initialize(std::move(loaded.value), qc); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }

        std::string prev_top;
        std::string prev_set;
        const int max_windows = static_cast<int>(kMaxS / kPeriod);
        for (int k = 0; k < max_windows; ++k)
        {
            const JointPosition q = stream.estimator().commandPosition();
            const JointPosition q_model = stream.model().commandToModel(q);
            std::vector<ContactRow> rows;
            if (auto n = shadow.query(q_model, rows); !n)
            {
                out.ok = false;
                out.error = n.message;
                return out;
            }

            auto step = stream.computeStep();
            if (!step)
            {
                out.ok = false;
                out.error = step.message;
                return out;
            }
            ++out.windows;
            out.path.push_back(step.value.command_rad);
            out.max_slack = std::max(out.max_slack, step.value.max_slack);
            out.min_h = std::min(out.min_h, step.value.min_barrier_h);
            if (step.value.max_slack > 0.001)
            {
                ++out.slack_1mm;
            }
            if (step.value.opposing_rows)
            {
                ++out.opposing;
            }

            if (!rows.empty())
            {
                const std::string& top = rows.front().pair_key;
                out.unique_top.insert(top);
                if (!prev_top.empty() && top != prev_top)
                {
                    ++out.top_switches;
                }
                prev_top = top;
                out.last_top = top;

                if (rows.size() >= 2)
                {
                    const double extra = rows[1].h - rows[0].h;
                    out.max_sticky_extra_m = std::max(out.max_sticky_extra_m, extra);
                }
            }
            for (const auto& r : rows)
            {
                out.unique_any.insert(r.pair_key);
            }
            const std::string sk = setKey(rows);
            if (!prev_set.empty() && sk != prev_set)
            {
                ++out.set_switches;
            }
            prev_set = sk;

            double dq = 0.0;
            for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
            {
                dq = std::max(dq, std::abs(step.value.command_rad[j] - kGoal[j]));
            }
            if (dq < constants::kGoalSettleRad)
            {
                break;
            }
        }

        if (ref_path != nullptr && ref_path->size() == out.path.size())
        {
            double acc = 0.0;
            for (size_t i = 0; i < out.path.size(); ++i)
            {
                for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
                {
                    const double d = out.path[i][j] - (*ref_path)[i][j];
                    acc += d * d;
                }
            }
            out.path_vs_zero = std::sqrt(acc / static_cast<double>(out.path.size() * robot_model::kC12aAxes));
        }
        return out;
    }

}  // namespace

int main(int argc, char** argv)
{
    std::string scene;
    bool deep = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        if (a == "deep")
        {
            deep = true;
        }
        else if (a == "k1")
        {
            g_per_group = 1;
        }
        else
        {
            scene = a;
        }
    }
    if (scene.empty())
    {
        scene = SceneLoader::resolveSceneDir();
    }
    if (deep)
    {
        kStart = kDeepStart;
        kGoal = kDeepGoal;
    }
    const double hy[] = {0.0, 0.001, 0.005, 0.015, 0.050, 0.150};

    std::printf(
        "recipe  %s  K/group=%d  speed=%.2f  safe=%.0f mm  T=%.0f ms  "
        "wj=%.2f  max %.1f s  scene %s\n",
        deep ? "deep-reach (through frame)" : "park→load", g_per_group, kSpeed, kSafe * 1000.0, kPeriod * 1000.0,
        kWeightJerk, kMaxS, scene.c_str());
    std::printf(
        "%7s  win  topΔ  setΔ  uniqT  uniqA  slack>1mm  opp  "
        "maxξ mm  min h mm  2nd-1st mm  |Δq| vs 0\n",
        "hyst");

    std::vector<JointPosition> ref;
    int rc = 0;
    for (double h : hy)
    {
        const Stats st = runOnce(h, scene, h == 0.0 ? nullptr : &ref);
        if (!st.ok)
        {
            std::printf("%6.0fmm  FAIL  %s\n", h * 1000.0, st.error.c_str());
            rc = 1;
            continue;
        }
        if (h == 0.0)
        {
            ref = st.path;
        }
        std::printf("%6.0fmm  %3d  %4d  %4d  %5zu  %5zu  %9d  %3d  %7.3f  %8.2f  %10.2f  %.4e\n", h * 1000.0,
                    st.windows, st.top_switches, st.set_switches, st.unique_top.size(), st.unique_any.size(),
                    st.slack_1mm, st.opposing, st.max_slack * 1000.0, st.min_h * 1000.0, st.max_sticky_extra_m * 1000.0,
                    st.path_vs_zero);
        if (!st.last_top.empty())
        {
            std::printf("         last top %s\n", st.last_top.c_str());
        }
    }
    return rc;
}
