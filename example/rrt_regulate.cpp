/*
 * microi_mpc - Offline RRT plan, walked through the SCM fast layer
 *
 * The 0.2.0 hand-off, offline: MORA RRT-Connect plans park→load around the
 * machine frame (the straight line penetrates ~37 mm and stalls Regulate),
 * then each waypoint is handed to the SCM fast layer one at a time and the
 * loop steps computeStep() until the arm settles on it. The result is the
 * walk's command stream plus per-via diagnostics.
 *
 * This is exactly the long-term slow/fast split minus the planning thread
 * and the via mailbox: same solver, same scene-clone contract, no thread.
 *
 * Usage:
 *   microi_mpc_rrt_regulate [<scene_dir>] [options]
 *     --from j1,..,j6   start configuration (default: park)
 *     --to   j1,..,j6   goal configuration  (default: load)
 *     --safe MM         planner + fast-layer air gap (default 5 mm; the load
 *                       pose is ~5.6 mm from a wall, more is unreachable)
 *     --exclude id,id   static devices to leave out of the scene
 *     --threads N       RRT threads (0 = auto; 1 = deterministic)
 *     --seed N          fixed RRT seed (0 = new seed every run)
 *     --max-time S      RRT time budget (default 8 s)
 *     --dump PREFIX     write PREFIX_commands.csv and PREFIX_vias.csv
 */

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/planner/rrt_planner.h"
#include "microi_mpc/planner/rrt_walk.h"
#include "microi_mpc/planner/workspace_planner.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/version.h"
#include "scene_dir.h"

using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::planner::RrtPlanner;
using microi_mpc::planner::RrtPlannerConfig;
using microi_mpc::planner::ViaWalkOptions;

namespace
{
    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;

    struct Options
    {
        std::string scene_dir;
        JointPosition start = microi_mpc::planner::defaultC12aPark();
        JointPosition goal = microi_mpc::planner::defaultC12aLoadGoal();
        double safe_mm = 5.0;
        std::vector<std::string> excluded;
        unsigned threads = 0;
        size_t seed = 2026;
        double max_time_s = 8.0;
        std::string dump_prefix;
    };

    std::vector<std::string> splitCsv(const std::string& csv)
    {
        std::vector<std::string> out;
        std::stringstream ss(csv);
        std::string field;
        while (std::getline(ss, field, ','))
        {
            if (!field.empty())
            {
                out.push_back(field);
            }
        }
        return out;
    }

    bool parseJoints(const std::string& csv, JointPosition& out)
    {
        const auto fields = splitCsv(csv);
        if (fields.size() != kAxes)
        {
            return false;
        }
        for (size_t i = 0; i < kAxes; ++i)
        {
            try
            {
                out[i] = std::stod(fields[i]);
            }
            catch (const std::exception&)
            {
                return false;
            }
        }
        return true;
    }

    bool writeCommandsCsv(const std::string& file, const std::vector<std::vector<double>>& commands)
    {
        std::ofstream out(file);
        for (const auto& row : commands)
        {
            for (size_t j = 0; j < row.size(); ++j)
            {
                out << (j ? "," : "") << row[j];
            }
            out << "\n";
        }
        return out.good();
    }

    bool writeViasCsv(const std::string& file, const std::vector<JointPosition>& vias,
                      const std::vector<size_t>& steps_per_via)
    {
        std::ofstream out(file);
        out << "via_index,j1,j2,j3,j4,j5,j6,steps\n";
        for (size_t i = 0; i < vias.size(); ++i)
        {
            out << i;
            for (size_t j = 0; j < kAxes; ++j)
            {
                out << "," << vias[i][j];
            }
            out << "," << (i < steps_per_via.size() ? steps_per_via[i] : 0) << "\n";
        }
        return out.good();
    }
}  // namespace

int main(int argc, char** argv)
{
    Options opt;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const bool has_value = (i + 1 < argc);
        if (arg == "--from" && has_value)
        {
            if (!parseJoints(argv[++i], opt.start))
            {
                std::fprintf(stderr, "--from needs 6 comma-separated radians\n");
                return 2;
            }
        }
        else if (arg == "--to" && has_value)
        {
            if (!parseJoints(argv[++i], opt.goal))
            {
                std::fprintf(stderr, "--to needs 6 comma-separated radians\n");
                return 2;
            }
        }
        else if (arg == "--safe" && has_value)
        {
            opt.safe_mm = std::atof(argv[++i]);
        }
        else if (arg == "--exclude" && has_value)
        {
            opt.excluded = splitCsv(argv[++i]);
        }
        else if (arg == "--threads" && has_value)
        {
            opt.threads = static_cast<unsigned>(std::atoi(argv[++i]));
        }
        else if (arg == "--seed" && has_value)
        {
            opt.seed = static_cast<size_t>(std::strtoull(argv[++i], nullptr, 10));
        }
        else if (arg == "--max-time" && has_value)
        {
            opt.max_time_s = std::atof(argv[++i]);
        }
        else if (arg == "--dump" && has_value)
        {
            opt.dump_prefix = argv[++i];
        }
        else if (!arg.empty() && arg[0] != '-')
        {
            opt.scene_dir = arg;
        }
        else
        {
            std::fprintf(stderr, "unknown option: %s\n", arg.c_str());
            return 2;
        }
    }

    opt.scene_dir = exampleSceneDir(opt.scene_dir);
    if (opt.scene_dir.empty())
    {
        std::fprintf(stderr, "%s\n", sceneDirHint());
        return 2;
    }

    microi_mpc::collision::SceneLoaderOptions scene_options;
    scene_options.excluded_static_pieces = opt.excluded;

    RrtPlannerConfig planner_config;
    planner_config.safe_distance_m = opt.safe_mm * 1e-3;
    planner_config.max_time_s = opt.max_time_s;
    planner_config.number_of_multithreading = opt.threads;
    if (opt.seed != 0)
    {
        planner_config.seed_mode = microi_mpc::planner::RrtSeedMode::kFixed;
        planner_config.random_seed = opt.seed;
    }

    RrtPlanner planner;
    if (auto configured = planner.configure(planner_config); !configured)
    {
        std::fprintf(stderr, "planner configure: %s\n", configured.message.c_str());
        return 1;
    }
    if (auto loaded = planner.loadScene(opt.scene_dir, scene_options); !loaded)
    {
        std::fprintf(stderr, "scene load: %s\n", loaded.message.c_str());
        return 1;
    }
    if (auto goal = planner.setGoal(opt.goal); !goal)
    {
        std::fprintf(stderr, "setGoal: %s\n", goal.message.c_str());
        return 1;
    }

    const auto planned = planner.plan(opt.start);
    if (!planned)
    {
        std::fprintf(stderr, "RRT failed: %s\n", planned.message.c_str());
        return 1;
    }
    const auto& waypoints = planned.value.waypoints_rad;
    std::printf("RRT (v%s): %zu waypoints, path %.3f rad, solve %.1f ms, min clearance %.2f mm, direct %d\n",
                MICROI_MPC_VERSION, waypoints.size(), planned.value.path_length_rad, planned.value.solve_time_ms,
                planned.value.min_clearance_m * 1000.0, planned.value.direct_connect);
    for (size_t i = 0; i < waypoints.size(); ++i)
    {
        std::printf("  via %2zu: %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f\n", i, waypoints[i][0], waypoints[i][1],
                    waypoints[i][2], waypoints[i][3], waypoints[i][4], waypoints[i][5]);
    }

    MicroiMPCConfig run_config;
    run_config.control_period = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
    run_config.mpc.dt = run_config.control_period;
    run_config.mpc.horizon = 16;
    run_config.mpc.polish = false;
    run_config.cbf.enabled = true;
    run_config.cbf.max_rows = 12;
    run_config.collision.safe_distance_m = opt.safe_mm * 1e-3;

    MicroiMPC mpc;
    if (auto configured = mpc.configure(run_config); !configured)
    {
        std::fprintf(stderr, "runtime configure: %s\n", configured.message.c_str());
        return 1;
    }
    if (auto loaded = mpc.loadScene(opt.scene_dir, scene_options); !loaded)
    {
        std::fprintf(stderr, "runtime scene load: %s\n", loaded.message.c_str());
        return 1;
    }
    mpc.reset(opt.start);

    std::vector<std::vector<double>> commands;
    ViaWalkOptions walk;
    walk.track_true_clearance = true;
    const auto walked = microi_mpc::planner::walkViaChain(
        mpc, waypoints, walk,
        [&](const microi_mpc::planner::ViaWalkProgress& p)
        {
            if (p.step == nullptr)
            {
                return;
            }
            if (!opt.dump_prefix.empty())
            {
                std::vector<double> row;
                row.reserve(kAxes);
                for (size_t j = 0; j < kAxes; ++j)
                {
                    row.push_back(p.command_rad[j]);
                }
                commands.push_back(std::move(row));
            }
            if (p.via_reached)
            {
                std::printf("  via %2zu reached after %4zu steps (%.2f s)\n", p.via_index, p.steps_in_via,
                            static_cast<double>(p.steps_in_via) * run_config.control_period);
            }
        });
    if (!walked)
    {
        std::fprintf(stderr, "walk failed: %s\n", walked.message.c_str());
        return 1;
    }

    const auto& result = walked.value;
    std::printf(
        "walk: %zu steps (%.2f s), goal error %.2f mrad, min h %.2f mm, min clearance %.2f mm, slack %.2f mm, "
        "opposing %d\n",
        result.total_steps, static_cast<double>(result.total_steps) * run_config.control_period,
        result.final_goal_error_rad * 1000.0, result.min_barrier_h * 1000.0, result.min_true_clearance_m * 1000.0,
        result.max_slack_m * 1000.0, result.opposing_rows_seen);

    if (!opt.dump_prefix.empty())
    {
        writeCommandsCsv(opt.dump_prefix + "_commands.csv", commands);
        writeViasCsv(opt.dump_prefix + "_vias.csv", waypoints, result.steps_per_via);
        std::printf("wrote %s_commands.csv, %s_vias.csv\n", opt.dump_prefix.c_str(), opt.dump_prefix.c_str());
    }
    return 0;
}
