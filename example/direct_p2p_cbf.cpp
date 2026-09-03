/*
 * microi_mpc - Direct point-to-point with CBF obstacle avoidance
 *
 * The case this reproduces: the arm is parked outside the machine and has to
 * reach a point deep inside it, and it is given nothing but those two joint
 * configurations. No transition waypoint, no offline RRT path. The reference
 * is a straight MIR point-to-point between them, which drives the arm 36.8 mm
 * into the machine frame; the tracking-layer CBF is the only thing that bends
 * the command around it.
 *
 * The run is done twice, with the barrier fed to the QP and without, so the
 * clearance can be compared against the bare reference. The machinery behind
 * it is the same one the Regulate runtime uses with `--cbf`.
 *
 * Usage:
 *   microi_mpc_direct_p2p_cbf [<scene_dir>] [options]
 *     --from j1,..,j6     start configuration    (default: outside the machine)
 *     --to   j1,..,j6     goal configuration     (default: inside, load point)
 *     --safe METERS       required air gap       (default 0.005)
 *     --speed RATIO       time dilation of the reference (default 0.12)
 *     --exclude id,id     static devices to leave out of the scene
 *     --dump PREFIX       write PREFIX_cbf_on.csv / _off.csv / _clearance.csv
 *     --soft-min MM       aggregate per-link rows with soft-min (0 = off)
 */

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/mpc/position_mpc.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/safety/safety_limiter.h"
#include "scene_dir.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfConfig;
using microi_mpc::cbf::CbfConstraintBuilder;
using microi_mpc::cbf::CbfRow;
using microi_mpc::collision::CollisionQuery;
using microi_mpc::collision::SceneLoader;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::PositionMpc;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::safety::SafetyLimiter;

namespace
{

    constexpr double kDt = microi_mpc::constants::kDefaultControlPeriodSeconds;
    constexpr size_t kAxes = microi_mpc::constants::kNumArmAxes;

    /// Outside the machine, and the load point inside it. Two real C12A cell
    /// configurations; the straight line between them goes through the frame.
    constexpr JointPosition kDefaultStart{2.28517646, 1.42961299, -2.49365042, 1.09394666, -0.15733236, -1.56964306};
    constexpr JointPosition kDefaultGoal{1.56411421, 0.93841741, -1.41958045, -0.04423401, 1.55078545, -0.02808721};

    struct Options
    {
        std::string scene_dir;
        JointPosition start = kDefaultStart;
        JointPosition goal = kDefaultGoal;
        double safe_distance_m = 0.005;
        /// The tracking layer needs headroom below its own limits to have any
        /// authority left for avoidance, so the reference is planned slow.
        double speed_scale = 0.12;
        double soft_min_mm = 0.0;
        std::vector<std::string> excluded;
        std::string dump_prefix;
    };

    std::vector<std::string> splitCsv(const std::string &csv)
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

    bool parseJoints(const std::string &csv, JointPosition &out)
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
            catch (const std::exception &)
            {
                return false;
            }
        }
        return true;
    }

    /// Straight point-to-point from MIR, sampled at the control period, with a
    /// hold on the goal so the loop settles on it rather than merely aiming at
    /// it -- long enough that the MPC's lookahead never runs off the end.
    std::vector<JointPosition> planReference(const Options &opt, int horizon, double &duration_s)
    {
        microi_mpc::reference::MirPlanOptions p2p;
        p2p.dt = kDt;
        p2p.speed_scale = opt.speed_scale;
        p2p.hold_seconds = 0.5 + static_cast<double>(horizon) * kDt;

        auto planned = microi_mpc::reference::mirPlan({opt.start, opt.goal}, getJbtC12aDefaultLimits(), p2p);
        if (!planned)
        {
            std::fprintf(stderr, "reference planning failed: %s\n", planned.message.c_str());
            return {};
        }

        const auto hold_frames = static_cast<size_t>(std::lround(p2p.hold_seconds / kDt));
        const size_t moving_frames = planned.value.size() > hold_frames ? planned.value.size() - hold_frames : 0u;
        duration_s = static_cast<double>(moving_frames) * kDt;
        return std::move(planned.value);
    }

    struct RunResult
    {
        JointPosition final_command{};
        double min_clearance_m = 1e30;
        double max_slack_m = 0.0;
        double peak_solve_ms = 0.0;
        int peak_active_rows = 0;
        int unconverged = 0;
        std::vector<JointPosition> commands;
        std::vector<double> clearance_m;
    };

    /// One closed loop at the control period. `use_cbf` only decides whether the
    /// rows reach the QP -- the clearance is measured either way, so the two
    /// runs are directly comparable.
    RunResult run(CollisionQuery &query, const CbfConstraintBuilder &builder,
                  const std::vector<JointPosition> &trajectory, const JointPosition &start, const MpcConfig &mpc_config,
                  const CbfConfig &cbf, bool use_cbf, double soft_min_mm)
    {
        const auto limits = getJbtC12aDefaultLimits();
        CbfConfig cbf_used = cbf;
        cbf_used.enabled = use_cbf;

        PositionMpc mpc(mpc_config, limits, cbf_used);
        SafetyLimiter safety(limits, kDt);
        StateEstimator estimator(kDt);
        estimator.reset(start);

        ReferenceBuffer reference;
        reference.setReference(trajectory);

        RunResult result;
        result.commands.reserve(trajectory.size());
        result.clearance_m.reserve(trajectory.size());
        query.resetHysteresis();

        const std::vector<CbfRow> no_rows;
        std::vector<CbfRow> rows;

        for (size_t k = 0; k < trajectory.size(); ++k)
        {
            const auto q_now = estimator.commandPosition();

            rows.clear();
            if (auto found = query.queryCbfRows(q_now, rows); !found.ok())
            {
                std::fprintf(stderr, "geometry query failed at step %zu: %s\n", k, found.message.c_str());
                break;
            }

            // CollisionQuery reports h = distance minus the pair air gap.
            double clearance = 1e30;
            for (const auto &row : rows)
            {
                clearance = std::min(clearance, row.h + query.config().deductedSafeDistanceM(row.is_self_collision));
            }
            result.min_clearance_m = std::min(result.min_clearance_m, clearance);
            result.clearance_m.push_back(clearance);
            result.commands.push_back(q_now);

            // Charges braking distance against h and keeps the closest rows, so
            // the horizon does not have to be long enough to stop on its own.
            if (auto kept = builder.finalize(estimator, rows); !kept.ok())
            {
                std::fprintf(stderr, "cbf builder failed at step %zu: %s\n", k, kept.message.c_str());
                break;
            }
            if (soft_min_mm > 0.0)
            {
                rows = CbfConstraintBuilder::aggregateSoftMin(rows, soft_min_mm * 1e-3);
            }

            auto step = mpc.compute(estimator, reference, k, use_cbf ? rows : no_rows);
            if (!step.ok())
            {
                std::fprintf(stderr, "mpc failed at step %zu: %s\n", k, step.message.c_str());
                break;
            }

            result.max_slack_m = std::max(result.max_slack_m, step.value.max_slack);
            result.peak_active_rows = std::max(result.peak_active_rows, step.value.active_cbf_rows);
            result.peak_solve_ms = std::max(result.peak_solve_ms, step.value.solve_time_ms);
            result.unconverged += step.value.solver_converged ? 0 : 1;

            // Commit the cubic's end state, the way the runtime does. A
            // backward difference of positions lags it by half a window and
            // the next solve would plan from a state this one never passes
            // through -- with a 50x tracking weight that feedback error is
            // enough to stall the whole move on the wrist axes.
            JointPosition v_end{};
            JointPosition a_end{};
            for (size_t j = 0; j < kAxes; ++j)
            {
                const double w = step.value.next_jerk_rad_s3[j];
                v_end[j] =
                    estimator.commandVelocity()[j] + estimator.commandAcceleration()[j] * kDt + 0.5 * w * kDt * kDt;
                a_end[j] = estimator.commandAcceleration()[j] + w * kDt;
            }
            estimator.setCommandState(safety.clampCommand(estimator, step.value.next_command_rad), v_end, a_end);
        }

        result.final_command = estimator.commandPosition();
        return result;
    }

    bool writeCommandCsv(const std::string &file, const std::vector<JointPosition> &commands)
    {
        std::ofstream out(file);
        for (const auto &q : commands)
        {
            for (size_t j = 0; j < kAxes; ++j)
            {
                out << (j ? "," : "") << q[j];
            }
            out << "\n";
        }
        return out.good();
    }

    bool writeClearanceCsv(const std::string &file, const RunResult &off, const RunResult &on)
    {
        std::ofstream out(file);
        out << "t_s,clearance_off_mm,clearance_on_mm\n";
        const size_t n = std::max(off.clearance_m.size(), on.clearance_m.size());
        for (size_t i = 0; i < n; ++i)
        {
            out << static_cast<double>(i) * kDt << ",";
            if (i < off.clearance_m.size())
            {
                out << off.clearance_m[i] * 1000.0;
            }
            out << ",";
            if (i < on.clearance_m.size())
            {
                out << on.clearance_m[i] * 1000.0;
            }
            out << "\n";
        }
        return out.good();
    }

    void report(const char *label, const RunResult &r, const JointPosition &goal, size_t steps)
    {
        double goal_error = 0.0;
        for (size_t j = 0; j < kAxes; ++j)
        {
            goal_error = std::max(goal_error, std::abs(r.final_command[j] - goal[j]));
        }
        std::printf(
            "%-8s goal error %6.2f mrad   min clearance %+7.1f mm   slack %6.3f mm"
            "   rows %2d   peak solve %5.2f ms   unconverged %d/%zu\n",
            label, goal_error * 1000.0, r.min_clearance_m * 1000.0, r.max_slack_m * 1000.0, r.peak_active_rows,
            r.peak_solve_ms, r.unconverged, steps);
    }

}  // namespace

int main(int argc, char **argv)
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
            opt.safe_distance_m = std::atof(argv[++i]);
        }
        else if (arg == "--speed" && has_value)
        {
            opt.speed_scale = std::atof(argv[++i]);
        }
        else if (arg == "--exclude" && has_value)
        {
            opt.excluded = splitCsv(argv[++i]);
        }
        else if (arg == "--soft-min" && has_value)
        {
            opt.soft_min_mm = std::atof(argv[++i]);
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

    // 1. Geometry. Excluded devices are dropped here rather than filtered
    //    later, so a typo fails the load instead of silently keeping them.
    SceneLoader::Options load_options;
    load_options.excluded_static_pieces = opt.excluded;
    load_options.load_flange_tools = false;
    auto loaded = SceneLoader::load(opt.scene_dir, 0u, load_options);
    if (!loaded.ok())
    {
        std::fprintf(stderr, "scene load failed: %s\n", loaded.message.c_str());
        return 1;
    }
    std::printf("scene %s\n  %d static pieces over %d devices\n", opt.scene_dir.c_str(), loaded.value.num_static_pieces,
                loaded.value.num_static_devices);

    CollisionQuery::Config query_config;
    query_config.safe_distance_m = opt.safe_distance_m;
    query_config.max_rows = 12;

    CollisionQuery query;
    if (auto init = query.initialize(std::move(loaded.value), query_config); !init.ok())
    {
        std::fprintf(stderr, "collision query init failed: %s\n", init.message.c_str());
        return 1;
    }

    // 2. Barrier. max_rows must match what the QP reserves, because the
    //    sparsity structure is fixed at construction.
    CbfConfig cbf;
    cbf.enabled = true;
    cbf.max_rows = query_config.max_rows;
    const CbfConstraintBuilder builder(cbf, getJbtC12aDefaultLimits());

    // 3. MPC. The defaults are the ones measured in the doc; the two that are
    //    not OSQP's own are solver_scaling = 0 (Ruiz equilibration costs an
    //    order of magnitude in iterations here) and nondimensionalize = true.
    MpcConfig mpc_config;
    mpc_config.dt = kDt;
    mpc_config.weight_tracking = 50.0;

    // 4. Reference: a straight two-point P2P, nothing else.
    double duration_s = 0.0;
    std::vector<JointPosition> trajectory;
    try
    {
        trajectory = planReference(opt, mpc_config.horizon, duration_s);
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "MIR planning failed: %s\n", e.what());
        return 1;
    }
    std::printf(
        "reference: direct MIR P2P, %.2f s at speed %.2f, %zu steps"
        " (safe distance %.1f mm)\n\n",
        duration_s, opt.speed_scale, trajectory.size(), opt.safe_distance_m * 1000.0);

    const auto without = run(query, builder, trajectory, opt.start, mpc_config, cbf, false, opt.soft_min_mm);
    const auto with = run(query, builder, trajectory, opt.start, mpc_config, cbf, true, opt.soft_min_mm);
    report("cbf off", without, opt.goal, trajectory.size());
    report("cbf on", with, opt.goal, trajectory.size());

    if (!opt.dump_prefix.empty())
    {
        writeCommandCsv(opt.dump_prefix + "_cbf_off.csv", without.commands);
        writeCommandCsv(opt.dump_prefix + "_cbf_on.csv", with.commands);
        writeClearanceCsv(opt.dump_prefix + "_clearance.csv", without, with);
        std::printf("\nwrote %s_cbf_off.csv, %s_cbf_on.csv, %s_clearance.csv\n", opt.dump_prefix.c_str(),
                    opt.dump_prefix.c_str(), opt.dump_prefix.c_str());
    }

    std::printf("\n");
    if (with.min_clearance_m < 0.0)
    {
        std::printf("FAIL: the guarded run penetrated by %.1f mm\n", -with.min_clearance_m * 1000.0);
        return 1;
    }
    if (without.min_clearance_m < 0.0)
    {
        std::printf("PASS: the bare reference penetrated %.1f mm; the barrier kept %.1f mm\n",
                    -without.min_clearance_m * 1000.0, with.min_clearance_m * 1000.0);
    }
    else
    {
        std::printf("PASS: nothing to avoid on this pair (bare reference kept %.1f mm)\n",
                    without.min_clearance_m * 1000.0);
    }
    return 0;
}
