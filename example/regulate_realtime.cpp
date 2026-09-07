/*
 * microi_mpc - C12A Regulate on the Agilebot realtime wire
 *
 * Cabinet send path: 16 × 1 ms points per TCP packet under one seq, QP at
 * 16 ms, ACK-driven. TCP-only; the NNG :5600 RPC is not part of this path.
 * Python is not on this path.
 *
 * Bring it up in three steps, each with --trace and a capture kept:
 *   1. TCP-only hold, no QP in the way. Confirm the ACKs run past where the
 *      old one-point-per-packet path failed, and the pendant stays quiet:
 *        ... --ip 10.27.1.254 --start j1,...,j6 --hold 4
 *   2. One offline MIR trajectory, chunked into the same 16-point packets.
 *      No QP in the loop, so a failure here is the cabinet or the wire:
 *        ... --ip 10.27.1.254 --start j1,...,j6 --replay-deg 2
 *   3. A short Regulate move at 10%, still no barriers:
 *        ... --ip 10.27.1.254 --start j1,...,j6 --delta-deg 2
 *   4. Only then --cbf.
 *
 * Do not aim park→load here. Straight deep penetration is supposed to
 * stop at the barrier, not finish: Regulate will not pick a way around.
 * Plan a collision-free polyline off this path first.
 *
 * --dry-run runs the same loop against a recorder (no sockets).
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/realtime_loop.h"
#include "microi_mpc/transport/agilebot_client.h"
#include "scene_dir.h"

using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::RealtimeLoop;
using microi_mpc::RealtimeLoopConfig;
using microi_mpc::constants::kNumArmAxes;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::robot_model::JointLimit;
using microi_mpc::transport::AgilebotClientConfig;
using microi_mpc::transport::AgilebotRealtimeClient;
using microi_mpc::transport::RealtimeTransport;
using microi_mpc::transport::RecordingTransport;

namespace
{
    std::atomic<bool> g_cancel{false};

    void onSignal(int) { g_cancel.store(true); }

    struct Options
    {
        std::string ip;
        bool dry_run = false;
        bool hold = false;
        double hold_s = 2.0;
        bool replay = false;
        double replay_deg = 2.0;
        double delta_deg = 2.0;
        bool has_goal = false;
        JointPosition goal_rad{};
        bool has_start = false;
        JointPosition start_rad{};
        bool start_is_rad = false;
        bool goal_is_rad = false;
        double speed = 0.1;
        bool cbf = false;
        std::string scene_dir;
        bool feedback = true;
        double max_s = 20.0;
        bool trace = false;
        int cbf_stride = 0;
    };

    void usage()
    {
        std::cerr << "microi_mpc_regulate_realtime --ip <controller> [options]\n"
                  << "  --dry-run            no sockets; run computeStep against a recorder\n"
                  << "  --hold [SEC]         stream the current command (default 2 s)\n"
                  << "  --replay-deg D       one offline MIR move of j1 by +D deg, no QP in the loop\n"
                  << "  --delta-deg D        Regulate j1 by +D degrees from start (default 2)\n"
                  << "  --goal j1,...,j6     goal joints (degrees unless --goal-rad)\n"
                  << "  --start j1,...,j6    start command (required online; degrees unless --start-rad)\n"
                  << "  --speed S            scale vel/acc/jerk limits (default 0.1)\n"
                  << "  --cbf                load a cell and enable barriers\n"
                  << "  --scene DIR          cell directory (default: repo assets)\n"
                  << "  --no-feedback        do not bind UDP :5605\n"
                  << "  --max-s T            loop cap (default 20)\n"
                  << "  --trace              print one line per TrajectorySegment\n"
                  << "  --cbf-stride N       1 ms sample clearance (0=off, default; CBF is on QP knots)\n";
    }

    bool parseJoints(const std::string& text, JointPosition* out)
    {
        std::stringstream ss(text);
        std::string item;
        size_t i = 0;
        while (std::getline(ss, item, ',') && i < kNumArmAxes)
        {
            char* end = nullptr;
            (*out)[i] = std::strtod(item.c_str(), &end);
            if (end == item.c_str())
            {
                return false;
            }
            ++i;
        }
        return i == kNumArmAxes;
    }

    JointLimit scaleLimits(JointLimit limit, double scale)
    {
        for (size_t i = 0; i < kNumArmAxes; ++i)
        {
            limit.velocity_max[i] *= scale;
            limit.acceleration_max[i] *= scale;
            limit.jerk_max[i] *= scale;
        }
        return limit;
    }

    bool parseArgs(int argc, char** argv, Options* opt)
    {
        for (int i = 1; i < argc; ++i)
        {
            const std::string a = argv[i];
            auto need = [&](const char* name) -> const char*
            {
                if (i + 1 >= argc)
                {
                    std::cerr << name << " needs a value\n";
                    return nullptr;
                }
                return argv[++i];
            };
            if (a == "--help" || a == "-h")
            {
                usage();
                return false;
            }
            if (a == "--ip")
            {
                const char* v = need("--ip");
                if (v == nullptr)
                {
                    return false;
                }
                opt->ip = v;
            }
            else if (a == "--dry-run")
            {
                opt->dry_run = true;
            }
            else if (a == "--hold")
            {
                opt->hold = true;
                if (i + 1 < argc && argv[i + 1][0] != '-')
                {
                    opt->hold_s = std::strtod(argv[++i], nullptr);
                }
            }
            else if (a == "--replay-deg")
            {
                const char* v = need("--replay-deg");
                if (v == nullptr)
                {
                    return false;
                }
                opt->replay = true;
                opt->replay_deg = std::strtod(v, nullptr);
            }
            else if (a == "--delta-deg")
            {
                const char* v = need("--delta-deg");
                if (v == nullptr)
                {
                    return false;
                }
                opt->delta_deg = std::strtod(v, nullptr);
            }
            else if (a == "--goal")
            {
                const char* v = need("--goal");
                if (v == nullptr || !parseJoints(v, &opt->goal_rad))
                {
                    std::cerr << "--goal needs 6 comma-separated joints\n";
                    return false;
                }
                opt->has_goal = true;
            }
            else if (a == "--start")
            {
                const char* v = need("--start");
                if (v == nullptr || !parseJoints(v, &opt->start_rad))
                {
                    std::cerr << "--start needs 6 comma-separated joints\n";
                    return false;
                }
                opt->has_start = true;
            }
            else if (a == "--start-rad")
            {
                opt->start_is_rad = true;
            }
            else if (a == "--goal-rad")
            {
                opt->goal_is_rad = true;
            }
            else if (a == "--speed")
            {
                const char* v = need("--speed");
                if (v == nullptr)
                {
                    return false;
                }
                opt->speed = std::strtod(v, nullptr);
            }
            else if (a == "--cbf")
            {
                opt->cbf = true;
            }
            else if (a == "--scene")
            {
                const char* v = need("--scene");
                if (v == nullptr)
                {
                    return false;
                }
                opt->scene_dir = v;
            }
            else if (a == "--no-feedback")
            {
                opt->feedback = false;
            }
            else if (a == "--max-s")
            {
                const char* v = need("--max-s");
                if (v == nullptr)
                {
                    return false;
                }
                opt->max_s = std::strtod(v, nullptr);
            }
            else if (a == "--trace")
            {
                opt->trace = true;
            }
            else if (a == "--cbf-stride")
            {
                const char* v = need("--cbf-stride");
                if (v == nullptr)
                {
                    return false;
                }
                opt->cbf_stride = std::atoi(v);
            }
            else
            {
                std::cerr << "unknown argument: " << a << "\n";
                usage();
                return false;
            }
        }
        if (!opt->dry_run && opt->ip.empty())
        {
            std::cerr << "--ip is required unless --dry-run\n";
            usage();
            return false;
        }
        if (!opt->dry_run && !opt->has_start)
        {
            std::cerr << "online TCP-only needs --start (no getJointsFeedBack without :5600)\n";
            usage();
            return false;
        }
        if (opt->speed <= 0.0 || opt->speed > 1.0)
        {
            std::cerr << "--speed must be in (0, 1]\n";
            return false;
        }
        if (opt->replay && opt->hold)
        {
            std::cerr << "--replay-deg and --hold are different bring-up steps; pick one\n";
            return false;
        }
        if (opt->replay && opt->cbf)
        {
            // Replay exists to take everything but the wire out of the picture,
            // so it runs no clearance query. Accepting --cbf here would read as
            // a barrier guarantee it does not give.
            std::cerr << "--replay-deg does not check clearance; drop --cbf or use the Regulate path\n";
            return false;
        }
        return true;
    }

    void printJoints(const char* label, const JointPosition& rad)
    {
        std::cout << label << " rad [";
        for (size_t i = 0; i < kNumArmAxes; ++i)
        {
            std::cout << (i ? ", " : "") << rad[i];
        }
        std::cout << "]  deg [";
        const auto deg = microi_mpc::radToDeg(rad);
        for (size_t i = 0; i < kNumArmAxes; ++i)
        {
            std::cout << (i ? ", " : "") << deg[i];
        }
        std::cout << "]\n";
    }

    JointPosition toRadIfNeeded(const JointPosition& in, bool already_rad)
    {
        return already_rad ? in : microi_mpc::degToRad(in);
    }

    /// Stream one MIR trajectory planned up front, in the same 16 × 1 ms
    /// packets the QP path uses.
    ///
    /// Step 2 of bring-up: the whole reference exists before the first packet
    /// goes out, so nothing in the loop can be late and nothing can replan. If
    /// this alarms, the online MPC is not the suspect -- the cabinet's consumer
    /// thread, the framing or the ACK bookkeeping is.
    int replayOfflineTrajectory(RealtimeTransport& bus, const JointPosition& start, const JointPosition& goal,
                                const JointLimit& limit, bool trace, bool sleep)
    {
        const int n = microi_mpc::constants::kAgilebotPointsPerSegment;
        const double sample = microi_mpc::constants::kAgilebotSamplePeriodSeconds;

        microi_mpc::reference::MirPlanOptions plan;
        plan.dt = sample;
        // The whole reference is known here, so there is no tracker window to
        // run out and nothing to dwell for.
        plan.hold_seconds = 0.0;
        auto frames = microi_mpc::reference::mirPlanStates({start, goal}, limit, plan);
        if (!frames)
        {
            std::cerr << "mirPlanStates: " << frames.message << "\n";
            return 1;
        }
        // Frame 0 is the start state, which the hold handshake already put on
        // the wire.
        std::vector<microi_mpc::transport::RealtimeCommand> points;
        for (size_t i = 1; i < frames.value.size(); ++i)
        {
            microi_mpc::transport::RealtimeCommand cmd;
            cmd.position_rad = frames.value[i].position_rad;
            cmd.velocity_rad_s = frames.value[i].velocity_rad_s;
            cmd.acceleration_rad_s2 = frames.value[i].acceleration_rad_s2;
            points.push_back(cmd);
        }
        if (points.empty())
        {
            microi_mpc::transport::RealtimeCommand cmd;
            cmd.position_rad = goal;
            points.push_back(cmd);
        }
        // Pad the tail so the last packet is full. MIR has already braked to
        // rest here, so a repeated sample is the trajectory, not a stall.
        microi_mpc::transport::RealtimeCommand rest;
        rest.position_rad = points.back().position_rad;
        while (points.size() % static_cast<size_t>(n) != 0)
        {
            points.push_back(rest);
        }

        // seq 0 is a full packet of the start command: the cabinet needs
        // something queued before it plays, and the global wire sample axis
        // starts there.
        std::vector<microi_mpc::transport::RealtimeCommand> wire;
        wire.reserve(points.size() + static_cast<size_t>(n));
        for (int i = 0; i < n; ++i)
        {
            microi_mpc::transport::RealtimeCommand cmd;
            cmd.position_rad = start;
            wire.push_back(cmd);
        }
        wire.insert(wire.end(), points.begin(), points.end());
        for (size_t i = 0; i < wire.size(); ++i)
        {
            wire[i].seq = static_cast<std::uint32_t>(i / static_cast<size_t>(n));
            wire[i].time_from_start_s = static_cast<double>(i) * sample;
        }
        wire.back().last_fragment = true;

        const size_t segments = wire.size() / static_cast<size_t>(n);
        for (size_t s = 0; s < segments; ++s)
        {
            const auto first = wire.begin() + static_cast<long>(s * static_cast<size_t>(n));
            const std::vector<microi_mpc::transport::RealtimeCommand> segment(first, first + n);
            const bool last = s + 1 == segments;
            if (auto st = bus.sendSegment(segment); !st)
            {
                std::cerr << "sendSegment seq=" << segment.front().seq << ": " << st.message << "\n";
                static_cast<void>(bus.sendStop());
                return 1;
            }
            if (trace)
            {
                std::printf("seq=%-4u n=%2d last=%d t=[%.3f, %.3f]s  j1 %.5f -> %.5f\n", segment.front().seq, n,
                            last ? 1 : 0, segment.front().time_from_start_s, segment.back().time_from_start_s,
                            segment.front().position_rad[0], segment.back().position_rad[0]);
            }
            // Every packet but the last one paces the stream through its ACK.
            if (!last)
            {
                if (auto st = bus.waitAck(segment.front().seq); !st)
                {
                    std::cerr << "waitAck seq=" << segment.front().seq << ": " << st.message << "\n";
                    static_cast<void>(bus.sendStop());
                    return 1;
                }
            }
            if (g_cancel.load())
            {
                static_cast<void>(bus.sendStop());
                std::cout << "cancelled at seq=" << segment.front().seq << "\n";
                return 130;
            }
        }
        if (sleep)
        {
            // The last fragment carries no ACK, and an ACK means "enqueued",
            // not "played": the previously ACKed segment may still be
            // unplayed when the last one leaves, so one window is not
            // enough. Wait the same estimate RealtimeLoop uses without
            // feedback: 3 windows (docs/protocol_agilebot_realtime.md §2).
            const double drain = 3.0 * sample * static_cast<double>(n);
            std::this_thread::sleep_for(std::chrono::duration<double>(drain));
        }
        std::cout << "replay sent " << segments << " segments (" << wire.size() << " samples, "
                  << static_cast<double>(wire.size()) * sample << " s)\n";
        return 0;
    }
}  // namespace

int main(int argc, char** argv)
{
    Options opt;
    if (!parseArgs(argc, argv, &opt))
    {
        return 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    MicroiMPC stream;
    auto limits = scaleLimits(getJbtC12aDefaultLimits(), opt.speed);
    stream.model().setJointLimit(limits);

    MicroiMPCConfig cfg;
    cfg.control_period = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
    cfg.mpc.dt = cfg.control_period;
    cfg.mpc.horizon = 16;
    cfg.mpc.polish = false;
    cfg.cbf.enabled = opt.cbf;
    if (auto st = stream.configure(cfg); !st)
    {
        std::cerr << "configure: " << st.message << "\n";
        return 1;
    }
    if (opt.cbf)
    {
        microi_mpc::collision::SceneLoaderOptions scene;
        opt.scene_dir = exampleSceneDir(opt.scene_dir);
        if (opt.scene_dir.empty())
        {
            std::cerr << sceneDirHint() << "\n";
            return 2;
        }
        if (auto st = stream.loadScene(opt.scene_dir, scene); !st)
        {
            std::cerr << "loadScene: " << st.message << "\n";
            return 1;
        }
    }

    AgilebotClientConfig client_cfg;
    client_cfg.controller_ip = opt.ip;
    AgilebotRealtimeClient client(client_cfg);
    RecordingTransport recorder;
    RealtimeTransport* bus = &recorder;

    JointPosition start{};
    if (opt.dry_run)
    {
        if (opt.has_start)
        {
            start = toRadIfNeeded(opt.start_rad, opt.start_is_rad);
        }
        else
        {
            for (size_t i = 0; i < kNumArmAxes; ++i)
            {
                start[i] = microi_mpc::constants::kDefaultC12aPark[i];
            }
        }
        std::cout << "dry-run: no sockets\n";
    }
    else
    {
        if (auto st = client.connect(); !st)
        {
            std::cerr << "connect: " << st.message << "\n";
            return 1;
        }
        std::cout << "ready  TCP :" << client_cfg.tcp_port << " opens at enter  local=" << client.localIp() << "\n";
        start = toRadIfNeeded(opt.start_rad, opt.start_is_rad);
        bus = &client;
    }

    printJoints("start command", start);
    stream.reset(start);

    JointPosition goal = start;
    if (opt.hold)
    {
        goal = start;
    }
    else if (opt.has_goal)
    {
        goal = toRadIfNeeded(opt.goal_rad, opt.goal_is_rad);
    }
    else
    {
        goal[0] += microi_mpc::deg2rad(opt.replay ? opt.replay_deg : opt.delta_deg);
    }
    printJoints("goal", goal);

    if (opt.replay)
    {
        if (!opt.dry_run)
        {
            if (opt.feedback)
            {
                if (auto st = client.subscribeJointStream(); !st)
                {
                    std::cerr << "udp :5605: " << st.message << " (continuing without feedback)\n";
                }
            }
            if (auto st = client.enterTrajectoryControl(); !st)
            {
                std::cerr << "enterTrajectoryControl: " << st.message << "\n";
                return 1;
            }
        }
        std::cout << "replay  offline MIR, " << microi_mpc::constants::kAgilebotPointsPerSegment << "x"
                  << microi_mpc::constants::kAgilebotSamplePeriodSeconds * 1000.0
                  << " ms per packet, no QP in the loop\n";
        const int rc = replayOfflineTrajectory(*bus, start, goal, limits, opt.trace, !opt.dry_run);
        if (!opt.dry_run)
        {
            static_cast<void>(client.unsubscribeJointStream());
            static_cast<void>(client.exitTrajectoryControl());
            static_cast<void>(client.disconnect());
        }
        if (opt.dry_run)
        {
            std::cout << "dry-run sent " << recorder.sent.size() << " points\n";
        }
        return rc;
    }

    if (auto st = stream.setGoal(goal); !st)
    {
        std::cerr << "setGoal: " << st.message << "\n";
        return 1;
    }
    std::cout << "warmup  8 computeStep + reset\n";
    for (int i = 0; i < 8; ++i)
    {
        if (auto step = stream.computeStep(); !step)
        {
            std::cerr << "warmup: " << step.message << "\n";
            return 1;
        }
    }
    stream.reset(start);
    if (auto st = stream.setGoal(goal); !st)
    {
        std::cerr << "setGoal: " << st.message << "\n";
        return 1;
    }
    if (auto step = stream.computeStep(); !step)
    {
        std::cerr << "warmup: " << step.message << "\n";
        return 1;
    }
    stream.reset(start);
    if (auto st = stream.setGoal(goal); !st)
    {
        std::cerr << "setGoal: " << st.message << "\n";
        return 1;
    }

    if (!opt.dry_run)
    {
        if (opt.feedback)
        {
            if (auto st = client.subscribeJointStream(); !st)
            {
                std::cerr << "udp :5605: " << st.message << " (continuing without feedback)\n";
            }
        }
        if (auto st = client.enterTrajectoryControl(); !st)
        {
            std::cerr << "enterTrajectoryControl: " << st.message << "\n";
            return 1;
        }
    }

    RealtimeLoopConfig loop;
    // Batch pacing comes from the ACK; sleep only gates the drain after the
    // last fragment, which a recorder does not need.
    loop.sleep = !opt.dry_run;
    loop.use_feedback = opt.feedback && !opt.dry_run;
    loop.check_settle = !opt.hold;
    loop.max_duration_s = opt.hold ? opt.hold_s : opt.max_s;
    loop.points_per_segment = microi_mpc::constants::kAgilebotPointsPerSegment;
    loop.sample_period_s = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    loop.period_s = cfg.control_period;
    loop.cbf_check_stride = opt.cbf_stride;
    loop.cancel = &g_cancel;
    if (opt.trace)
    {
        loop.on_segment = [](const microi_mpc::SegmentDiagnostics& d)
        {
            std::printf(
                "seq=%-4u n=%2d last=%d t=[%.3f, %.3f]s  solve=%.2f plan=%.2f gate=%.2f ack=%.2f work=%.2f ms  "
                "limit=%.3f h=%.4f d=%.4f  conv=%d opp=%d stall=%d pair=%.30s  j1 %.5f -> %.5f\n",
                d.seq, d.points, d.last_fragment ? 1 : 0, d.first_time_s, d.last_time_s, d.solve_ms, d.plan_ms,
                d.gate_ms, d.ack_ms, d.work_ms, d.max_limit_ratio, d.min_barrier_h, d.min_clearance_m,
                d.solver_converged ? 1 : 0, d.opposing_rows ? 1 : 0, d.stalled ? 1 : 0, d.closest_pair.c_str(),
                d.first_rad[0], d.last_rad[0]);
        };
    }

    std::cout << "loop  plan=" << loop.period_s << "s  " << loop.points_per_segment << "x"
              << loop.sample_period_s * 1000.0 << " ms  speed=" << opt.speed << "  tcp-only\n";
    RealtimeLoop runner;
    auto result = runner.run(stream, *bus, loop);

    if (!opt.dry_run)
    {
        static_cast<void>(client.unsubscribeJointStream());
        static_cast<void>(client.exitTrajectoryControl());
        static_cast<void>(client.disconnect());
    }

    if (!result)
    {
        std::cerr << "loop failed: " << result.message << "\n";
        return 1;
    }
    printJoints("final command", result.value.final_command_rad);
    std::cout << "steps=" << result.value.steps << " overruns=" << result.value.overruns
              << " settled=" << result.value.settled << " " << result.value.message << "\n";
    std::cout << "worst  limit ratio=" << result.value.max_limit_ratio << "  work=" << result.value.max_work_ms
              << " ms  ack=" << result.value.max_ack_ms << " ms  h=" << result.value.min_barrier_h
              << " m  d=" << result.value.min_clearance_m << " m\n";
    std::cout << "diag   unconverged=" << result.value.unconverged_steps
              << "  stalled=" << result.value.stalled_segments << "  opposing=" << (result.value.saw_opposing ? 1 : 0);
    if (!std::isnan(result.value.servo_delay_s))
    {
        std::cout << "  servo_delay=" << result.value.servo_delay_s * 1000.0 << " ms"
                  << "  -> set CbfConfig.brake_delay_s to this";
    }
    if (!result.value.closest_pair.empty())
    {
        std::cout << "  closest=" << result.value.closest_pair;
    }
    std::cout << "\n";
    if (opt.dry_run)
    {
        std::cout << "dry-run sent " << recorder.sent.size() << " points\n";
    }
    return result.value.cancelled ? 130 : 0;
}
