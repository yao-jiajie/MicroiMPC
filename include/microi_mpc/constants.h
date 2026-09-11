/*
 * microi_mpc - Constants and configuration defaults
 * Copyright (c) 2026 Micro-I
 */

#pragma once

#include <cstddef>
#include <cstdint>

/**
 * @namespace microi_mpc::constants
 * @brief Default tolerances and control defaults (SI: rad / m).
 */
namespace microi_mpc::constants
{

    /// Default sampling period [s] for offline references, planners and
    /// one-point tools. The cabinet QP period is the separate 16 ms segment
    /// period below.
    constexpr double kDefaultControlPeriodSeconds = 0.004;

    // Sizes
    constexpr size_t kMaxAxes = 9;
    constexpr size_t kNumArmAxes = 6;

    /// Pi, so angle literals do not drift between files.
    constexpr double kPi = 3.14159265358979323846;

    // Control / MPC
    constexpr int kDefaultMpcHorizon = 16;

    /// Default time dilation for synthesized references, in (0, 1]. A reference
    /// planned at the full limits leaves the tracking layer no authority: every
    /// correction it wants to make is already out of budget, so the limiter
    /// clips the command and the CBF has nothing to work with. 0.8 keeps ~20%
    /// velocity headroom (and more in acceleration / jerk, which scale as s^2
    /// and s^3).
    constexpr double kDefaultReferenceSpeedScale = 0.8;

    /// A goal counts as reached once every axis is this close [rad].
    constexpr double kGoalSettleRad = 0.01;

    /// Slack above this [m] means the QP is buying the barrier rather than
    /// respecting it: report it, do not keep approaching.
    constexpr double kBarrierHoldM = 0.001;

    /// Self-collision air gap [m]. Environment uses CollisionQuery::Config::
    /// safe_distance_m; link–link pairs always deduct this and ignore that knob.
    constexpr double kSelfCollisionSafeDistanceM = 0.001;

    /// Default C12A cell id. The scene resolves from the in-tree
    /// `assets/machine_<id>/` by default (config/scene.json ships a relative
    /// assets_root). Override with `config/scene.local.json`, an explicit
    /// SceneLoader / loadScene argument. The JAKA unit
    /// (`machine_2054447109330964480`) is a different arm and must not be
    /// used as a stand-in.
    constexpr const char* kDefaultC12aCellId = "machine_2042522135246671872";
    /// Repo-relative site files. `scene.local.json` is machine-specific.
    constexpr const char* kSceneConfigRelPath = "config/scene.json";
    constexpr const char* kSceneLocalConfigRelPath = "config/scene.local.json";
    /// The `机台` device id: the arm's own mount table. Its collision/ directory
    /// ships 32 decomposed pieces while its URDF declares only the 2 that
    /// universalplanningandcollision loads; the other 30 wrap the arm base and
    /// used to make every CBF query infeasible at q = 0, which is why this
    /// device used to be excluded by default. SceneLoader now loads the
    /// URDF-declared pieces, so no default exclusion is needed; the id stays
    /// as the documented hook for an explicit --exclude.
    constexpr const char* kC12aMachineTableDeviceId = "2042523149043503104";

    /// Parked pose outside the machine (the easy `direct_p2p_cbf` start) [rad].
    constexpr double kDefaultC12aPark[kNumArmAxes] = {2.28517646, 1.42961299,  -2.49365042,
                                                      1.09394666, -0.15733236, -1.56964306};
    /// Load pose inside the machine (the current planning goal) [rad].
    constexpr double kDefaultC12aLoadGoal[kNumArmAxes] = {1.56411421,  0.93841741, -1.41958045,
                                                          -0.04423401, 1.55078545, -0.02808721};

    /// Agilebot realtime ports. See docs/protocol_agilebot_realtime.md.
    constexpr std::uint16_t kAgilebotRpcPort = 5600;
    constexpr std::uint16_t kAgilebotTrajectoryPort = 5604;
    constexpr std::uint16_t kAgilebotFeedbackPort = 5605;
    /// First RPC after dial: fetch the method→hash table.
    constexpr std::uint32_t kAgilebotRpcTableHash = 0x00004FA5u;
    /// Controller-side cache_frame (RPC kRpcSetFifo, range 1-10). 1 keeps the
    /// controller from buffering a delay we cannot see. This is not the
    /// trajectory-control FIFO the cabinet plays segments out of, and it is
    /// never set on the TCP-only path, which leaves use_rpc false.
    constexpr int kDefaultAgilebotFifoSize = 1;
    /// Official file player packs this many samples in one TrajectorySegment.
    /// TrajectoryPointList caps at 50 (proto/agilebot/motion_trajectory.options).
    constexpr int kAgilebotPointsPerSegment = 16;
    /// Wire sample inside a segment [s]. The GBT cabinet supports 1 ms
    /// trajectory samples only. A coarser sample is not played back as written.
    ///
    /// The QP cannot run at 1 ms, so the cabinet path is two layers: it solves
    /// once per kAgilebotSegmentPeriodSeconds and the sender evaluates its
    /// constant-jerk cubic at this wire period.
    constexpr double kAgilebotSamplePeriodSeconds = 0.001;
    /// QP step on the cabinet path [s]: one TrajectorySegment of play, so the
    /// guide target is re-aimed exactly once per packet. 16 ms avoids the
    /// opposing-row slack and jerk chatter measured with the former 32 ms
    /// window while leaving the tuned QP's ~3.3 ms mean / ~6.5 ms peak solve
    /// plus the cubic fill and gates inside one play window. The window is the
    /// work-budget watchdog's default (RealtimeLoopConfig::segment_wall_budget_s).
    constexpr double kAgilebotSegmentPeriodSeconds =
        kAgilebotSamplePeriodSeconds * static_cast<double>(kAgilebotPointsPerSegment);

}  // namespace microi_mpc::constants
