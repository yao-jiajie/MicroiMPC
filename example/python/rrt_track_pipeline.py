#!/usr/bin/env python3
"""RRT -> MIR reference -> SCM Track, one pipeline.

1. Slow layer: `RrtPlanner` solves the cell scene once for a joint waypoint
   chain (start and goal included).
2. This is a settled, per-point handover:
   - MIR generates the reference from the actual command state to the next
     point and the window goes through the latest-only mailbox; SCM Track
     filters it and every committed window needs a verified `StoppableBackup`;
   - the point counts as reached when the settle rule below holds, then the
     next segment is planned from the state the arm is actually in.
3. The point counts as reached when, for SETTLE_PACKETS consecutive packets,
       max |q - q_target| <= SETTLE_RAD   and   max |v| <= SETTLE_VEL
   (every point is a rest target; the MIR window ends there at rest). The
   final point uses the stricter SETTLE_GOAL_* bands.
4. Local correction: when the CBF buys slack, the command drifts toward the
   deviation budget, or Track falls back, MIR re-times the *same* point from
   the current state. The target never moves backward.

Usage:
    pip install -e .
    python3 example/python/rrt_track_pipeline.py [--no-viz] [--no-cbf]

Python only configures and reads diagnostics; RRT, MIR, the QP and the 1 ms
fill all stay in C++.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

import microi_mpc as mim

from mim_demo import arr, downsample_for_viz, find_scene_viz, resolve_scene

# --- edit these ---
# A move the direct line cannot make (RRT returns 4 vias) with a comfortable
# 15.8 mm chain clearance. The canonical park -> load pose is tighter: the load
# pose sits ~5.6 mm from a machine wall, so SAFE has to drop to ~5 mm there.
START = [2.23518, 1.361, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [
    1.63518,
    0.8613,
    -1.89365,
    -1.04395,
    0.64267,
    -1.56964,
]
SAFE = 0.02  # planner margin = fast-layer air gap [m]
MIR_SPEED_SCALE = 0.5  # window time dilation: slower than the boxes, so the
# QP tracks with little lag and local corrections stay rare
# Handover rule (mirrors walkViaChain / RealtimeLoop): intermediate points
# use the loose bands, the final point the strict ones. Every target is at
# rest, so the velocity band is an absolute max |v|.
SETTLE_RAD = 0.1  # max |q - q_target| [rad], intermediate points
SETTLE_VEL = 0.5  # max |v| [rad/s], intermediate points
SETTLE_GOAL_RAD = 0.005  # max |q - goal| [rad], final point
SETTLE_GOAL_VEL = 0.05  # max |v| [rad/s], final point
SETTLE_PACKETS = 1  # consecutive packets inside the bands
SETTLE_MAX_STEPS = 4000  # a point that never settles -> report and stop
DEVIATION_BUDGET = 0.05  # runtime Track nominal-vs-command budget [rad]
RRT_SEED = 202  # 0 = new seed every run
MAX_S = 120.0  # give up after this many seconds of playback
CBF = True  # needs the in-tree scene; run with --no-cbf to skip
VIZ = True  # dump CSV and open scene_viz
# --- end knobs ---

# Fixed pipeline internals (not tunables).
RRT_THREADS = 1  # deterministic single-thread solve
RRT_MAX_TIME_S = 8.0
HOLD_S = 0.0
SETTLE_STEPS_AFTER_GOAL = 16  # extra steps so the landing runs out
SETTLE_MAX_SLACK_M = 2.0 * mim.constants.BARRIER_HOLD_M  # barrier bought -> stop
REPLAN_DEVIATION = 0.95  # fraction of DEVIATION_BUDGET that triggers a re-time
REPLAN_MIN_GAP = 10  # packets between two re-times
REPLAN_SLACK_M = 2.0 * mim.constants.BARRIER_HOLD_M
VIZ_DT = 0.1  # scene_viz samples the finished 1 ms command at this period [s]
DUMP = str(Path(__file__).resolve().parent / "output" / "microi_mpc_rrt_pipeline")

POINTS = mim.constants.AGILEBOT_POINTS_PER_SEGMENT  # 16 points/packet
SAMPLE_DT = mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS  # 1 ms wire sample
PLAN_DT = SAMPLE_DT * POINTS  # 16 ms QP window
AXES = mim.constants.NUM_ARM_AXES


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--no-viz", action="store_true", help="skip CSV + scene_viz")
    parser.add_argument(
        "--no-cbf", action="store_true", help="run without the scene / CBF"
    )
    return parser.parse_args()


def make_stream(start, use_cbf: bool) -> mim.MicroiMPC:
    stream = mim.MicroiMPC()
    stream.set_joint_limit(mim.get_jbt_c12a_default_limits())
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = 16
    cfg.mpc.reference_mode = mim.ReferenceMode.TRACK
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.mpc.polish = False
    cfg.track.enabled = True
    cfg.track.verify_backup = True
    cfg.track.backup_dt = PLAN_DT
    cfg.track.deviation_budget_rad = DEVIATION_BUDGET
    cfg.track.stale_after_s = 0.0  # a precomputed window is valid until walked out
    cfg.cbf.slack_weight_quadratic = 1e6
    cfg.cbf.slack_weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.005
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.enabled = use_cbf
    cfg.collision.safe_distance_m = SAFE
    cfg.collision.witness_hysteresis_m = 0.0
    stream.configure(cfg)
    if use_cbf:
        info = stream.load_scene(
            resolve_scene(), exclude=mim.default_excluded_devices()
        )
        print(
            f"scene  cell={info.cell_id}  static={len(info.static_device_ids)} "
            f"devices  tools={len(info.flange_tool_ids)}  gap={SAFE * 1000:.1f} mm"
        )
    stream.reset(start)
    return stream


def plan_rrt(start, goal) -> np.ndarray:
    """Slow layer: RRT-Connect chain (start and goal included) [rad]."""
    cfg = mim.RrtPlannerConfig()
    cfg.safe_distance_m = SAFE
    cfg.number_of_multithreading = RRT_THREADS
    cfg.max_time_s = RRT_MAX_TIME_S
    if RRT_SEED:
        cfg.seed_mode = mim.RrtSeedMode.Fixed
        cfg.random_seed = RRT_SEED

    planner = mim.RrtPlanner()
    planner.configure(cfg)
    planner.load_scene(resolve_scene(), exclude=mim.default_excluded_devices())
    planner.set_goal(goal)
    plan = planner.plan(start)
    vias = np.asarray(plan.waypoints_rad, dtype=float)
    print(
        f"rrt    {len(vias)} vias  path {plan.path_length_rad:.3f} rad  "
        f"solve {plan.solve_time_ms:.1f} ms  "
        f"min_d {plan.min_clearance_m * 1000.0:.2f} mm  "
        f"direct {int(plan.direct_connect)}"
    )
    return vias


def plan_window(stream, target_waypoint, sequence: int) -> mim.NominalWindow:
    """One MIR reference from the actual command state to `target_waypoint`."""
    frames = mim.mir_plan_states(
        np.vstack([arr(stream.command_position()), target_waypoint]),
        limit=stream.joint_limit(),
        dt=PLAN_DT,
        speed_scale=MIR_SPEED_SCALE,
        hold_seconds=HOLD_S,
        start_velocity=stream.command_velocity(),
        start_acceleration=stream.command_acceleration(),
    )
    window = mim.NominalWindow()
    window.dt = PLAN_DT
    window.sequence = sequence
    samples = []
    for i in range(len(frames["time_s"])):
        state = mim.NominalState()
        state.time_s = float(frames["time_s"][i])
        state.position = frames["position"][i]
        state.velocity = frames["velocity"][i]
        state.acceleration = frames["acceleration"][i]
        state.jerk = frames["jerk"][i]
        samples.append(state)
    window.samples = samples
    return window


def submit(stream, window, sequence: int) -> bool:
    reason = stream.submit_track_reference(window)
    if reason != int(mim.ReferenceRejectReason.NONE):
        print(
            f"window {sequence} rejected: {mim.ReferenceRejectReason(reason)}",
            file=sys.stderr,
        )
        return False
    return True


def replan_reason(result, use_cbf: bool) -> str:
    """Why the current point needs a local correction, or "" to keep it."""
    if result.execution_state in (
        mim.ExecutionState.FALLBACK_BRAKING,
        mim.ExecutionState.HELD,
    ):
        return "fallback"
    if not use_cbf:
        return ""
    if result.max_slack >= REPLAN_SLACK_M:
        return "slack"
    if result.nominal_error_rad >= DEVIATION_BUDGET * REPLAN_DEVIATION:
        return "deviation"
    return ""


def fill_window(before, jerk, points: int) -> np.ndarray:
    """1 ms cubic fill of the window, the way the C++ sender plays it."""
    q0 = arr(before[0])
    v0 = arr(before[1])
    a0 = arr(before[2])
    w = arr(jerk)
    out = np.zeros((points, AXES), dtype=float)
    for i in range(points):
        t = float(i + 1) * SAMPLE_DT
        out[i] = q0 + v0 * t + 0.5 * a0 * t * t + (w / 6.0) * t * t * t
    return out


def write_csv(prefix: str, suffix: str, data) -> str:
    path = prefix + suffix
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, np.asarray(data, dtype=float), delimiter=",", fmt="%.9f")
    print(f"wrote {path}  {len(np.asarray(data))} rows")
    return path


def launch_scene_viz(reference_csv: str, nominal_csv: str, command_csv: str) -> int:
    binary = find_scene_viz()
    if binary is None:
        print(
            "scene_viz not found; build with -DMICROI_MPC_BUILD_VIZ=ON", file=sys.stderr
        )
        return 1
    cmd = [
        str(binary),
        resolve_scene(),
        "--path",
        reference_csv,
        "--path",
        nominal_csv,
        "--path",
        command_csv,
        "--no-decimate",
        "--safe",
        str(SAFE),
    ]
    print("opening scene_viz: RRT chain, MIR nominal (walked), SCM command")
    return subprocess.call(cmd)


def plot_trace(
    prefix: str, nominal_error, slack, modes, commands, nominal, corrections
) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skip plot", file=sys.stderr)
        return
    t = np.arange(len(nominal_error), dtype=float) * PLAN_DT
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.0), sharex=True)
    fig.suptitle("RRT -> MIR per point -> SCM Track  error / slack / mode")
    axes[0].plot(t, np.asarray(nominal_error) * 1000.0, lw=1.0, color="#b45309")
    axes[0].axhline(DEVIATION_BUDGET * 1000.0, ls=":", lw=0.8, color="#dc2626")
    axes[0].set_ylabel("|cmd - nominal| [mrad]")
    axes[1].plot(t, np.asarray(slack) * 1000.0, lw=1.0, color="#2563eb")
    axes[1].axhline(
        mim.constants.BARRIER_HOLD_M * 1000.0, ls=":", lw=0.8, color="#dc2626"
    )
    axes[1].set_ylabel("CBF slack [mm]")
    axes[2].plot(t, modes, lw=1.0, drawstyle="steps-post", color="#059669")
    axes[2].set_yticks([0, 1, 2, 3], labels=["Following", "Deviating", "Braking", "Held"])
    axes[2].set_ylabel("execution state")
    axes[2].set_xlabel("playback time [s]")
    for i, pack in enumerate(corrections):
        for ax in axes:
            ax.axvline(
                float(pack) * PLAN_DT,
                ls="--",
                lw=0.8,
                color="#6b7280",
                alpha=0.7,
                label="MIR correction" if (i == 0 and ax is axes[0]) else None,
            )
    if corrections:
        axes[0].legend(loc="upper right", fontsize="small")
    for ax in axes:
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    out = Path(prefix + "_diag.png")
    fig.savefig(str(out), dpi=120)
    plt.close(fig)
    print(f"wrote {out}")

    command_q = np.asarray(commands, dtype=float)
    nominal_q = np.asarray(nominal, dtype=float)
    command_t = (np.arange(len(command_q), dtype=float) + 1.0) * SAMPLE_DT
    nominal_t = (np.arange(len(nominal_q), dtype=float) + 1.0) * PLAN_DT
    fig, axes = plt.subplots(3, 2, figsize=(12.0, 8.0), sharex=True)
    fig.suptitle("RRT -> MIR per point -> SCM Track  nominal vs command")
    for joint, ax in enumerate(axes.flat):
        ax.plot(
            nominal_t,
            nominal_q[:, joint],
            ls="--",
            lw=1.2,
            color="#2563eb",
            label="MIR nominal" if joint == 0 else None,
        )
        ax.plot(
            command_t,
            command_q[:, joint],
            lw=1.0,
            color="#b45309",
            label="SCM command" if joint == 0 else None,
        )
        ax.set_ylabel(f"j{joint + 1} [rad]")
        ax.grid(True, alpha=0.3)
    for ax in axes[-1]:
        ax.set_xlabel("time [s]")
    fig.legend(loc="upper right")
    fig.tight_layout()
    out = Path(prefix + "_joints.png")
    fig.savefig(str(out), dpi=120)
    plt.close(fig)
    print(f"wrote {out}")


def main() -> int:
    args = parse_args()
    start = arr(START)
    goal = arr(GOAL)
    use_cbf = CBF and not args.no_cbf
    if use_cbf and not mim.resolve_scene_dir():
        print("no scene configured; running without CBF", file=sys.stderr)
        use_cbf = False

    vias = plan_rrt(start, goal)
    print(
        f"settle mid |q-q*|<={SETTLE_RAD} rad |v|<={SETTLE_VEL} rad/s; "
        f"goal <={SETTLE_GOAL_RAD} / {SETTLE_GOAL_VEL}; {SETTLE_PACKETS} packet(s)"
    )

    stream = make_stream(start, use_cbf)

    via_index = 1
    sequence = 1
    last = via_index == len(vias) - 1
    planned = plan_window(stream, vias[via_index], sequence)
    if not submit(stream, planned, sequence):
        return 1
    sequence += 1
    active_ref = np.asarray([arr(state.position) for state in planned.samples])
    active_ref_epoch = 0
    print(
        f"mir    segment {via_index - 1}->{via_index}  {len(planned)} samples = "
        f"{len(planned) * PLAN_DT:.2f} s"
    )

    times: list[float] = []
    commands: list[np.ndarray] = []
    nominal_series: list[np.ndarray] = []
    nominal_errors: list[float] = []
    slacks: list[float] = []
    barrier_h: list[float] = []
    modes: list[int] = []
    corrections: list[int] = []
    correction_counts = {"fallback": 0, "slack": 0, "deviation": 0}
    mode_names = {
        mim.ExecutionState.FOLLOWING: 0,
        mim.ExecutionState.DEVIATING: 1,
        mim.ExecutionState.FALLBACK_BRAKING: 2,
        mim.ExecutionState.HELD: 3,
    }
    pack = 0
    via_start_pack = 0
    via_corrections = 0
    via_steps: list[int] = []
    settle_count = 0
    post_goal_steps = 0
    last_correction_pack = -REPLAN_MIN_GAP
    backup_failures = 0
    abort_message = ""

    max_steps = max(int(round(MAX_S / PLAN_DT)), 2 * len(planned))
    for plan_step in range(max_steps):
        before = (
            stream.command_position(),
            stream.command_velocity(),
            stream.command_acceleration(),
        )
        result = stream.compute_step()

        fill = fill_window(before, result.jerk, POINTS)
        for i in range(POINTS):
            times.append((plan_step * POINTS + i + 1) * SAMPLE_DT)
            commands.append(fill[i])

        command_position = arr(stream.command_position())
        command_velocity = arr(stream.command_velocity())
        nominal_errors.append(result.nominal_error_rad)
        slacks.append(result.max_slack)
        if np.isfinite(result.min_barrier_h):
            barrier_h.append(result.min_barrier_h)
        modes.append(mode_names[result.execution_state])
        if not result.backup_valid:
            backup_failures += 1
        pack += 1
        walk = min(max(pack - active_ref_epoch, 0), len(active_ref) - 1)
        nominal_series.append(active_ref[walk])

        # A window that buys more than the cap is a stop, like walkViaChain.
        if use_cbf and result.max_slack >= SETTLE_MAX_SLACK_M:
            abort_message = (
                f"window {pack} bought {result.max_slack * 1000.0:.2f} mm of "
                f"slack (> {SETTLE_MAX_SLACK_M * 1000.0:.2f} mm)"
            )
            break

        # Landing tail after the final handover.
        if post_goal_steps > 0:
            post_goal_steps -= 1
            if post_goal_steps == 0:
                break
            continue

        # Handover: position and velocity-difference bands for
        # SETTLE_PACKETS consecutive packets.
        settle_rad = SETTLE_GOAL_RAD if last else SETTLE_RAD
        settle_vel = SETTLE_GOAL_VEL if last else SETTLE_VEL
        inside = (
            float(np.max(np.abs(command_position - vias[via_index]))) <= settle_rad
            and float(np.max(np.abs(command_velocity))) <= settle_vel
        )
        settle_count = settle_count + 1 if inside else 0
        if settle_count >= SETTLE_PACKETS:
            via_steps.append(pack - via_start_pack)
            print(
                f"via {via_index:<2d} settled after {via_steps[-1]:4d} steps "
                f"({via_steps[-1] * PLAN_DT:.2f} s, {via_corrections} corrections)  "
                f"|v|={np.max(np.abs(command_velocity)):.3f} rad/s"
            )
            via_index += 1
            via_start_pack = pack
            via_corrections = 0
            settle_count = 0
            if via_index >= len(vias):
                post_goal_steps = SETTLE_STEPS_AFTER_GOAL
                continue
            last = via_index == len(vias) - 1
            fresh = plan_window(stream, vias[via_index], sequence)
            if not submit(stream, fresh, sequence):
                return 1
            active_ref = np.asarray([arr(state.position) for state in fresh.samples])
            active_ref_epoch = pack
            sequence += 1
            continue
        if pack - via_start_pack >= SETTLE_MAX_STEPS:
            abort_message = (
                f"via {via_index} not settled within {SETTLE_MAX_STEPS} steps"
            )
            break

        # Local correction: re-time the same point from the current state.
        near_goal = (
            float(np.max(np.abs(command_position - goal))) < 0.05
            and float(np.max(np.abs(command_velocity))) < 0.1
        )
        reason = "" if near_goal else replan_reason(result, use_cbf)
        if reason and pack - last_correction_pack >= REPLAN_MIN_GAP:
            fresh = plan_window(stream, vias[via_index], sequence)
            if submit(stream, fresh, sequence):
                active_ref = np.asarray(
                    [arr(state.position) for state in fresh.samples]
                )
                active_ref_epoch = pack
                corrections.append(pack)
                correction_counts[reason] += 1
                via_corrections += 1
                last_correction_pack = pack
                if len(corrections) <= 10:
                    print(
                        f"corr {len(corrections):2d}  packet {pack:4d}  reason={reason:<9s}  "
                        f"via={via_index}  "
                        f"err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                        f"slack={result.max_slack * 1000.0:.3f} mm"
                    )
            sequence += 1

        if pack % 25 == 0:
            print(
                f"packet {pack:4d}  t={times[-1]:7.3f}s  via={via_index}  "
                f"state={result.execution_state.name:<16s}  "
                f"err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                f"backup={int(result.backup_valid)}  slack={result.max_slack * 1000.0:.3f} mm  "
                f"h={result.min_barrier_h:.4f} m"
            )

    diag = stream.track_reference_diagnostics()
    final = arr(stream.command_position())
    min_h = min(barrier_h) if barrier_h else float("inf")
    print()
    print(
        f"done   packets={pack}  {times[-1]:.3f} s  "
        f"final error={float(np.max(np.abs(final - goal))) * 1000.0:.1f} mrad  "
        f"final |v|={np.max(np.abs(arr(stream.command_velocity()))):.4f} rad/s  "
        f"points settled={len(via_steps)}/{len(vias) - 1}"
    )
    if via_steps:
        print(f"settle steps per point={via_steps}")
    print(
        f"state  following={modes.count(0)} deviating={modes.count(1)} "
        f"braking={modes.count(2)} held={modes.count(3)}  "
        f"max nominal error={max(nominal_errors) * 1000.0:.1f} mrad  "
        f"max slack={max(slacks) * 1000.0:.3f} mm  min barrier h={min_h * 1000.0:.2f} mm"
    )
    print(
        f"ref    submitted={diag.submitted} accepted={diag.accepted} dropped={diag.dropped} "
        f"applied={diag.applied} rejected={diag.rejected()}  "
        f"rejoin_rejected={stream.track_rejoin_rejections()}"
    )
    print(
        f"mir corrections={len(corrections)}  fallback={correction_counts['fallback']} "
        f"slack={correction_counts['slack']} deviation={correction_counts['deviation']}  "
        f"at packets={corrections[:12]}{' ...' if len(corrections) > 12 else ''}"
    )
    if backup_failures:
        print(f"backup rejected {backup_failures} window(s)", file=sys.stderr)
    if abort_message:
        print(f"aborted: {abort_message}", file=sys.stderr)

    if VIZ and not args.no_viz:
        commands_arr = np.asarray(commands, dtype=float)
        viz_nominal = downsample_for_viz(nominal_series, VIZ_DT, PLAN_DT)[0]
        viz_commands = downsample_for_viz(commands_arr, VIZ_DT, SAMPLE_DT)[0]
        print(
            f"viz    RRT {len(vias)} points, MIR {len(viz_nominal)} knots, "
            f"Track {len(viz_commands)} knots at about {VIZ_DT * 1000.0:.0f} ms"
        )
        reference_csv = write_csv(DUMP, "_rrt.csv", vias)
        nominal_csv = write_csv(DUMP, "_nominal.csv", viz_nominal)
        command_csv = write_csv(DUMP, "_command.csv", viz_commands)
        plot_trace(
            DUMP,
            nominal_errors,
            slacks,
            modes,
            commands_arr,
            nominal_series,
            corrections,
        )
        return launch_scene_viz(reference_csv, nominal_csv, command_csv)
    return 1 if abort_message else 0


if __name__ == "__main__":
    sys.exit(main())
