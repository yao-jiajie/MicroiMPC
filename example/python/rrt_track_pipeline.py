#!/usr/bin/env python3
"""RRT -> MIR chain window -> SCM Track, one pipeline.

The two-layer design in a single script:

1. Slow layer: `RrtPlanner` solves the cell scene once for a joint waypoint
   chain (start and goal included). RRT owns the homotopy decision; it never
   runs again.
2. Planning happens once at the start: the whole chain is time-parameterized
   by MIR into a single timed window. `OPTIMIZE_INTERMEDIATE` selects how the
   interior vias are treated -- True lets MIR optimize their pass-through
   velocity / acceleration (continuous motion, positions untouched), False
   keeps the rest-at-via behavior (the arm stops at every waypoint).
3. The window goes through the latest-only mailbox and SCM Track filters it
   against the CBF rows; every committed window still needs a valid
   `StoppableBackup`.
4. Local correction: when the CBF buys slack, the command drifts toward the
   deviation budget, or Track falls back, MIR re-times the *remaining* chain
   from the actual command state (same `OPTIMIZE_INTERMEDIATE` setting). The
   re-entry cursor only moves forward, so a correction never sends the arm
   back to an earlier via.

MIR is a pure time-parameterizer: positions are never moved. Pair it with
`MIR_SPEED_SCALE` below 1 to keep the QP track lag small, which is what keeps
the local corrections rare.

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

from mim_demo import (
    arr,
    downsample_for_viz,
    find_scene_viz,
    resolve_scene,
    scale_limits,
)

# --- edit these ---
# A move the direct line cannot make (RRT returns 4 vias) with a comfortable
# 15.8 mm chain clearance. The canonical park -> load pose is tighter: the load
# pose sits ~5.6 mm from a machine wall, so SAFE has to drop to ~5 mm and even
# the C++ walkViaChain reference aborts there on ~1 mm of slack.
START = [2.23518, 1.5961, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [1.63518, 0.9613, -1.59365, 2.84395, 1.64267, -1.56964]
SPEED = 1.0  # scale URDF vel/acc/jerk limits, in (0, 1]
SAFE = 0.02  # planner margin = fast-layer air gap [m]
RRT_SEED = 2026  # 0 = new seed every run
RRT_THREADS = 1  # 1 = deterministic single-thread solve
RRT_MAX_TIME_S = 8.0
# Whether MIR optimizes interior via velocity / acceleration. True = continuous
# pass-through (no stop at vias), False = rest at every via. Positions are
# fixed either way; both are planned once at the start of the run.
OPTIMIZE_INTERMEDIATE = True
MIR_SPEED_SCALE = 0.5  # window time dilation: slower than the boxes, so the QP
# tracks with little lag and local corrections stay rare
HOLD_S = 0.0  # MIR dwell on the last waypoint
MAX_S = 120.0  # give up after this many seconds of playback
DEVIATION_BUDGET = 0.10  # runtime Track nominal-vs-command budget [rad]
# Event-driven local correction: the trigger is the fast layer's report, not a
# clock, and REPLAN_MIN_GAP only rate-limits a persistent event. Keep the
# deviation trigger close to the runtime's own Fallback line: the QP runs a
# steady-state lag of ~50-80 mrad against a moving nominal, and correcting
# below that turns the pipeline into a per-window reference restart. Slack
# sits above the 1 mm stop line for the same reason.
REPLAN_DEVIATION = 0.95  # fraction of DEVIATION_BUDGET that counts as off-nominal
REPLAN_SLACK_M = 2.0 * mim.constants.BARRIER_HOLD_M  # barrier interference [m]
REPLAN_MIN_GAP = 10  # minimum packets between two local corrections
# True: events re-time the remaining chain from the actual state (same
# OPTIMIZE_INTERMEDIATE setting). False: the start window is the only plan and
# CBF interference then ends in Fallback / a stop, the way a precomputed
# reference is supposed to behave.
LOCAL_CORRECTION = True
VIA_REENTRY_TOL_RAD = 0.02  # vias closer than this to the command are dropped
VERIFY_BACKUP = True  # reject a Track window with no verified brake
CBF = True  # needs the in-tree scene; run with --no-cbf to skip
EXCLUDE = mim.default_excluded_devices()
VIZ = True  # dump CSV and open scene_viz
VIZ_DT = 0.1  # scene_viz samples the finished 1 ms command at this period [s]
DUMP = str(Path(__file__).resolve().parent / "output" / "microi_mpc_rrt_pipeline")
# --- end knobs ---

POINTS = mim.constants.AGILEBOT_POINTS_PER_SEGMENT  # 16 points/packet
SAMPLE_DT = mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS  # 1 ms wire sample
PLAN_DT = SAMPLE_DT * POINTS  # 16 ms QP window
AXES = mim.constants.NUM_ARM_AXES
HORIZON = 16


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--no-viz", action="store_true", help="skip CSV + scene_viz")
    parser.add_argument(
        "--no-cbf", action="store_true", help="run without the scene / CBF"
    )
    return parser.parse_args()


def make_stream(start, use_cbf: bool) -> mim.MicroiMPC:
    stream = mim.MicroiMPC()
    stream.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = HORIZON
    cfg.mpc.reference_mode = mim.ReferenceMode.TRACK
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 1.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 1.0
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.mpc.polish = False
    cfg.track.enabled = True
    cfg.track.verify_backup = VERIFY_BACKUP
    cfg.track.backup_dt = PLAN_DT
    cfg.track.deviation_budget_rad = DEVIATION_BUDGET
    cfg.track.stale_after_s = 0.0  # precomputed windows are valid until walked out
    cfg.cbf.slack_weight_quadratic = 1e6
    cfg.cbf.slack_weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.005
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.enabled = use_cbf
    cfg.collision.safe_distance_m = SAFE
    cfg.collision.witness_hysteresis_m = 0.0
    stream.configure(cfg)
    if use_cbf:
        info = stream.load_scene(resolve_scene(), exclude=EXCLUDE)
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
    planner.load_scene(resolve_scene(), exclude=EXCLUDE)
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


def plan_window(stream, waypoints: np.ndarray, sequence: int) -> mim.NominalWindow:
    """Time-parameterize `waypoints` with MIR, from the actual command state."""
    frames = mim.mir_plan_states(
        waypoints,
        limit=stream.joint_limit(),
        dt=PLAN_DT,
        speed_scale=MIR_SPEED_SCALE,
        hold_seconds=HOLD_S,
        start_velocity=stream.command_velocity(),
        start_acceleration=stream.command_acceleration(),
        optimize_intermediate_states=OPTIMIZE_INTERMEDIATE,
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


def remaining_chain(vias: np.ndarray, q_now: np.ndarray, cursor: int):
    """The chain from the next un-passed via to the goal, command first.

    `cursor` is monotone: it starts past the start waypoint and advances only
    when the command is closer to the next via than to the current one. A
    nearest-via re-entry is not enough here -- while the command is still
    between start and via 1 the nearest point is the start, and a correction
    would send the arm back to the beginning. Vias the command already sits on
    are dropped (MIR wants no zero-length segment); the goal is always kept.
    """
    distances = np.max(np.abs(vias - q_now), axis=1)
    while cursor + 1 < len(vias) and distances[cursor + 1] < distances[cursor]:
        cursor += 1
    ahead = [
        via
        for via in vias[cursor:]
        if np.max(np.abs(via - q_now)) > VIA_REENTRY_TOL_RAD
    ]
    if not ahead or np.max(np.abs(ahead[-1] - vias[-1])) > 1e-9:
        ahead.append(vias[-1])
    return np.vstack([q_now, np.asarray(ahead, dtype=float)]), cursor


def replan_reason(result, use_cbf: bool, deviation_rad: float) -> str:
    """Why the nominal needs a local correction, or "" to keep walking it."""
    if result.mode != mim.ControlMode.TRACK:
        return "fallback"
    if not use_cbf:
        return ""
    if result.max_slack >= REPLAN_SLACK_M:
        return "slack"
    if result.nominal_error_rad >= deviation_rad:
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
    if EXCLUDE:
        cmd.extend(["--exclude", ",".join(EXCLUDE)])
    print("opening scene_viz: RRT chain, MIR nominal (walked), SCM command")
    return subprocess.call(cmd)


def plot_trace(
    prefix: str,
    nominal_error,
    slack,
    modes,
    commands,
    nominal,
    corrections,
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
    fig.suptitle("RRT -> MIR chain window -> SCM Track  error / slack / mode")
    axes[0].plot(t, np.asarray(nominal_error) * 1000.0, lw=1.0, color="#b45309")
    axes[0].axhline(DEVIATION_BUDGET * 1000.0, ls=":", lw=0.8, color="#dc2626")
    axes[0].set_ylabel("|cmd - nominal| [mrad]")
    axes[1].plot(t, np.asarray(slack) * 1000.0, lw=1.0, color="#2563eb")
    axes[1].axhline(
        mim.constants.BARRIER_HOLD_M * 1000.0, ls=":", lw=0.8, color="#dc2626"
    )
    axes[1].set_ylabel("CBF slack [mm]")
    axes[2].plot(t, modes, lw=1.0, drawstyle="steps-post", color="#059669")
    axes[2].set_yticks([0, 1, 2], labels=["Regulate", "Track", "Fallback"])
    axes[2].set_ylabel("mode")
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
    fig.suptitle("RRT -> MIR chain window -> SCM Track  nominal vs command")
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
    if SPEED <= 0.0 or SPEED > 1.0:
        print("SPEED must be in (0, 1]", file=sys.stderr)
        return 2

    start = arr(START)
    goal = arr(GOAL)
    use_cbf = CBF and not args.no_cbf
    if use_cbf and not mim.resolve_scene_dir():
        print("no scene configured; running without CBF", file=sys.stderr)
        use_cbf = False

    # Slow layer: the homotopy. Everything after this is local.
    vias = plan_rrt(start, goal)

    stream = make_stream(start, use_cbf)

    # Planning happens here, once: one MIR window carries the whole chain.
    sequence = 1
    planned = plan_window(stream, vias, sequence)
    if stream.submit_track_reference(planned) != int(mim.ReferenceRejectReason.NONE):
        print("first window rejected", file=sys.stderr)
        return 1
    sequence += 1
    active_ref = np.asarray([arr(state.position) for state in planned.samples])
    active_ref_epoch = 0
    print(
        f"mir    {'pass-through' if OPTIMIZE_INTERMEDIATE else 'rest-at-via'}  "
        f"window {len(planned)} samples = {len(planned) * PLAN_DT:.2f} s  "
        f"local_correction={'on' if LOCAL_CORRECTION else 'off'}"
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
        mim.ControlMode.REGULATE: 0,
        mim.ControlMode.TRACK: 1,
        mim.ControlMode.FALLBACK: 2,
    }
    pack = 0
    via_cursor = 1  # vias[0] is the start; corrections never go back past it
    last_correction_pack = -REPLAN_MIN_GAP
    backup_failures = 0
    first_backup_message = ""

    max_steps = max(int(round(MAX_S / PLAN_DT)), len(planned) + 2 * HORIZON)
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
        modes.append(mode_names[result.mode])
        if not result.backup_valid:
            backup_failures += 1
            if not first_backup_message:
                first_backup_message = result.backup_message
        pack += 1
        walk = min(max(pack - active_ref_epoch, 0), len(active_ref) - 1)
        nominal_series.append(active_ref[walk])

        # Local correction: re-time the remaining chain from the current state
        # with the same OPTIMIZE_INTERMEDIATE setting. The monotone cursor
        # means the target never moves backward.
        near_goal = (
            float(np.max(np.abs(command_position - goal))) < 0.05
            and float(np.max(np.abs(command_velocity))) < 0.1
        )
        reason = (
            ""
            if near_goal
            else replan_reason(result, use_cbf, DEVIATION_BUDGET * REPLAN_DEVIATION)
        )
        if (
            LOCAL_CORRECTION
            and reason
            and pack - last_correction_pack >= REPLAN_MIN_GAP
        ):
            chain, via_cursor = remaining_chain(vias, command_position, via_cursor)
            fresh = plan_window(stream, chain, sequence)
            submitted = stream.submit_track_reference(fresh)
            if submitted == int(mim.ReferenceRejectReason.NONE):
                active_ref = np.asarray(
                    [arr(state.position) for state in fresh.samples]
                )
                active_ref_epoch = pack
                corrections.append(pack)
                correction_counts[reason] += 1
                last_correction_pack = pack
                if len(corrections) <= 10:
                    print(
                        f"corr {len(corrections):2d}  packet {pack:4d}  reason={reason:<9s}  "
                        f"via>={via_cursor:<2d} vias={len(chain) - 1:<2d}  "
                        f"err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                        f"slack={result.max_slack * 1000.0:.3f} mm"
                    )
            else:
                print(
                    f"correction rejected: {mim.ReferenceRejectReason(submitted)}",
                    file=sys.stderr,
                )
            sequence += 1

        if pack % 25 == 0:
            print(
                f"packet {pack:4d}  t={times[-1]:7.3f}s  "
                f"mode={result.mode.name:<8s}  "
                f"err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                f"backup={int(result.backup_valid)}  slack={result.max_slack * 1000.0:.3f} mm  "
                f"h={result.min_barrier_h:.4f} m"
            )

        if (
            float(np.max(np.abs(command_position - goal))) < 0.01
            and float(np.max(np.abs(command_velocity))) < 0.02
            and pack > HORIZON
        ):
            break

    diag = stream.track_reference_diagnostics()
    final = arr(stream.command_position())
    error_mrad = float(np.max(np.abs(final - goal))) * 1000.0
    min_h = min(barrier_h) if barrier_h else float("inf")
    print()
    print(
        f"done   packets={pack}  {times[-1]:.3f} s  final error={error_mrad:.1f} mrad  "
        f"final |v|={np.max(np.abs(arr(stream.command_velocity()))):.4f} rad/s"
    )
    print(
        f"mode   regulate={modes.count(0)} track={modes.count(1)} fallback={modes.count(2)}  "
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
        print(
            f"backup rejected {backup_failures} window(s); first: {first_backup_message}",
            file=sys.stderr,
        )

    if VIZ and not args.no_viz:
        commands_arr = np.asarray(commands, dtype=float)
        # The chain is already sparse: keep every via, do not stride it.
        viz_reference = vias
        viz_nominal = downsample_for_viz(nominal_series, VIZ_DT, PLAN_DT)[0]
        viz_commands = downsample_for_viz(commands_arr, VIZ_DT, SAMPLE_DT)[0]
        print(
            f"viz    RRT {len(viz_reference)} vias, MIR {len(viz_nominal)} knots, "
            f"Track {len(viz_commands)} knots at about {VIZ_DT * 1000.0:.0f} ms"
        )
        reference_csv = write_csv(DUMP, "_rrt.csv", viz_reference)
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
