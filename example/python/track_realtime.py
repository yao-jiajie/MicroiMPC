#!/usr/bin/env python3
"""Track a moving MIR reference on the SCM fast layer.

Unlike regulate_realtime.py, the fast layer is never handed a rest goal. It
runs the 0.3.0 Track path end to end:

1. `MirNominalSource` plans a timed q / v / a / j window from the last
   command state to the goal (slow-thread work).
2. `submit_track_reference()` offers it through the latest-only mailbox.
3. `computeStep()` walks the nominal one sample per 16 ms packet. Every
   window is accepted only when a verified `StoppableBackup` still exists
   from the cubic endpoint it commits.
4. Running out of reference is a normal ending: the runtime lands on its
   endpoint and keeps tracking it until the command converges. Only a stale
   (`STALE_S > 0`) or over-budget reference falls back to the verified
   brake; a fresh window re-joins from the actual command state.

By default the source plans one window that carries the whole motion, and the
fast layer walks it to the end and converges on the endpoint. The nominal is
event-driven, not periodic: that initial window plays as precomputed, and a
fresh window is planned from the actual command state only when the fast
layer reports the nominal is no longer executable as-is -- the CBF buying
barrier slack, the command deviating from the nominal, or losing Track to
`Fallback`. A clean track therefore runs without a single replan, which is
exactly the "slow thread supplies a window" contract; a blocked track re-aims
at the rate `REPLAN_MIN_GAP` allows. `STALE_S = 0` keeps a precomputed window
valid until it is walked out; set `STALE_S > 0` to stop Track if the producer
goes silent. The demo records the 1 ms cubic fill, prints mode / tracking /
backup / replan diagnostics, and optionally opens scene_viz.

    pip install -e .
    python3 example/python/track_realtime.py [--no-viz] [--no-cbf]

Python only configures and reads diagnostics; the loop stays in C++.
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
START = [2.23518, 1.361, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [1.61787, 0.588721, -1.46917, 2.68441, 1.54869, -1.59173]
DELTA_DEG = 2.0  # j1 offset when GOAL is None
SPEED = 1  # scale URDF vel/acc/jerk limits, in (0, 1]
HOLD_S = 0.0  # MIR dwell at the goal, so the window carries a rest tail
MAX_S = 30.0  # give up after this many seconds of playback
DEVIATION_BUDGET = 0.01  # Track nominal-vs-command budget / replan trigger [rad]
# Event-driven replanning (no periodic refresh): a fresh window is planned
# from the command state only when the fast layer reports the nominal is not
# being executed as-is. REPLAN_MIN_GAP only rate-limits a persistent event
# (anti-chatter), it is not a schedule.
REPLAN_SLACK_M = mim.constants.BARRIER_HOLD_M  # barrier interference line [m]
REPLAN_MIN_GAP = 1  # minimum packets between two triggered replans
STALE_S = (
    0.0  # 0 = a precomputed window is valid until walked out; >0 stops Track on silence
)
VERIFY_BACKUP = True  # reject a Track window with no verified brake
CBF = True  # needs the in-tree scene; run with --no-cbf to skip
SAFE = 0.01  # CBF air gap [m]
# Build a CBF row when a pair is closer than this. Must cover d_safe plus the
# brake-aware stopping distance, or the first live window is already violated
# and the QP can only buy slack. Library default 0.15 m; full-speed dual-arm
# needed 0.5 m. Smaller = late rows; larger = more pairs and slower solves.
ACTIVATION = 0.5
# Top-K contacts kept per moving body (link / tool). K=1 has pierced; 2 is
# the library default. Raise if one link sees two faces of the same obstacle.
MAX_ROWS_PER_GROUP = 4
# QP reserved CBF slots (sparsity is frozen at configure). Extra geometry is
# dropped closest-first. Keep this >= groups × K you actually expect.
CBF_MAX_ROWS = 24
EXCLUDE = mim.default_excluded_devices()
VIZ = True  # dump CSV and open scene_viz
VIZ_DT = 0.1  # scene_viz samples the finished 1 ms command at this period [s]
DUMP = str(Path(__file__).resolve().parent / "output" / "microi_mpc_track")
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
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.mpc.polish = False
    cfg.track.enabled = True
    cfg.track.verify_backup = VERIFY_BACKUP
    cfg.track.backup_dt = PLAN_DT
    cfg.track.deviation_budget_rad = DEVIATION_BUDGET
    cfg.track.stale_after_s = STALE_S
    cfg.cbf.slack_weight_quadratic = 1e6
    cfg.cbf.slack_weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.00
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.max_rows = CBF_MAX_ROWS
    cfg.cbf.enabled = use_cbf
    # cfg.cbf.hard_cbf = True
    # cfg.cbf.decay_full_horizon = True
    # cfg.cbf.enable_decay_rows = False
    # cfg.cbf.enable_brake_margin = False
    cfg.collision.safe_distance_m = SAFE
    cfg.collision.activation_distance_m = ACTIVATION
    cfg.collision.max_rows = CBF_MAX_ROWS
    cfg.collision.max_rows_per_group = MAX_ROWS_PER_GROUP
    stream.configure(cfg)
    if use_cbf:
        info = stream.load_scene(resolve_scene(), exclude=EXCLUDE)
        print(
            f"scene  cell={info.cell_id}  static={len(info.static_device_ids)} "
            f"devices  tools={len(info.flange_tool_ids)}  "
            f"gap={SAFE * 1000:.0f} mm  act={ACTIVATION * 1000:.0f} mm  "
            f"K={MAX_ROWS_PER_GROUP}  rows={CBF_MAX_ROWS}"
        )
    stream.reset(start)
    return stream


def plan_window(source, stream, goal, sequence: int):
    """Plan one MIR window from the last command state to the goal."""
    return source.plan_to_goal(
        stream.command_position(),
        stream.command_velocity(),
        stream.command_acceleration(),
        goal,
        sequence,
    )


def replan_reason(result, use_cbf: bool, deviation_rad: float, slack_m: float) -> str:
    """Why the nominal needs a fresh window, or "" to keep walking it.

    The triggers are the fast layer's own reports, not a clock: losing Track
    to Fallback, the CBF buying barrier slack, and the command drifting toward
    the deviation budget. Without CBF the nominal is assumed executable and is
    played out, so only Fallback (a rejected backup) can trigger a replan.
    """
    if result.execution_state in (
        mim.ExecutionState.FALLBACK_BRAKING,
        mim.ExecutionState.HELD,
    ):
        return "fallback"
    if not use_cbf:
        return ""
    if result.max_slack >= slack_m:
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


def write_csv(prefix: str, commands) -> str:
    path = prefix + ".csv"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    data = np.asarray(commands, dtype=float)
    # One comma-separated joint waypoint per line, the scene_viz --path format.
    np.savetxt(path, data, delimiter=",", fmt="%.9f")
    print(f"wrote {path}  {len(data)} rows")
    return path


def launch_scene_viz(reference_csv: str, command_csv: str) -> int:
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
        command_csv,
        "--no-decimate",
        "--safe",
        str(SAFE),
    ]
    if EXCLUDE:
        cmd.extend(["--exclude", ",".join(EXCLUDE)])
    print("opening scene_viz: MIR reference, then SCM command (Up/Down switches)")
    return subprocess.call(cmd)


def plot_trace(
    prefix: str, nominal_error, slack, modes, commands, nominal, replans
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
    fig.suptitle("Track  nominal error / CBF slack / execution state")
    axes[0].plot(t, np.asarray(nominal_error) * 1000.0, lw=1.0, color="#b45309")
    axes[0].axhline(DEVIATION_BUDGET * 1000.0, ls=":", lw=0.8, color="#dc2626")
    axes[0].set_ylabel("|cmd - nominal| [mrad]")
    axes[1].plot(t, np.asarray(slack) * 1000.0, lw=1.0, color="#2563eb")
    axes[1].axhline(
        mim.constants.BARRIER_HOLD_M * 1000.0, ls=":", lw=0.8, color="#dc2626"
    )
    axes[1].set_ylabel("CBF slack [mm]")
    axes[2].plot(t, modes, lw=1.0, drawstyle="steps-post", color="#059669")
    axes[2].set_yticks(
        [0, 1, 2, 3], labels=["Following", "Deviating", "Braking", "Held"]
    )
    axes[2].set_ylabel("execution state")
    axes[2].set_xlabel("playback time [s]")
    for i, replan_pack in enumerate(replans):
        for ax in axes:
            ax.axvline(
                float(replan_pack) * PLAN_DT,
                ls="--",
                lw=0.8,
                color="#6b7280",
                alpha=0.7,
                label="replan" if (i == 0 and ax is axes[0]) else None,
            )
    if replans:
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
    fig.suptitle("Track  MIR reference vs SCM command")
    for joint, ax in enumerate(axes.flat):
        ax.plot(
            nominal_t,
            nominal_q[:, joint],
            ls="--",
            lw=1.2,
            color="#2563eb",
            label="MIR reference" if joint == 0 else None,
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

    start = arr(mim.constants.DEFAULT_C12A_PARK if START is None else START)
    if GOAL is None:
        goal = start.copy()
        goal[0] += mim.deg2rad(DELTA_DEG)
    else:
        goal = arr(GOAL)
    use_cbf = CBF and not args.no_cbf
    if use_cbf and not mim.resolve_scene_dir():
        print("no scene configured; running without CBF", file=sys.stderr)
        use_cbf = False

    stream = make_stream(start, use_cbf)
    source_cfg = mim.MirNominalSourceConfig()
    source_cfg.dt = PLAN_DT
    source_cfg.speed_scale = 1.0
    source_cfg.hold_seconds = HOLD_S
    source = mim.MirNominalSource(stream.joint_limit(), source_cfg)

    # First window: MIR from rest to the goal. The source plans from the
    # command state, exactly like a slow thread would. It plays as precomputed
    # until one of the event triggers below asks for a fresh one.
    sequence = 1
    planned = source.plan_to_goal(start, np.zeros(AXES), np.zeros(AXES), goal, sequence)
    if stream.submit_track_reference(planned) != int(mim.ReferenceRejectReason.NONE):
        print("first window rejected", file=sys.stderr)
        return 1
    sequence += 1
    active_ref = np.asarray([arr(state.position) for state in planned.samples])
    active_ref_epoch = 0  # packet the active reference window starts governing

    times: list[float] = []
    commands: list[np.ndarray] = []
    nominal_series: list[np.ndarray] = []
    nominal_errors: list[float] = []
    slacks: list[float] = []
    modes: list[int] = []
    replans: list[int] = []
    replan_counts = {"fallback": 0, "slack": 0, "deviation": 0}
    mode_names = {
        mim.ExecutionState.FOLLOWING: 0,
        mim.ExecutionState.DEVIATING: 1,
        mim.ExecutionState.FALLBACK_BRAKING: 2,
        mim.ExecutionState.HELD: 3,
    }
    pack = 0
    last_replan_pack = -REPLAN_MIN_GAP
    backup_failures = 0
    first_backup_message = ""

    # A single precomputed window can be longer than MAX_S of playback (SPEED
    # scales the limits): always leave enough steps to walk it out and land.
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
        modes.append(mode_names[result.execution_state])
        if not result.backup_valid:
            backup_failures += 1
            if not first_backup_message:
                first_backup_message = result.backup_message
        pack += 1
        # The nominal actually walked: one MIR sample per committed packet,
        # clamped to the window end (the runtime holds its endpoint after
        # exhaustion). A fresh window replaces it only once it is accepted.
        walk = min(max(pack - active_ref_epoch, 0), len(active_ref) - 1)
        nominal_series.append(active_ref[walk])

        # Event-driven rejoin. Nothing here runs on a clock: a clean track
        # plays the precomputed window out, and a fresh window is planned from
        # the actual command state only when the fast layer reports the
        # nominal is not executable as-is.
        near_goal = (
            float(np.max(np.abs(command_position - goal))) < 0.05
            and float(np.max(np.abs(command_velocity))) < 0.1
        )
        reason = (
            ""
            if near_goal
            else replan_reason(result, use_cbf, DEVIATION_BUDGET, REPLAN_SLACK_M)
        )
        if reason and pack - last_replan_pack >= REPLAN_MIN_GAP:
            fresh = plan_window(source, stream, goal, sequence)
            submitted = stream.submit_track_reference(fresh)
            if submitted == int(mim.ReferenceRejectReason.NONE):
                active_ref = np.asarray(
                    [arr(state.position) for state in fresh.samples]
                )
                active_ref_epoch = pack
                replans.append(pack)
                replan_counts[reason] += 1
                last_replan_pack = pack
                if len(replans) <= 10:
                    print(
                        f"replan {len(replans):2d}  packet {pack:4d}  reason={reason:<9s}  "
                        f"err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                        f"slack={result.max_slack * 1000.0:.3f} mm"
                    )
            else:
                print(
                    f"replan rejected: {mim.ReferenceRejectReason(submitted)}",
                    file=sys.stderr,
                )
            sequence += 1

        if pack % 25 == 0 or result.execution_state in (
            mim.ExecutionState.FALLBACK_BRAKING,
            mim.ExecutionState.HELD,
        ):
            if pack % 25 == 0:
                print(
                    f"packet {pack:4d}  t={times[-1]:6.3f}s  state={result.execution_state.name:<16s} "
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
    print()
    print(
        f"done   packets={pack}  {times[-1]:.3f} s  final error={error_mrad:.1f} mrad  "
        f"final |v|={np.max(np.abs(arr(stream.command_velocity()))):.4f} rad/s"
    )
    print(
        f"state  following={modes.count(0)} deviating={modes.count(1)} "
        f"braking={modes.count(2)} held={modes.count(3)}  "
        f"max nominal error={max(nominal_errors) * 1000.0:.1f} mrad  "
        f"max slack={max(slacks) * 1000.0:.3f} mm"
    )
    print(
        f"ref    submitted={diag.submitted} accepted={diag.accepted} dropped={diag.dropped} "
        f"applied={diag.applied} rejected={diag.rejected()}  "
        f"rejoin_rejected={stream.track_rejoin_rejections()}"
    )
    print(
        f"replan events={len(replans)}  fallback={replan_counts['fallback']} "
        f"slack={replan_counts['slack']} deviation={replan_counts['deviation']}  "
        f"at packets={replans[:12]}{' ...' if len(replans) > 12 else ''}"
    )
    if backup_failures:
        print(
            f"backup rejected {backup_failures} window(s); first: {first_backup_message}",
            file=sys.stderr,
        )

    if VIZ and not args.no_viz:
        commands_arr = np.asarray(commands, dtype=float)
        viz_reference = downsample_for_viz(nominal_series, VIZ_DT, PLAN_DT)[0]
        viz_commands = downsample_for_viz(commands_arr, VIZ_DT, SAMPLE_DT)[0]
        print(
            f"viz   MIR {len(viz_reference)} knots, Track {len(viz_commands)} knots "
            f"at about {VIZ_DT * 1000.0:.0f} ms"
        )
        reference_csv = write_csv(DUMP + "_reference", viz_reference)
        command_csv = write_csv(DUMP + "_command", viz_commands)
        plot_trace(
            DUMP, nominal_errors, slacks, modes, commands_arr, nominal_series, replans
        )
        return launch_scene_viz(reference_csv, command_csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
