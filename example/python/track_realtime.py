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

By default the source plans one window that carries the whole motion plus a
dwell, and the fast layer walks it to the end and converges on the endpoint.
`STALE_S = 0` keeps that precomputed window valid until it is walked out. Set
`REPLAN_EVERY > 0` to refresh the nominal from the command state every N
packets, the way a slow thread would keep a longer task alive; then set
`STALE_S > 0` to stop Track if the producer goes silent. The demo records the
1 ms cubic fill, prints mode / tracking / backup diagnostics, and optionally
opens scene_viz.

    pip install -e .
    python3 example/python/track_realtime.py [--no-viz] [--no-cbf]

Python only configures and reads diagnostics; the loop stays in C++.
"""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

import microi_mpc as mim

# --- edit these ---
START = [2.23518, 1.5961, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [
    1.63518,
    0.9613,
    -1.59365,
    2.84395,
    1.64267,
    -1.56964,
]
DELTA_DEG = 2.0  # j1 offset when GOAL is None
SPEED = 1  # scale URDF vel/acc/jerk limits, in (0, 1]
HOLD_S = 0.0  # MIR dwell at the goal, so the window carries a rest tail
REPLAN_EVERY = 20  # 0 = play the whole window; N = refresh the nominal every N packets
MAX_S = 30.0  # give up after this many seconds of playback
DEVIATION_BUDGET = 0.1  # Track nominal-vs-command budget [rad]
STALE_S = (
    0.0  # 0 = a precomputed window is valid until walked out; >0 stops Track on silence
)
VERIFY_BACKUP = True  # reject a Track window with no verified brake
CBF = True  # needs the in-tree scene; run with --no-cbf to skip
SAFE = 0.02  # CBF air gap [m]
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


def _arr(xs) -> np.ndarray:
    return np.asarray(xs, dtype=float)[:AXES]


def scale_limits(limit, speed: float):
    limit.velocity_max = _arr(limit.velocity_max) * speed
    limit.acceleration_max = _arr(limit.acceleration_max) * speed
    limit.jerk_max = _arr(limit.jerk_max) * speed
    return limit


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--no-viz", action="store_true", help="skip CSV + scene_viz")
    parser.add_argument(
        "--no-cbf", action="store_true", help="run without the scene / CBF"
    )
    return parser.parse_args()


def resolve_scene() -> str:
    scene = mim.resolve_scene_dir()
    if not scene:
        raise SystemExit("edit config/scene.local.json")
    return scene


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
    cfg.mpc.weight_track_jerk = 2.0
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
            f"devices  tools={len(info.flange_tool_ids)}  gap={SAFE * 1000:.0f} mm"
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


def fill_window(before, jerk, points: int) -> np.ndarray:
    """1 ms cubic fill of the window, the way the C++ sender plays it."""
    q0 = _arr(before[0])
    v0 = _arr(before[1])
    a0 = _arr(before[2])
    w = _arr(jerk)
    out = np.zeros((points, AXES), dtype=float)
    for i in range(points):
        t = float(i + 1) * SAMPLE_DT
        out[i] = q0 + v0 * t + 0.5 * a0 * t * t + (w / 6.0) * t * t * t
    return out


def find_scene_viz() -> Path | None:
    here = Path(__file__).resolve()
    for path in (
        here.parents[2] / "build" / "example" / "microi_mpc_scene_viz",
        Path.cwd() / "build" / "example" / "microi_mpc_scene_viz",
    ):
        if path.is_file():
            return path
    return None


def downsample_for_viz(commands, period_s: float, sample_dt: float) -> np.ndarray:
    q = np.asarray(commands, dtype=float)
    if q.ndim != 2 or len(q) == 0 or len(q) == 1 or period_s <= 0.0:
        return q
    stride = max(1, int(round(period_s / sample_dt)))
    idx = list(range(0, len(q), stride))
    if idx[-1] != len(q) - 1:
        idx.append(len(q) - 1)
    return q[idx]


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


def plot_trace(prefix: str, nominal_error, slack, modes, commands, nominal) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skip plot", file=sys.stderr)
        return
    t = np.arange(len(nominal_error), dtype=float) * PLAN_DT
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.0), sharex=True)
    fig.suptitle("Track  nominal error / CBF slack / guide mode")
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
    nominal_t = np.arange(len(nominal_q), dtype=float) * PLAN_DT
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

    start = _arr(mim.constants.DEFAULT_C12A_PARK if START is None else START)
    if GOAL is None:
        goal = start.copy()
        goal[0] += mim.deg2rad(DELTA_DEG)
    else:
        goal = _arr(GOAL)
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
    # command state, exactly like a slow thread would.
    sequence = 1
    planned = source.plan_to_goal(start, np.zeros(AXES), np.zeros(AXES), goal, sequence)
    nominal_commands = np.asarray([_arr(state.position) for state in planned.samples])
    if stream.submit_track_reference(planned) != int(mim.ReferenceRejectReason.NONE):
        print("first window rejected", file=sys.stderr)
        return 1
    sequence += 1

    times: list[float] = []
    commands: list[np.ndarray] = []
    nominal_errors: list[float] = []
    slacks: list[float] = []
    modes: list[int] = []
    mode_names = {
        mim.ControlMode.REGULATE: 0,
        mim.ControlMode.TRACK: 1,
        mim.ControlMode.FALLBACK: 2,
    }
    pack = 0
    backup_failures = 0
    first_backup_message = ""

    max_steps = int(round(MAX_S / PLAN_DT))
    if REPLAN_EVERY <= 0:
        # A single precomputed window can be longer than MAX_S of playback
        # (SPEED scales the limits): give it enough steps to be walked out and
        # land on its endpoint.
        max_steps = max(max_steps, len(planned) + 2 * HORIZON)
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

        nominal_errors.append(result.nominal_error_rad)
        slacks.append(result.max_slack)
        modes.append(mode_names[result.mode])
        if not result.backup_valid:
            backup_failures += 1
            if not first_backup_message:
                first_backup_message = result.backup_message
        pack += 1

        if (
            REPLAN_EVERY > 0
            and pack % REPLAN_EVERY == 0
            and not (
                np.max(np.abs(_arr(stream.command_position()) - goal)) < 0.03
                and np.max(np.abs(_arr(stream.command_velocity()))) < 0.05
            )
        ):
            fresh = plan_window(source, stream, goal, sequence)
            reason = stream.submit_track_reference(fresh)
            if reason != int(mim.ReferenceRejectReason.NONE):
                print(
                    f"replan rejected: {mim.ReferenceRejectReason(reason)}",
                    file=sys.stderr,
                )
            sequence += 1

        if pack % 25 == 0 or result.mode != mim.ControlMode.TRACK:
            if pack % 25 == 0:
                print(
                    f"packet {pack:4d}  t={times[-1]:6.3f}s  mode={result.mode.name:<8s} "
                    f"err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                    f"backup={int(result.backup_valid)}  slack={result.max_slack * 1000.0:.3f} mm  "
                    f"h={result.min_barrier_h:.4f} m"
                )

        if (
            np.max(np.abs(_arr(stream.command_position()) - goal)) < 0.01
            and np.max(np.abs(_arr(stream.command_velocity()))) < 0.02
            and pack > REPLAN_EVERY
        ):
            break

    diag = stream.track_reference_diagnostics()
    final = _arr(stream.command_position())
    error_mrad = float(np.max(np.abs(final - goal))) * 1000.0
    print()
    print(
        f"done   packets={pack}  {times[-1]:.3f} s  final error={error_mrad:.1f} mrad  "
        f"final |v|={np.max(np.abs(_arr(stream.command_velocity()))):.4f} rad/s"
    )
    print(
        f"mode   regulate={modes.count(0)} track={modes.count(1)} fallback={modes.count(2)}  "
        f"max nominal error={max(nominal_errors) * 1000.0:.1f} mrad  "
        f"max slack={max(slacks) * 1000.0:.3f} mm"
    )
    print(
        f"ref    submitted={diag.submitted} accepted={diag.accepted} dropped={diag.dropped} "
        f"applied={diag.applied} rejected={diag.rejected()}  "
        f"rejoin_rejected={stream.track_rejoin_rejections()}"
    )
    if backup_failures:
        print(
            f"backup rejected {backup_failures} window(s); first: {first_backup_message}",
            file=sys.stderr,
        )

    if VIZ and not args.no_viz:
        commands_arr = np.asarray(commands, dtype=float)
        viz_reference = downsample_for_viz(nominal_commands, VIZ_DT, PLAN_DT)
        viz_commands = downsample_for_viz(commands_arr, VIZ_DT, SAMPLE_DT)
        print(
            f"viz   MIR {len(viz_reference)} knots, Track {len(viz_commands)} knots "
            f"at about {VIZ_DT * 1000.0:.0f} ms"
        )
        reference_csv = write_csv(DUMP + "_reference", viz_reference)
        command_csv = write_csv(DUMP + "_command", viz_commands)
        plot_trace(DUMP, nominal_errors, slacks, modes, commands_arr, nominal_commands)
        return launch_scene_viz(reference_csv, command_csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
