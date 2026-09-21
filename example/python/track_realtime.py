#!/usr/bin/env python3
"""Predictive Safety Filter (PSF) tracking with MIR nominal reference.

Unlike regulate_realtime.py, the fast layer is never handed a rest goal. It
runs the Track / PSF path end to end:

1. At every step (16 ms packet), `MirRealtimeSource` plans a fresh nominal
   window (q / v / a / j) from the arm's current command state toward the goal.
2. The reference mode is selectable:
   - `direct`: direct Ruckig behavior (reactiveness = 0.0)
   - `optimize-fast`: fast realtime signal tracking (reactiveness = 1.0, Fast mode)
   - `optimize`: optimized prediction time search (reactiveness = 1.0, Optimized mode)
3. `submit_track_reference()` offers the fresh window to the fast layer.
4. `computeStep()` runs the window MPC-CBF as a Predictive Safety Filter (PSF):
   it follows the nominal when clear and provides bounded orthogonal deviation
   when guarding CBF barrier rows (`active_cbf` reports the active row).
5. The 1 ms cubic fill is generated, recorded, and can be viewed in scene_viz.

    pip install -e .
    python3 example/python/track_realtime.py --mode direct [--no-viz] [--no-cbf]
    python3 example/python/track_realtime.py --mode optimize-fast
    python3 example/python/track_realtime.py --mode optimize

Python only configures and coordinates reference production; the control loop stays in C++.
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
SPEED = 1.0  # scale URDF vel/acc/jerk limits, in (0, 1]
MAX_S = 30.0  # give up after this many seconds of playback
MODE = "direct"  # "direct", "optimize-fast", or "optimize"
WINDOW_FRAMES = 32  # nominal window samples produced per step
LOOK_AHEAD_CYCLES = 1
REACTIVENESS = 1.0  # used for optimize-fast / optimize
STALE_S = 0.0  # 0 = fresh nominal each step; >0 holds position if producer stops
CBF = True  # needs the in-tree scene; run with --no-cbf to skip
SAFE = 0.02  # CBF air gap [m]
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


MODES = ("direct", "optimize-fast", "optimize")


def mode_config(mode: str) -> tuple[float, bool]:
    """Return `(reactiveness, optimized)` for the selected reference mode."""
    if mode == "direct":
        # Direct Ruckig behavior (reactiveness = 0.0)
        return 0.0, False
    if mode in ("optimize-fast", "fast"):
        return REACTIVENESS, False
    if mode == "optimize":
        return REACTIVENESS, True
    raise ValueError(f"unknown mode: {mode}; choose from {MODES}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument(
        "--mode",
        choices=MODES,
        default=MODE,
        help="nominal reference generation mode: direct, optimize-fast, or optimize",
    )
    parser.add_argument("--no-viz", action="store_true", help="skip CSV + scene_viz")
    parser.add_argument(
        "--no-cbf", action="store_true", help="run without the scene / CBF"
    )
    return parser.parse_args()


def make_realtime_source(limit: mim.JointLimit, mode: str) -> mim.MirRealtimeSource:
    reactiveness, optimized = mode_config(mode)
    src_cfg = mim.MirRealtimeSourceConfig()
    src_cfg.dt = PLAN_DT
    src_cfg.speed_scale = 1.0
    src_cfg.max_frames = WINDOW_FRAMES
    src_cfg.look_ahead_cycles = LOOK_AHEAD_CYCLES
    src_cfg.reactiveness = reactiveness
    src_cfg.optimized = optimized
    return mim.MirRealtimeSource(limit, src_cfg)


def make_stream(start, use_cbf: bool) -> mim.MicroiMPC:
    stream = mim.MicroiMPC()
    stream.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.reference_policy = mim.ReferencePolicy.PSF
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = HORIZON
    cfg.mpc.reference_mode = mim.ReferenceMode.PSF
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.mpc.polish = False
    cfg.track.enabled = True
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
    prefix: str, nominal_error, slack, active_cbf, commands, nominal, steps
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
    fig.suptitle("PSF Track  nominal error / CBF slack / active CBF rows")
    axes[0].plot(t, np.asarray(nominal_error) * 1000.0, lw=1.0, color="#b45309")
    axes[0].set_ylabel("|cmd - nominal| [mrad]")
    axes[1].plot(t, np.asarray(slack) * 1000.0, lw=1.0, color="#2563eb")
    axes[1].axhline(
        mim.constants.BARRIER_HOLD_M * 1000.0, ls=":", lw=0.8, color="#dc2626"
    )
    axes[1].set_ylabel("CBF slack [mm]")
    axes[2].plot(t, active_cbf, lw=1.0, drawstyle="steps-post", color="#059669")
    axes[2].set_yticks([0, 1], labels=["clear", "CBF active"])
    axes[2].set_ylabel("active CBF")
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
    nominal_t = (np.arange(len(nominal_q), dtype=float) + 1.0) * PLAN_DT
    fig, axes = plt.subplots(3, 2, figsize=(12.0, 8.0), sharex=True)
    fig.suptitle("PSF Track  MIR reference vs SCM command")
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
    goal = start.copy() if GOAL is None else arr(GOAL)
    use_cbf = CBF and not args.no_cbf
    if use_cbf and not mim.resolve_scene_dir():
        print("no scene configured; running without CBF", file=sys.stderr)
        use_cbf = False

    stream = make_stream(start, use_cbf)
    source = make_realtime_source(stream.joint_limit(), args.mode)

    print(f"PSF Track mode: {args.mode}")

    times: list[float] = []
    commands: list[np.ndarray] = []
    nominal_series: list[np.ndarray] = []
    nominal_errors: list[float] = []
    slacks: list[float] = []
    active_cbf: list[int] = []
    pack = 0
    sequence = 1
    zero_vel = np.zeros(AXES)
    zero_acc = np.zeros(AXES)

    max_steps = int(round(MAX_S / PLAN_DT))
    for plan_step in range(max_steps):
        # 1. Nominal reference generation (PSF): MIR generates fresh nominal window from command state toward goal
        q_cmd = arr(stream.command_position())[:AXES]
        v_cmd = arr(stream.command_velocity())[:AXES]
        a_cmd = arr(stream.command_acceleration())[:AXES]

        win = source.track_to(
            goal,
            zero_vel,
            zero_acc,
            q_cmd,
            v_cmd,
            a_cmd,
            sequence,
        )
        submitted = stream.submit_track_reference(win)
        if submitted != int(mim.ReferenceRejectReason.NONE):
            if pack == 0:
                print(
                    f"first window rejected: {mim.ReferenceRejectReason(submitted)}",
                    file=sys.stderr,
                )
                return 1
            if pack % 25 == 0:
                print(
                    f"packet {pack:4d} nominal rejected: {mim.ReferenceRejectReason(submitted)}",
                    file=sys.stderr,
                )
        sequence += 1

        # Record nominal reference position for this step (first lookahead knot in nominal window)
        if len(win.samples) > 1:
            nominal_series.append(arr(win.samples[1].position)[:AXES])
        elif len(win.samples) > 0:
            nominal_series.append(arr(win.samples[0].position)[:AXES])
        else:
            nominal_series.append(goal.copy())

        before = (
            stream.command_position(),
            stream.command_velocity(),
            stream.command_acceleration(),
        )
        # 2. Predictive Safety Filter (PSF): MPC-CBF filters nominal against constraints & CBF barriers
        result = stream.compute_step()

        fill = fill_window(before, result.jerk, POINTS)
        for i in range(POINTS):
            times.append((plan_step * POINTS + i + 1) * SAMPLE_DT)
            commands.append(fill[i])

        command_position = arr(stream.command_position())[:AXES]
        command_velocity = arr(stream.command_velocity())[:AXES]
        nominal_errors.append(result.nominal_error_rad)
        slacks.append(result.max_slack)
        active_cbf.append(1 if result.active_cbf else 0)
        pack += 1

        if pack % 25 == 0:
            print(
                f"packet {pack:4d}  t={times[-1]:6.3f}s  "
                f"cbf={int(result.active_cbf)}  err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                f"slack={result.max_slack * 1000.0:.3f} mm  "
                f"h={result.min_barrier_h:.4f} m"
            )

        if (
            float(np.max(np.abs(command_position - goal))) < 0.01
            and float(np.max(np.abs(command_velocity))) < 0.02
            and pack > HORIZON
        ):
            break

    diag = stream.track_reference_diagnostics()
    final = arr(stream.command_position())[:AXES]
    error_mrad = float(np.max(np.abs(final - goal))) * 1000.0
    print()
    print(
        f"done   packets={pack}  {times[-1]:.3f} s  final error={error_mrad:.1f} mrad  "
        f"final |v|={np.max(np.abs(arr(stream.command_velocity())[:AXES])):.4f} rad/s"
    )
    print(
        f"state  cbf_active={sum(active_cbf)}/{pack}  "
        f"max nominal error={max(nominal_errors) * 1000.0:.1f} mrad  "
        f"max slack={max(slacks) * 1000.0:.3f} mm"
    )
    print(
        f"ref    submitted={diag.submitted} accepted={diag.accepted} dropped={diag.dropped} "
        f"applied={diag.applied} rejected={diag.rejected()}"
    )

    if VIZ and not args.no_viz:
        commands_arr = np.asarray(commands, dtype=float)
        viz_reference = downsample_for_viz(nominal_series, VIZ_DT, PLAN_DT)[0]
        viz_command = downsample_for_viz(commands_arr, VIZ_DT, SAMPLE_DT)[0]
        ref_csv = write_csv(f"{DUMP}_{args.mode}_ref", viz_reference)
        cmd_csv = write_csv(f"{DUMP}_{args.mode}_cmd", viz_command)
        plot_trace(
            f"{DUMP}_{args.mode}",
            nominal_errors,
            slacks,
            active_cbf,
            commands,
            nominal_series,
            pack,
        )
        launch_scene_viz(ref_csv, cmd_csv)

    return 0


if __name__ == "__main__":
    sys.exit(main())
