#!/usr/bin/env python3
"""PSF or Regulate entry point for offline playback or cabinet control.

Select the configuration with STRATEGY or ``--strategy``. The cabinet, the motion,
the limits, the scene and the viewer are one setup. `USE_RRT` is shared:
both strategies walk one chain. A strategy only keeps the switch that
defines it: PSF mode, or Regulate's SGR / hold.

    python3 example/python/realtime.py --strategy psf --mode direct --plot
    python3 example/python/realtime.py --strategy psf --no-viz --no-cbf
    python3 example/python/realtime.py --strategy regulate
    python3 example/python/realtime.py --strategy regulate --no-viz --plot

``--plot`` writes the closest-pair distance at each committed command, and,
for every joint, the executed command position, velocity, acceleration and
jerk. PSF samples those states
from the same constant-jerk cubic the 1 ms fill uses. Regulate reads the 1 ms
wire state; jerk on that path is the interval difference of the recorded
acceleration, with the last sample holding the previous interval.

Python only configures. Encode, sockets, ACK and the send loop stay in C++.
"""

from __future__ import annotations

import argparse
import fcntl
import subprocess
import sys
import time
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

# --- default strategy for a run without a command-line override ---
STRATEGY = "psf"  # "psf" or "regulate"

SAMPLE_DT = mim.constants.AGILEBOT_SAMPLE_PERIOD_SECONDS  # 1 ms wire sample
# 32 points per packet produced more than 1 mm of CBF relaxation in the
# regulate deep-penetration benchmark.
POINTS = 16
PLAN_DT = SAMPLE_DT * POINTS  # 16 ms QP window
DT = SAMPLE_DT
AXES = len(mim.constants.DEFAULT_C12A_PARK)
HORIZON = 16

# --- one setup for both strategies ---
CONTROLLER_IP = ""  # e.g. "10.27.1.254"; empty => preview + viz only
USE_RPC = True  # compat only; the cabinet path is TCP-only
SPEED = 1.0  # scale URDF vel/acc/jerk limits, in (0, 1]
MAX_S = 20.0  # give up after this many seconds of playback
BACKEND = "hpipm"  # hard geometric prediction; "piqp", "clarabel", "osqp" retain legacy rows
START = [2.23518, 1.361, -0.94365, 0.693947, -1.15733, -0.56964]
GOAL = [1.61787, 0.588721, -1.46917, 2.68441, 1.54869, -1.59173]


# Known failing pair (benchmark pair 13,
# tools/benchmark_track_p2p.py --pairs 50 --seed 7, docs/experiments.md §8.20):
# both endpoints are barrier-clear, but PSF direct never reaches (the benchmark
# gives up at 1250 windows / 20 s; a 30 s run still ends ~1.87 rad away) and
# the executed cubic penetrates ~9-10 mm between link3 and the mounted flange
# tool while the QP relaxes the soft CBF constraint (133 mm peak). Uncomment
# to reproduce the failure; this target does not complete the demo.
# START = [5.26470, 0.20791, 0.39737, 1.61035, -5.29415, -4.67407]
# GOAL = [-0.32207, 3.39766, -2.38381, 2.13888, 4.55179, 4.57364]
# START = [5.26470, 0.20791, 0.39737, 1.61035, -5.29415, -4.67407]
# GOAL = [-0.32207, 3.39766, -2.38381, 2.13888, 4.55179, 4.57364]
SAFE = 0.030  # CBF air gap, RRT margin, and scene_viz threshold [m]
EXCLUDE = mim.default_excluded_devices()
CBF = True  # needs the in-tree scene; --no-cbf skips it on either strategy
# Legacy backend configuration. HPIPM uses hard geometry at every knot and
# first-segment sample, without these Safety/Decay/slack policies.
SAFETY_KNOTS = mim.KnotSelection.ALL
SAFETY_HARD_KNOTS = mim.KnotSelection.FIRST
STOPPABLE_KNOTS = mim.KnotSelection.FIRST
DECAY_KNOTS = mim.KnotSelection.FIRST
DECAY_HARD_KNOTS = mim.KnotSelection.NONE
SAFETY_BRAKE_MARGIN_KNOTS = mim.KnotSelection.NONE
DECAY_BRAKE_MARGIN_KNOTS = mim.KnotSelection.NONE

# SAFETY_KNOTS = mim.KnotSelection.ALL
# SAFETY_HARD_KNOTS = mim.KnotSelection.NONE
# STOPPABLE_KNOTS = mim.KnotSelection.NONE
# DECAY_KNOTS = mim.KnotSelection.FIRST
# DECAY_HARD_KNOTS = mim.KnotSelection.NONE
# SAFETY_BRAKE_MARGIN_KNOTS = mim.KnotSelection.ALL
# DECAY_BRAKE_MARGIN_KNOTS = mim.KnotSelection.FIRST
# Build a CBF row when a pair is closer than this. Must cover d_safe plus the
# brake-aware stopping distance, or the first live window is already violated
# and the QP can only relax the soft CBF constraint. Smaller values create rows
# later; larger values include more contact pairs.
ACTIVATION = 0.5
# Top-K contacts kept per moving body (link / tool). K=1 has pierced; 2 is
# the library default. Raise if one link sees two faces of the same obstacle.
MAX_ROWS_PER_GROUP = 20
# Reserved QP rows. Native HPIPM rejects excess nonredundant rows; legacy
# backends keep the closest rows according to their configured group quotas.
CBF_MAX_ROWS = 200
GEOMETRY_QUERY_ROWS = 4096  # complete near-contact queries; QP removes redundant affine rows
GEOMETRY_ACTIVATION = 0.060  # query at each future pose; always >= SAFE
GEOMETRY_SELF_ACTIVATION = 0.020
DECAY_GAMMA = 0.2
SCP_ITERATIONS = 1
GEOMETRY_ITERATIONS = 3
GEOMETRY_TRUST_RAD = 0.1
GEOMETRY_SEGMENT_SAMPLES = 4
CONSTRAINED_STEP_STRIDE = 8
SLACK_WEIGHT_QUADRATIC = 1e6
SLACK_WEIGHT_LINEAR = 1e3
VIZ = True  # dump traces and open scene_viz
VIZ_DT = 0.1  # scene_viz samples the finished 1 ms command at this period [s]
VIZ_BIN = ""  # empty => look next to the build tree
OUTPUT_DIR = Path(__file__).resolve().parent / "output"
DUMP_CSV = True
USE_RRT = False  # False: start→goal. True: one RRT chain, then either strategy walks it
TRACE = True  # one line per TrajectorySegment while sending
STARTUP_HOLD_PACKETS = 1  # 1 × 16 ms = 16 ms queued before the first live QP

# --- PSF. Unused when --strategy regulate. ---
PSF_MODE = "optimize"  # "direct", "optimize-fast", "optimize", or "predictive"
PSF_MODES = ("direct", "optimize-fast", "optimize", "predictive")

# --- Regulate. Unused when --strategy psf. ---
SGR = True  # False tracks the raw setGoal() (short-horizon overshoot form)
HOLD_S = 0.0  # >0 streams the start pose that many seconds


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--backend", choices=("hpipm", "piqp", "clarabel", "osqp"), default=BACKEND)
    parser.add_argument(
        "--strategy",
        choices=("psf", "regulate"),
        default=STRATEGY,
        help="psf = MIR nominal; regulate = SGR, optional cabinet send",
    )
    parser.add_argument(
        "--mode",
        choices=PSF_MODES,
        default=PSF_MODE,
        help="psf only: direct, optimize-fast, optimize, or predictive",
    )
    parser.add_argument("--no-viz", action="store_true", help="skip CSV + scene_viz")
    parser.add_argument(
        "--plot",
        action="store_true",
        help="save per-step min distance and per-joint command q/v/a/jerk",
    )
    parser.add_argument(
        "--no-cbf",
        action="store_true",
        help="run without the scene / CBF",
    )
    parser.add_argument(
        "--stoppable-rows",
        action="store_true",
        help="enable multi-step state-dependent stoppable rows instead of static brake margin",
    )
    parser.add_argument(
        "--stoppable-knots",
        choices=("none", "first", "after-first", "all"),
        help="override Safety stoppable knot selection",
    )
    parser.add_argument(
        "--decay-knots",
        choices=("none", "first", "after-first", "all"),
        help="override Decay active knot selection",
    )
    return parser.parse_args()


def _qp_backend(name: str):
    if name == "hpipm":
        return mim.QpBackend.HPIPM
    if name == "clarabel":
        return mim.QpBackend.CLARABEL
    if name == "piqp":
        return mim.QpBackend.PIQP
    return mim.QpBackend.OSQP


def output_prefix(strategy: str, mode: str = "") -> str:
    name = f"microi_mpc_psf_{mode}" if strategy == "psf" else "microi_mpc_regulate"
    return str(OUTPUT_DIR / name)


def apply_shared_cfg(cfg, use_cbf: bool, backend: str | None = None) -> None:
    """Cabinet-independent setup both strategies configure the same way."""
    backend = BACKEND if backend is None else backend
    cfg.control_period = PLAN_DT
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = HORIZON
    cfg.mpc.qp_backend = _qp_backend(backend)
    cfg.mpc.polish = False
    cfg.cbf.enabled = use_cbf
    cfg.cbf.prediction.enabled = use_cbf and backend == "hpipm"
    cfg.cbf.prediction.max_iterations = GEOMETRY_ITERATIONS
    cfg.cbf.prediction.trust_region_rad = GEOMETRY_TRUST_RAD
    cfg.cbf.prediction.segment_samples = GEOMETRY_SEGMENT_SAMPLES
    cfg.cbf.decay.gamma = DECAY_GAMMA
    cfg.cbf.scp_iterations = SCP_ITERATIONS
    cfg.cbf.max_rows = CBF_MAX_ROWS
    cfg.cbf.constrained_step_stride = CONSTRAINED_STEP_STRIDE
    cfg.cbf.safety.knots = SAFETY_KNOTS
    cfg.cbf.safety.hard_knots = SAFETY_HARD_KNOTS
    cfg.cbf.safety.stoppable_knots = STOPPABLE_KNOTS
    cfg.cbf.safety.margin.brake_margin_knots = SAFETY_BRAKE_MARGIN_KNOTS
    cfg.cbf.decay.knots = DECAY_KNOTS
    cfg.cbf.decay.hard_knots = DECAY_HARD_KNOTS
    cfg.cbf.decay.margin.brake_margin_knots = DECAY_BRAKE_MARGIN_KNOTS
    cfg.cbf.slack.weight_quadratic = SLACK_WEIGHT_QUADRATIC
    cfg.cbf.slack.weight_linear = SLACK_WEIGHT_LINEAR
    cfg.collision.safe_distance_m = SAFE
    cfg.collision.activation_distance_m = GEOMETRY_ACTIVATION if backend == "hpipm" else ACTIVATION
    cfg.collision.self_activation_distance_m = GEOMETRY_SELF_ACTIVATION if backend == "hpipm" else 0.2
    cfg.collision.max_rows = GEOMETRY_QUERY_ROWS if backend == "hpipm" else CBF_MAX_ROWS
    cfg.collision.max_rows_per_group = GEOMETRY_QUERY_ROWS if backend == "hpipm" else MAX_ROWS_PER_GROUP


def make_psf_stream(
    start,
    use_cbf: bool,
    mode: str,
    *,
    backend: str | None = None,
    eps_abs: float | None = None,
    eps_rel: float | None = None,
    stoppable_rows: bool = False,
) -> mim.MicroiMPC:
    backend = BACKEND if backend is None else backend
    stream = mim.MicroiMPC()
    stream.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))
    cfg = mim.MicroiMPCConfig()
    apply_shared_cfg(cfg, use_cbf, backend)
    if stoppable_rows:
        cfg.cbf.safety.stoppable_knots = mim.KnotSelection.ALL
        cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE
    cfg.reference_strategy = mim.ReferenceStrategy.MIR
    cfg.mir.mode = {
        "direct": mim.MirTrackingMode.DIRECT,
        "optimize-fast": mim.MirTrackingMode.PREDICTIVE_FAST,
        "optimize": mim.MirTrackingMode.PREDICTIVE_OPTIMIZED,
        "predictive": mim.MirTrackingMode.PREDICTIVE,
    }[mode]
    cfg.mpc.weight_tracking = 20.0
    cfg.mpc.weight_track_velocity = 2.0
    cfg.mpc.weight_track_acceleration = 0.5
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = 1e-6
    cfg.mpc.solver_eps_rel = 1e-6
    cfg.mpc.max_solver_iterations = 30
    cfg.cbf.soft_min_temperature_m = 0.00
    # cfg.cbf.decay.knots = mim.KnotSelection.ALL
    # cfg.cbf.decay.knots = mim.KnotSelection.NONE
    if eps_abs is not None:
        cfg.mpc.solver_eps_abs = eps_abs
    if eps_rel is not None:
        cfg.mpc.solver_eps_rel = eps_rel
    stream.configure(cfg)
    if use_cbf:
        info = stream.load_scene(resolve_scene(), exclude=EXCLUDE)
        print(
            f"scene  cell={info.cell_id}  static={len(info.static_device_ids)} "
            f"devices  tools={len(info.flange_tool_ids)}  "
            f"gap={SAFE * 1000:.0f} mm  act={cfg.collision.activation_distance_m * 1000:.0f} mm  "
            f"K={cfg.collision.max_rows_per_group}  rows={CBF_MAX_ROWS}"
        )
    stream.reset(start)
    return stream


def fill_window(before, jerk, points: int):
    """1 ms analytic cubic, the way the C++ sender plays a constant jerk."""
    q0 = arr(before[0])
    v0 = arr(before[1])
    a0 = arr(before[2])
    w = arr(jerk)
    q = np.zeros((points, AXES), dtype=float)
    v = np.zeros((points, AXES), dtype=float)
    a = np.zeros((points, AXES), dtype=float)
    j = np.repeat(w.reshape(1, AXES), points, axis=0)
    for i in range(points):
        t = float(i + 1) * SAMPLE_DT
        q[i] = q0 + v0 * t + 0.5 * a0 * t * t + (w / 6.0) * t * t * t
        v[i] = v0 + a0 * t + 0.5 * w * t * t
        a[i] = a0 + w * t
    return q, v, a, j


def write_path_csv(prefix: str, commands) -> str:
    path = prefix + ".csv"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    data = np.asarray(commands, dtype=float)
    np.savetxt(path, data, delimiter=",", fmt="%.9f")
    print(f"wrote {path}  {len(data)} rows")
    return path


def launch_psf_viz(reference_csv: str, command_csv: str) -> int:
    binary = find_scene_viz(VIZ_BIN)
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


def _matplotlib():
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skip plot", file=sys.stderr)
        return None
    return plt


def _distance_mm(distance) -> np.ndarray:
    out = np.asarray(distance, dtype=float) * 1000.0
    out[~np.isfinite(out)] = np.nan
    return out


def _min_distance_mm(distance) -> float:
    finite = _distance_mm(distance)
    finite = finite[np.isfinite(finite)]
    if finite.size == 0:
        return float("nan")
    return float(finite.min())


def plot_clearance_and_state(
    prefix: str,
    clearance_t,
    clearance,
    state_t,
    position,
    velocity,
    acceleration,
    jerk,
) -> None:
    """Closest-pair distance at each committed command, plus q / v / a / jerk."""
    plt = _matplotlib()
    if plt is None:
        return
    clearance_t = np.asarray(clearance_t, dtype=float)
    clearance_mm = _distance_mm(clearance)
    if clearance_t.size and np.any(np.isfinite(clearance_mm)):
        fig, ax = plt.subplots(figsize=(10.5, 3.2))
        ax.plot(clearance_t, clearance_mm, lw=1.0, color="#2563eb")
        ax.axhline(SAFE * 1000.0, color="#b91c1c", lw=0.8, ls="--", label="safe gap")
        ax.set_ylabel("min distance [mm]")
        ax.set_xlabel("time [s]")
        ax.set_title("closest-pair distance at the committed command")
        ax.legend(frameon=False)
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        out = Path(prefix + "_clearance.png")
        fig.savefig(str(out), dpi=120)
        plt.close(fig)
        print(f"wrote {out}")

    position = np.asarray(position, dtype=float)
    if position.ndim != 2 or len(position) == 0:
        return
    state_t = np.asarray(state_t, dtype=float)
    series = (
        ("q [rad]", position),
        ("v [rad/s]", np.asarray(velocity, dtype=float)),
        ("a [rad/s²]", np.asarray(acceleration, dtype=float)),
        ("j [rad/s³]", np.asarray(jerk, dtype=float)),
    )
    fig, axes = plt.subplots(AXES, 4, figsize=(12.5, 9.5), sharex=True)
    for joint in range(AXES):
        for col, (name, data) in enumerate(series):
            ax = axes[joint, col]
            ax.plot(state_t, data[:, joint], lw=0.9, color="#b45309")
            if joint == 0:
                ax.set_title(name)
            if col == 0:
                ax.set_ylabel(f"j{joint + 1}")
            ax.grid(True, alpha=0.3)
    for ax in axes[-1]:
        ax.set_xlabel("time [s]")
    fig.suptitle("command position / velocity / acceleration / jerk")
    fig.tight_layout()
    out = Path(prefix + "_state.png")
    fig.savefig(str(out), dpi=120)
    plt.close(fig)
    print(f"wrote {out}")


def run_psf(args) -> int:
    start = arr(mim.constants.DEFAULT_C12A_PARK if START is None else START)
    goal = start.copy() if GOAL is None else arr(GOAL)
    use_cbf = CBF and not args.no_cbf
    if use_cbf and not mim.resolve_scene_dir():
        print("no scene configured; running without CBF", file=sys.stderr)
        use_cbf = False

    stream = make_psf_stream(
        start, use_cbf, args.mode, stoppable_rows=args.stoppable_rows
    )
    vias = motion_vias(start, goal)
    via_i = 1
    stream.update_target(vias[via_i])
    print(f"PSF mode: {args.mode}  vias={len(vias)}")

    times: list[float] = []
    positions: list[np.ndarray] = []
    velocities: list[np.ndarray] = []
    accelerations: list[np.ndarray] = []
    jerks: list[np.ndarray] = []
    nominal_series: list[np.ndarray] = []
    nominal_errors: list[float] = []
    slacks: list[float] = []
    clearances: list[float] = []
    active_cbf: list[int] = []
    pack = 0
    result = None

    max_steps = int(round(MAX_S / PLAN_DT))
    for plan_step in range(max_steps):
        before = (
            stream.command_position(),
            stream.command_velocity(),
            stream.command_acceleration(),
        )
        result = stream.compute_step()
        nominal_series.append(arr(result.nominal_position)[:AXES])
        q_w, v_w, a_w, j_w = fill_window(before, result.jerk, POINTS)
        for i in range(POINTS):
            times.append((plan_step * POINTS + i + 1) * SAMPLE_DT)
            positions.append(q_w[i])
            velocities.append(v_w[i])
            accelerations.append(a_w[i])
            jerks.append(j_w[i])

        command_position = arr(stream.command_position())[:AXES]
        command_velocity = arr(stream.command_velocity())[:AXES]
        nominal_errors.append(result.nominal_error_rad)
        slacks.append(result.max_slack)
        if use_cbf:
            clearances.append(float(stream.clearance_at(command_position.tolist())))
        else:
            clearances.append(float("nan"))
        active_cbf.append(1 if result.active_cbf else 0)
        pack += 1

        if pack % 25 == 0:
            print(
                f"packet {pack:4d}  t={times[-1]:6.3f}s  via={via_i}/{len(vias) - 1}  "
                f"cbf={int(result.active_cbf)}  err={result.nominal_error_rad * 1000.0:7.3f} mrad  "
                f"slack={result.max_slack * 1000.0:.3f} mm  "
                f"h={result.min_barrier_h:.4f} m"
            )

        at_via = (
            float(np.max(np.abs(command_position - vias[via_i]))) < 0.01
            and float(np.max(np.abs(command_velocity))) < 0.02
            and pack > HORIZON
        )
        if at_via and via_i + 1 < len(vias):
            via_i += 1
            stream.update_target(vias[via_i])
            print(f"via {via_i - 1} -> {via_i}  t={times[-1]:.3f}s", flush=True)
        elif at_via:
            break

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
        f"max slack={max(slacks) * 1000.0:.3f} mm  "
        f"min distance={_min_distance_mm(clearances):.1f} mm"
    )
    if result is not None:
        print(
            f"target sequence={result.target_sequence} seed command={result.seed_command_sequence}"
        )

    prefix = output_prefix("psf", args.mode)
    if args.plot and pack:
        plot_clearance_and_state(
            prefix,
            (np.arange(pack, dtype=float) + 1.0) * PLAN_DT,
            clearances,
            times,
            positions,
            velocities,
            accelerations,
            jerks,
        )
    if VIZ and not args.no_viz and pack:
        commands = np.asarray(positions, dtype=float)
        viz_reference = downsample_for_viz(nominal_series, VIZ_DT, PLAN_DT)[0]
        viz_command = downsample_for_viz(commands, VIZ_DT, SAMPLE_DT)[0]
        ref_csv = write_path_csv(f"{prefix}_ref", viz_reference)
        cmd_csv = write_path_csv(f"{prefix}_cmd", viz_command)
        return launch_psf_viz(ref_csv, cmd_csv)
    return 0


def _print_joints(label: str, q) -> None:
    q = arr(q)
    deg = [mim.rad2deg(v) for v in q]
    print(
        f"{label} rad {np.array2string(q, precision=5)}  deg {np.array2string(np.asarray(deg), precision=3)}"
    )


def plan_rrt(start, goal) -> np.ndarray:
    cfg = mim.RrtPlannerConfig()
    cfg.safe_distance_m = SAFE
    cfg.simplify_level = mim.RrtSimplifyLevel.Strong
    cfg.number_of_multithreading = 0
    cfg.max_time_s = 2
    cfg.seed_mode = mim.RrtSeedMode.Fixed
    cfg.random_seed = 202

    planner = mim.RrtPlanner()
    planner.configure(cfg)
    planner.load_scene(resolve_scene(), exclude=EXCLUDE)
    planner.set_goal(goal)
    plan = planner.plan(start)
    vias = np.asarray(plan.waypoints_rad, dtype=float)
    print(
        f"rrt   {len(vias)} vias  path {plan.path_length_rad:.3f} rad  "
        f"solve {plan.solve_time_ms:.1f} ms  "
        f"min_d {plan.min_clearance_m * 1000.0:.2f} mm  "
        f"direct {int(plan.direct_connect)}"
    )
    return vias


def motion_vias(start, goal) -> np.ndarray:
    if USE_RRT and not np.allclose(start, goal):
        vias = plan_rrt(start, goal)
        if len(vias) >= 2:
            return vias
    return np.asarray([start, goal], dtype=float)


def make_regulate_stream(start, goal, use_cbf: bool | None = None) -> mim.MicroiMPC:
    enabled = CBF if use_cbf is None else use_cbf
    stream = mim.MicroiMPC()
    stream.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))
    cfg = mim.MicroiMPCConfig()
    apply_shared_cfg(cfg, enabled)
    cfg.collision.witness_hysteresis_m = 0.000
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_acceleration = 0.0
    cfg.mpc.weight_velocity = 0.0
    cfg.mpc.weight_jerk = 0.5
    cfg.mpc.solver_eps_abs = 1e-4
    cfg.mpc.solver_eps_rel = 1e-4
    cfg.mpc.max_solver_iterations = 200
    cfg.cbf.soft_min_temperature_m = 0.005
    cfg.sgr.enabled = SGR
    preferred = (
        1.53518,
        2.22961,
        -2.29365,
        0.693947,
        -0.107332,
        -1.56964,
    )
    # Cost: leave the SGR setpoint alone; add a bounded tangent PSD term.
    # gain is beta vs weight_tracking; tangent_step_rad caps ||d_perp||.
    cfg.nullspace_cost.enabled = False
    cfg.nullspace_cost.gain = 50.0
    cfg.nullspace_cost.tangent_step_rad = 1e-2
    cfg.nullspace_cost.yield_band_rad = 0.1
    cfg.nullspace_cost.preferred_position_rad = preferred
    stream.configure(cfg)
    if enabled:
        scene = resolve_scene()
        info = stream.load_scene(scene, exclude=EXCLUDE)
        print(
            f"scene  dir={info.scene_dir}\n"
            f"       cell={info.cell_id}  arm={info.arm_device_id}\n"
            f"       static={info.static_device_ids}  tools={info.flange_tool_ids}\n"
            f"       excluded {len(info.excluded_pieces)} pieces"
        )
    stream.reset(start)
    stream.set_goal(goal)
    return stream


def make_stepper(stream, vias):
    current = [1]
    errors = []

    def on_segment(diag):
        i = current[0]
        if i >= len(vias) or i <= 0:
            return
        last = arr(diag.last_rad)
        first = arr(diag.first_rad)
        if np.max(np.abs(last - vias[i])) > 0.05:
            return
        if np.max(np.abs(last - first)) > 0.03:
            return
        if i + 1 >= len(vias):
            current[0] = len(vias)
            return
        try:
            stream.set_goal(vias[i + 1])
        except Exception as exc:  # noqa: BLE001
            errors.append(exc)
            return
        if TRACE:
            print(
                f"via {i:2d} settled at t={diag.last_time_s:7.3f}s  -> via {i + 1:2d}",
                flush=True,
            )
        current[0] = i + 1

    return on_segment, current, errors


def trace_segment(d, current, n_vias) -> None:
    print(
        f"seq={d.seq:<4d} n={d.points:2d} last={int(d.last_fragment)} "
        f"t=[{d.first_time_s:.3f}, {d.last_time_s:.3f}]s  "
        f"solve={d.solve_ms:.2f} plan={d.plan_ms:.2f} gate={d.gate_ms:.2f} "
        f"ack={d.ack_ms:.2f} work={d.work_ms:.2f} ms  "
        f"via={current[0]:2d}/{n_vias - 1:<2d}  "
        f"limit={d.max_limit_ratio:.3f} h={d.min_barrier_h:.4f} "
        f"slack={d.max_slack * 1000.0:.3f} mm  "
        f"j1 {d.first_rad[0]:.5f} -> {d.last_rad[0]:.5f}",
        flush=True,
    )


def loop_cfg(
    max_s: float,
    check_settle: bool,
    *,
    sleep: bool,
    on_segment,
):
    loop = mim.RealtimeLoopConfig()
    loop.sleep = sleep
    # Library default is on. This script never closes the loop on servo state.
    loop.use_feedback = False
    loop.check_settle = check_settle
    loop.max_duration_s = max_s
    loop.points_per_segment = POINTS
    loop.sample_period_s = SAMPLE_DT
    loop.period_s = PLAN_DT
    loop.startup_hold_segments = STARTUP_HOLD_PACKETS
    loop.verify_micro_trajectory = True
    # Collision is the QP CBF at the knots. Probing every 1 ms fill sample
    # is diagnostic only and blew the cabinet play window (gate 14–35 ms).
    loop.cbf_check_stride = 0
    loop.segment_wall_budget_s = 0.0  # One 16 ms playback window.

    loop.on_segment = on_segment
    return loop


def recorded_states(bus) -> dict:
    """Wire samples as a mir_plan_states() dict for write_trajectory_csv()."""
    position = np.asarray(bus.sent_positions(), dtype=float)
    velocity = np.asarray(bus.sent_velocities(), dtype=float)
    acceleration = np.asarray(bus.sent_accelerations(), dtype=float)
    times = np.asarray(bus.sent_times(), dtype=float)
    if position.ndim != 2 or len(position) == 0:
        empty = np.zeros((0, AXES), dtype=float)
        return {
            "time_s": np.asarray([], dtype=float),
            "position": empty,
            "velocity": empty,
            "acceleration": empty,
            "jerk": empty,
        }
    if times.size != len(position):
        times = np.arange(len(position), dtype=float) * SAMPLE_DT
    jerk = np.zeros_like(acceleration)
    if len(acceleration) > 1:
        dt = np.diff(times)
        dt[dt <= 0.0] = SAMPLE_DT
        jerk[:-1] = np.diff(acceleration, axis=0) / dt[:, None]
    return {
        "time_s": times,
        "position": position,
        "velocity": velocity,
        "acceleration": acceleration,
        "jerk": jerk,
    }


def write_dump_csv(prefix: str, states) -> str:
    path = prefix + ".csv"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    mim.write_trajectory_csv(path, states)
    n = len(np.asarray(states["time_s"]))
    last_t = float(states["time_s"][-1]) if n else 0.0
    print(f"wrote {path}  {n} rows  {last_t:.3f} s", flush=True)
    return path


def dump_sent(source, *, note: str = "") -> int:
    """Write the regulate trajectory csv when DUMP_CSV is set."""
    if not DUMP_CSV:
        return 0
    states = recorded_states(source)
    n = len(np.asarray(states["time_s"]))
    if n == 0:
        print("dump  0 samples (nothing accepted by sendSegment yet)", flush=True)
        return 0
    write_dump_csv(output_prefix("regulate"), states)
    if note:
        print(f"dump  {note}", flush=True)
    return n


def preview(start, vias, max_s: float, check_settle: bool, use_cbf: bool):
    stream = make_regulate_stream(start, vias[1], use_cbf)
    # Same solver / collision prime as send_online: reset() does not clear the
    # solver warm start, so a cold preview would not match the cabinet pass.
    warmup_stream(stream, start, vias[1])
    stepper, _, errors = make_stepper(stream, vias)
    slack_t: list[float] = []
    slack: list[float] = []
    clearance: list[float] = []

    def on_segment(diag):
        stepper(diag)
        slack_t.append(float(diag.last_time_s))
        slack.append(float(diag.max_slack))
        if use_cbf:
            clearance.append(float(stream.clearance_at(diag.last_rad)))
        else:
            clearance.append(float("nan"))

    bus = mim.RecordingTransport()
    runner = mim.RealtimeLoop()
    error = None
    result = None
    try:
        result = runner.run(
            stream,
            bus,
            loop_cfg(
                max_s,
                check_settle,
                sleep=False,
                on_segment=on_segment,
            ),
        )
    except Exception as exc:
        error = exc
        print(f"preview failed: {exc}", file=sys.stderr)
    dump_sent(runner, note="partial preview" if error is not None else "")
    states = recorded_states(runner)
    if error is not None:
        raise error
    if errors:
        raise errors[0]
    return result, states, np.asarray(slack_t), np.asarray(slack), np.asarray(clearance)


def dump_command_viz(prefix: str, viz_commands) -> str:
    path = prefix + "_cmd.csv"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(path, np.asarray(viz_commands, dtype=float), delimiter=",")
    print(f"wrote {path}", flush=True)
    return path


def launch_regulate_viz(command_csv: str) -> int:
    scene = mim.resolve_scene_dir()
    if not scene:
        print(
            "edit config/scene.local.json, or set config/scene.local.json",
            file=sys.stderr,
        )
        return 1
    binary = find_scene_viz(VIZ_BIN)
    if binary is None:
        print(
            "scene_viz not found. Build with -DMICROI_MPC_BUILD_VIZ=ON.",
            file=sys.stderr,
        )
        return 1
    if not Path(command_csv).is_file():
        print(f"no viz trace {command_csv}", file=sys.stderr)
        return 1
    cmd = [
        str(binary),
        scene,
        "--path",
        command_csv,
        "--no-decimate",
        "--safe",
        str(SAFE),
    ]
    if EXCLUDE:
        cmd.extend(["--exclude", ",".join(EXCLUDE)])
    print(
        f"opening scene_viz: Regulate command at {VIZ_DT * 1000:.0f} ms. "
        f"Collision uses SAFE={SAFE * 1000:.0f} mm "
        "(h<0 is a hit). Left / Right step, close the "
        "window to send (or to finish if CONTROLLER_IP is empty)."
    )
    print("  " + " ".join(cmd))
    return subprocess.call(cmd)


def resolve_motion():
    if START is not None:
        start = arr(START)
    else:
        start = arr(mim.constants.DEFAULT_C12A_PARK)

    if HOLD_S > 0.0:
        return start, start.copy(), False, HOLD_S
    if GOAL is not None:
        return start, arr(GOAL), True, MAX_S
    return start, start.copy(), True, MAX_S


def open_client():
    cfg = mim.AgilebotClientConfig()
    cfg.controller_ip = CONTROLLER_IP
    cfg.use_rpc = USE_RPC
    # Several play windows: a healthy cabinet may hold the ACK until the
    # queue frees a slot, so anything near one window false-fails.
    cfg.ack_timeout_s = 0.15
    client = mim.AgilebotRealtimeClient(cfg)
    client.connect()
    if USE_RPC:
        print(
            f"connected  rpc :{cfg.rpc_port}  (TCP :{cfg.tcp_port} at enter)  "
            f"local={client.local_ip()}"
        )
    else:
        print(f"ready  TCP :{cfg.tcp_port} opens at enter  local={client.local_ip()}")
    return client


def warmup_stream(stream, start, goal, steps: int = 8) -> None:
    """Prime the solver / collision so the first packet's computeStep is warm."""
    print(f"warmup  {steps} computeStep + reset", flush=True)
    for _ in range(steps):
        stream.compute_step()
    stream.reset(start)
    stream.set_goal(goal)
    stream.compute_step()
    stream.reset(start)
    stream.set_goal(goal)


def send_online(
    client, start, vias, max_s: float, check_settle: bool, use_cbf: bool
) -> int:
    lock_path = f"/tmp/microi_mpc_{CONTROLLER_IP.replace('.', '_')}.lock"
    with open(lock_path, "w", encoding="ascii") as sender_lock:
        try:
            fcntl.flock(sender_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print(
                f"another sender holds {lock_path}; refusing a second cabinet connection",
                file=sys.stderr,
            )
            return 1

        stream = make_regulate_stream(start, vias[1], use_cbf)
        warmup_stream(stream, start, vias[1])
        stepper, current, errors = make_stepper(stream, vias)

        def on_segment(diag):
            stepper(diag)
            if TRACE:
                trace_segment(diag, current, len(vias))

        loop = loop_cfg(
            max_s,
            check_settle,
            sleep=True,
            on_segment=on_segment,
        )
        loop.before_send = client.enter_trajectory_control
        runner = mim.RealtimeLoop()
        result = None
        error = None
        try:
            tag = "rpc+tcp" if USE_RPC else "tcp-only"
            print(
                f"loop  plan={loop.period_s}s  {POINTS}×{SAMPLE_DT * 1000:.0f} ms  "
                f"{len(vias)} vias  startup={STARTUP_HOLD_PACKETS} hold packets  "
                f"speed={SPEED}  {tag}",
                flush=True,
            )
            result = runner.run(stream, client, loop)
        except Exception as exc:
            error = exc
            print(f"loop failed: {exc}", file=sys.stderr)
        finally:
            if error is None and result is not None and result.settled:
                print("drain  3 s after last packet, then exit", flush=True)
                time.sleep(3.0)
            try:
                client.exit_trajectory_control()
            except Exception:
                pass
            dump_sent(
                runner,
                note=(
                    "partial send (error; prefix already on the wire)"
                    if error is not None
                    else "send"
                ),
            )

    if error is not None or result is None:
        if errors:
            print(f"via hand-over failed: {errors[0]}", file=sys.stderr)
        return 1
    _print_joints("final command", result.final_command_rad)
    print(
        f"steps={result.steps} overruns={result.overruns} "
        f"settled={int(result.settled)} vias={len(vias)} {result.message}"
    )
    print(
        f"worst  limit ratio={result.max_limit_ratio:.3f}  "
        f"work={result.max_work_ms:.2f} ms of {PLAN_DT * 1000:.0f} ms  "
        f"ack={result.max_ack_ms:.2f} ms  h={result.min_barrier_h:.4f} m  "
        f"d={result.min_clearance_m:.4f} m  slack={result.max_slack * 1000.0:.3f} mm"
    )
    extra = [
        f"unconverged={result.unconverged_steps}",
        f"stalled={result.stalled_segments}",
        f"opposing={int(result.saw_opposing)}",
    ]
    if result.closest_pair:
        extra.append(f"closest={result.closest_pair}")
    print("diag   " + "  ".join(extra))
    return 130 if result.cancelled else 0


def run_regulate(args) -> int:
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except Exception:
        pass
    use_cbf = CBF and not args.no_cbf
    if use_cbf and not mim.resolve_scene_dir():
        print("no scene configured; running without CBF", file=sys.stderr)
        use_cbf = False
    viz = VIZ and not args.no_viz
    client = None
    preview_result = None
    try:
        if CONTROLLER_IP:
            client = open_client()
        else:
            print("no CONTROLLER_IP: preview + viz only")

        start, goal, check_settle, max_s = resolve_motion()
        _print_joints("start command", start)
        _print_joints("goal", goal)
        if USE_RRT and check_settle and not np.allclose(start, goal):
            vias = plan_rrt(start, goal)
        else:
            vias = np.asarray([start, goal], dtype=float)

        need_preview = client is None or viz or args.plot
        if need_preview:
            preview_result, states, slack_t, slack, clearance = preview(
                start, vias, max_s, check_settle, use_cbf
            )
            commands = np.asarray(states["position"], dtype=float)
            if commands.size == 0:
                print("preview produced no commands", file=sys.stderr)
                return 1
            _print_joints("preview final", commands[-1])
            print(
                f"preview  steps={preview_result.steps} "
                f"settled={int(preview_result.settled)} {preview_result.message} "
                f"points={len(commands)}  "
                f"slack={preview_result.max_slack * 1000.0:.3f} mm  "
                f"min distance={_min_distance_mm(clearance):.1f} mm"
            )
            if args.plot:
                jerk = np.asarray(states["jerk"], dtype=float)
                if len(jerk) > 1:
                    jerk = jerk.copy()
                    jerk[-1] = jerk[-2]
                plot_clearance_and_state(
                    output_prefix("regulate"),
                    slack_t,
                    clearance,
                    states["time_s"],
                    states["position"],
                    states["velocity"],
                    states["acceleration"],
                    jerk,
                )
            if viz:
                slack_hold = (
                    use_cbf and preview_result.max_slack > mim.constants.BARRIER_HOLD_M
                )
                if slack_hold:
                    print(
                        "preview bought more than 1 mm of CBF slack; "
                        "dump and viz still run, online send is refused",
                        file=sys.stderr,
                    )
                viz_commands, _ = downsample_for_viz(commands, VIZ_DT, DT)
                err_mrad = float(np.max(np.abs(commands[-1] - goal))) * 1000.0
                print(
                    f"viz   Regulate {len(viz_commands)} knots at {VIZ_DT * 1000:.0f} ms  "
                    f"end error {err_mrad:.1f} mrad  {preview_result.message}",
                    flush=True,
                )
                if DUMP_CSV:
                    print(
                        "csv is the 1 ms command just recorded (preview; send will "
                        "overwrite it with the wire prefix). "
                        "_cmd.csv is the scene_viz sample of that command.",
                        flush=True,
                    )
                command_csv = dump_command_viz(output_prefix("regulate"), viz_commands)
                viz_rc = launch_regulate_viz(command_csv)
                if viz_rc != 0:
                    print("scene_viz failed; not sending", file=sys.stderr)
                    return viz_rc
                print("scene_viz closed")

        if client is None:
            if not viz:
                if preview_result is None:
                    return 1
                _print_joints("final command", preview_result.final_command_rad)
                print(
                    f"dry-run  steps={preview_result.steps} "
                    f"settled={int(preview_result.settled)} {preview_result.message} "
                    f"sent {len(commands)} points"
                )
                return 130 if preview_result.cancelled else 0
            return 0

        if (
            viz
            and use_cbf
            and preview_result is not None
            and preview_result.max_slack > mim.constants.BARRIER_HOLD_M
        ):
            print(
                "preview bought more than 1 mm of CBF slack; not sending",
                file=sys.stderr,
            )
            return 1

        print(f"sending  {POINTS} points/packet, {SAMPLE_DT * 1000:.0f} ms sample")
        return send_online(client, start, vias, max_s, check_settle, use_cbf)
    except SystemExit:
        raise
    except Exception as exc:
        print(f"{exc}", file=sys.stderr)
        return 1
    finally:
        if client is not None:
            try:
                client.disconnect()
            except Exception:
                pass


def main() -> int:
    global STOPPABLE_KNOTS, DECAY_KNOTS, BACKEND
    args = parse_args()
    BACKEND = args.backend
    if BACKEND == "hpipm" and (args.stoppable_rows or args.stoppable_knots is not None or args.decay_knots is not None):
        raise ValueError("HPIPM uses hard geometric prediction; legacy Decay/Stoppable options require --backend piqp/clarabel/osqp")
    selection = {
        "none": mim.KnotSelection.NONE,
        "first": mim.KnotSelection.FIRST,
        "after-first": mim.KnotSelection.AFTER_FIRST,
        "all": mim.KnotSelection.ALL,
    }
    if args.stoppable_rows:
        STOPPABLE_KNOTS = mim.KnotSelection.ALL
    if args.stoppable_knots is not None:
        STOPPABLE_KNOTS = selection[args.stoppable_knots]
        args.stoppable_rows = False
    if args.decay_knots is not None:
        DECAY_KNOTS = selection[args.decay_knots]
    if not (0.0 < SPEED <= 1.0):
        print("SPEED must be in (0, 1]", file=sys.stderr)
        return 2
    if args.strategy == "psf":
        return run_psf(args)
    return run_regulate(args)


if __name__ == "__main__":
    sys.exit(main())
