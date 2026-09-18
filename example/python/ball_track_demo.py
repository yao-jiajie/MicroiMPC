#!/usr/bin/env python3
"""Single-arm ball tracking with a MicroiRuckig realtime reference.

The moving reference is produced by MIR itself, not hand-rolled in Python:
MicroiRuckig's realtime signal tracker (`MirRealtimeSource`) observes the ball
state, predicts one control cycle ahead and answers with a jerk-limited
trajectory. The slow loop resubmits one sampled window every few control
windows through the usual latest-only mailbox; the fast layer (Track + CBF +
StoppableBackup) walks it unchanged.

The ball is the FK of the observed joint-space signal (a small URDF parser),
so the MORA replay shows the arm chasing the marker. A real cell would feed a
perceived Cartesian ball through offline IK or a Cartesian tracker; this demo
keeps the signal in joint space so the derivatives are exact and the only
nondeterministic part is MIR's own planning.

`--mode` picks the slow-side reference; the Track fast layer is identical in
all three:

  ruckig    reactiveness = 0, MIR's direct Ruckig behavior (no prediction)
  fast      RealtimeTrackingMode::Fast
  optimize  RealtimeTrackingMode::Optimized

`--compare` runs all three on the same ball signal, prints a metrics table and
writes an overlaid error plot (`output/ball_track_compare.png`).

The dual scene's second arm is parked by `OTHER_ARM_Q` at a pose that intrudes
into the left arm's ball sweep, so the CBF has real geometry to work around;
`--free-other-arm` leaves it out of the way for an A/B. The replay shows the
parked arm through `scene_viz --partner`.

    python3 example/python/ball_track_demo.py [--viz] [--no-cbf] [--mode fast]
    python3 example/python/ball_track_demo.py --compare
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

import microi_mpc as mim

import dual_arm_common as common
from mim_demo import find_scene_viz

# --- edit these ---
# The arm starts parked at ARM_START, the ball signal starts at CENTER: the
# tracker has to catch up first, then hold the moving ball.
ARM_START = [0.0, 0.6, -1.2, 0.0, 0.6, 0.0]
CENTER = [0.0, 0.9, -1.4, 0.0, 0.6, 0.0]
AMP = [0.35, 0.25, 0.20, 0.0, 0.30, 0.0]  # joint amplitudes [rad]
FREQ = [0.15, 0.11, 0.13, 0.0, 0.17, 0.0]  # joint frequencies [Hz]
ENVELOPE_S = 1.0  # smooth start so the ball begins at rest
DURATION_S = 10.0
DEVIATION_BUDGET_RAD = 0.05  # moving reference lags ~v*dt; keep the budget above it
SLOW_TICK_PACKETS = 8  # resubmit a MIR window every 128 ms
BALL_LEAD_S = 0.20  # phase lead that cancels the follower's ~0.2 s lag
WINDOW_FRAMES = 32  # samples per submitted window (512 ms ahead)
MODE = "optimize"  # ruckig | fast | optimize; --mode overrides
MODES = ("ruckig", "fast", "optimize")
REACTIVENESS = 1.0  # fast / optimize only; ruckig uses 0.0
LOOK_AHEAD_CYCLES = 6
CATCH_TCP_TOL_M = 0.02  # "caught the ball" threshold for the catch-up metric
BALL_RADIUS = 0.05
VIZ_SAFE = 0.03
# The second arm of the dual scene is parked with its upper arm across the
# left arm's ball sweep: the ideal path runs ~82 mm inside it (38% of the
# samples inside the 30 mm CBF air gap, 48% inside the 50 mm activation
# radius), while ARM_START keeps ~78 mm. Track has to deviate or slow down
# where the ball comes past. None (or --free-other-arm) leaves the arm at the
# scene default, out of the way; the pose is a knob, not a guarantee.
OTHER_ARM_Q = [math.radians(-35.0), 1.2, -1.5, 1.0, 0.3, 0.0]
DUMP = str(Path(__file__).resolve().parent / "output" / "ball_track")
# --- end knobs ---

DT = common.DT
AXES = common.AXES
STATE_NAMES = {
    int(mim.ExecutionState.FOLLOWING): "Following",
    int(mim.ExecutionState.DEVIATING): "Deviating",
    int(mim.ExecutionState.FALLBACK_BRAKING): "FallbackBraking",
    int(mim.ExecutionState.HELD): "Held",
}


def mode_config(mode: str) -> tuple[float, bool]:
    """`(reactiveness, optimized)` for one slow-side reference mode."""
    if mode == "ruckig":
        # MIR documents prediction scale zero as direct Ruckig behavior.
        return 0.0, False
    if mode == "fast":
        return REACTIVENESS, False
    if mode == "optimize":
        return REACTIVENESS, True
    raise ValueError("unknown mode: %s" % mode)


# --------------------------------------------------------------------------- #
# Minimal URDF FK (same chain the scene loads; used only to place the marker)
# --------------------------------------------------------------------------- #


def _rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [
            [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
            [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
            [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
        ]
    )


class ArmFk:
    """FK for the C12A chain parsed from the scene's URDF."""

    def __init__(self, urdf) -> None:
        import xml.etree.ElementTree as ET

        root = ET.parse(urdf).getroot()
        self.order: list[str] = []
        self.origin: dict[str, np.ndarray] = {}
        self.axis: dict[str, np.ndarray] = {}
        self.revolute: dict[str, bool] = {}
        for joint in root.findall("joint"):
            name = joint.get("name")
            origin = joint.find("origin")
            xyz = (
                [float(v) for v in (origin.get("xyz") or "0 0 0").split()]
                if origin is not None
                else [0, 0, 0]
            )
            rpy = (
                [float(v) for v in (origin.get("rpy") or "0 0 0").split()]
                if origin is not None
                else [0, 0, 0]
            )
            t = np.eye(4)
            t[:3, :3] = _rpy_to_matrix(*rpy)
            t[:3, 3] = xyz
            self.origin[name] = t
            axis = joint.find("axis")
            self.axis[name] = np.asarray(
                [
                    float(v)
                    for v in (axis.get("xyz") if axis is not None else "0 0 1").split()
                ]
            )
            self.revolute[name] = joint.get("type") == "revolute"
            self.order.append(name)

    def tcp(self, q) -> np.ndarray:
        transform = np.eye(4)
        index = 0
        for name in self.order:
            transform = transform @ self.origin[name]
            if self.revolute[name]:
                rotation = np.eye(4)
                rotation[:3, :3] = _axis_angle(self.axis[name], float(q[index]))
                transform = transform @ rotation
                index += 1
        return transform[:3, 3]


# --------------------------------------------------------------------------- #
# Ball signal (the observation a perception layer would hand over)
# --------------------------------------------------------------------------- #


def _envelope(t: float):
    """Quintic 0 -> 1 ramp; s, s', s'', s''' vanish cleanly at both ends."""
    if t >= ENVELOPE_S:
        return 1.0, 0.0, 0.0, 0.0
    u = t / ENVELOPE_S
    s = 6 * u**5 - 15 * u**4 + 10 * u**3
    ds = (30 * u**4 - 60 * u**3 + 30 * u**2) / ENVELOPE_S
    dds = (120 * u**3 - 180 * u**2 + 60 * u) / ENVELOPE_S**2
    ddds = (360 * u**2 - 360 * u + 60) / ENVELOPE_S**3
    return s, ds, dds, ddds


def ball_state(t: float):
    """Observed ball q / v / a / j at time t (the target signal)."""
    q = np.asarray(CENTER, dtype=float).copy()
    v = np.zeros(AXES)
    a = np.zeros(AXES)
    j = np.zeros(AXES)
    s, ds, dds, ddds = _envelope(t)
    for axis in range(AXES):
        w = 2 * math.pi * FREQ[axis]
        amp = AMP[axis]
        if amp == 0.0 or w == 0.0:
            continue
        S = amp * math.sin(w * t)
        dS = amp * w * math.cos(w * t)
        ddS = -amp * w * w * math.sin(w * t)
        dddS = -amp * w**3 * math.cos(w * t)
        q[axis] += s * S
        v[axis] += ds * S + s * dS
        a[axis] += dds * S + 2 * ds * dS + s * ddS
        j[axis] += ddds * S + 3 * dds * dS + 3 * ds * ddS + s * dddS
    return q, v, a, j


# --------------------------------------------------------------------------- #
# Run / report / replay
# --------------------------------------------------------------------------- #


def make_track_arm(cbf: bool, blocker: bool = True) -> mim.MicroiMPC:
    """Left arm in Track mode with a budget wide enough for the moving ball."""
    mpc = mim.MicroiMPC()
    mpc.load_robot_model(str(common.ARM_URDF))
    common.apply_speed_scale(mpc)
    cfg = common.base_config(True, True, deviation_budget_rad=DEVIATION_BUDGET_RAD)
    mpc.configure(cfg)
    mpc.load_scene(str(common.SCENE), controlled_arm_index=0)
    if blocker and OTHER_ARM_Q is not None:
        # Arm 1 is the non-controlled twin; its pose stays fixed and the CBF
        # sees it as real environment geometry on every query.
        mpc.set_external_robot_joints(1, [float(v) for v in OTHER_ARM_Q])
    mpc.reset(ARM_START)
    return mpc


def run(
    cbf: bool,
    duration_s: float,
    mode: str = MODE,
    python_window: bool = False,
    blocker: bool = True,
):
    mpc = make_track_arm(cbf, blocker)
    fk = ArmFk(common.ARM_URDF)

    source = None
    window = None
    if python_window:
        window = mim.NominalWindow()
        window.dt = DT
        window.sequence = 1
        window.source_time_s = 0.0
        samples = []
        for i in range(int(round(duration_s / DT)) + 1):
            q, v, a, j = ball_state(i * DT)
            state = mim.NominalState()
            state.time_s = i * DT
            state.position = q.tolist()
            state.velocity = v.tolist()
            state.acceleration = a.tolist()
            state.jerk = j.tolist()
            samples.append(state)
        window.samples = samples
        print(
            "submit python window:",
            mim.ReferenceRejectReason(mpc.submit_track_reference(window)),
        )
    else:
        reactiveness, optimized = mode_config(mode)
        src_cfg = mim.MirRealtimeSourceConfig()
        src_cfg.dt = DT
        src_cfg.speed_scale = 1.0
        src_cfg.max_frames = WINDOW_FRAMES
        src_cfg.look_ahead_cycles = LOOK_AHEAD_CYCLES
        src_cfg.reactiveness = reactiveness
        src_cfg.optimized = optimized
        source = mim.MirRealtimeSource(mpc.joint_limit(), src_cfg)

    packets = int(round(duration_s / DT)) + 120
    log = {
        "mode": "python-window" if python_window else mode,
        "blocker": blocker and OTHER_ARM_Q is not None,
        "t": [],
        "q": [],
        "q_ball": [],
        "p_cmd": [],
        "p_ball": [],
        "states": [],
        "slack": [],
        "nominal_error": [],
        "solve_ms": [],
        "mir_calls": 0,
        "catch_packet": None,
    }

    sequence = 0
    for k in range(packets):
        if source is not None and k % SLOW_TICK_PACKETS == 0:
            t = k * DT + BALL_LEAD_S
            ball = ball_state(t)
            q_cmd = np.asarray(mpc.command_position())[:AXES]
            v_cmd = np.asarray(mpc.command_velocity())[:AXES]
            a_cmd = np.asarray(mpc.command_acceleration())[:AXES]
            sequence += 1
            try:
                window = source.track_to(
                    ball[0].tolist(),
                    ball[1].tolist(),
                    ball[2].tolist(),
                    q_cmd.tolist(),
                    v_cmd.tolist(),
                    a_cmd.tolist(),
                    sequence,
                )
            except Exception as exc:
                print("MIR realtime update failed at packet %d: %s" % (k, exc))
                break
            rejected = mpc.submit_track_reference(window)
            if rejected != int(mim.ReferenceRejectReason.NONE):
                print(
                    "window rejected at packet %d: %s"
                    % (k, mim.ReferenceRejectReason(rejected))
                )
            log["mir_calls"] += 1

        step = mpc.compute_step()
        q = np.asarray(mpc.command_position())[:AXES]
        ball = ball_state(k * DT)
        log["t"].append((k + 1) * DT)
        log["q"].append(q.copy())
        log["q_ball"].append(ball[0].copy())
        log["p_cmd"].append(fk.tcp(q))
        log["p_ball"].append(fk.tcp(ball[0]))
        log["states"].append(int(step.execution_state))
        log["slack"].append(step.max_slack)
        log["nominal_error"].append(step.nominal_error_rad)
        log["solve_ms"].append(step.solve_time_ms)
        if (
            log["catch_packet"] is None
            and float(np.linalg.norm(log["p_cmd"][-1] - log["p_ball"][-1]))
            < CATCH_TCP_TOL_M
        ):
            log["catch_packet"] = k
    return log


def metrics(log) -> dict:
    """Error / solver / safety summary shared by summarize() and compare()."""
    q_ball = np.asarray(log["q_ball"])
    joint_error = np.linalg.norm(np.asarray(log["q"]) - q_ball, axis=1)
    tcp_error = np.linalg.norm(
        np.asarray(log["p_cmd"]) - np.asarray(log["p_ball"]), axis=1
    )
    solve = np.asarray(log["solve_ms"])
    states = np.asarray(log["states"])
    catch = log["catch_packet"]
    steady = slice(catch + 1, None) if catch is not None else slice(None)
    return {
        "mode": log["mode"],
        "packets": len(log["t"]),
        "t_end": float(log["t"][-1]),
        "mir_calls": log["mir_calls"],
        "catch_s": None if catch is None else (catch + 1) * DT,
        "tcp_gap0": float(tcp_error[0]),
        "joint_mean_steady": float(joint_error[steady].mean()),
        "tcp_max_steady": float(tcp_error[steady].max()),
        "tcp_mean_steady": float(tcp_error[steady].mean()),
        "joint_max": float(joint_error.max()),
        "joint_mean": float(joint_error.mean()),
        "tcp_max": float(tcp_error.max()),
        "tcp_mean": float(tcp_error.mean()),
        "solve_mean": float(solve.mean()),
        "solve_p99": float(np.percentile(solve, 99)),
        "solve_max": float(solve.max()),
        "slack_max": float(max(log["slack"])),
        "fallback": int(
            np.count_nonzero(
                np.isin(
                    states,
                    (
                        int(mim.ExecutionState.FALLBACK_BRAKING),
                        int(mim.ExecutionState.HELD),
                    ),
                )
            )
        ),
        "states": sorted({STATE_NAMES.get(int(s), str(s)) for s in states}),
        "t": np.asarray(log["t"]),
        "tcp_error": tcp_error,
        "joint_error": joint_error,
    }


def summarize(log) -> None:
    m = metrics(log)
    label = m["mode"]
    print(
        "[%s] MIR realtime calls=%d  packets=%d  t=%.2f s"
        % (label, m["mir_calls"], m["packets"], m["t_end"])
    )
    if m["catch_s"] is None:
        print("never caught the ball (TCP mean %.4f m)" % m["tcp_mean"])
    else:
        print(
            "catch-up at %.2f s, initial TCP gap %.3f m; then "
            "joint mean=%.4f rad, TCP max=%.4f mean=%.4f m"
            % (
                m["catch_s"],
                m["tcp_gap0"],
                m["joint_mean_steady"],
                m["tcp_max_steady"],
                m["tcp_mean_steady"],
            )
        )
    print(
        "whole run: joint max=%.4f mean=%.4f rad | TCP max=%.4f mean=%.4f m"
        % (m["joint_max"], m["joint_mean"], m["tcp_max"], m["tcp_mean"])
    )
    print(
        "solve mean=%.2f p99=%.2f max=%.2f ms | max slack=%.2f mm | states=%s"
        % (
            m["solve_mean"],
            m["solve_p99"],
            m["solve_max"],
            m["slack_max"] * 1000.0,
            m["states"],
        )
    )


def report(log, cbf: bool) -> None:
    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = np.asarray(log["t"])
    p = np.asarray(log["p_cmd"])
    p_ball = np.asarray(log["p_ball"])
    fig, axes = plt.subplots(3, 1, figsize=(9.5, 8.0), sharex=True)
    axes[0].plot(t, np.asarray(log["q"])[:, 0], lw=1.0, label="j1 command")
    axes[0].plot(t, np.asarray(log["q_ball"])[:, 0], lw=1.0, ls="--", label="j1 ball")
    axes[0].set_ylabel("j1 [rad]")
    axes[0].legend(fontsize=8)
    axes[1].plot(
        t,
        np.linalg.norm(np.asarray(log["q"]) - np.asarray(log["q_ball"]), axis=1)
        * 1000.0,
        lw=1.0,
        color="#2563eb",
        label="joint error [mrad]",
    )
    axes[1].plot(
        t,
        np.linalg.norm(p - p_ball, axis=1) * 1000.0,
        lw=1.0,
        color="#dc2626",
        label="TCP error [mm]",
    )
    axes[1].set_ylabel("tracking error")
    axes[1].legend(fontsize=8)
    axes[2].plot(
        t, np.asarray(log["states"]), lw=1.0, drawstyle="steps-post", color="#7c3aed"
    )
    axes[2].set_yticks(
        range(len(STATE_NAMES)), labels=["Foll.", "Dev.", "Brake", "Held"]
    )
    axes[2].set_xlabel("time [s]")
    axes[2].set_ylabel("state")
    for ax in axes:
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    out = DUMP + "_%s%s.png" % (log["mode"], "_no_cbf" if not cbf else "")
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140)
    print("plot saved:", out)
    if common.PLOT:
        plt.show()


def replay(log, open_viz: bool = True) -> int:
    from mim_demo import downsample_for_viz

    q, times = downsample_for_viz(np.asarray(log["q"]), 0.1, DT)
    p_ball = np.asarray(log["p_ball"])
    Path(DUMP).parent.mkdir(parents=True, exist_ok=True)
    prefix = "%s_%s" % (DUMP, log["mode"])
    command_path = prefix + "_command.csv"
    frame_path = prefix + "_ball.csv"
    np.savetxt(command_path, q, delimiter=",", fmt="%.6f")
    with open(frame_path, "w") as stream:
        stream.write("# sequence,time_s,object_name,m00..m33\n")
        for sequence, t in enumerate(times):
            matrix = np.eye(4)
            ball = p_ball[min(int(round(t / DT)), len(p_ball) - 1)]
            matrix[:3, 3] = ball
            stream.write(
                "%d,%.9f,dyn/ball,%s\n"
                % (sequence, t, ",".join("%.9g" % v for v in matrix.reshape(-1)))
            )
    print("wrote", command_path, "and", frame_path)
    if not open_viz:
        return 0

    binary = find_scene_viz()
    if binary is None:
        print(
            "microi_mpc_scene_viz not found; build with -DMICROI_MPC_BUILD_VIZ=ON",
            file=sys.stderr,
        )
        return 1
    # --path animates one robot; --track cannot be combined with --dynamic.
    command = [
        str(binary),
        str(common.SCENE),
        "--path",
        command_path,
        "--dynamic",
        frame_path,
        "--dynamic-shape",
        "sphere",
        "--dynamic-size",
        str(BALL_RADIUS),
        "--no-decimate",
        "--safe",
        str(VIZ_SAFE),
    ]
    if log.get("blocker"):
        command += [
            "--partner",
            "1:" + ",".join("%.6f" % float(v) for v in (OTHER_ARM_Q or [])),
        ]
    print("opening MORA replay (Left/Right steps one frame)")
    print("  " + " ".join(command))
    return subprocess.call(command)


def compare(logs, plot: bool = True) -> None:
    """Metrics table for the same ball signal run under every mode."""
    rows = {mode: metrics(logs[mode]) for mode in MODES}
    header = "%-9s %9s %10s %11s %11s %9s %9s %10s" % (
        "mode",
        "catch[s]",
        "ssTCP[mm]",
        "maxTCP[mm]",
        "meanTCP[mm]",
        "jointMax",
        "solveP99",
        "slackMax",
    )
    print("\n== mode comparison ==")
    print(header)
    print("-" * len(header))
    for mode in MODES:
        m = rows[mode]
        catch = "never" if m["catch_s"] is None else "%.2f" % m["catch_s"]
        print(
            "%-9s %9s %10.2f %11.2f %11.2f %9.2f %9.2f %8.2f mm"
            % (
                mode,
                catch,
                m["tcp_mean_steady"] * 1000.0,
                m["tcp_max"] * 1000.0,
                m["tcp_mean"] * 1000.0,
                m["joint_max"] * 1000.0,
                m["solve_p99"],
                m["slack_max"] * 1000.0,
            )
        )
    print(
        "jointMax in mrad, solveP99 in ms, fallback packets=%s"
        % {mode: rows[mode]["fallback"] for mode in MODES}
    )
    if not plot:
        return

    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"ruckig": "#111827", "fast": "#2563eb", "optimize": "#dc2626"}
    fig, axes = plt.subplots(2, 1, figsize=(9.5, 6.2), sharex=True)
    for mode in MODES:
        m = rows[mode]
        axes[0].plot(
            m["t"],
            m["tcp_error"] * 1000.0,
            lw=1.1,
            color=colors.get(mode),
            label=mode,
        )
        axes[1].plot(
            m["t"],
            m["joint_error"] * 1000.0,
            lw=1.1,
            color=colors.get(mode),
            label=mode,
        )
    axes[0].set_ylabel("TCP error [mm]")
    axes[1].set_ylabel("joint error [mrad]")
    axes[1].set_xlabel("time [s]")
    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle("ball tracking: MIR reference mode comparison")
    fig.tight_layout()
    out = DUMP + "_compare.png"
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140)
    print("plot saved:", out)
    if common.PLOT:
        plt.show()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viz", action="store_true", help="open the MORA replay")
    parser.add_argument(
        "--dump-only",
        action="store_true",
        help="write the replay CSVs without opening the viewer",
    )
    parser.add_argument(
        "--python-window",
        action="store_true",
        help="author the reference in Python instead of MIR",
    )
    parser.add_argument(
        "--mode",
        default=MODE,
        choices=list(MODES),
        help="slow-side MIR reference: ruckig (direct) | fast | optimize",
    )
    parser.add_argument(
        "--compare",
        action="store_true",
        help="run ruckig / fast / optimize on the same ball signal",
    )
    parser.add_argument(
        "--free-other-arm",
        action="store_true",
        help="leave the second arm parked out of the workspace",
    )
    parser.add_argument("--no-cbf", action="store_true")
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--duration", type=float, default=DURATION_S)
    args = parser.parse_args()
    common.PLOT = not args.no_plot

    use_cbf = not args.no_cbf
    blocker = not args.free_other_arm
    if args.compare:
        if args.python_window:
            print(
                "--compare compares the MIR modes; drop --python-window",
                file=sys.stderr,
            )
            return 2
        logs = {}
        for mode in MODES:
            print("\n=== %s ===" % mode)
            logs[mode] = run(use_cbf, args.duration, mode, blocker=blocker)
            summarize(logs[mode])
        compare(logs, plot=not args.no_plot)
        if args.viz:
            for mode in MODES:
                replay(logs[mode])
        elif args.dump_only:
            for mode in MODES:
                replay(logs[mode], open_viz=False)
        return 0

    log = run(
        use_cbf,
        args.duration,
        args.mode,
        python_window=args.python_window,
        blocker=blocker,
    )
    summarize(log)
    if not args.no_plot:
        report(log, use_cbf)
    if args.viz:
        return replay(log)
    if args.dump_only:
        replay(log, open_viz=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
