#!/usr/bin/env python3
"""Dual-arm ball tracking with a MicroiRuckig realtime reference.

Each arm runs its own 6-axis Track instance and chases its own ball. The
moving reference is produced by MIR itself (`MirRealtimeSource`): the slow
loop resubmits one sampled window every few control windows; the fast layer
(Track + CBF + StoppableBackup) walks it. Partner pose is refreshed once per
window so each CBF sees the other arm as live geometry.

The balls are the FK of two independent joint-space signals (a small URDF
parser plus each arm's base pose), so the MORA replay shows both arms chasing
markers. A real cell would feed perceived Cartesian balls through IK; this
demo keeps the signals in joint space so the derivatives are exact.

`--mode` picks the slow-side reference; the Track fast layer is identical in
all three:

  ruckig    reactiveness = 0, MIR's direct Ruckig behavior (no prediction)
  fast      RealtimeTrackingMode::Fast
  optimize  RealtimeTrackingMode::Optimized

`--compare` runs all three on the same pair of ball signals.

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
# Each arm starts at ARM_START; its ball starts at that arm's CENTER. The
# tracker has to catch up first, then hold the moving ball.
ARM_START = [0.0, 0.6, -1.2, 0.0, 0.6, 0.0]
# Right-arm base in the dual_demo scene (coord_design_transformation y = 0.8).
ARM_BASE = ((0.0, 0.0, 0.0), (0.0, 0.8, 0.0))
# The right ball's j1 center is rotated toward the left arm (-0.45 rad, the
# left ball only -0.05) so the two world paths nearly touch: measured min
# path gap ~5 mm, same-time gap ~65 mm, i.e. the arms cross the same region at
# different times. The arm-arm CBF has to act; 10 s optimize measured no
# fallback, min arm-arm clearance ~3 mm and max slack ~27 mm. A knob, not a
# guarantee: pushing the centers closer (paths truly intersecting) made the
# CBF buy ~60 mm of slack at ~-33 mm clearance.
BALLS = (
    {
        "center": [-0.05, 0.9, -1.4, 0.0, 0.6, 0.0],
        "amp": [0.35, 0.25, 0.20, 0.0, 0.30, 0.0],
        "freq": [0.15, 0.11, 0.13, 0.0, 0.17, 0.0],
        "phase": 0.0,
        "name": "dyn/ball0",
    },
    {
        "center": [-0.25, 0.9, -1.4, 0.0, 0.6, 0.0],
        "amp": [-0.35, 0.25, 0.20, 0.0, 0.30, 0.0],
        "freq": [0.13, 0.12, 0.11, 0.0, 0.16, 0.0],
        "phase": 0.6 * math.pi,
        "name": "dyn/ball1",
    },
)
ENVELOPE_S = 1.0  # smooth start so the ball begins at rest
DURATION_S = 10.0
DEVIATION_BUDGET_RAD = 0.05  # moving reference lags ~v*dt; keep the budget above it
SLOW_TICK_PACKETS = 8  # resubmit a MIR window every 128 ms
BALL_LEAD_S = 0.20  # phase lead that cancels the follower's ~0.2 s lag
LEAD_WINDOWS = 1.0  # partner-pose prediction, in control windows
WINDOW_FRAMES = 32  # samples per submitted window (512 ms ahead)
MODE = "optimize"  # ruckig | fast | optimize; --mode overrides
MODES = ("ruckig", "fast", "optimize")
REACTIVENESS = 1.0  # fast / optimize only; ruckig uses 0.0
LOOK_AHEAD_CYCLES = 1
CATCH_TCP_TOL_M = 0.02  # "caught the ball" threshold for the catch-up metric
BALL_RADIUS = 0.05
# Environment CBF air gap [m]: h = d − SAFE. Self-collision always uses 1 mm
# (not this knob). Keep ACTIVATION in dual_arm_common well above SAFE plus the
# brake distance, or the first live window is already violated.
SAFE = 0.05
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


def ball_state(t: float, spec: dict):
    """Observed ball q / v / a / j at time t for one arm (the target signal)."""
    q = np.asarray(spec["center"], dtype=float).copy()
    v = np.zeros(AXES)
    a = np.zeros(AXES)
    j = np.zeros(AXES)
    s, ds, dds, ddds = _envelope(t)
    phase = float(spec.get("phase", 0.0))
    amp = spec["amp"]
    freq = spec["freq"]
    for axis in range(AXES):
        w = 2 * math.pi * freq[axis]
        if amp[axis] == 0.0 or w == 0.0:
            continue
        S = amp[axis] * math.sin(w * t + phase)
        dS = amp[axis] * w * math.cos(w * t + phase)
        ddS = -amp[axis] * w * w * math.sin(w * t + phase)
        dddS = -amp[axis] * w**3 * math.cos(w * t + phase)
        q[axis] += s * S
        v[axis] += ds * S + s * dS
        a[axis] += dds * S + 2 * ds * dS + s * ddS
        j[axis] += ddds * S + 3 * dds * dS + 3 * ds * ddS + s * dddS
    return q, v, a, j


def world_tcp(fk: ArmFk, q, base) -> np.ndarray:
    return np.asarray(base, dtype=float) + fk.tcp(q)


# --------------------------------------------------------------------------- #
# Run / report / replay
# --------------------------------------------------------------------------- #

ARM_NAMES = ("left", "right")


def make_track_arm(index: int, cbf: bool) -> mim.MicroiMPC:
    """One 6-axis Track instance driving arm `index` of the dual scene."""
    mpc = mim.MicroiMPC()
    mpc.load_robot_model(str(common.ARM_URDF))
    common.apply_speed_scale(mpc)
    cfg = common.base_config(
        cbf,
        True,
        deviation_budget_rad=DEVIATION_BUDGET_RAD,
        safe_distance_m=SAFE,
    )
    mpc.configure(cfg)
    mpc.load_scene(str(common.SCENE), controlled_arm_index=index)
    mpc.reset(ARM_START)
    return mpc


def make_realtime_source(mpc: mim.MicroiMPC, mode: str) -> mim.MirRealtimeSource:
    reactiveness, optimized = mode_config(mode)
    src_cfg = mim.MirRealtimeSourceConfig()
    src_cfg.dt = DT
    src_cfg.speed_scale = 1.0
    src_cfg.max_frames = WINDOW_FRAMES
    src_cfg.look_ahead_cycles = LOOK_AHEAD_CYCLES
    src_cfg.reactiveness = reactiveness
    src_cfg.optimized = optimized
    return mim.MirRealtimeSource(mpc.joint_limit(), src_cfg)


def make_python_window(duration_s: float, spec: dict) -> mim.NominalWindow:
    window = mim.NominalWindow()
    window.dt = DT
    window.sequence = 1
    window.source_time_s = 0.0
    samples = []
    for i in range(int(round(duration_s / DT)) + 1):
        q, v, a, j = ball_state(i * DT, spec)
        state = mim.NominalState()
        state.time_s = i * DT
        state.position = q.tolist()
        state.velocity = v.tolist()
        state.acceleration = a.tolist()
        state.jerk = j.tolist()
        samples.append(state)
    window.samples = samples
    return window


def predicted_partner_q(mpc: mim.MicroiMPC) -> list[float]:
    q = np.asarray(mpc.command_position(), dtype=float)[:AXES]
    v = np.asarray(mpc.command_velocity(), dtype=float)[:AXES]
    a = np.asarray(mpc.command_acceleration(), dtype=float)[:AXES]
    t = LEAD_WINDOWS * DT
    return (q + t * v + 0.5 * t * t * a).tolist()


def run(
    cbf: bool,
    duration_s: float,
    mode: str = MODE,
    python_window: bool = False,
):
    arms = [make_track_arm(i, cbf) for i in range(2)]
    measurer = make_track_arm(0, True)
    fk = ArmFk(common.ARM_URDF)
    sources: list[mim.MirRealtimeSource | None] = [None, None]
    sequences = [0, 0]

    if python_window:
        for i in range(2):
            window = make_python_window(duration_s, BALLS[i])
            print(
                "submit python window %s:" % ARM_NAMES[i],
                mim.ReferenceRejectReason(arms[i].submit_track_reference(window)),
            )
    else:
        sources = [make_realtime_source(arms[i], mode) for i in range(2)]

    packets = int(round(duration_s / DT)) + 120
    log = {
        "mode": "python-window" if python_window else mode,
        "t": [],
        "q": [[], []],
        "q_ball": [[], []],
        "p_cmd": [[], []],
        "p_ball": [[], []],
        "states": [[], []],
        "slack": [[], []],
        "nominal_error": [[], []],
        "solve_ms": [],
        "clearance": [],
        "pair": [],
        "mir_calls": [0, 0],
        "catch_packet": [None, None],
    }

    for k in range(packets):
        if sources[0] is not None and k % SLOW_TICK_PACKETS == 0:
            t = k * DT + BALL_LEAD_S
            for i in range(2):
                ball = ball_state(t, BALLS[i])
                q_cmd = np.asarray(arms[i].command_position())[:AXES]
                v_cmd = np.asarray(arms[i].command_velocity())[:AXES]
                a_cmd = np.asarray(arms[i].command_acceleration())[:AXES]
                sequences[i] += 1
                try:
                    window = sources[i].track_to(
                        ball[0].tolist(),
                        ball[1].tolist(),
                        ball[2].tolist(),
                        q_cmd.tolist(),
                        v_cmd.tolist(),
                        a_cmd.tolist(),
                        sequences[i],
                    )
                except Exception as exc:
                    print(
                        "MIR realtime update failed on %s at packet %d: %s"
                        % (ARM_NAMES[i], k, exc)
                    )
                    return log
                rejected = arms[i].submit_track_reference(window)
                if rejected != int(mim.ReferenceRejectReason.NONE):
                    print(
                        "window rejected on %s at packet %d: %s"
                        % (
                            ARM_NAMES[i],
                            k,
                            mim.ReferenceRejectReason(rejected),
                        )
                    )
                log["mir_calls"][i] += 1

        lead = [predicted_partner_q(arms[i]) for i in range(2)]
        arms[0].set_external_robot_joints(1, lead[1])
        arms[1].set_external_robot_joints(0, lead[0])
        steps = [arms[i].compute_step() for i in range(2)]

        log["t"].append((k + 1) * DT)
        log["solve_ms"].append(steps[0].solve_time_ms + steps[1].solve_time_ms)
        q_now = []
        for i in range(2):
            q = np.asarray(arms[i].command_position())[:AXES]
            ball_q = ball_state(k * DT, BALLS[i])[0]
            p_cmd = world_tcp(fk, q, ARM_BASE[i])
            p_ball = world_tcp(fk, ball_q, ARM_BASE[i])
            q_now.append(q)
            log["q"][i].append(q.copy())
            log["q_ball"][i].append(ball_q.copy())
            log["p_cmd"][i].append(p_cmd)
            log["p_ball"][i].append(p_ball)
            log["states"][i].append(int(steps[i].execution_state))
            log["slack"][i].append(steps[i].max_slack)
            log["nominal_error"][i].append(steps[i].nominal_error_rad)
            if (
                log["catch_packet"][i] is None
                and float(np.linalg.norm(p_cmd - p_ball)) < CATCH_TCP_TOL_M
            ):
                log["catch_packet"][i] = k
        clearance, pair = common.measure_clearance(measurer, q_now[0], q_now[1])
        log["clearance"].append(clearance)
        log["pair"].append(pair)
    return log


def _arm_metrics(log, arm: int) -> dict:
    q_ball = np.asarray(log["q_ball"][arm])
    joint_error = np.linalg.norm(np.asarray(log["q"][arm]) - q_ball, axis=1)
    tcp_error = np.linalg.norm(
        np.asarray(log["p_cmd"][arm]) - np.asarray(log["p_ball"][arm]), axis=1
    )
    states = np.asarray(log["states"][arm])
    catch = log["catch_packet"][arm]
    steady = slice(catch + 1, None) if catch is not None else slice(None)
    return {
        "name": ARM_NAMES[arm],
        "mir_calls": log["mir_calls"][arm],
        "catch_s": None if catch is None else (catch + 1) * DT,
        "tcp_gap0": float(tcp_error[0]),
        "joint_mean_steady": float(joint_error[steady].mean()),
        "tcp_max_steady": float(tcp_error[steady].max()),
        "tcp_mean_steady": float(tcp_error[steady].mean()),
        "joint_max": float(joint_error.max()),
        "joint_mean": float(joint_error.mean()),
        "tcp_max": float(tcp_error.max()),
        "tcp_mean": float(tcp_error.mean()),
        "slack_max": float(max(log["slack"][arm])),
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
        "tcp_error": tcp_error,
        "joint_error": joint_error,
    }


def metrics(log) -> dict:
    """Error / solver / safety summary shared by summarize() and compare()."""
    solve = np.asarray(log["solve_ms"])
    clearance = np.asarray(log["clearance"])
    pair = np.asarray(log["pair"])
    arm_arm = np.array(["/robot1/" in p for p in pair])
    finite_aa = np.isfinite(clearance) & arm_arm
    return {
        "mode": log["mode"],
        "packets": len(log["t"]),
        "t_end": float(log["t"][-1]) if log["t"] else 0.0,
        "solve_mean": float(solve.mean()) if len(solve) else 0.0,
        "solve_p99": float(np.percentile(solve, 99)) if len(solve) else 0.0,
        "solve_max": float(solve.max()) if len(solve) else 0.0,
        "clearance_min": (
            float(clearance[finite_aa].min()) if np.any(finite_aa) else None
        ),
        "t": np.asarray(log["t"]),
        "arms": [_arm_metrics(log, i) for i in range(2)],
    }


def summarize(log) -> None:
    if not log["t"]:
        print("[%s] no packets recorded" % log.get("mode", "?"))
        return
    m = metrics(log)
    print(
        "[%s] packets=%d  t=%.2f s  MIR calls L/R=%d/%d"
        % (
            m["mode"],
            m["packets"],
            m["t_end"],
            m["arms"][0]["mir_calls"],
            m["arms"][1]["mir_calls"],
        )
    )
    for arm in m["arms"]:
        if arm["catch_s"] is None:
            print(
                "  %s: never caught the ball (TCP mean %.4f m)"
                % (arm["name"], arm["tcp_mean"])
            )
        else:
            print(
                "  %s: catch-up at %.2f s, initial TCP gap %.3f m; then "
                "joint mean=%.4f rad, TCP max=%.4f mean=%.4f m"
                % (
                    arm["name"],
                    arm["catch_s"],
                    arm["tcp_gap0"],
                    arm["joint_mean_steady"],
                    arm["tcp_max_steady"],
                    arm["tcp_mean_steady"],
                )
            )
        print(
            "       whole run: joint max=%.4f mean=%.4f rad | TCP max=%.4f mean=%.4f m"
            % (arm["joint_max"], arm["joint_mean"], arm["tcp_max"], arm["tcp_mean"])
        )
        print(
            "       max slack=%.2f mm | fallback packets=%d | states=%s"
            % (arm["slack_max"] * 1000.0, arm["fallback"], arm["states"])
        )
    gap = (
        "n/a"
        if m["clearance_min"] is None
        else "%.1f mm" % (m["clearance_min"] * 1000.0)
    )
    print(
        "solve mean=%.2f p99=%.2f max=%.2f ms | min arm-arm clearance=%s"
        % (m["solve_mean"], m["solve_p99"], m["solve_max"], gap)
    )


def report(log, cbf: bool) -> None:
    if not log["t"]:
        return
    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = np.asarray(log["t"])
    colors = ("#2563eb", "#dc2626")
    fig, axes = plt.subplots(4, 1, figsize=(9.5, 10.0), sharex=True)
    for i, name in enumerate(ARM_NAMES):
        axes[0].plot(
            t,
            np.asarray(log["q"][i])[:, 0],
            lw=1.0,
            color=colors[i],
            label="%s j1" % name,
        )
        axes[0].plot(
            t,
            np.asarray(log["q_ball"][i])[:, 0],
            lw=1.0,
            ls="--",
            color=colors[i],
            label="%s ball" % name,
        )
        tcp = np.linalg.norm(
            np.asarray(log["p_cmd"][i]) - np.asarray(log["p_ball"][i]), axis=1
        )
        joint = np.linalg.norm(
            np.asarray(log["q"][i]) - np.asarray(log["q_ball"][i]), axis=1
        )
        axes[1].plot(t, tcp * 1000.0, lw=1.0, color=colors[i], label=name)
        axes[2].plot(t, joint * 1000.0, lw=1.0, color=colors[i], label=name)
        axes[3].plot(
            t,
            np.asarray(log["states"][i]),
            lw=1.0,
            drawstyle="steps-post",
            color=colors[i],
            label=name,
        )
    axes[0].set_ylabel("j1 [rad]")
    axes[1].set_ylabel("TCP error [mm]")
    axes[2].set_ylabel("joint error [mrad]")
    axes[3].set_yticks(
        range(len(STATE_NAMES)), labels=["Foll.", "Dev.", "Brake", "Held"]
    )
    axes[3].set_xlabel("time [s]")
    axes[3].set_ylabel("state")
    for ax in axes:
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    out = DUMP + "_%s%s.png" % (log["mode"], "_no_cbf" if not cbf else "")
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140)
    print("plot saved:", out)
    if common.PLOT:
        plt.show()


def replay(log, open_viz: bool = True) -> int:
    if not log["t"]:
        print("nothing to replay", file=sys.stderr)
        return 1
    from mim_demo import downsample_for_viz

    q12, times = downsample_for_viz(
        np.asarray(
            [
                np.concatenate([log["q"][0][k][:AXES], log["q"][1][k][:AXES]])
                for k in range(len(log["t"]))
            ]
        ),
        0.1,
        DT,
    )
    Path(DUMP).parent.mkdir(parents=True, exist_ok=True)
    prefix = "%s_%s" % (DUMP, log["mode"])
    left, right = common.write_two_track_csv(q12, prefix + "_command")
    frame_path = prefix + "_balls.csv"
    with open(frame_path, "w") as stream:
        stream.write("# sequence,time_s,object_name,m00..m33\n")
        for sequence, t in enumerate(times):
            sample = min(int(round(t / DT)), len(log["p_ball"][0]) - 1)
            for i in range(2):
                matrix = np.eye(4)
                matrix[:3, 3] = log["p_ball"][i][sample]
                stream.write(
                    "%d,%.9f,%s,%s\n"
                    % (
                        sequence,
                        t,
                        BALLS[i]["name"],
                        ",".join("%.9g" % v for v in matrix.reshape(-1)),
                    )
                )
    print("wrote", left, right, "and", frame_path)
    if not open_viz:
        return 0

    binary = find_scene_viz()
    if binary is None:
        print(
            "microi_mpc_scene_viz not found; build with -DMICROI_MPC_BUILD_VIZ=ON",
            file=sys.stderr,
        )
        return 1
    command = [
        str(binary),
        str(common.SCENE),
        "--track",
        "0:%s" % left,
        "--track",
        "1:%s" % right,
        "--dynamic",
        frame_path,
        "--dynamic-shape",
        "sphere",
        "--dynamic-size",
        str(BALL_RADIUS),
        "--no-decimate",
        "--safe",
        str(SAFE),
    ]
    print("opening MORA replay (Left/Right steps both arms and both balls)")
    print("  " + " ".join(command))
    return subprocess.call(command)


def compare(logs, plot: bool = True) -> None:
    """Metrics table for the same pair of ball signals under every mode."""
    rows = {mode: metrics(logs[mode]) for mode in MODES}
    header = "%-9s %-5s %9s %10s %11s %11s %9s %9s %10s" % (
        "mode",
        "arm",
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
        for arm in m["arms"]:
            catch = "never" if arm["catch_s"] is None else "%.2f" % arm["catch_s"]
            print(
                "%-9s %-5s %9s %10.2f %11.2f %11.2f %9.2f %9.2f %8.2f mm"
                % (
                    mode,
                    arm["name"],
                    catch,
                    arm["tcp_mean_steady"] * 1000.0,
                    arm["tcp_max"] * 1000.0,
                    arm["tcp_mean"] * 1000.0,
                    arm["joint_max"] * 1000.0,
                    m["solve_p99"],
                    arm["slack_max"] * 1000.0,
                )
            )
    print(
        "jointMax in mrad, solveP99 in ms (both QPs), fallback packets=%s"
        % {
            mode: {arm["name"]: arm["fallback"] for arm in rows[mode]["arms"]}
            for mode in MODES
        }
    )
    if not plot:
        return

    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"ruckig": "#111827", "fast": "#2563eb", "optimize": "#dc2626"}
    fig, axes = plt.subplots(2, 2, figsize=(11.0, 6.4), sharex=True)
    for mode in MODES:
        m = rows[mode]
        for i, arm in enumerate(m["arms"]):
            axes[0, i].plot(
                m["t"],
                arm["tcp_error"] * 1000.0,
                lw=1.1,
                color=colors.get(mode),
                label=mode,
            )
            axes[1, i].plot(
                m["t"],
                arm["joint_error"] * 1000.0,
                lw=1.1,
                color=colors.get(mode),
                label=mode,
            )
    for i, name in enumerate(ARM_NAMES):
        axes[0, i].set_title("%s TCP error [mm]" % name)
        axes[1, i].set_ylabel("joint error [mrad]" if i == 0 else "")
        axes[1, i].set_xlabel("time [s]")
    axes[0, 0].set_ylabel("TCP error [mm]")
    for ax in axes.ravel():
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle("dual-arm ball tracking: MIR reference mode comparison")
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
        help="run ruckig / fast / optimize on the same pair of ball signals",
    )
    parser.add_argument("--no-cbf", action="store_true")
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--duration", type=float, default=DURATION_S)
    args = parser.parse_args()
    common.PLOT = not args.no_plot

    use_cbf = not args.no_cbf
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
            logs[mode] = run(use_cbf, args.duration, mode)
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
