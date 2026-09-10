#!/usr/bin/env python3
"""MIM dynamic-obstacle avoidance with synchronized MORA playback.

Runs the realtime path dry (RealtimeLoop + RecordingTransport, no sockets)
with CBF on, and shuttles one to four synthetic MORA boxes or spheres between
explicit world-frame endpoints while the arm regulates to a joint goal.

The robot and obstacle both move while MIM computes the real CBF command. After
the dry run, the sent command and obstacle frames are replayed together in the
MORA OSG viewer. The answer also shows up in the diagnostics:
  - min_barrier_h dips exactly when the obstacle crosses the arm,
  - the closest pair flips to "dyn_box|..." during those windows,
  - slack stays bounded and the command bends away, then resumes.

Usage:
  pip install -e .
    python3 example/python/dynamic_obstacle_cbf.py [--shape box|sphere]
                                                [--obstacles 1..4] [--no-viz]

The MORA viewer opens in manual indexed-track mode: Left/Right steps one
synchronized robot/obstacle frame; Up/Down switches tracks.

Knobs are the uppercase block below. Joint 2 is raised and joint 3 lowered
slightly from the old elbow-down pose; the wrist lands near
(1.10, 0.28, 0.50) m and the obstacle passes beside it along y.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import subprocess
from pathlib import Path

import microi_mpc as mim

# --- edit these ---
SHAPE = "sphere"  # "box" or "sphere"
BOX_SIDE = [0.12, 0.12, 0.12]  # full side lengths [m] for the box
SPHERE_RADIUS = 0.15  # [m] for the sphere
OBSTACLE_TRAJECTORIES = (
    ("dyn_obstacle_1", (0.901, 0.30, 0.803), (1.30, -0.15, 0.03)),
    ("dyn_obstacle_2", (0.901, 0.52, 0.803), (1.30, 0.07, 0.03)),
    ("dyn_obstacle_3", (0.901, 0.08, 0.803), (1.30, -0.37, 0.03)),
    ("dyn_obstacle_4", (0.901, 0.30, 1.023), (1.30, -0.15, 0.25)),
)
OBSTACLE_COUNT = 4
SHUTTLE_PERIOD_S = 8.0  # one round trip
FRAME_HZ = 20.0
MAX_S = 16.0
SPEED = 0.4  # limit scaling, same knob as regulate_realtime.py
SAFE = 0.05  # CBF air gap [m]
START = [0.2, 1.5, -0.9, 0.0, 0.0, 0.0]  # initial command joints [rad]
GOAL = [0.0, 1.0, -0.9, 2.0, -1.0, 1.0]  # target command joints [rad]
PLOT = True
VIZ = True
# --- end knobs ---

POINTS = 32
PLAN_DT = 0.001 * POINTS
VIZ_DT = PLAN_DT


def scale_limits(limit, speed: float):
    import numpy as np

    limit.velocity_max = np.asarray(limit.velocity_max) * speed
    limit.acceleration_max = np.asarray(limit.acceleration_max) * speed
    limit.jerk_max = np.asarray(limit.jerk_max) * speed
    return limit


def pose_4x4(position):
    return [
        [1.0, 0.0, 0.0, position[0]],
        [0.0, 1.0, 0.0, position[1]],
        [0.0, 0.0, 1.0, position[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def line_point(t_s, obstacle_start, obstacle_goal):
    """Sinusoidal shuttle between the obstacle endpoints."""
    k = 0.5 * (1.0 - math.cos(2.0 * math.pi * t_s / SHUTTLE_PERIOD_S))
    return [
        obstacle_start[i] + (obstacle_goal[i] - obstacle_start[i]) * k for i in range(3)
    ]


def find_scene_viz():
    explicit = os.environ.get("MICROI_MPC_SCENE_VIZ")
    candidates = [
        Path(explicit) if explicit else None,
        Path(__file__).resolve().parents[2] / "build/example/microi_mpc_scene_viz",
        Path.cwd() / "build/example/microi_mpc_scene_viz",
        Path(__file__).resolve().parents[2] / "build-viz/example/microi_mpc_scene_viz",
        Path.cwd() / "build-viz/example/microi_mpc_scene_viz",
    ]
    return next(
        (path for path in candidates if path is not None and path.is_file()), None
    )


def write_mora_replay(bus, recorded_frames):
    import numpy as np

    sent = np.asarray(bus.sent_positions(), dtype=float)
    if sent.ndim != 2 or len(sent) < 2:
        raise RuntimeError("no command trajectory was recorded")
    indices = list(range(0, len(sent), POINTS))
    if indices[-1] != len(sent) - 1:
        indices.append(len(sent) - 1)

    out = Path(__file__).parent / "output"
    out.mkdir(parents=True, exist_ok=True)
    command_path = out / "dynamic_obstacle_cbf_command.csv"
    frame_path = out / "dynamic_obstacle_cbf_frames.csv"
    np.savetxt(command_path, sent[indices], delimiter=",")

    with frame_path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["# sequence", "time_s", "object_name", "m00..m33"])
        for sequence, frame_time_s, poses in recorded_frames:
            for obstacle_id, position in poses:
                matrix = pose_4x4(position)
                writer.writerow(
                    [sequence, f"{frame_time_s:.9f}", f"dyn/{obstacle_id}"]
                    + [
                        f"{matrix[row][column]:.9g}"
                        for row in range(4)
                        for column in range(4)
                    ]
                )
    print(
        f"wrote {command_path} ({len(indices)} MORA samples at {VIZ_DT * 1000:.0f} ms)"
    )
    print(f"wrote {frame_path} ({len(recorded_frames)} dynamic frames)")
    return command_path, frame_path


def launch_mora_replay(scene, shape, command_path, frame_path):
    binary = find_scene_viz()
    if binary is None:
        raise RuntimeError(
            "microi_mpc_scene_viz not found in build/example (set "
            "MICROI_MPC_SCENE_VIZ or build with -DMICROI_MPC_BUILD_VIZ=ON)"
        )
    # The viewer must draw the same size the CBF saw, or the picture lies.
    size = (
        str(SPHERE_RADIUS) if shape == "sphere" else ",".join(str(s) for s in BOX_SIDE)
    )
    command = [
        str(binary),
        scene,
        "--path",
        str(command_path),
        "--no-decimate",
        "--dynamic",
        str(frame_path),
        "--dynamic-shape",
        shape,
        "--dynamic-size",
        size,
        "--safe",
        str(SAFE),
    ]
    print("opening synchronized MORA indexed track")
    print("  Left/Right: step one synchronized frame")
    print("  " + " ".join(command))
    return subprocess.call(command)


def main() -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--shape", default=SHAPE, choices=["box", "sphere"])
    parser.add_argument("--duration", type=float, default=MAX_S)
    parser.add_argument(
        "--obstacles",
        type=int,
        choices=range(1, len(OBSTACLE_TRAJECTORIES) + 1),
        default=OBSTACLE_COUNT,
    )
    parser.add_argument("--no-viz", action="store_true")
    args = parser.parse_args()
    if args.duration <= 0.0:
        parser.error("--duration must be positive")
    shape = args.shape
    obstacle_specs = OBSTACLE_TRAJECTORIES[: args.obstacles]

    scene = mim.resolve_scene_dir()
    if not scene:
        raise SystemExit("edit config/scene.local.json")

    stream = mim.MicroiMPC()
    stream.set_joint_limit(scale_limits(mim.get_jbt_c12a_default_limits(), SPEED))
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = PLAN_DT
    cfg.mpc.dt = PLAN_DT
    cfg.mpc.horizon = 16
    cfg.mpc.weight_tracking = 100.0
    cfg.mpc.weight_jerk = 0.5
    cfg.mpc.polish = False

    cfg.cbf.enabled = True
    cfg.cbf.slack_weight_quadratic = 1.0e6
    cfg.collision.safe_distance_m = SAFE
    cfg.collision.witness_hysteresis_m = 0.005
    stream.configure(cfg)
    stream.load_scene(scene)

    for obstacle_id, start, goal in obstacle_specs:
        if shape == "box":
            stream.add_dynamic_box(obstacle_id, BOX_SIDE, start)
            shape_description = f"box {BOX_SIDE} m"
        else:
            stream.add_dynamic_sphere(obstacle_id, SPHERE_RADIUS, start)
            shape_description = f"sphere r={SPHERE_RADIUS} m"
        print(f"added MORA {shape_description}: {obstacle_id}")
        print(f"  START [m]: {start}")
        print(f"  GOAL  [m]: {goal}")

    stream.reset(START)
    stream.set_goal(GOAL)
    print(f"robot START [rad]: {START}")
    print(f"robot GOAL  [rad]: {GOAL}")

    rows = []  # (t, h_mm, slack_mm, pair, dyn_closest)
    recorded_frames = []
    frame_period_s = 1.0 / FRAME_HZ
    next_frame_time_s = 0.0
    frame_sequence = 0

    def submit_frame(frame_time_s):
        nonlocal frame_sequence
        poses = [
            (obstacle_id, line_point(frame_time_s, start, goal))
            for obstacle_id, start, goal in obstacle_specs
        ]
        frame_sequence += 1
        reason = stream.submit_dynamic_obstacle_frame(
            frame_sequence,
            [(obstacle_id, pose_4x4(position)) for obstacle_id, position in poses],
        )
        if reason != 0:
            print(f"frame {frame_sequence} rejected: reason {reason}")
        else:
            recorded_frames.append((frame_sequence, frame_time_s, poses))

    submit_frame(next_frame_time_s)
    next_frame_time_s += frame_period_s

    def on_segment(d):
        nonlocal next_frame_time_s
        rows.append(
            (
                d.last_time_s,
                d.min_barrier_h * 1000.0 if d.min_barrier_h < 1e29 else float("nan"),
                d.max_slack * 1000.0,
                d.closest_pair,
                any(
                    obstacle_id in d.closest_pair
                    for obstacle_id, _, _ in obstacle_specs
                ),
            )
        )
        while d.last_time_s + 1.0e-9 >= next_frame_time_s:
            submit_frame(next_frame_time_s)
            next_frame_time_s += frame_period_s

    loop = mim.RealtimeLoopConfig()
    loop.points_per_segment = POINTS
    loop.sample_period_s = 0.001
    loop.period_s = PLAN_DT
    loop.max_duration_s = args.duration
    loop.sleep = False
    loop.limit_margin = 2.0  # 必须 >= 1

    loop.use_feedback = False
    loop.check_settle = False  # the obstacle keeps the arm busy
    loop.segment_wall_budget_s = 1.0  # offline recorder has no cabinet queue to starve
    loop.cbf_check_stride = 4  # per-window barrier telemetry
    loop.on_segment = on_segment

    bus = mim.RecordingTransport()
    result = mim.RealtimeLoop().run(stream, bus, loop)

    diag = stream.dynamic_obstacle_diagnostics()
    print(
        f"loop: settled={result.settled}  windows={len(rows)}  frames applied={diag['applied']}"
    )
    dyn_windows = sum(1 for r in rows if r[4])
    finite_rows = [row for row in rows if row[1] == row[1]]
    worst = min(finite_rows, key=lambda row: row[1], default=None)
    h_min = worst[1] if worst is not None else float("nan")
    slack_max = max((r[2] for r in rows), default=0.0)
    print(f"obstacle was the closest pair in {dyn_windows}/{len(rows)} windows")
    print(f"min barrier h {h_min:+.2f} mm   max slack {slack_max:.2f} mm")
    if worst is not None:
        print(f"worst pair: {worst[3]}")
    dynamic_rows = [row for row in finite_rows if row[4]]
    static_rows = [row for row in finite_rows if not row[4]]
    if dynamic_rows:
        print(f"dynamic-pair min h {min(row[1] for row in dynamic_rows):+.2f} mm")
    if static_rows:
        print(f"other-pair min h {min(row[1] for row in static_rows):+.2f} mm")
    if dyn_windows == 0:
        print("the arm never saw the obstacle: adjust OBSTACLE_TRAJECTORIES or GOAL")

    if PLOT and rows:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        t = [r[0] for r in rows]
        h = [r[1] for r in rows]
        fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
        ax[0].plot(t, h, ".-", markersize=3, label="min barrier h (window)")
        ax[0].axhline(0.0, color="k", lw=0.6)
        ax[0].axhline(
            SAFE * 1000, color="gray", ls="--", lw=0.8, label=f"safe {SAFE*1000:.0f} mm"
        )
        dyn_t = [r[0] for r in rows if r[4]]
        ax[0].scatter(
            dyn_t,
            [0.0] * len(dyn_t),
            marker="v",
            color="r",
            s=8,
            label="dynamic obstacle is closest pair",
        )
        ax[0].set_ylabel("h [mm]")
        ax[0].legend(fontsize=8)
        ax[1].plot(
            [r[0] for r in rows],
            [r[2] for r in rows],
            ".-",
            markersize=3,
            label="max slack",
        )
        ax[1].set_ylabel("slack [mm]")
        ax[1].set_xlabel("t [s]")
        ax[1].legend(fontsize=8)
        out = Path(__file__).parent / "output" / "dynamic_obstacle_cbf.png"
        out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(str(out), dpi=110)
        print(f"wrote {out}")

    command_path, frame_path = write_mora_replay(bus, recorded_frames)
    if VIZ and not args.no_viz:
        return launch_mora_replay(scene, shape, command_path, frame_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
