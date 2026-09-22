#!/usr/bin/env python3
"""Shared machinery for the dual-arm P2P demo (`dual_arm.py`).

  * `make_arm` / `make_dual_arm12` – one 6-axis instance or one unified 12-axis
    instance on the `assets/dual_demo` scene, same CBF and window settings;
  * `SPEED_SCALE` – one knob: scale C12A URDF v/a/j after load, before
    configure. MIR `speed_scale` stays 1.0 so the window uses the same box;
  * `measure_clearance` – arm-arm clearance through a CBF-enabled instance;
  * `Arm` / `Runner` – the per-arm PSF runners for `--mode 6d`: each instance
    owns its MIR target worker, partner pose refreshed once per window;
  * `write_two_track_csv` / `launch_track_replay` – split a 12-D command into
    two 6-axis tracks and open the MORA OSG replay.

Constants live here; the scenario points stay in the demo script.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np

import microi_mpc as mim

from mim_demo import find_scene_viz

REPO = Path(__file__).resolve().parents[2]
SCENE = REPO / "assets" / "dual_demo"
ARM_URDF = SCENE / "device_dual_c12a_left" / "robot_link.urdf"

DT = 0.016
HORIZON = 16  # Experimental single-window prediction; see docs/experiments.md.
SAFE_DISTANCE_M = 0.03
# Build barrier rows at 0.5 m, not 0.25 m: the row carries the brake-aware
# margin v_n^2 / (2 * a_n), so the activation radius must leave room for the
# stopping distance, or the first active window is born violated and the QP
# can only buy slack (163 mm at 0.25 m on the full-speed crossing).
ACTIVATION_M = 0.5
# One speed knob: scale C12A URDF v/a/j after the model load. QP, limiter,
# SGR, Track and MIR all share that box. MIR speed_scale stays 1.0 — no
# second time dilation on top of the already-scaled limits.
SPEED_SCALE = 0.4
SETTLE_RAD = 0.02
SETTLE_VEL = 0.05

AXES = mim.constants.NUM_ARM_AXES

DEFAULT_HOME = [0.0, 0.6, -1.2, 0.0, 0.6, 0.0]


# --------------------------------------------------------------------------- #
# Instances
# --------------------------------------------------------------------------- #


def base_config(
    cbf: bool,
    mir: bool = False,
    *,
    max_rows: int = 16,
    safe_distance_m: float = SAFE_DISTANCE_M,
) -> mim.MicroiMPCConfig:
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = DT
    cfg.mpc.dt = DT
    cfg.mpc.horizon = HORIZON
    if mir:
        cfg.reference_strategy = mim.ReferenceStrategy.MIR
    cfg.cbf.enabled = cbf
    cfg.cbf.max_rows = max_rows
    cfg.cbf.scp_iterations = 2
    cfg.mpc.max_solver_iterations = 2000
    cfg.collision.activation_distance_m = ACTIVATION_M
    cfg.collision.safe_distance_m = safe_distance_m
    # Keep self-collision protection on the library default self radius (5 cm;
    # the folded home pose already runs at 1.7 cm, so self rows are live from
    # the start but stay well clear of the 1 mm self air gap).
    cfg.collision.include_self_collision = True
    return cfg


def apply_speed_scale(mpc: mim.MicroiMPC, speed: float | None = None) -> None:
    """Scale loaded URDF v/a/j on every axis. Call after load_*, before configure()."""
    if speed is None:
        speed = SPEED_SCALE
    if speed == 1.0:
        return
    lim = mpc.joint_limit()
    n = int(lim.dof)
    for name in ("velocity_max", "acceleration_max", "jerk_max"):
        values = np.asarray(getattr(lim, name), dtype=float)
        values[:n] *= speed
        setattr(lim, name, values.tolist())
    mpc.set_joint_limit(lim)


def make_arm(
    index: int,
    cbf: bool,
    mir: bool = False,
    *,
    scene: Path = SCENE,
    urdf: Path = ARM_URDF,
    home: list[float] = DEFAULT_HOME,
    speed_scale: float | None = None,
    safe_distance_m: float = SAFE_DISTANCE_M,
) -> mim.MicroiMPC:
    """One 6-axis instance driving arm `index` of the dual scene."""
    mpc = mim.MicroiMPC()
    mpc.load_robot_model(str(urdf))
    apply_speed_scale(mpc, speed_scale)
    mpc.configure(base_config(cbf, mir, safe_distance_m=safe_distance_m))
    mpc.load_scene(str(scene), controlled_arm_index=index)
    mpc.reset(home)
    return mpc


def make_dual_arm12(
    cbf: bool,
    mir: bool = True,
    *,
    scene: Path = SCENE,
    urdf: Path = ARM_URDF,
    speed_scale: float | None = None,
) -> mim.MicroiMPC:
    """One unified 12-axis instance driving both arms in a single QP."""
    mpc = mim.MicroiMPC()
    mpc.load_dual_arm_model(str(urdf), str(urdf))
    apply_speed_scale(mpc, speed_scale)
    mpc.configure(base_config(cbf, mir, max_rows=24))
    mpc.load_scene(str(scene), drive_all_arms=True)
    mpc.reset(DEFAULT_HOME + DEFAULT_HOME)
    return mpc


def measure_clearance(measurer: mim.MicroiMPC, q_left, q_right):
    """True min distance and pair identity for (left, right) commands."""
    measurer.set_external_robot_joints(1, np.asarray(q_right)[:AXES].tolist())
    c = measurer.barrier_clearance_at(np.asarray(q_left)[:AXES].tolist())
    return c.signed_distance_m, c.closest_pair


def settled(mpc: mim.MicroiMPC, goal) -> bool:
    q = np.asarray(mpc.command_position())[: len(goal)]
    v = np.asarray(mpc.command_velocity())[: len(goal)]
    return bool(
        np.max(np.abs(q - np.asarray(goal))) < SETTLE_RAD
        and np.max(np.abs(v)) < SETTLE_VEL
    )


# --------------------------------------------------------------------------- #
# Per-arm Track coordinator
# --------------------------------------------------------------------------- #


class Arm:
    """One PSF instance with an internally owned MIR target worker."""

    def __init__(
        self,
        index: int,
        cbf: bool,
        speed_scale: float | None = None,
        home: list[float] = DEFAULT_HOME,
        safe_distance_m: float = SAFE_DISTANCE_M,
    ) -> None:
        self.index = index
        self.home = list(home)
        self.mpc = make_arm(
            index,
            cbf,
            mir=True,
            speed_scale=speed_scale,
            safe_distance_m=safe_distance_m,
        )
        self.last_result = None


class Runner:
    """Two independent 6-axis PSF instances using internal MIR target workers."""

    def __init__(
        self,
        cbf: bool,
        speed_scale: float | None = None,
        home: list[float] = DEFAULT_HOME,
    ) -> None:
        self.home = list(home)
        self.arms = [Arm(0, cbf, speed_scale, home), Arm(1, cbf, speed_scale, home)]
        # A second instance used only to measure arm-arm clearance, so the
        # comparison run can measure even with the control CBF switched off.
        self.measurer = make_arm(0, True, home=home, speed_scale=speed_scale)
        self.goals = [list(home), list(home)]
        self.log = {
            "t": [],
            "q": [[], []],
            "v": [[], []],
            "clearance": [],
            "pair": [],
            "cbf": [[], []],
            "slack": [[], []],
            "nominal_error": [[], []],
            "solve_ms": [],
        }
        self.phase_marks: list[tuple[int, str]] = []
        self.pack = 0

    def set_goal(self, arm: int, goal: list[float]) -> None:
        self.goals[arm] = list(goal)
        self.arms[arm].mpc.update_target(goal)

    def hold(self, arm: int) -> None:
        self.set_goal(arm, list(self.home))

    def converged(self, arm: int) -> bool:
        return settled(self.arms[arm].mpc, self.goals[arm])

    def step(self, packets: int, label: str, stop_when_converged: bool = False) -> None:
        self.phase_marks.append((self.pack, label))
        for _ in range(packets):
            # Push the partner's current command into each collision query
            # before solving, then step both instances on the same window.
            q_before = [
                np.asarray(self.arms[i].mpc.command_position()) for i in range(2)
            ]
            for i in range(2):
                self.arms[i].mpc.set_external_robot_joints(
                    1 - i, q_before[1 - i].tolist()
                )
            results = [self.arms[i].mpc.compute_step() for i in range(2)]

            self.log["solve_ms"].append(
                results[0].solve_time_ms + results[1].solve_time_ms
            )
            for i in range(2):
                arm = self.arms[i]
                arm.last_result = results[i]
                self.log["q"][i].append(np.asarray(arm.mpc.command_position()))
                self.log["v"][i].append(np.asarray(arm.mpc.command_velocity()))
                self.log["cbf"][i].append(int(results[i].active_cbf))
                self.log["slack"][i].append(results[i].max_slack)
                self.log["nominal_error"][i].append(results[i].nominal_error_rad)

            clearance, pair = measure_clearance(
                self.measurer,
                self.arms[0].mpc.command_position(),
                self.arms[1].mpc.command_position(),
            )
            self.log["t"].append((self.pack + 1) * DT)
            self.log["clearance"].append(clearance)
            self.log["pair"].append(pair)
            self.pack += 1
            if stop_when_converged and all(self.converged(i) for i in range(2)):
                break


# --------------------------------------------------------------------------- #
# Reporting / replay
# --------------------------------------------------------------------------- #


def write_two_track_csv(q12, prefix: str) -> tuple[str, str]:
    """Split a unified command stream into two 6-axis replay CSVs."""
    out_dir = Path(prefix).parent
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for arm, name in enumerate(("left", "right")):
        path = "%s_%s.csv" % (prefix, name)
        np.savetxt(
            path,
            np.asarray(q12)[:, arm * AXES : (arm + 1) * AXES],
            delimiter=",",
            fmt="%.6f",
        )
        paths.append(path)
    return paths[0], paths[1]


def launch_track_replay(csv_left: str, csv_right: str, scene: Path = SCENE) -> int:
    binary = find_scene_viz()
    if binary is None:
        print(
            "microi_mpc_scene_viz not found; build with -DMICROI_MPC_BUILD_VIZ=ON",
            file=sys.stderr,
        )
        return 1
    command = [
        str(binary),
        str(scene),
        "--track",
        "0:%s" % csv_left,
        "--track",
        "1:%s" % csv_right,
        "--no-decimate",
        "--safe",
        str(SAFE_DISTANCE_M),
    ]
    print("opening MORA replay (Left/Right step both arms)")
    print("  " + " ".join(command))
    return subprocess.call(command)


def replay_runner(r: Runner, dump: str) -> int:
    from mim_demo import downsample_for_viz

    q, _ = downsample_for_viz(
        np.asarray(
            [
                np.concatenate([r.log["q"][0][k][:AXES], r.log["q"][1][k][:AXES]])
                for k in range(len(r.log["t"]))
            ]
        ),
        0.1,
        DT,
    )
    left, right = write_two_track_csv(q, dump)
    return launch_track_replay(left, right)


# The demo script sets this to True for --plot.
PLOT = False
