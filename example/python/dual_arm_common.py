#!/usr/bin/env python3
"""Shared machinery for the dual-arm P2P demo (`dual_arm.py`).

  * `make_arm` / `make_dual_arm12` – one 6-axis instance or one unified 12-axis
    instance on the `assets/dual_demo` scene, same CBF and window settings;
  * `SPEED_SCALE` – one knob: scale C12A URDF v/a/j after load, before
    configure. MIR `speed_scale` stays 1.0 so the window uses the same box;
  * `measure_clearance` – arm-arm clearance through a CBF-enabled instance;
  * `Arm` / `Runner` – the per-arm PSF runners for `--mode 6d`: each instance
     generates its MIR reference synchronously, partner pose refreshed once per window;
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
SAFE_DISTANCE_M = 0.05
# Build barrier rows at 0.5 m, not 0.25 m: the row carries the brake-aware
# margin v_n^2 / (2 * a_n), so the activation radius must leave room for the
# stopping distance, or the first active window is born violated and the QP
# can only relax the soft CBF constraint (163 mm at 0.25 m in the full-speed
# crossing).
ACTIVATION_M = 0.5
# One speed knob: scale C12A URDF v/a/j after the model load. QP, limiter,
# SGR, Track and MIR all share that box. MIR speed_scale stays 1.0 — no
# second time dilation on top of the already-scaled limits.
SPEED_SCALE = 1.0
SETTLE_RAD = 0.02
SETTLE_VEL = 0.05
# Same CBF row budget as example/python/realtime.py --strategy psf.
MAX_ROWS_PER_GROUP = 4
CBF_MAX_ROWS = 24

AXES = len(mim.constants.DEFAULT_C12A_PARK)

# Reference the fast layer tracks. regulate = SGR rest setpoint (set_goal).
# Internal MIR uses direct Ruckig, Fast, Optimized or Predictive (Kalman).
# look_ahead_time and adaptive_horizon stay at the library defaults.
REFERENCES = ("regulate", "direct", "optimize-fast", "optimize", "predictive")
BACKENDS = ("osqp", "clarabel", "piqp")

DEFAULT_HOME = [0.0, 0.6, -1.2, 0.0, 0.6, 0.0]


# --------------------------------------------------------------------------- #
# Instances
# --------------------------------------------------------------------------- #


def apply_reference(cfg: mim.MicroiMPCConfig, reference: str) -> None:
    """Select Regulate or an internal MIR tracking mode. Call before configure()."""
    modes = {
        "direct": mim.MirTrackingMode.DIRECT,
        "optimize-fast": mim.MirTrackingMode.PREDICTIVE_FAST,
        "optimize": mim.MirTrackingMode.PREDICTIVE_OPTIMIZED,
        "predictive": mim.MirTrackingMode.PREDICTIVE,
    }
    if reference == "regulate":
        cfg.reference_strategy = mim.ReferenceStrategy.REGULATE
        return
    mode = modes.get(reference)
    if mode is None:
        raise ValueError(
            "unknown reference %r; choose from %s" % (reference, ", ".join(REFERENCES))
        )
    cfg.reference_strategy = mim.ReferenceStrategy.MIR
    cfg.mir.mode = mode


def apply_backend(cfg: mim.MicroiMPCConfig, backend: str) -> None:
    """Select the QP backend; both are always compiled in."""
    if backend == "osqp":
        cfg.mpc.qp_backend = mim.QpBackend.OSQP
        return
    if backend == "clarabel":
        cfg.mpc.qp_backend = mim.QpBackend.CLARABEL
        return
    if backend == "piqp":
        cfg.mpc.qp_backend = mim.QpBackend.PIQP
        return
    raise ValueError(
        "unknown backend %r; choose from %s" % (backend, ", ".join(BACKENDS))
    )


def base_config(
    cbf: bool,
    mir: bool = False,
    *,
    max_rows: int = CBF_MAX_ROWS,
    safe_distance_m: float = SAFE_DISTANCE_M,
    reference: str | None = None,
    backend: str = "piqp",
    eps_abs: float | None = None,
    eps_rel: float | None = None,
) -> mim.MicroiMPCConfig:
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = DT
    cfg.mpc.dt = DT
    cfg.mpc.horizon = HORIZON
    if reference is not None:
        apply_reference(cfg, reference)
    elif mir:
        cfg.reference_strategy = mim.ReferenceStrategy.REGULATE
    apply_backend(cfg, backend)
    cfg.cbf.enabled = cbf
    cfg.cbf.max_rows = max_rows
    cfg.mpc.weight_tracking = 10.0
    cfg.mpc.weight_track_velocity = 5.0
    cfg.mpc.weight_track_acceleration = 1.0
    cfg.mpc.weight_track_jerk = 0.1
    cfg.mpc.solver_eps_abs = 1e-6
    cfg.mpc.solver_eps_rel = 1e-6
    if eps_abs is not None:
        cfg.mpc.solver_eps_abs = eps_abs
    if eps_rel is not None:
        cfg.mpc.solver_eps_rel = eps_rel
    cfg.mpc.max_solver_iterations = 200
    cfg.mpc.polish = False
    cfg.cbf.slack.weight_quadratic = 1e6
    cfg.cbf.slack.weight_linear = 1e3
    cfg.cbf.soft_min_temperature_m = 0.0
    cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
    cfg.cbf.enable_external_motion = False
    cfg.cbf.constrained_step_stride = 4
    cfg.cbf.scp_iterations = 1
    cfg.cbf.decay.gamma = 0.05
    cfg.collision.activation_distance_m = ACTIVATION_M
    cfg.collision.safe_distance_m = safe_distance_m
    cfg.collision.max_rows = max_rows
    cfg.collision.max_rows_per_group = MAX_ROWS_PER_GROUP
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
    reference: str | None = None,
    backend: str = "piqp",
    eps_abs: float | None = None,
    eps_rel: float | None = None,
) -> mim.MicroiMPC:
    """One 6-axis instance driving arm `index` of the dual scene."""
    mpc = mim.MicroiMPC()
    mpc.load_robot_model(str(urdf))
    apply_speed_scale(mpc, speed_scale)
    mpc.configure(
        base_config(
            cbf,
            mir,
            safe_distance_m=safe_distance_m,
            reference=reference,
            backend=backend,
            eps_abs=eps_abs,
            eps_rel=eps_rel,
        )
    )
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
    reference: str | None = None,
    backend: str = "piqp",
    eps_abs: float | None = None,
    eps_rel: float | None = None,
) -> mim.MicroiMPC:
    """One unified 12-axis instance driving both arms in a single QP."""
    mpc = mim.MicroiMPC()
    mpc.load_dual_arm_model(str(urdf), str(urdf))
    apply_speed_scale(mpc, speed_scale)
    mpc.configure(
        base_config(cbf, mir, max_rows=24, reference=reference, backend=backend)
    )
    mpc.load_scene(str(scene), drive_all_arms=True)
    mpc.reset(DEFAULT_HOME + DEFAULT_HOME)
    return mpc


def measure_clearance(measurer: mim.MicroiMPC, q_left, q_right):
    """True min distance and pair identity for (left, right) commands."""
    measurer.set_external_robot_joints(
        1, np.asarray(q_right)[:AXES].tolist(), [0.0] * AXES
    )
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
        reference: str | None = None,
        backend: str = "piqp",
    ) -> None:
        self.index = index
        self.home = list(home)
        self.mpc = make_arm(
            index,
            cbf,
            mir=False,
            speed_scale=speed_scale,
            safe_distance_m=safe_distance_m,
            reference=reference,
            backend=backend,
        )
        self.last_result = None


class Runner:
    """Two independent 6-axis PSF instances using internal MIR target workers."""

    def __init__(
        self,
        cbf: bool,
        speed_scale: float | None = None,
        home: list[float] = DEFAULT_HOME,
        reference: str | None = None,
        backend: str = "piqp",
    ) -> None:
        self.home = list(home)
        self.reference = reference
        self.backend = backend
        self.arms = [
            Arm(0, cbf, speed_scale, home, reference=reference, backend=backend),
            Arm(1, cbf, speed_scale, home, reference=reference, backend=backend),
        ]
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
        # set_goal is update_target when the instance was configured for MIR.
        self.arms[arm].mpc.set_goal(goal)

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
            v_before = [self.arms[i].mpc.command_velocity() for i in range(2)]
            for i in range(2):
                self.arms[i].mpc.set_external_robot_joints(
                    1 - i, q_before[1 - i].tolist(), v_before[1 - i]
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
