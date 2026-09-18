#!/usr/bin/env python3
"""Shared machinery for the dual-arm P2P demo (`dual_arm.py`).

  * `make_arm` / `make_dual_arm12` – one 6-axis instance or one unified 12-axis
    instance on the `assets/dual_demo` scene, same CBF and window settings;
  * `SPEED_SCALE` – one knob: scale C12A URDF v/a/j after load, before
    configure. MIR `speed_scale` stays 1.0 so the window uses the same box;
  * `measure_clearance` – arm-arm clearance through a CBF-enabled instance;
  * `Arm` / `Runner` – the per-arm Track coordinator for `--mode 6d`: MIR
    windows, latest-only mailbox, event-driven re-planning, partner pose
    refreshed once per window;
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
# Track trip and caller replan share this: error above it is "nominal not
# executable". Fallback replan covers the same event if the runtime trips first.
DEVIATION_BUDGET_RAD = 0.01
REPLAN_SLACK_M = 2.0 * mim.constants.BARRIER_HOLD_M
REPLAN_MIN_GAP = 1
# One speed knob: scale C12A URDF v/a/j after the model load. QP, limiter,
# SGR, Track and MIR all share that box. MIR speed_scale stays 1.0 — no
# second time dilation on top of the already-scaled limits.
SPEED_SCALE = 1
HOLD_SECONDS = 0.6
SETTLE_RAD = 0.02
SETTLE_VEL = 0.05

AXES = mim.constants.NUM_ARM_AXES
STATE_NAMES = {
    int(mim.ExecutionState.FOLLOWING): "Following",
    int(mim.ExecutionState.DEVIATING): "Deviating",
    int(mim.ExecutionState.FALLBACK_BRAKING): "FallbackBraking",
    int(mim.ExecutionState.HELD): "Held",
}

DEFAULT_HOME = [0.0, 0.6, -1.2, 0.0, 0.6, 0.0]


# --------------------------------------------------------------------------- #
# Instances
# --------------------------------------------------------------------------- #


def base_config(
    cbf: bool,
    track: bool = False,
    *,
    max_rows: int = 16,
    deviation_budget_rad: float | None = None,
    safe_distance_m: float = SAFE_DISTANCE_M,
) -> mim.MicroiMPCConfig:
    cfg = mim.MicroiMPCConfig()
    cfg.control_period = DT
    cfg.mpc.dt = DT
    cfg.mpc.horizon = HORIZON
    if track:
        cfg.reference_policy = mim.ReferencePolicy.TRACK
        cfg.track.enabled = True
        cfg.track.deviation_budget_rad = (
            DEVIATION_BUDGET_RAD
            if deviation_budget_rad is None
            else deviation_budget_rad
        )
        # Precomputed windows stay valid until walked out; age is not a fault.
        cfg.track.stale_after_s = 0.0
        cfg.track.verify_backup = True
        cfg.track.backup_dt = DT
    cfg.cbf.enabled = cbf
    cfg.cbf.max_rows = max_rows
    cfg.cbf.scp_iterations = 1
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
    track: bool = True,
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
    mpc.configure(base_config(cbf, track, safe_distance_m=safe_distance_m))
    mpc.load_scene(str(scene), controlled_arm_index=index)
    mpc.reset(home)
    return mpc


def make_dual_arm12(
    cbf: bool,
    track: bool = False,
    *,
    scene: Path = SCENE,
    urdf: Path = ARM_URDF,
    speed_scale: float | None = None,
) -> mim.MicroiMPC:
    """One unified 12-axis instance driving both arms in a single QP."""
    mpc = mim.MicroiMPC()
    mpc.load_dual_arm_model(str(urdf), str(urdf))
    apply_speed_scale(mpc, speed_scale)
    mpc.configure(base_config(cbf, track, max_rows=24))
    mpc.load_scene(str(scene), drive_all_arms=True)
    mpc.reset(DEFAULT_HOME + DEFAULT_HOME)
    return mpc


def make_source(
    mpc: mim.MicroiMPC,
    speed_scale: float = 1.0,
    hold_seconds: float | None = None,
) -> mim.MirNominalSource:
    """MIR windows on the already-scaled URDF box; default speed_scale is 1.0."""
    cfg = mim.MirNominalSourceConfig()
    cfg.dt = DT
    cfg.speed_scale = speed_scale
    cfg.hold_seconds = HOLD_SECONDS if hold_seconds is None else hold_seconds
    return mim.MirNominalSource(mpc.joint_limit(), cfg)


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
    """One Track instance plus its slow-side MIR window source."""

    def __init__(
        self,
        index: int,
        cbf: bool,
        speed_scale: float | None = None,
        home: list[float] = DEFAULT_HOME,
        safe_distance_m: float = SAFE_DISTANCE_M,
        hold_seconds: float | None = None,
    ) -> None:
        self.index = index
        self.home = list(home)
        self.mpc = make_arm(index, cbf, speed_scale=speed_scale, safe_distance_m=safe_distance_m)
        self.source = make_source(self.mpc, hold_seconds=hold_seconds)
        self.sequence = 0
        self.ref_positions = np.zeros((0, AXES))
        self.ref_epoch = 0
        self.replans: list[tuple[int, str]] = []
        self.last_replan_pack = -REPLAN_MIN_GAP
        self.want_new_window = False
        self.last_result = None
        self.backup_failures = 0
        self.first_backup_message = ""

    def plan_and_submit(self, goal: list[float], pack: int, reason: str) -> bool:
        self.sequence += 1
        window = self.source.plan_to_goal(
            self.mpc.command_position(),
            self.mpc.command_velocity(),
            self.mpc.command_acceleration(),
            goal,
            self.sequence,
        )
        submitted = self.mpc.submit_track_reference(window)
        if submitted != int(mim.ReferenceRejectReason.NONE):
            print(
                "arm %d window rejected: %s"
                % (self.index, mim.ReferenceRejectReason(submitted)),
                file=sys.stderr,
            )
            return False
        self.ref_positions = np.asarray(
            [np.asarray(state.position) for state in window.samples]
        )
        self.ref_epoch = pack
        self.replans.append((pack, reason))
        self.last_replan_pack = pack
        return True

    def want_replan(self) -> str:
        if self.want_new_window:
            return "goal"
        result = self.last_result
        if result is None:
            return "first"
        if result.execution_state in (
            mim.ExecutionState.FALLBACK_BRAKING,
            mim.ExecutionState.HELD,
        ):
            return "fallback"
        if result.max_slack >= REPLAN_SLACK_M:
            return "slack"
        if result.nominal_error_rad >= DEVIATION_BUDGET_RAD:
            return "deviation"
        return ""


class Runner:
    """Two independent 6-axis instances coordinated from the caller side.

    `slack_stop_m` opts into the documented stop line: when the QP buys that
    much predicted slack the runner stops re-planning that arm (a deadlock
    push should not keep feeding windows). None keeps the 0.3.0 policy of
    treating a slack raise as a re-plan trigger.
    """

    def __init__(
        self,
        cbf: bool,
        speed_scale: float | None = None,
        home: list[float] = DEFAULT_HOME,
        slack_stop_m: float | None = None,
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
            "states": [[], []],
            "slack": [[], []],
            "nominal_error": [[], []],
            "backup": [[], []],
            "solve_ms": [],
        }
        self.phase_marks: list[tuple[int, str]] = []
        self.pack = 0
        self.slack_stop_m = slack_stop_m
        self.blocked = False

    def set_goal(self, arm: int, goal: list[float]) -> None:
        self.goals[arm] = list(goal)
        self.arms[arm].want_new_window = True

    def hold(self, arm: int) -> None:
        self.set_goal(arm, list(self.home))

    def converged(self, arm: int) -> bool:
        return settled(self.arms[arm].mpc, self.goals[arm])

    def step(self, packets: int, label: str, stop_when_converged: bool = False) -> None:
        self.phase_marks.append((self.pack, label))
        for _ in range(packets):
            # Event-driven re-plan: fresh MIR window from the actual command
            # state only when Track reports the current nominal is not
            # executable (or a phase goal changed).
            for i, arm in enumerate(self.arms):
                if self.converged(i):
                    arm.want_new_window = False
                    continue
                reason = arm.want_replan()
                if not reason:
                    continue
                if (
                    reason == "slack"
                    and self.slack_stop_m is not None
                    and arm.last_result.max_slack >= self.slack_stop_m
                ):
                    self.blocked = True
                    continue
                if (
                    reason != "goal"
                    and self.pack - arm.last_replan_pack < REPLAN_MIN_GAP
                ):
                    continue
                if arm.plan_and_submit(self.goals[i], self.pack, reason):
                    arm.want_new_window = False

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
                if not results[i].backup_valid:
                    arm.backup_failures += 1
                    if not arm.first_backup_message:
                        arm.first_backup_message = results[i].backup_message
                self.log["q"][i].append(np.asarray(arm.mpc.command_position()))
                self.log["v"][i].append(np.asarray(arm.mpc.command_velocity()))
                self.log["states"][i].append(int(results[i].execution_state))
                self.log["slack"][i].append(results[i].max_slack)
                self.log["nominal_error"][i].append(results[i].nominal_error_rad)
                self.log["backup"][i].append(results[i].backup_valid)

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
    """Split a (N, 12) command stream into two 6-axis `--track` CSVs."""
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


# The demo script flips this to False for --no-plot.
PLOT = True
