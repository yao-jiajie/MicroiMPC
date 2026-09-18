#!/usr/bin/env python3
"""Dual-arm logistics shuttle: two 6-D QPs, both arms moving at once.

Each arm runs its own 6-axis MicroiMPC and tracks MIR windows between a pick
point and a place point on the far side of the cell, so the shared cell sees
both arms moving concurrently. The architecture is the two-QP one:

  * the partner is fed to each QP as a single frozen pose
    (`set_external_robot_joints`); the caller refreshes it once per window with
    a one-window lead (q + v*dt + a*dt^2/2). Each QP therefore treats the
    partner as static geometry: exact while the partner is parked, a bounded
    approximation while it moves.
  * the stations are chosen so this is a fair fight: the synchronized straight
    legs stay clear (+75 mm), and the conflict appears when one arm arrives
    first and parks at its place while the other is still moving, so the filter
    has to bend the mover around a static partner (the nominal path grazes that
    parked pose by -4 mm).
  * a stall break is the only caller rule: if both arms stop moving short of
    their goals, one holds for a few windows and then resumes. It is a deadlock
    recovery, not a schedule.
  * the true clearance is measured by a separate CBF-enabled instance, never
    read from a QP prediction.

  The old exchange layout (places 6 cm apart, synchronized path -32 mm) is not
  usable with two independent QPs: each filter cannot predict a moving partner
  over its 256 ms horizon, and both arms penetrating was measured at every
  speed. That case needs the 12-axis unified QP.

Usage:
    python3 example/python/dual_arm_logistics.py [--legs 4] [--no-viz]
    python3 example/python/dual_arm_logistics.py --no-cbf   # collision baseline
"""

from __future__ import annotations

import argparse
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

import microi_mpc as mim

import dual_arm_common as common

# --- edit these ---
PICK = list(common.DEFAULT_HOME)
# Places measured for the two-QP contract: 113 mm apart at rest, the
# synchronized legs stay clear, and an arm parked at its place is grazed by
# -4 mm from the other arm's nominal leg, so the filter has a real detour.
PLACE = (
    [0.6, 0.6, -1.68, 0.0, 0.54, 0.0],  # left arm place
    [-0.3, 0.45, -1.32, 0.0, 0.55, 0.0],  # right arm place
)
LEGS = 4  # legs per arm; one leg is pick -> place or place -> pick
DWELL_PACKETS = 20  # rest at a point before the next leg
ARM_ARM_SAFE_M = 0.05  # deducted arm-arm gap [m]
LEAD_WINDOWS = 1.0  # partner-pose lead, in control windows
BACKOFF_PACKETS = 25  # stall break: hold this long, then resume
STALL_EPS_RAD = 5e-3
STALL_WINDOWS = 4
PACKETS = 1700
DUMP = str(Path(__file__).resolve().parent / "output" / "dual_arm_logistics")
# --- end knobs ---

AXES = common.AXES
STATE_NAMES = common.STATE_NAMES


class Log:
    def __init__(self) -> None:
        self.t: list[float] = []
        self.q: list[list[np.ndarray]] = [[], []]
        self.states: list[list[int]] = [[], []]
        self.slack: list[list[float]] = [[], []]
        self.pred_h: list[list[float]] = [[], []]
        self.backup: list[list[bool]] = [[], []]
        self.clearance: list[float] = []
        self.pair: list[str] = []
        self.solve_ms: list[float] = []
        self.replans: list[list[tuple[int, str]]] = [[], []]
        self.legs = [0, 0]
        self.backoffs = [0, 0]

    def push(self, k: int, q0, q1, steps, clearance: float, pair: str) -> None:
        self.t.append((k + 1) * common.DT)
        self.q[0].append(np.asarray(q0))
        self.q[1].append(np.asarray(q1))
        for i, step in enumerate(steps):
            self.states[i].append(int(step.execution_state))
            self.slack[i].append(step.max_slack)
            self.pred_h[i].append(float(step.min_predicted_h))
            self.backup[i].append(bool(step.backup_valid))
        self.clearance.append(clearance)
        self.pair.append(pair)
        self.solve_ms.append(sum(step.solve_time_ms for step in steps))

    def q12(self) -> np.ndarray:
        return np.column_stack(
            [np.asarray(self.q[0])[:, :AXES], np.asarray(self.q[1])[:, :AXES]]
        )


def make_measurer(speed_scale: float) -> mim.MicroiMPC:
    """Measurer with self-collision rows off: its closest pair is the arm-arm one."""
    measurer = mim.MicroiMPC()
    measurer.load_robot_model(str(common.ARM_URDF))
    common.apply_speed_scale(measurer, speed_scale)
    cfg = common.base_config(True, False)
    cfg.collision.include_self_collision = False
    measurer.configure(cfg)
    measurer.load_scene(str(common.SCENE), controlled_arm_index=0)
    measurer.reset(common.DEFAULT_HOME)
    return measurer


def run(
    legs_limit: int,
    packets: int,
    cbf: bool,
    speed_scale: float = 1.0,
    arm_arm_safe_m: float = ARM_ARM_SAFE_M,
) -> Log:
    arms = [
        common.Arm(0, cbf, speed_scale=speed_scale, safe_distance_m=arm_arm_safe_m),
        common.Arm(1, cbf, speed_scale=speed_scale, safe_distance_m=arm_arm_safe_m),
    ]
    measurer = make_measurer(speed_scale)
    origin = [list(PICK), list(PICK)]
    goals = [list(PLACE[0]), list(PLACE[1])]
    done = [False, False]
    dwell = [0, 0]
    backoff = [0, 0]
    hist = [deque(maxlen=STALL_WINDOWS), deque(maxlen=STALL_WINDOWS)]
    backoff_side = 1
    log = Log()

    for i in (0, 1):
        arms[i].plan_and_submit(goals[i], 0, "first")
        log.replans[i].append((0, "first"))

    for k in range(packets):
        if all(done):
            break
        for i in (0, 1):
            if done[i]:
                continue
            if backoff[i] > 0:
                backoff[i] -= 1
                if backoff[i] == 0:
                    arms[i].plan_and_submit(goals[i], k, "resume")
                    log.replans[i].append((k, "resume"))
                continue
            if dwell[i] > 0:
                dwell[i] -= 1
                continue
            if common.settled(arms[i].mpc, goals[i]):
                log.legs[i] += 1
                if log.legs[i] >= legs_limit:
                    done[i] = True
                    continue
                origin[i], goals[i] = list(goals[i]), list(origin[i])
                dwell[i] = DWELL_PACKETS
                arms[i].want_new_window = True
                continue
            reason = arms[i].want_replan()
            if reason and k - arms[i].last_replan_pack >= common.REPLAN_MIN_GAP:
                if arms[i].plan_and_submit(goals[i], k, reason):
                    arms[i].want_new_window = False
                    log.replans[i].append((k, reason))

        # Partner pose with a one-window lead. Each QP still treats it as a
        # frozen pose for its whole horizon; while the partner moves that is a
        # bounded approximation, which is what the extra arm-arm gap covers.
        lead = []
        for i in (0, 1):
            q = np.asarray(arms[i].mpc.command_position(), dtype=float)[:AXES]
            v = np.asarray(arms[i].mpc.command_velocity(), dtype=float)[:AXES]
            a = np.asarray(arms[i].mpc.command_acceleration(), dtype=float)[:AXES]
            t = LEAD_WINDOWS * common.DT
            lead.append((q + t * v + 0.5 * t * t * a).tolist())
        arms[0].mpc.set_external_robot_joints(1, lead[1])
        arms[1].mpc.set_external_robot_joints(0, lead[0])

        steps = [arms[i].mpc.compute_step() for i in (0, 1)]
        for i in (0, 1):
            arms[i].last_result = steps[i]
        q_now = [np.asarray(arm.mpc.command_position())[:AXES] for arm in arms]
        for i in (0, 1):
            hist[i].append(q_now[i].copy())
        clearance, pair = common.measure_clearance(measurer, q_now[0], q_now[1])
        log.push(k, q_now[0], q_now[1], steps, clearance, pair)

        # Stall break: both filters stopped the arms short of their goals.
        if not any(backoff) and not all(done):
            moving = [
                not done[i]
                and dwell[i] == 0
                and len(hist[i]) == STALL_WINDOWS
                and float(np.max(np.abs(hist[i][-1] - hist[i][0]))) >= STALL_EPS_RAD
                for i in (0, 1)
            ]
            if not any(moving):
                victim = backoff_side
                arms[victim].plan_and_submit(q_now[victim].tolist(), k, "backoff")
                arms[victim].want_new_window = False
                backoff[victim] = BACKOFF_PACKETS
                log.replans[victim].append((k, "backoff"))
                log.backoffs[victim] += 1
                backoff_side = 1 - backoff_side

    return log


def summarize(log: Log, legs_limit: int, cbf: bool) -> None:
    clearance = np.asarray(log.clearance)
    pair = np.asarray(log.pair)
    arm_arm = np.array(["/robot1/" in p for p in pair])
    finite_aa = np.isfinite(clearance) & arm_arm
    solve = np.asarray(log.solve_ms)
    print(
        "CBF=%s  packets=%d  wall/window=%.2f ms"
        % (cbf, len(log.t), solve.sum() / max(1, len(log.t)))
    )
    if finite_aa.any():
        idx = np.where(finite_aa)[0]
        worst = idx[int(np.argmin(clearance[idx]))]
        print(
            "true arm-arm min %+.1f mm (%s)  safe=%.0f mm"
            % (clearance[worst] * 1000.0, pair[worst], common.SAFE_DISTANCE_M * 1000.0)
        )
    print(
        "solve mean=%.2f p99=%.2f max=%.2f ms  replans L/R=%d/%d  backoffs L/R=%d/%d"
        % (
            solve.mean(),
            np.percentile(solve, 99),
            solve.max(),
            len(log.replans[0]),
            len(log.replans[1]),
            log.backoffs[0],
            log.backoffs[1],
        )
    )
    for i, name in ((0, "left"), (1, "right")):
        states = np.asarray(log.states[i])
        deviating = int(np.sum(states == int(mim.ExecutionState.DEVIATING)))
        braking = int(np.sum(states == int(mim.ExecutionState.FALLBACK_BRAKING)))
        print(
            "arm %d %-5s  arrivals=%d/%d  deviating=%d  fallback=%d  max slack=%.2f mm  "
            "backup failures=%d"
            % (
                i,
                name,
                log.legs[i],
                legs_limit,
                deviating,
                braking,
                max(log.slack[i]) * 1000.0,
                sum(1 for ok in log.backup[i] if not ok),
            )
        )


def report(log: Log, cbf: bool) -> None:
    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = np.asarray(log.t)
    fig, axes = plt.subplots(3, 1, figsize=(10.0, 7.5), sharex=True)
    axes[0].plot(t, np.asarray(log.q[0])[:, 0], lw=1.1, label="left q1")
    axes[0].plot(t, np.asarray(log.q[1])[:, 0], lw=1.1, label="right q1")
    axes[0].set_ylabel("q1 [rad]")
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].plot(t, np.asarray(log.clearance) * 1000.0, lw=1.1, color="#059669")
    axes[1].axhline(common.SAFE_DISTANCE_M * 1000.0, ls=":", lw=0.9, color="#dc2626")
    axes[1].axhline(0.0, lw=0.6, color="#111827")
    axes[1].set_ylabel("true arm-arm [mm]")

    for i, color in ((0, "#2563eb"), (1, "#dc2626")):
        axes[2].plot(t, log.states[i], lw=1.0, drawstyle="steps-post", color=color)
    axes[2].set_yticks(
        range(len(STATE_NAMES)), labels=["Foll.", "Dev.", "Brake", "Held"]
    )
    axes[2].set_ylabel("state")
    axes[2].set_xlabel("time [s]")
    for ax in axes:
        ax.grid(True, alpha=0.3)
        for i in (0, 1):
            for k, _ in log.replans[i]:
                ax.axvline(float(k) * common.DT, lw=0.4, color="#9ca3af", alpha=0.5)
    fig.tight_layout()
    out = DUMP + ("_no_cbf" if not cbf else "") + ".png"
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140)
    print("plot saved:", out)
    if common.PLOT:
        plt.show()


def replay(log: Log) -> int:
    from mim_demo import downsample_for_viz

    q, _ = downsample_for_viz(log.q12(), 0.1, common.DT)
    left, right = common.write_two_track_csv(q, DUMP)
    print("replaying in MORA")
    return common.launch_track_replay(left, right)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--legs", type=int, default=LEGS, help="arrivals per arm")
    parser.add_argument("--packets", type=int, default=PACKETS)
    parser.add_argument("--speed", type=float, default=1.0, help="URDF v/a/j scale")
    parser.add_argument(
        "--arm-arm-safe",
        type=float,
        default=ARM_ARM_SAFE_M,
        help="deducted arm-arm air gap [m]",
    )
    parser.add_argument("--no-cbf", action="store_true", help="collision baseline")
    parser.add_argument("--no-viz", action="store_true")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    common.PLOT = not args.no_plot

    wall = time.perf_counter()
    log = run(args.legs, args.packets, not args.no_cbf, args.speed, args.arm_arm_safe)
    print(
        "wall/window = %.2f ms"
        % (1000.0 * (time.perf_counter() - wall) / max(1, len(log.t)))
    )
    summarize(log, args.legs, not args.no_cbf)
    if not args.no_plot:
        report(log, not args.no_cbf)
    if not args.no_viz:
        return replay(log)
    return 0


if __name__ == "__main__":
    sys.exit(main())
