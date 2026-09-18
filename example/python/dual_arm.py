#!/usr/bin/env python3
"""Dual-arm crossing P2P: direct baseline, per-arm 6-D planning, unified 12-D QP.

One scenario, three execution modes (chosen with --mode):

  direct  the 12-D straight line q(s) = (1-s) q_start + s q_goal, no controller.
          Both targets are collision-free, but the synchronized line puts the
          forearms through each other mid-path.
  6d      two independent MicroiMPC instances, one per arm. Each tracks its own
          MIR window and sees the partner through set_external_robot_joints();
          the caller-side runner re-plans on fallback/slack/deviation. Two QPs
          per window, mutual geometry one window stale.
  12d     one MicroiMPC over q = [q_left, q_right]. One 12-axis QP per window;
          an arm-arm CBF row carries the left Jacobian in columns 0-5 and the
          right in columns 6-11, so the yield is decided inside the solve.

`--reference {track,sgr}` selects MIR windows + mailbox (Track) or rest
setpoints (SGR) for the 12d mode; the 6d mode always uses the per-arm Track
coordinator. `--no-cbf` drops the barrier. `--bench` times both architectures
on the same run. `--viz` splits the 12-D command into two 6-axis CSVs and
replays it in the MORA OSG viewer.

Run:
    pip install -e .
    python3 example/python/dual_arm.py --mode all
    python3 example/python/dual_arm.py --mode 12d --reference track --viz
    python3 example/python/dual_arm.py --mode 6d --no-cbf
    python3 example/python/dual_arm.py --bench
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

import microi_mpc as mim

import dual_arm_common as common

# --- edit these ---
HOME = list(common.DEFAULT_HOME)
# Crossing P2P: both targets clear (6.1 cm apart) and each reachable alone
# (>= 7 cm from the partner at home); the synchronized motion between them
# collides mid-path (-3 cm). This is the case that needs CBF coordination.
LEFT_GOAL = [1.0, 0.6, -2.0, 0.0, 0.5, 0.0]
RIGHT_GOAL = [-0.8, 0.3, -1.6, 0.0, 0.5, 0.0]
# Speed knob: common.SPEED_SCALE scales URDF v/a/j. MIR uses speed_scale=1.0.
# The 12-D barrier is conservative while one arm yields: the QP can transiently
# relax ~2 mm of *predicted* slack while the true geometry still clears the air
# gap. Report and stop above this line, not at 1 mm.
SLACK_STOP_M = 5.0 * mim.constants.BARRIER_HOLD_M
PACKETS = 420
BENCH_PACKETS = 300
DUMP = str(Path(__file__).resolve().parent / "output" / "microi_mpc_dual_arm_modes")
# --- end knobs ---

AXES = common.AXES
STATE_NAMES = common.STATE_NAMES


# --------------------------------------------------------------------------- #
# Result record
# --------------------------------------------------------------------------- #


class Run:
    def __init__(self, label: str) -> None:
        self.label = label
        self.t: list[float] = []
        self.q12: list[np.ndarray] = []
        self.clearance: list[float] = []
        self.pair: list[str] = []
        self.states: list[int] = []
        self.slack: list[float] = []
        self.replans: list[int] = []
        self.blocked = False
        self.reached = False
        self.min_arm_clearance = float("inf")
        self.backup_failures = 0
        self.solve_ms: list[float] = []

    def push(self, k: int, q12, step, clearance: float, pair: str) -> None:
        self.t.append((k + 1) * common.DT)
        self.q12.append(np.asarray(q12))
        self.clearance.append(clearance)
        self.pair.append(pair)
        self.states.append(int(step.execution_state))
        self.slack.append(step.max_slack)
        if not step.backup_valid:
            self.backup_failures += 1
        if "/robot1/" in pair:
            self.min_arm_clearance = min(self.min_arm_clearance, clearance)


class _FakeStep:
    """The straight line has no controller step; keep the log fields uniform."""

    execution_state = mim.ExecutionState.FOLLOWING
    max_slack = 0.0
    backup_valid = True


def measure12(measurer: mim.MicroiMPC, q12) -> tuple[float, str]:
    c = measurer.barrier_clearance_at(q12)
    return c.signed_distance_m, c.closest_pair


# --------------------------------------------------------------------------- #
# direct: 12-D straight line, no controller
# --------------------------------------------------------------------------- #


def run_direct(samples: int = 60) -> Run:
    run = Run("direct")
    measurer = common.make_dual_arm12(True, False)
    q0 = np.asarray(HOME + HOME, dtype=float)
    q1 = np.asarray(LEFT_GOAL + RIGHT_GOAL, dtype=float)
    for k, s in enumerate(np.linspace(0.0, 1.0, samples)):
        q = q0 + (q1 - q0) * s
        clearance, pair = measure12(measurer, q)
        run.push(k, q, _FakeStep(), clearance, pair)
    return run


# --------------------------------------------------------------------------- #
# 6d: two independent instances (shared runner)
# --------------------------------------------------------------------------- #


def run_6d(cbf: bool, packets: int) -> Run:
    runner = common.Runner(cbf)
    runner.set_goal(0, LEFT_GOAL)
    runner.set_goal(1, RIGHT_GOAL)
    runner.step(packets, "crossing", stop_when_converged=True)

    run = Run("6d")
    for k in range(len(runner.log["t"])):
        q12 = np.concatenate(
            [runner.log["q"][0][k][:AXES], runner.log["q"][1][k][:AXES]]
        )
        run.t.append(runner.log["t"][k])
        run.q12.append(q12)
        run.clearance.append(runner.log["clearance"][k])
        run.pair.append(runner.log["pair"][k])
        run.states.append(max(runner.log["states"][0][k], runner.log["states"][1][k]))
        run.slack.append(max(runner.log["slack"][0][k], runner.log["slack"][1][k]))
        run.solve_ms.append(runner.log["solve_ms"][k])
    run.replans = [len(runner.arms[0].replans), len(runner.arms[1].replans)]
    run.reached = runner.converged(0) and runner.converged(1)
    for pair, clearance in zip(run.pair, run.clearance):
        if "/robot1/" in pair:
            run.min_arm_clearance = min(run.min_arm_clearance, clearance)
    return run


# --------------------------------------------------------------------------- #
# 12d: one unified instance
# --------------------------------------------------------------------------- #


def run_12d(track: bool, cbf: bool, packets: int) -> Run:
    run = Run("12d-track" if track else "12d-sgr")
    mpc = common.make_dual_arm12(cbf, track)
    measurer = common.make_dual_arm12(True, False) if not cbf else mpc
    goal12 = LEFT_GOAL + RIGHT_GOAL
    source = common.make_source(mpc) if track else None
    sequence = 0
    replan_q: list[np.ndarray] = []
    last_replan = -common.REPLAN_MIN_GAP
    last_step = None

    def submit(reason: str, k: int) -> None:
        nonlocal sequence, last_replan
        sequence += 1
        window = source.plan_to_goal(
            mpc.command_position(),
            mpc.command_velocity(),
            mpc.command_acceleration(),
            goal12,
            sequence,
        )
        if mpc.submit_track_reference(window) == int(mim.ReferenceRejectReason.NONE):
            run.replans.append(k)
            last_replan = k
            replan_q.append(np.asarray(mpc.command_position()).copy())
            if len(run.replans) <= 8:
                print(
                    "replan %2d at packet %3d  reason=%s"
                    % (len(run.replans), k, reason)
                )

    if track:
        submit("first", 0)
    else:
        mpc.set_goal(goal12)

    for k in range(packets):
        if (
            track
            and not run.blocked
            and last_step is not None
            and k - last_replan >= common.REPLAN_MIN_GAP
        ):
            if len(replan_q) >= 3:
                progress = float(
                    np.max(np.abs(np.asarray(mpc.command_position()) - replan_q[-3]))
                )
                if progress < 5e-3:
                    run.blocked = True
                    print("blocked at packet %d: 12-D planner stalled" % k)
            if not run.blocked:
                if last_step.max_slack >= SLACK_STOP_M:
                    run.blocked = True
                    print(
                        "blocked at packet %d: slack %.2f mm above the stop line"
                        % (k, last_step.max_slack * 1000)
                    )
                elif last_step.execution_state in (
                    mim.ExecutionState.FALLBACK_BRAKING,
                    mim.ExecutionState.HELD,
                ):
                    submit("fallback", k)
                elif last_step.nominal_error_rad >= common.DEVIATION_BUDGET_RAD:
                    submit("deviation", k)
        if run.blocked:
            break
        step = mpc.compute_step()
        last_step = step
        clearance, pair = measure12(measurer, mpc.command_position())
        run.push(k, mpc.command_position(), step, clearance, pair)
        run.solve_ms.append(step.solve_time_ms)
        if common.settled(mpc, goal12):
            run.reached = True
            break
    return run


# --------------------------------------------------------------------------- #
# Reporting / replay
# --------------------------------------------------------------------------- #


def summarize(run: Run) -> None:
    q = run.q12[-1] if run.q12 else np.zeros(2 * AXES)
    goal = np.asarray(LEFT_GOAL + RIGHT_GOAL)
    err = float(np.max(np.abs(q - goal)))
    finite = [c for c in run.clearance if np.isfinite(c)]
    print(
        "%-9s packets=%3d  min arm-arm=%+.4f m (%s)  reached=%s  final|q-goal|=%.4f  "
        "max slack=%.2f mm  states=%s"
        % (
            run.label,
            len(run.t),
            min(finite) if finite else float("nan"),
            run.pair[int(np.argmin(run.clearance))],
            run.reached,
            err,
            max(run.slack) * 1000.0,
            sorted({STATE_NAMES[s] for s in run.states}),
        )
    )
    if run.replans:
        print(
            "          replans=%s  backup failures=%d"
            % (run.replans, run.backup_failures)
        )


def plot_runs(runs: list[Run], no_cbf: bool) -> None:
    import matplotlib

    if not common.PLOT:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(
        len(runs), 3, figsize=(12.5, 3.0 * len(runs)), squeeze=False
    )
    fig.suptitle(
        "dual-arm crossing P2P: %s"
        % ("CBF on" if not no_cbf else "CBF off (comparison)")
    )
    for row, run in enumerate(runs):
        t = np.asarray(run.t)
        q = np.asarray(run.q12)
        axes[row][0].plot(t, q[:, 0], lw=1.1, color="#2563eb", label="left q1")
        axes[row][0].plot(t, q[:, AXES], lw=1.1, color="#dc2626", label="right q1")
        axes[row][0].axhline(LEFT_GOAL[0], ls=":", lw=0.8, color="#2563eb")
        axes[row][0].axhline(RIGHT_GOAL[0], ls=":", lw=0.8, color="#dc2626")
        axes[row][0].set_ylabel("%s\nq1 [rad]" % run.label)
        axes[row][0].legend(loc="lower right", fontsize=7)

        axes[row][1].plot(
            t, np.asarray(run.clearance) * 1000.0, lw=1.1, color="#059669"
        )
        axes[row][1].axhline(
            common.SAFE_DISTANCE_M * 1000.0, ls=":", lw=0.8, color="#dc2626"
        )
        axes[row][1].axhline(0.0, ls="-", lw=0.6, color="#111827")
        axes[row][1].set_ylabel("clearance [mm]")

        axes[row][2].plot(
            t, run.states, lw=1.0, drawstyle="steps-post", color="#7c3aed"
        )
        axes[row][2].set_yticks(
            range(len(STATE_NAMES)), labels=["Foll.", "Dev.", "Brake", "Held"]
        )
        axes[row][2].set_ylabel("state")
        for k in run.replans:
            for ax in axes[row]:
                ax.axvline(float(k) * common.DT, lw=0.5, color="#9ca3af", alpha=0.6)
        for ax in axes[row]:
            ax.grid(True, alpha=0.3)
    for ax in axes[-1]:
        ax.set_xlabel("time [s]")
    fig.tight_layout()
    Path(DUMP).parent.mkdir(parents=True, exist_ok=True)
    out = DUMP + ("_no_cbf" if no_cbf else "") + ".png"
    fig.savefig(out, dpi=140)
    print("plot saved:", out)
    if common.PLOT:
        plt.show()


def replay_in_mora(run: Run) -> int:
    from mim_demo import downsample_for_viz

    q, _ = downsample_for_viz(np.asarray(run.q12), 0.1, common.DT)
    left, right = common.write_two_track_csv(
        q, "%s_%s" % (DUMP, run.label.replace("-", "_"))
    )
    print("replaying %s in MORA" % run.label)
    return common.launch_track_replay(left, right)


def bench() -> None:
    """Same run, both architectures: is the 12-D QP slower in practice?"""
    means = []
    for label, runner in (
        ("6d (two QPs)", lambda: run_6d(True, BENCH_PACKETS)),
        ("12d (one QP)", lambda: run_12d(True, True, BENCH_PACKETS)),
    ):
        wall_start = time.perf_counter()
        run = runner()
        wall_ms = 1000.0 * (time.perf_counter() - wall_start)
        t = np.asarray(run.solve_ms)
        print(
            "%-13s windows=%d  solve mean=%.2f  p50=%.2f  p95=%.2f  p99=%.2f  max=%.2f ms  "
            "wall/window=%.2f ms"
            % (
                label,
                len(t),
                t.mean(),
                np.percentile(t, 50),
                np.percentile(t, 95),
                np.percentile(t, 99),
                t.max(),
                wall_ms / max(1, len(t)),
            )
        )
        means.append(t.mean())
    if means[0] > 0:
        print("12D mean / 6D mean = %.2fx" % (means[1] / means[0]))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("direct", "6d", "12d", "all"), default="all")
    parser.add_argument("--reference", choices=("track", "sgr"), default="track")
    parser.add_argument("--no-cbf", action="store_true")
    parser.add_argument("--packets", type=int, default=PACKETS)
    parser.add_argument(
        "--bench", action="store_true", help="time 6d vs 12d on the same run"
    )
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--viz", action="store_true")
    args = parser.parse_args()
    common.PLOT = not args.no_plot
    if args.bench:
        bench()
        return 0

    runs: list[Run] = []
    modes = ("direct", "6d", "12d") if args.mode == "all" else (args.mode,)
    for mode in modes:
        if mode == "direct":
            run = run_direct()
        elif mode == "6d":
            run = run_6d(not args.no_cbf, args.packets)
        else:
            run = run_12d(args.reference == "track", not args.no_cbf, args.packets)
        summarize(run)
        runs.append(run)
        if args.viz:
            replay_in_mora(run)
    if common.PLOT:
        plot_runs(runs, args.no_cbf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
